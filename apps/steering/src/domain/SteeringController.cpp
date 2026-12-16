#include "SteeringController.hpp"

#include <stdlib.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(steering_controller, LOG_LEVEL_INF);

namespace steering::domain {

SteeringController::SteeringController(hal::IMotorDriver &motor)
    : motor_(motor) {
    k_mutex_init(&lock_);
}

int16_t SteeringController::clamp_to_endstops_locked(int16_t angle_cdeg) const {
    if (angle_cdeg < min_angle_cdeg_) {
        return min_angle_cdeg_;
    }
    if (angle_cdeg > max_angle_cdeg_) {
        return max_angle_cdeg_;
    }
    return angle_cdeg;
}

int SteeringController::init() {
    const int rc = motor_.init();

    k_mutex_lock(&lock_, K_FOREVER);
    target_angle_cdeg_     = 0;
    ramped_target_cdeg_    = 0;
    target_ang_vel_cdeg_s_ = 0U;
    duty_permille_         = 0;
    motor_current_deci_a_  = 0U;
    motor_temp_deci_c_     = 300;
    min_angle_cdeg_        = kDefaultMinAngleCdeg;
    max_angle_cdeg_        = kDefaultMaxAngleCdeg;
    kp_centi_              = kDefaultPidKpCenti;
    ki_centi_              = kDefaultPidKiCenti;
    kd_centi_              = kDefaultPidKdCenti;
    deadband_cdeg_         = kDefaultDeadbandCdeg;
    current_limit_deci_a_  = kDefaultCurrentLimDa;
    cmd_timeout_ms_        = kDefaultCmdTimeoutMs;
    integral_accum_        = 0;
    prev_angle_cdeg_       = 0;
    prev_angle_seeded_     = false;
    ramp_seeded_           = false;
    last_cmd_ms_           = 0;
    tracking_              = false;
    cmd_timed_out_         = false;
    overcurrent_tripped_   = false;
    motor_.disable();
    k_mutex_unlock(&lock_);

    return rc;
}

int SteeringController::set_target(int16_t target_angle_cdeg, uint16_t target_ang_vel_cdeg_s) {
    const int64_t now = k_uptime_get();

    k_mutex_lock(&lock_, K_FOREVER);
    target_angle_cdeg_     = clamp_to_endstops_locked(target_angle_cdeg);
    target_ang_vel_cdeg_s_ = target_ang_vel_cdeg_s;
    last_cmd_ms_           = now;
    if (!tracking_) {
        ramp_seeded_       = false;
        prev_angle_seeded_ = false;
        integral_accum_    = 0;
    }
    tracking_            = true;
    cmd_timed_out_       = false;
    overcurrent_tripped_ = false;
    k_mutex_unlock(&lock_);

    return 0;
}

void SteeringController::stop() {
    k_mutex_lock(&lock_, K_FOREVER);
    tracking_          = false;
    duty_permille_     = 0;
    integral_accum_    = 0;
    prev_angle_seeded_ = false;
    ramp_seeded_       = false;
    motor_.disable();
    k_mutex_unlock(&lock_);
}

ControlTickResult SteeringController::control_tick(int16_t current_angle_cdeg, bool allow_drive) {
    const int64_t now = k_uptime_get();
    const uint16_t sampled_curr = motor_.read_current_deci_a();
    const int16_t sampled_temp  = motor_.read_temp_deci_c();

    k_mutex_lock(&lock_, K_FOREVER);
    motor_current_deci_a_ = sampled_curr;
    motor_temp_deci_c_    = sampled_temp;

    if (!allow_drive || !tracking_) {
        tracking_          = false;
        duty_permille_     = 0;
        integral_accum_    = 0;
        prev_angle_seeded_ = false;
        ramp_seeded_       = false;
        motor_.disable();
        k_mutex_unlock(&lock_);
        return ControlTickResult::OK;
    }

    /* Latching overcurrent protection guard (always active, independent of tracking error) */
    if (sampled_curr > current_limit_deci_a_) {
        tracking_            = false;
        overcurrent_tripped_ = true;
        duty_permille_       = 0;
        integral_accum_      = 0;
        prev_angle_seeded_   = false;
        ramp_seeded_         = false;
        motor_.disable();
        k_mutex_unlock(&lock_);
        return ControlTickResult::OVERCURRENT;
    }

    /* Command timeout watchdog while actively tracking (#20) */
    const uint16_t effective_timeout_ms =
        (cmd_timeout_ms_ >= kMinCmdTimeoutMs) ? cmd_timeout_ms_ : kMinCmdTimeoutMs;
    if ((now - last_cmd_ms_) > static_cast<int64_t>(effective_timeout_ms)) {
        tracking_          = false;
        cmd_timed_out_     = true;
        duty_permille_     = 0;
        integral_accum_    = 0;
        prev_angle_seeded_ = false;
        ramp_seeded_       = false;
        motor_.disable();
        k_mutex_unlock(&lock_);
        return ControlTickResult::CMD_TIMEOUT;
    }

    /* Angular-velocity slew-rate limiter (0 = unlimited step to clamped target) */
    const int16_t clamped_goal = clamp_to_endstops_locked(target_angle_cdeg_);
    if (!ramp_seeded_) {
        ramped_target_cdeg_ = clamp_to_endstops_locked(current_angle_cdeg);
        ramp_seeded_ = true;
    }

    if (target_ang_vel_cdeg_s_ == 0U) {
        ramped_target_cdeg_ = clamped_goal;
    } else {
        int32_t max_step =
            (static_cast<int32_t>(target_ang_vel_cdeg_s_) * kControlPeriodMs + 500) / 1000;
        if (max_step < 1) {
            max_step = 1;
        }
        const int32_t diff =
            static_cast<int32_t>(clamped_goal) - static_cast<int32_t>(ramped_target_cdeg_);
        if (diff > max_step) {
            ramped_target_cdeg_ =
                clamp_to_endstops_locked(static_cast<int16_t>(ramped_target_cdeg_ + max_step));
        } else if (diff < -max_step) {
            ramped_target_cdeg_ =
                clamp_to_endstops_locked(static_cast<int16_t>(ramped_target_cdeg_ - max_step));
        } else {
            ramped_target_cdeg_ = clamped_goal;
        }
    }

    /* Software endstop protection against driving further past physical travel bounds */
    const int32_t error = static_cast<int32_t>(ramped_target_cdeg_) -
                          static_cast<int32_t>(current_angle_cdeg);
    if (abs(error) <= static_cast<int32_t>(deadband_cdeg_)) {
        duty_permille_     = 0;
        integral_accum_    = 0;
        prev_angle_cdeg_   = current_angle_cdeg;
        prev_angle_seeded_ = true;
        motor_.disable();
        k_mutex_unlock(&lock_);
        return ControlTickResult::OK;
    }

    integral_accum_ += error;
    if (integral_accum_ > 50000) {
        integral_accum_ = 50000;
    } else if (integral_accum_ < -50000) {
        integral_accum_ = -50000;
    }

    /* Derivative on measurement (-d(angle)/dt) avoids setpoint derivative kick */
    const int32_t deriv = prev_angle_seeded_
                              ? -(static_cast<int32_t>(current_angle_cdeg) -
                                  static_cast<int32_t>(prev_angle_cdeg_))
                              : 0;
    prev_angle_cdeg_   = current_angle_cdeg;
    prev_angle_seeded_ = true;

    /* 64-bit intermediate PID sum prevents signed overflow / direction inversion */
    const int64_t p_term = static_cast<int64_t>(kp_centi_) * static_cast<int64_t>(error);
    const int64_t i_term =
        (static_cast<int64_t>(ki_centi_) * static_cast<int64_t>(integral_accum_)) / 100LL;
    const int64_t d_term = static_cast<int64_t>(kd_centi_) * static_cast<int64_t>(deriv);
    int64_t out64 = (p_term + i_term + d_term) / 100LL;

    if (out64 > 1000LL) {
        out64 = 1000LL;
    } else if (out64 < -1000LL) {
        out64 = -1000LL;
    }

    /* Prevent driving further outward if wheel angle is already beyond software endstops */
    if ((current_angle_cdeg >= max_angle_cdeg_ && out64 > 0LL) ||
        (current_angle_cdeg <= min_angle_cdeg_ && out64 < 0LL)) {
        out64 = 0LL;
        integral_accum_ = 0;
    }

    duty_permille_ = static_cast<int16_t>(out64);
    if (duty_permille_ == 0) {
        motor_.disable();
    } else {
        motor_.set_output_permille(duty_permille_);
    }
    k_mutex_unlock(&lock_);

    return ControlTickResult::OK;
}

void SteeringController::set_pid(uint16_t kp_centi, uint16_t ki_centi,
                                 uint16_t kd_centi, uint16_t deadband_cdeg) {
    k_mutex_lock(&lock_, K_FOREVER);
    kp_centi_      = kp_centi;
    ki_centi_      = ki_centi;
    kd_centi_      = kd_centi;
    deadband_cdeg_ = deadband_cdeg;
    if (ki_centi_ == 0U) {
        integral_accum_ = 0;
    }
    k_mutex_unlock(&lock_);
}

void SteeringController::set_angle_limits(int16_t min_angle_cdeg, int16_t max_angle_cdeg) {
    k_mutex_lock(&lock_, K_FOREVER);
    min_angle_cdeg_     = min_angle_cdeg;
    max_angle_cdeg_     = max_angle_cdeg;
    target_angle_cdeg_  = clamp_to_endstops_locked(target_angle_cdeg_);
    ramped_target_cdeg_ = clamp_to_endstops_locked(ramped_target_cdeg_);
    k_mutex_unlock(&lock_);
}

void SteeringController::set_safety_limits(uint16_t current_limit_deci_a,
                                           uint16_t cmd_timeout_ms) {
    k_mutex_lock(&lock_, K_FOREVER);
    current_limit_deci_a_ = current_limit_deci_a;
    cmd_timeout_ms_       = (cmd_timeout_ms >= kMinCmdTimeoutMs) ? cmd_timeout_ms : kMinCmdTimeoutMs;
    k_mutex_unlock(&lock_);
}

void SteeringController::restore_defaults() {
    k_mutex_lock(&lock_, K_FOREVER);
    min_angle_cdeg_       = kDefaultMinAngleCdeg;
    max_angle_cdeg_       = kDefaultMaxAngleCdeg;
    kp_centi_             = kDefaultPidKpCenti;
    ki_centi_             = kDefaultPidKiCenti;
    kd_centi_             = kDefaultPidKdCenti;
    deadband_cdeg_        = kDefaultDeadbandCdeg;
    current_limit_deci_a_ = kDefaultCurrentLimDa;
    cmd_timeout_ms_       = kDefaultCmdTimeoutMs;
    target_angle_cdeg_    = 0;
    ramped_target_cdeg_   = 0;
    integral_accum_       = 0;
    prev_angle_seeded_    = false;
    ramp_seeded_          = false;
    tracking_             = false;
    duty_permille_        = 0;
    motor_.disable();
    k_mutex_unlock(&lock_);
}

SteeringActuatorTelemetry SteeringController::get_telemetry() const {
    k_mutex_lock(&lock_, K_FOREVER);
    SteeringActuatorTelemetry out{};
    out.target_angle_cdeg       = target_angle_cdeg_;
    out.ramped_target_cdeg      = ramped_target_cdeg_;
    out.target_ang_vel_cdeg_s   = target_ang_vel_cdeg_s_;
    out.commanded_duty_permille = duty_permille_;
    out.motor_current_deci_a    = motor_current_deci_a_;
    out.motor_temp_deci_c       = motor_temp_deci_c_;
    out.is_tracking_target      = tracking_;
    out.cmd_timed_out           = cmd_timed_out_;
    out.overcurrent_tripped     = overcurrent_tripped_;
    k_mutex_unlock(&lock_);
    return out;
}

} // namespace steering::domain
