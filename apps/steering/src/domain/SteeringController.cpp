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
    last_cmd_ms_           = 0;
    last_test_log_ms_      = 0;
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
    tracking_              = true;
    cmd_timed_out_         = false;
    overcurrent_tripped_   = false;
    k_mutex_unlock(&lock_);

    return 0;
}

void SteeringController::stop() {
    k_mutex_lock(&lock_, K_FOREVER);
    tracking_      = false;
    duty_permille_ = 0;
    motor_.disable();
    k_mutex_unlock(&lock_);
}

ControlTickResult SteeringController::control_tick(int16_t current_angle_cdeg, bool allow_drive) {
    const int64_t now = k_uptime_get();
    const uint16_t sampled_curr = motor_.read_current_deci_a();
    const int16_t sampled_temp  = motor_.read_temp_deci_c();

    bool log_test_state = false;
    int16_t log_target = 0;
    int32_t log_error = 0;
    int16_t log_duty = 0;

    k_mutex_lock(&lock_, K_FOREVER);
    motor_current_deci_a_ = sampled_curr;
    motor_temp_deci_c_    = sampled_temp;

    if (!allow_drive || !tracking_) {
        tracking_      = false;
        duty_permille_ = 0;
        motor_.disable();
        k_mutex_unlock(&lock_);
        return ControlTickResult::OK;
    }

    /* Latching overcurrent protection guard */
    if (sampled_curr > current_limit_deci_a_) {
        tracking_            = false;
        overcurrent_tripped_ = true;
        duty_permille_       = 0;
        motor_.disable();
        k_mutex_unlock(&lock_);
        return ControlTickResult::OVERCURRENT;
    }

    /* Command timeout watchdog while actively tracking (#20) */
    const uint16_t effective_timeout_ms =
        (cmd_timeout_ms_ >= kMinCmdTimeoutMs) ? cmd_timeout_ms_ : kMinCmdTimeoutMs;
    if ((now - last_cmd_ms_) > static_cast<int64_t>(effective_timeout_ms)) {
        tracking_      = false;
        cmd_timed_out_ = true;
        duty_permille_ = 0;
        motor_.disable();
        k_mutex_unlock(&lock_);
        return ControlTickResult::CMD_TIMEOUT;
    }

    /*
     * TODO(control): Replace this simple bench-test placeholder with the final
     * steering control law (gains kp_centi_, ki_centi_, kd_centi_, deadband_cdeg_,
     * and target_ang_vel_cdeg_s_ are already wired from SteeringParamStore / CAN).
     */
    const int16_t clamped_goal = clamp_to_endstops_locked(target_angle_cdeg_);
    const int32_t error = static_cast<int32_t>(clamped_goal) -
                          static_cast<int32_t>(current_angle_cdeg);

    int16_t out = 0;
    if (abs(error) > static_cast<int32_t>(deadband_cdeg_)) {
        out = (error > 0) ? kTestDutyPermille : static_cast<int16_t>(-kTestDutyPermille);
    }

    /* Prevent driving further outward if wheel angle is already beyond software endstops */
    if ((current_angle_cdeg >= max_angle_cdeg_ && out > 0) ||
        (current_angle_cdeg <= min_angle_cdeg_ && out < 0)) {
        out = 0;
    }

    duty_permille_ = out;
    if (duty_permille_ == 0) {
        motor_.disable();
    } else {
        motor_.set_output_permille(duty_permille_);
    }

    if ((now - last_test_log_ms_) >= 500LL) {
        last_test_log_ms_ = now;
        log_test_state    = true;
        log_target        = clamped_goal;
        log_error         = error;
        log_duty          = duty_permille_;
    }
    k_mutex_unlock(&lock_);

    if (log_test_state) {
        LOG_INF("[CTRL TEST] target=%d.%02d deg, cur=%d.%02d deg, err=%d.%02d deg, duty=%d/1000",
                log_target / 100, abs(log_target) % 100,
                current_angle_cdeg / 100, abs(current_angle_cdeg) % 100,
                log_error / 100, abs(log_error) % 100,
                log_duty);
    }

    return ControlTickResult::OK;
}

void SteeringController::set_pid(uint16_t kp_centi, uint16_t ki_centi,
                                 uint16_t kd_centi, uint16_t deadband_cdeg) {
    k_mutex_lock(&lock_, K_FOREVER);
    kp_centi_      = kp_centi;
    ki_centi_      = ki_centi;
    kd_centi_      = kd_centi;
    deadband_cdeg_ = deadband_cdeg;
    k_mutex_unlock(&lock_);
}

void SteeringController::set_angle_limits(int16_t min_angle_cdeg, int16_t max_angle_cdeg) {
    k_mutex_lock(&lock_, K_FOREVER);
    min_angle_cdeg_    = min_angle_cdeg;
    max_angle_cdeg_    = max_angle_cdeg;
    target_angle_cdeg_ = clamp_to_endstops_locked(target_angle_cdeg_);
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
    tracking_             = false;
    duty_permille_        = 0;
    motor_.disable();
    k_mutex_unlock(&lock_);
}

SteeringActuatorTelemetry SteeringController::get_telemetry() const {
    k_mutex_lock(&lock_, K_FOREVER);
    SteeringActuatorTelemetry out{};
    out.target_angle_cdeg       = target_angle_cdeg_;
    out.ramped_target_cdeg      = target_angle_cdeg_;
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
