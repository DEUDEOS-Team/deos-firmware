#include "SteeringController.hpp"

#include <stdlib.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(steering_controller, LOG_LEVEL_INF);

namespace steering::domain {

SteeringController::SteeringController(hal::IMotorDriver &motor)
    : motor_(motor) {
    k_mutex_init(&lock_);
}

int SteeringController::init() {
    int rc = motor_.init();

    k_mutex_lock(&lock_, K_FOREVER);
    target_angle_cdeg_     = 0;
    target_ang_vel_cdeg_s_ = 0U;
    duty_permille_         = 0;
    motor_current_deci_a_  = 0U;
    motor_temp_deci_c_     = 300;
    kp_centi_              = kDefaultPidKpCenti;
    ki_centi_              = kDefaultPidKiCenti;
    kd_centi_              = kDefaultPidKdCenti;
    deadband_cdeg_         = kDefaultDeadbandCdeg;
    current_limit_deci_a_  = kDefaultCurrentLimDa;
    cmd_timeout_ms_        = kDefaultCmdTimeoutMs;
    integral_accum_        = 0;
    prev_error_cdeg_       = 0;
    last_cmd_ms_           = 0;
    tracking_              = false;
    cmd_timed_out_         = false;
    motor_.disable();
    k_mutex_unlock(&lock_);

    return rc;
}

int SteeringController::set_target(int16_t target_angle_cdeg, uint16_t target_ang_vel_cdeg_s) {
    const int64_t now = k_uptime_get();

    k_mutex_lock(&lock_, K_FOREVER);
    target_angle_cdeg_     = target_angle_cdeg;
    target_ang_vel_cdeg_s_ = target_ang_vel_cdeg_s;
    last_cmd_ms_           = now;
    tracking_              = true;
    cmd_timed_out_         = false;
    k_mutex_unlock(&lock_);

    return 0;
}

void SteeringController::stop() {
    k_mutex_lock(&lock_, K_FOREVER);
    tracking_        = false;
    duty_permille_   = 0;
    integral_accum_  = 0;
    prev_error_cdeg_ = 0;
    motor_.disable();
    k_mutex_unlock(&lock_);
}

bool SteeringController::control_tick(int16_t current_angle_cdeg, bool allow_drive) {
    const int64_t now = k_uptime_get();
    const uint16_t sampled_curr = motor_.read_current_deci_a();
    const int16_t sampled_temp = motor_.read_temp_deci_c();

    k_mutex_lock(&lock_, K_FOREVER);
    motor_current_deci_a_ = sampled_curr;
    motor_temp_deci_c_    = sampled_temp;

    if (!allow_drive || !tracking_) {
        tracking_       = false;
        duty_permille_  = 0;
        integral_accum_ = 0;
        motor_.disable();
        k_mutex_unlock(&lock_);
        return false;
    }

    /* Command timeout watchdog while actively tracking (#20) */
    if (cmd_timeout_ms_ > 0U &&
        (now - last_cmd_ms_) > static_cast<int64_t>(cmd_timeout_ms_)) {
        tracking_       = false;
        cmd_timed_out_  = true;
        duty_permille_  = 0;
        integral_accum_ = 0;
        motor_.disable();
        k_mutex_unlock(&lock_);
        return true;
    }

    /* Overcurrent protection guard */
    if (sampled_curr > current_limit_deci_a_) {
        duty_permille_ = 0;
        motor_.disable();
        k_mutex_unlock(&lock_);
        return false;
    }

    /* Closed-loop position PID (error in 0.01 deg) */
    const int32_t error = static_cast<int32_t>(target_angle_cdeg_) -
                          static_cast<int32_t>(current_angle_cdeg);
    if (abs(error) <= static_cast<int32_t>(deadband_cdeg_)) {
        duty_permille_   = 0;
        prev_error_cdeg_ = 0;
        motor_.disable();
        k_mutex_unlock(&lock_);
        return false;
    }

    integral_accum_ += error;
    if (integral_accum_ > 50000) {
        integral_accum_ = 50000;
    } else if (integral_accum_ < -50000) {
        integral_accum_ = -50000;
    }

    const int32_t deriv = error - static_cast<int32_t>(prev_error_cdeg_);
    prev_error_cdeg_ = static_cast<int16_t>(error);

    int32_t out = (static_cast<int32_t>(kp_centi_) * error +
                   static_cast<int32_t>(ki_centi_) * integral_accum_ / 100 +
                   static_cast<int32_t>(kd_centi_) * deriv) / 100;

    if (out > 1000) {
        out = 1000;
    } else if (out < -1000) {
        out = -1000;
    }

    duty_permille_ = static_cast<int16_t>(out);
    motor_.set_output_permille(duty_permille_);
    k_mutex_unlock(&lock_);

    return false;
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

void SteeringController::set_safety_limits(uint16_t current_limit_deci_a,
                                           uint16_t cmd_timeout_ms) {
    k_mutex_lock(&lock_, K_FOREVER);
    current_limit_deci_a_ = current_limit_deci_a;
    cmd_timeout_ms_       = cmd_timeout_ms;
    k_mutex_unlock(&lock_);
}

SteeringActuatorTelemetry SteeringController::get_telemetry() const {
    k_mutex_lock(&lock_, K_FOREVER);
    SteeringActuatorTelemetry out{};
    out.target_angle_cdeg       = target_angle_cdeg_;
    out.target_ang_vel_cdeg_s   = target_ang_vel_cdeg_s_;
    out.commanded_duty_permille = duty_permille_;
    out.motor_current_deci_a    = motor_current_deci_a_;
    out.motor_temp_deci_c       = motor_temp_deci_c_;
    out.is_tracking_target      = tracking_;
    out.cmd_timed_out           = cmd_timed_out_;
    k_mutex_unlock(&lock_);
    return out;
}

} // namespace steering::domain
