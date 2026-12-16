#pragma once

#include <stdint.h>
#include <zephyr/kernel.h>

#include "../hal/IMotorDriver.hpp"
#include "SteeringTypes.hpp"

namespace steering::domain {

/**
 * @brief Hardware-independent steering actuator controller (SRP / DIP).
 *
 * Depends strictly on IMotorDriver. Owns:
 *  - Simple bench-test open-loop/deadband output placeholder (ready for custom control law)
 *  - Software endstop clamping
 *  - ACTIVE command-timeout watchdog (#20)
 *  - Latching overcurrent cutoff & immediate fail-safe stop()
 *  - Thread-safe telemetry snapshots (#24)
 */
class SteeringController {
public:
    static constexpr int32_t kControlPeriodMs  = 10;
    static constexpr int16_t kTestDutyPermille = 200; /* +-20.0% gentle bench-test drive */

    explicit SteeringController(hal::IMotorDriver &motor);

    SteeringController(const SteeringController &) = delete;
    SteeringController &operator=(const SteeringController &) = delete;

    int init();

    /**
     * @brief Latch a new target tyre angle and velocity cap, refreshing the watchdog.
     */
    int set_target(int16_t target_angle_cdeg, uint16_t target_ang_vel_cdeg_s);

    /**
     * @brief Immediately cut motor output and stop tracking.
     */
    void stop();

    /**
     * @brief Periodic control tick (10 ms).
     */
    ControlTickResult control_tick(int16_t current_angle_cdeg, bool allow_drive);

    void set_pid(uint16_t kp_centi, uint16_t ki_centi,
                 uint16_t kd_centi, uint16_t deadband_cdeg);

    void set_angle_limits(int16_t min_angle_cdeg, int16_t max_angle_cdeg);

    void set_safety_limits(uint16_t current_limit_deci_a, uint16_t cmd_timeout_ms);

    void restore_defaults();

    SteeringActuatorTelemetry get_telemetry() const;

private:
    int16_t clamp_to_endstops_locked(int16_t angle_cdeg) const;

    hal::IMotorDriver &motor_;

    mutable struct k_mutex lock_{};
    int16_t  target_angle_cdeg_{0};
    uint16_t target_ang_vel_cdeg_s_{0U};
    int16_t  duty_permille_{0};
    uint16_t motor_current_deci_a_{0U};
    int16_t  motor_temp_deci_c_{300};
    int16_t  min_angle_cdeg_{kDefaultMinAngleCdeg};
    int16_t  max_angle_cdeg_{kDefaultMaxAngleCdeg};
    uint16_t kp_centi_{kDefaultPidKpCenti};
    uint16_t ki_centi_{kDefaultPidKiCenti};
    uint16_t kd_centi_{kDefaultPidKdCenti};
    uint16_t deadband_cdeg_{kDefaultDeadbandCdeg};
    uint16_t current_limit_deci_a_{kDefaultCurrentLimDa};
    uint16_t cmd_timeout_ms_{kDefaultCmdTimeoutMs};
    int64_t  last_cmd_ms_{0};
    int64_t  last_test_log_ms_{0};
    bool     tracking_{false};
    bool     cmd_timed_out_{false};
    bool     overcurrent_tripped_{false};
};

} // namespace steering::domain
