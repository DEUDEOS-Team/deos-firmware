#pragma once

#include <stdint.h>
#include <zephyr/kernel.h>

#include "../hal/IMotorDriver.hpp"
#include "SteeringTypes.hpp"

namespace steering::domain {

/**
 * @brief Hardware-independent closed-loop steering actuator controller (SRP / DIP).
 *
 * Depends strictly on IMotorDriver. Owns:
 *  - PID + deadband position tracking
 *  - ACTIVE command-timeout watchdog (#20)
 *  - Overcurrent guard & immediate fail-safe stop()
 *  - Thread-safe telemetry snapshots (#24)
 */
class SteeringController {
public:
    explicit SteeringController(hal::IMotorDriver &motor);

    SteeringController(const SteeringController &) = delete;
    SteeringController &operator=(const SteeringController &) = delete;

    int init();

    /**
     * @brief Latch a new target tyre angle and velocity cap, refreshing the watchdog.
     */
    int set_target(int16_t target_angle_cdeg, uint16_t target_ang_vel_cdeg_s);

    /**
     * @brief Immediately cut motor output and reset closed-loop integrator.
     */
    void stop();

    /**
     * @brief Periodic closed-loop control tick (10 ms).
     * @return true if the ACTIVE command-timeout watchdog expired on this tick.
     */
    bool control_tick(int16_t current_angle_cdeg, bool allow_drive);

    void set_pid(uint16_t kp_centi, uint16_t ki_centi,
                 uint16_t kd_centi, uint16_t deadband_cdeg);

    void set_safety_limits(uint16_t current_limit_deci_a, uint16_t cmd_timeout_ms);

    SteeringActuatorTelemetry get_telemetry() const;

private:
    hal::IMotorDriver &motor_;

    mutable struct k_mutex lock_{};
    int16_t  target_angle_cdeg_{0};
    uint16_t target_ang_vel_cdeg_s_{0U};
    int16_t  duty_permille_{0};
    uint16_t motor_current_deci_a_{0U};
    int16_t  motor_temp_deci_c_{300};
    uint16_t kp_centi_{kDefaultPidKpCenti};
    uint16_t ki_centi_{kDefaultPidKiCenti};
    uint16_t kd_centi_{kDefaultPidKdCenti};
    uint16_t deadband_cdeg_{kDefaultDeadbandCdeg};
    uint16_t current_limit_deci_a_{kDefaultCurrentLimDa};
    uint16_t cmd_timeout_ms_{kDefaultCmdTimeoutMs};
    int32_t  integral_accum_{0};
    int16_t  prev_error_cdeg_{0};
    int64_t  last_cmd_ms_{0};
    bool     tracking_{false};
    bool     cmd_timed_out_{false};
};

} // namespace steering::domain
