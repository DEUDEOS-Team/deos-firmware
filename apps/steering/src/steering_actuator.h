#ifndef STEERING_ACTUATOR_H
#define STEERING_ACTUATOR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Default control & safety thresholds (configurable via DEOS_SERVICE_STEERING parameters) */
#define STEERING_ACTUATOR_DEFAULT_DEADBAND_CDEG      25U   /* 0.25 deg */
#define STEERING_ACTUATOR_DEFAULT_CURRENT_LIM_DA     150U  /* 15.0 A */
#define STEERING_ACTUATOR_DEFAULT_CMD_TIMEOUT_MS     500U  /* 500 ms ACTIVE command watchdog */

struct steering_actuator_telemetry {
    int16_t  target_angle_cdeg;       /* Commanded target tyre angle (0.01 deg) */
    uint16_t target_ang_vel_cdeg_s;   /* Commanded angular velocity cap (0.01 deg/s) */
    int16_t  commanded_duty_permille; /* Closed-loop output duty (-1000..+1000 placeholder) */
    uint16_t motor_current_deci_a;    /* Measured motor current (0.1 A) */
    int16_t  motor_temp_deci_c;       /* Measured motor temperature (0.1 degC) */
    bool     is_tracking_target;      /* 1 when actively tracking a setpoint */
    bool     cmd_timed_out;           /* Latched true on ACTIVE command watchdog expiry */
};

/**
 * @brief Initialize ZYT52 motor driver hardware hooks (PWM / H-bridge / current & temp ADC).
 */
int steering_actuator_init(void);

/**
 * @brief Latch a new steering target angle and velocity limit from DEOS SET_TARGET_ANGLE.
 *        Refreshes the command-timeout watchdog timestamp. Thread-safe.
 */
int steering_actuator_set_target(int16_t target_angle_cdeg, uint16_t target_ang_vel_cdeg_s);

/**
 * @brief Immediately cut motor PWM / H-bridge enable output (fail-safe free-wheel / stop).
 *        Safe to call from state-change callbacks on SAFE, FAULT, STANDBY, CALIBRATING.
 */
void steering_actuator_stop(void);

/**
 * @brief Periodic closed-loop motor control tick (called every 10 ms from main loop).
 *        Executes command-timeout check, PID / velocity-limited duty calculation placeholder,
 *        and motor telemetry sampling hooks.
 *
 * @param current_angle_cdeg Current road-tyre angle in 0.01 deg.
 * @param allow_drive        True only when DEOS_STATE_ACTIVE (or READY) and hw_configured.
 * @return true if a command-timeout occurred on this tick (caller should raise fault).
 */
bool steering_actuator_control_tick(int16_t current_angle_cdeg, bool allow_drive);

/**
 * @brief Update PID gains (0.01 scale) and deadband (0.01 deg) at runtime. Thread-safe.
 */
void steering_actuator_set_pid(uint16_t kp_centi, uint16_t ki_centi,
                               uint16_t kd_centi, uint16_t deadband_cdeg);

/**
 * @brief Update electrical current limit (0.1 A) and command watchdog timeout (ms).
 */
void steering_actuator_set_safety_limits(uint16_t current_limit_deci_a, uint16_t cmd_timeout_ms);

/**
 * @brief Thread-safe snapshot of actuator status & motor telemetry.
 */
void steering_actuator_get_telemetry(struct steering_actuator_telemetry *out);

#ifdef __cplusplus
}
#endif

#endif /* STEERING_ACTUATOR_H */
