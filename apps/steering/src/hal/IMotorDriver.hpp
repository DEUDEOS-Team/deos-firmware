#pragma once

#include <stdint.h>

namespace steering::hal {

/**
 * @brief Hardware-agnostic steering motor power stage & telemetry interface (ISP / DIP).
 *
 * Swap concrete implementations in src/hal/ when changing the motor or driver
 * (e.g. ZYT52 PWM H-bridge, BLDC controller, CAN servo) without touching PID,
 * watchdog, or DEOS application code.
 */
class IMotorDriver {
public:
    virtual ~IMotorDriver() = default;

    /**
     * @brief Initialize motor PWM / enable / ADC telemetry peripherals in safe disabled state.
     * @return 0 on success, negative errno on failure.
     */
    virtual int init() = 0;

    /**
     * @brief Apply normalized motor drive command in permille (-1000..+1000).
     *        0 disables / coasts output; positive = right turn, negative = left turn.
     */
    virtual void set_output_permille(int16_t duty_permille) = 0;

    /**
     * @brief Immediately cut motor output (fail-safe free-wheel / disable).
     */
    virtual void disable() = 0;

    /**
     * @brief Sample motor phase / bus current in 0.1 A (deci-Amps).
     */
    virtual uint16_t read_current_deci_a() = 0;

    /**
     * @brief Sample motor temperature in 0.1 degC (deci-Celsius).
     */
    virtual int16_t read_temp_deci_c() = 0;
};

} // namespace steering::hal
