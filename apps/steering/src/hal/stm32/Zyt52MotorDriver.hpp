#pragma once

#include "../IMotorDriver.hpp"

namespace steering::hal::stm32 {

/**
 * @brief ZYT52 DC motor H-bridge PWM/DIR/EN + ADC shunt/thermistor driver.
 *
 * Binds automatically to optional board-overlay Devicetree aliases `steering-pwm`,
 * `steering-dir`, and `steering-en` when defined; otherwise runs in safe disarmed
 * bench-simulation mode with an explicit boot warning.
 */
class Zyt52MotorDriver final : public IMotorDriver {
public:
    Zyt52MotorDriver() = default;

    int init() override;
    void set_output_permille(int16_t duty_permille) override;
    void disable() override;
    uint16_t read_current_deci_a() override;
    int16_t read_temp_deci_c() override;

private:
    bool ready_{false};
};

} // namespace steering::hal::stm32
