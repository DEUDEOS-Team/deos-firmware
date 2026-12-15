#pragma once

#include "../IMotorDriver.hpp"

namespace steering::hal::stm32 {

/**
 * @brief ZYT52 DC motor H-bridge PWM/DIR + ADC shunt/thermistor driver.
 *
 * Replace or extend this file (and board overlay PWM/ADC nodes) when wiring the
 * final H-bridge pins or switching to a different steering motor power stage.
 */
class Zyt52MotorDriver final : public IMotorDriver {
public:
    Zyt52MotorDriver() = default;

    int init() override;
    void set_output_permille(int16_t duty_permille) override;
    void disable() override;
    uint16_t read_current_deci_a() override;
    int16_t read_temp_deci_c() override;
};

} // namespace steering::hal::stm32
