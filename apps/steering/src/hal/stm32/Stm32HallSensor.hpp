#pragma once

#include "../IHallSensor.hpp"

namespace steering::hal::stm32 {

/**
 * @brief STM32 GPIO center-zero Hall sensor driver.
 *
 * Binds to Devicetree alias `hall_zero`. Swap this class for another
 * IHallSensor implementation when changing sensor type or wiring.
 */
class Stm32HallSensor final : public IHallSensor {
public:
    Stm32HallSensor() = default;

    int init() override;
    bool is_ready() const override;
    int read(bool &out_active) override;

private:
    bool ready_{false};
};

} // namespace steering::hal::stm32
