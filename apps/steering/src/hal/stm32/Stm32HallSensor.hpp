#pragma once

#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/atomic.h>

#include "../IHallSensor.hpp"

namespace steering::hal::stm32 {

/**
 * @brief STM32 GPIO center-zero Hall sensor driver with EXTI rising-edge latch.
 *
 * Binds to Devicetree alias `hall_zero`. Captures sub-10 ms Hall pulses via
 * GPIO_INT_EDGE_TO_ACTIVE in ISR context using lock-free atomic latching.
 */
class Stm32HallSensor final : public IHallSensor {
public:
    Stm32HallSensor() = default;

    int init() override;
    bool is_ready() const override;
    int read(bool &out_active) override;
    bool consume_rising_edge() override;

private:
    struct IrqContext {
        struct gpio_callback cb;
        atomic_t *edge_flag;
    };

    static void hall_edge_isr(const struct device *port,
                              struct gpio_callback *cb,
                              uint32_t pins);

    bool ready_{false};
    bool irq_armed_{false};
    atomic_t rising_edge_flag_{ATOMIC_INIT(0)};
    IrqContext irq_ctx_{{}, nullptr};
};

} // namespace steering::hal::stm32
