#include "Stm32HallSensor.hpp"

#include <errno.h>
#include <zephyr/devicetree.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(stm32_hall_sensor, LOG_LEVEL_INF);

namespace steering::hal::stm32 {

namespace {

const struct gpio_dt_spec kHallZeroGpio =
    GPIO_DT_SPEC_GET_OR(DT_ALIAS(hall_zero), gpios, {0});

} // namespace

void Stm32HallSensor::hall_edge_isr(const struct device *port,
                                    struct gpio_callback *cb,
                                    uint32_t pins) {
    ARG_UNUSED(port);
    ARG_UNUSED(pins);

    if (cb != nullptr) {
        auto *ctx = CONTAINER_OF(cb, IrqContext, cb);
        if (ctx->edge_flag != nullptr) {
            atomic_set(ctx->edge_flag, 1);
        }
    }
}

int Stm32HallSensor::init() {
    ready_ = false;
    irq_armed_ = false;
    atomic_set(&rising_edge_flag_, 0);

    if (!kHallZeroGpio.port || !gpio_is_ready_dt(&kHallZeroGpio)) {
        LOG_ERR("Hall zero GPIO device is not ready");
        return -ENODEV;
    }

    int rc = gpio_pin_configure_dt(&kHallZeroGpio, GPIO_INPUT);
    if (rc != 0) {
        LOG_ERR("Failed to configure Hall zero GPIO: %d", rc);
        return rc;
    }

    const int pin_val = gpio_pin_get_dt(&kHallZeroGpio);
    if (pin_val < 0) {
        LOG_ERR("Hall zero GPIO initial read failed: %d", pin_val);
        return pin_val;
    }

    irq_ctx_.edge_flag = &rising_edge_flag_;
    gpio_init_callback(&irq_ctx_.cb, &Stm32HallSensor::hall_edge_isr,
                       BIT(kHallZeroGpio.pin));
    if (gpio_add_callback(kHallZeroGpio.port, &irq_ctx_.cb) == 0 &&
        gpio_pin_interrupt_configure_dt(&kHallZeroGpio, GPIO_INT_EDGE_TO_ACTIVE) == 0) {
        irq_armed_ = true;
    } else {
        LOG_WRN("Hall zero EXTI interrupt unavailable; falling back to 10 ms polling");
    }

    ready_ = true;
    LOG_INF("STM32 Hall center-zero GPIO ready (EXTI=%d)", irq_armed_ ? 1 : 0);
    return 0;
}

bool Stm32HallSensor::is_ready() const {
    return ready_;
}

int Stm32HallSensor::read(bool &out_active) {
    if (!ready_ || !kHallZeroGpio.port) {
        out_active = false;
        return -ENODEV;
    }

    const int pin_val = gpio_pin_get_dt(&kHallZeroGpio);
    if (pin_val < 0) {
        out_active = false;
        return pin_val;
    }

    out_active = (pin_val > 0);
    return 0;
}

bool Stm32HallSensor::consume_rising_edge() {
    return atomic_cas(&rising_edge_flag_, 1, 0);
}

} // namespace steering::hal::stm32
