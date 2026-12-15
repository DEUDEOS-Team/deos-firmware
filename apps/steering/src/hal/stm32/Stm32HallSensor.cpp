#include "Stm32HallSensor.hpp"

#include <errno.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(stm32_hall_sensor, LOG_LEVEL_INF);

namespace steering::hal::stm32 {

namespace {

const struct gpio_dt_spec kHallZeroGpio =
    GPIO_DT_SPEC_GET_OR(DT_ALIAS(hall_zero), gpios, {0});

} // namespace

int Stm32HallSensor::init() {
    ready_ = false;

    if (!kHallZeroGpio.port || !gpio_is_ready_dt(&kHallZeroGpio)) {
        LOG_ERR("Hall zero GPIO device is not ready");
        return -ENODEV;
    }

    int rc = gpio_pin_configure_dt(&kHallZeroGpio, GPIO_INPUT);
    if (rc != 0) {
        LOG_ERR("Failed to configure Hall zero GPIO: %d", rc);
        return rc;
    }

    int pin_val = gpio_pin_get_dt(&kHallZeroGpio);
    if (pin_val < 0) {
        LOG_ERR("Hall zero GPIO initial read failed: %d", pin_val);
        return pin_val;
    }

    ready_ = true;
    LOG_INF("STM32 Hall center-zero GPIO ready");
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

    int pin_val = gpio_pin_get_dt(&kHallZeroGpio);
    if (pin_val < 0) {
        return pin_val;
    }

    out_active = (pin_val > 0);
    return 0;
}

} // namespace steering::hal::stm32
