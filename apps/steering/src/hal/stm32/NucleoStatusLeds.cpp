#include "NucleoStatusLeds.hpp"

#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>

namespace steering::hal::stm32 {

namespace {

const struct gpio_dt_spec kLedGreen  = GPIO_DT_SPEC_GET_OR(DT_ALIAS(led0), gpios, {0});
const struct gpio_dt_spec kLedYellow = GPIO_DT_SPEC_GET_OR(DT_ALIAS(led1), gpios, {0});
const struct gpio_dt_spec kLedRed    = GPIO_DT_SPEC_GET_OR(DT_ALIAS(led2), gpios, {0});

} // namespace

void NucleoStatusLeds::init() {
    if (kLedGreen.port && gpio_is_ready_dt(&kLedGreen)) {
        gpio_pin_configure_dt(&kLedGreen, GPIO_OUTPUT_INACTIVE);
    }
    if (kLedYellow.port && gpio_is_ready_dt(&kLedYellow)) {
        gpio_pin_configure_dt(&kLedYellow, GPIO_OUTPUT_INACTIVE);
    }
    if (kLedRed.port && gpio_is_ready_dt(&kLedRed)) {
        gpio_pin_configure_dt(&kLedRed, GPIO_OUTPUT_INACTIVE);
    }
}

void NucleoStatusLeds::update(deos_state_t current_state, bool hall_active, uint32_t ms_counter) {
    bool g = false;
    bool y = false;
    bool r = false;

    switch (current_state) {
    case DEOS_STATE_INIT:
        g = (ms_counter % 600U < 200U);
        y = (ms_counter % 600U >= 200U && ms_counter % 600U < 400U);
        r = (ms_counter % 600U >= 400U);
        break;
    case DEOS_STATE_STANDBY:
        g = y = (ms_counter % 1000U < 500U);
        break;
    case DEOS_STATE_READY:
    case DEOS_STATE_ACTIVE:
        g = true;
        y = hall_active;
        break;
    case DEOS_STATE_CALIBRATING:
        y = (ms_counter % 300U < 150U);
        g = hall_active;
        break;
    case DEOS_STATE_SAFE:
        r = true;
        g = y = (ms_counter % 250U < 125U);
        break;
    case DEOS_STATE_FAULT:
        g = (ms_counter % 200U < 100U);
        y = !g;
        r = g;
        break;
    default:
        break;
    }

    if (kLedGreen.port && gpio_is_ready_dt(&kLedGreen)) {
        gpio_pin_set_dt(&kLedGreen, g ? 1 : 0);
    }
    if (kLedYellow.port && gpio_is_ready_dt(&kLedYellow)) {
        gpio_pin_set_dt(&kLedYellow, y ? 1 : 0);
    }
    if (kLedRed.port && gpio_is_ready_dt(&kLedRed)) {
        gpio_pin_set_dt(&kLedRed, r ? 1 : 0);
    }
}

} // namespace steering::hal::stm32
