#include "StatusLeds.hpp"

#include <zephyr/drivers/gpio.h>

namespace {

const struct gpio_dt_spec kLedGreen  = GPIO_DT_SPEC_GET_OR(DT_ALIAS(led0), gpios, {0});
const struct gpio_dt_spec kLedYellow = GPIO_DT_SPEC_GET_OR(DT_ALIAS(led1), gpios, {0});
const struct gpio_dt_spec kLedRed    = GPIO_DT_SPEC_GET_OR(DT_ALIAS(led2), gpios, {0});

void configure_led(const struct gpio_dt_spec &led) {
    if (led.port && gpio_is_ready_dt(&led)) {
        (void)gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);
    }
}

void write_led(const struct gpio_dt_spec &led, bool on) {
    if (led.port && gpio_is_ready_dt(&led)) {
        (void)gpio_pin_set_dt(&led, on ? 1 : 0);
    }
}

} // namespace

void StatusLeds::init() {
    configure_led(kLedGreen);
    configure_led(kLedYellow);
    configure_led(kLedRed);
    last_g_ = false;
    last_y_ = false;
    last_r_ = false;
    initialized_ = true;
}

void StatusLeds::update(deos_state_t gateway_state, bool main_online, bool aux_online,
                        uint32_t uptime_ms) {
    if (!initialized_) {
        return;
    }

    bool g = false;
    bool y = false;
    bool r = false;

    switch (gateway_state) {
    case DEOS_STATE_INIT:
        g = (uptime_ms % 600U) < 200U;
        y = ((uptime_ms % 600U) >= 200U) && ((uptime_ms % 600U) < 400U);
        r = (uptime_ms % 600U) >= 400U;
        break;

    case DEOS_STATE_STANDBY:
        /* Slow heartbeat blink on green; yellow indicates partial Daly link */
        g = (uptime_ms % 1000U) < 500U;
        y = (!main_online || !aux_online) ? ((uptime_ms % 500U) < 250U) : false;
        r = false;
        break;

    case DEOS_STATE_READY:
    case DEOS_STATE_ACTIVE:
        g = true;
        y = (!main_online || !aux_online);
        r = false;
        break;

    case DEOS_STATE_SAFE:
        r = true;
        g = y = (uptime_ms % 250U) < 125U;
        break;

    case DEOS_STATE_FAULT:
        g = (uptime_ms % 200U) < 100U;
        y = !g;
        r = g;
        break;

    default:
        break;
    }

    if (g != last_g_) {
        write_led(kLedGreen, g);
        last_g_ = g;
    }
    if (y != last_y_) {
        write_led(kLedYellow, y);
        last_y_ = y;
    }
    if (r != last_r_) {
        write_led(kLedRed, r);
        last_r_ = r;
    }
}
