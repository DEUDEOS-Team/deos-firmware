#include "EstopSwitch.hpp"

#include <errno.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(main_node_app);

#define ESTOP_SW_NODE DT_ALIAS(sw0)

#if !DT_NODE_HAS_STATUS(ESTOP_SW_NODE, okay)
#error "Unsupported board: sw0 devicetree alias is not defined"
#endif

EstopSwitch::EstopSwitch()
    : pin_(GPIO_DT_SPEC_GET_OR(ESTOP_SW_NODE, gpios, {0})) {
    k_sem_init(&edge_sem_, 0, 1);
}

void EstopSwitch::edge_isr_cb(const struct device *port,
                              struct gpio_callback *cb,
                              gpio_port_pins_t pins) {
    ARG_UNUSED(port);
    ARG_UNUSED(pins);
    auto *self = CONTAINER_OF(cb, EstopSwitch, cb_data_);
    k_sem_give(&self->edge_sem_);
}

int EstopSwitch::init() {
    if (!gpio_is_ready_dt(&pin_)) {
        LOG_ERR("E-STOP GPIO device %s is not ready", pin_.port->name);
        return -ENODEV;
    }

    int ret = gpio_pin_configure_dt(&pin_, GPIO_INPUT);
    if (ret != 0) {
        LOG_ERR("Failed to configure E-STOP pin (%s:%u): %d",
                pin_.port->name, pin_.pin, ret);
        return ret;
    }

    ret = gpio_pin_interrupt_configure_dt(&pin_, GPIO_INT_EDGE_BOTH);
    if (ret != 0) {
        LOG_WRN("Failed to enable E-STOP EXTI interrupt (%d); falling back to polling", ret);
    } else {
        gpio_init_callback(&cb_data_, edge_isr_cb, BIT(pin_.pin));
        ret = gpio_add_callback(pin_.port, &cb_data_);
        if (ret != 0) {
            LOG_WRN("Failed to register E-STOP GPIO callback (%d); polling active", ret);
        } else {
            LOG_INF("E-STOP EXTI interrupt armed on %s pin %u",
                    pin_.port->name, pin_.pin);
        }
    }

    return 0;
}

bool EstopSwitch::is_triggered() const {
    return gpio_pin_get_dt(&pin_) > 0;
}

void EstopSwitch::wait_for_edge(uint32_t timeout_ms) {
    (void)k_sem_take(&edge_sem_, K_MSEC(timeout_ms));
}
