#include "EstopSwitch.hpp"

#include <deos/deos_fault.h>
#include <errno.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(main_node_app);

/*
 * Prefer a dedicated vehicle 'estop' devicetree alias when defined.
 * Fall back to 'sw0' (Nucleo user button) only for bench/development builds.
 */
#if DT_NODE_HAS_STATUS(DT_ALIAS(estop), okay)
#define ESTOP_SW_NODE            DT_ALIAS(estop)
#define ESTOP_HAS_GPIO_ALIAS     1
#define ESTOP_USING_DEV_FALLBACK 0
#elif DT_NODE_HAS_STATUS(DT_ALIAS(sw0), okay)
#define ESTOP_SW_NODE            DT_ALIAS(sw0)
#define ESTOP_HAS_GPIO_ALIAS     1
#define ESTOP_USING_DEV_FALLBACK 1
#else
#define ESTOP_HAS_GPIO_ALIAS     0
#define ESTOP_USING_DEV_FALLBACK 0
#endif

EstopSwitch::EstopSwitch()
#if ESTOP_HAS_GPIO_ALIAS
    : pin_(GPIO_DT_SPEC_GET_OR(ESTOP_SW_NODE, gpios, {0}))
#else
    : pin_{}
#endif
{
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
    ready_ = false;
    polling_fallback_ = false;
    atomic_set(&read_fault_logged_, 0);

#if ESTOP_USING_DEV_FALLBACK
    LOG_WRN("E-STOP using dev-board fallback alias 'sw0'; define dedicated 'estop' alias for vehicle hardware");
#endif

    if (!gpio_is_ready_dt(&pin_)) {
        LOG_ERR("E-STOP GPIO device %s is not ready", pin_.port ? pin_.port->name : "null");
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
        polling_fallback_ = true;
        LOG_WRN("Failed to enable E-STOP EXTI interrupt (%d); falling back to polling", ret);
    } else {
        gpio_init_callback(&cb_data_, edge_isr_cb, BIT(pin_.pin));
        ret = gpio_add_callback(pin_.port, &cb_data_);
        if (ret != 0) {
            polling_fallback_ = true;
            LOG_WRN("Failed to register E-STOP GPIO callback (%d); polling active", ret);
        } else {
            LOG_INF("E-STOP EXTI interrupt armed on %s pin %u",
                    pin_.port->name, pin_.pin);
        }
    }

    ready_ = true;
    return 0;
}

bool EstopSwitch::is_triggered() const {
    if (!ready_) {
        /* Fail-safe: uninitialized E-STOP hardware is treated as triggered */
        return true;
    }

    const int val = gpio_pin_get_dt(&pin_);
    if (val < 0) {
        /* Fail-safe: GPIO read error must never be treated as E-STOP released */
        if (atomic_cas(&read_fault_logged_, 0, 1)) {
            LOG_ERR("E-STOP GPIO read error (%d) -> fail-safe TRIGGERED", val);
            deos_fault_raise(DEOS_FAULT_ESTOP_HARDWARE_FAULT, DEOS_FAULT_SEVERITY_ERROR);
        }
        return true;
    }

    atomic_set(&read_fault_logged_, 0);
    return val > 0;
}

void EstopSwitch::wait_for_edge(uint32_t timeout_ms) {
    (void)k_sem_take(&edge_sem_, K_MSEC(timeout_ms));
}
