#include "SafetyManager.hpp"

#include <deos/deos_fault.h>
#include <zephyr/logging/log.h>

#if defined(CONFIG_WATCHDOG)
#include <zephyr/drivers/watchdog.h>
#endif

#if defined(CONFIG_HWINFO)
#include <zephyr/drivers/hwinfo.h>
#endif

LOG_MODULE_DECLARE(main_node_app);

#define SW0_NODE DT_ALIAS(sw0)

#if !DT_NODE_HAS_STATUS(SW0_NODE, okay)
#error "Unsupported board: sw0 devicetree alias is not defined"
#endif

SafetyManager::SafetyManager()
    : estop_pin_(GPIO_DT_SPEC_GET_OR(SW0_NODE, gpios, {0})) {
    k_sem_init(&estop_event_sem_, 0, 1);
}

void SafetyManager::estop_isr_cb(const struct device *port,
                                 struct gpio_callback *cb,
                                 gpio_port_pins_t pins) {
    ARG_UNUSED(port);
    ARG_UNUSED(pins);
    auto *self = CONTAINER_OF(cb, SafetyManager, estop_cb_data_);
    k_sem_give(&self->estop_event_sem_);
}

int SafetyManager::init() {
    if (!gpio_is_ready_dt(&estop_pin_)) {
        LOG_ERR("E-STOP GPIO device %s is not ready", estop_pin_.port->name);
        return -ENODEV;
    }

    int ret = gpio_pin_configure_dt(&estop_pin_, GPIO_INPUT);
    if (ret != 0) {
        LOG_ERR("Failed to configure E-STOP pin (%s:%u): %d",
                estop_pin_.port->name, estop_pin_.pin, ret);
        return ret;
    }

    ret = gpio_pin_interrupt_configure_dt(&estop_pin_, GPIO_INT_EDGE_BOTH);
    if (ret != 0) {
        LOG_WRN("Failed to enable E-STOP EXTI interrupt (%d); falling back to 10 ms polling", ret);
    } else {
        gpio_init_callback(&estop_cb_data_, estop_isr_cb, BIT(estop_pin_.pin));
        ret = gpio_add_callback(estop_pin_.port, &estop_cb_data_);
        if (ret != 0) {
            LOG_WRN("Failed to register E-STOP GPIO callback (%d); polling active", ret);
        } else {
            LOG_INF("E-STOP GPIO EXTI interrupt armed on %s pin %u",
                    estop_pin_.port->name, estop_pin_.pin);
        }
    }

#if defined(CONFIG_HWINFO)
    uint32_t reset_cause = 0;
    if (hwinfo_get_reset_cause(&reset_cause) == 0) {
        reset_by_watchdog_ = (reset_cause & RESET_WATCHDOG) != 0U;
        (void)hwinfo_clear_reset_cause();
    }
#endif

#if defined(CONFIG_WATCHDOG) && DT_NODE_HAS_STATUS(DT_ALIAS(watchdog0), okay)
    const struct device *wdt = DEVICE_DT_GET(DT_ALIAS(watchdog0));
    if (device_is_ready(wdt)) {
        wdt_dev_ = wdt;
    } else {
        LOG_WRN("Hardware watchdog device is not ready");
    }
#endif

    return 0;
}

void SafetyManager::report_boot_reset_cause() const {
    if (reset_by_watchdog_) {
        LOG_ERR("!!! MCU RECOVERED FROM HARDWARE WATCHDOG RESET !!!");
        deos_fault_raise(DEOS_FAULT_WATCHDOG_RESET, DEOS_FAULT_SEVERITY_ERROR);
    }
}

void SafetyManager::start_watchdog() {
#if defined(CONFIG_WATCHDOG)
    if (!wdt_dev_ || wdt_started_) {
        return;
    }

    struct wdt_timeout_cfg cfg = {};
    cfg.window.min = 0U;
    cfg.window.max = kWatchdogTimeoutMs;
    cfg.callback = nullptr;
    cfg.flags = WDT_FLAG_RESET_SOC;

    wdt_channel_id_ = wdt_install_timeout(wdt_dev_, &cfg);
    if (wdt_channel_id_ < 0) {
        LOG_ERR("Failed to install hardware watchdog timeout: %d", wdt_channel_id_);
        return;
    }

    int rc = wdt_setup(wdt_dev_, WDT_OPT_PAUSE_HALTED_BY_DBG);
    if (rc != 0) {
        LOG_ERR("Failed to start hardware watchdog: %d", rc);
        wdt_channel_id_ = -1;
        return;
    }

    wdt_started_ = true;
    LOG_INF("Hardware IWDG started (timeout=%u ms)", kWatchdogTimeoutMs);
#endif
}

void SafetyManager::feed_watchdog() {
#if defined(CONFIG_WATCHDOG)
    if (wdt_started_ && wdt_dev_ && wdt_channel_id_ >= 0) {
        (void)wdt_feed(wdt_dev_, wdt_channel_id_);
    }
#endif
}

void SafetyManager::wait_or_estop_event(uint32_t timeout_ms) {
    (void)k_sem_take(&estop_event_sem_, K_MSEC(timeout_ms));
}

bool SafetyManager::is_estop_triggered() const {
    return gpio_pin_get_dt(&estop_pin_) > 0;
}
