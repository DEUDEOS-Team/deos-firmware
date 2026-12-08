#include "HardwareWatchdog.hpp"

#include <deos/deos_fault.h>
#include <errno.h>
#include <zephyr/logging/log.h>

#if defined(CONFIG_WATCHDOG)
#include <zephyr/drivers/watchdog.h>
#endif

#if defined(CONFIG_HWINFO)
#include <zephyr/drivers/hwinfo.h>
#endif

LOG_MODULE_DECLARE(bms_gateway_app);

int HardwareWatchdog::init() {
#if defined(CONFIG_HWINFO)
    uint32_t reset_cause = 0U;
    if (hwinfo_get_reset_cause(&reset_cause) == 0) {
        reset_by_watchdog_ = (reset_cause & RESET_WATCHDOG) != 0U;
        (void)hwinfo_clear_reset_cause();
    }
#endif

#if defined(CONFIG_WATCHDOG)
#if DT_NODE_HAS_STATUS(DT_ALIAS(watchdog0), okay)
    const struct device *wdt = DEVICE_DT_GET(DT_ALIAS(watchdog0));
    if (!device_is_ready(wdt)) {
        LOG_ERR("Hardware IWDG device is not ready");
        return -ENODEV;
    }
    wdt_dev_ = wdt;
#else
    LOG_WRN("CONFIG_WATCHDOG enabled but 'watchdog0' alias is unavailable on this board");
    return -ENODEV;
#endif
#endif

    return 0;
}

void HardwareWatchdog::report_boot_reset_cause() const {
    if (reset_by_watchdog_) {
        LOG_ERR("!!! BMS GATEWAY RECOVERED FROM HARDWARE WATCHDOG RESET !!!");
        deos_fault_raise_for_node(DEOS_NODE_BMS_GATEWAY,
                                  DEOS_FAULT_WATCHDOG_RESET,
                                  DEOS_FAULT_SEVERITY_ERROR);
    }
}

int HardwareWatchdog::start() {
#if defined(CONFIG_WATCHDOG)
    if (started_) {
        return 0;
    }
    if (!wdt_dev_) {
        return -ENODEV;
    }

    struct wdt_timeout_cfg cfg = {};
    cfg.window.min = 0U;
    cfg.window.max = kTimeoutMs;
    cfg.callback = nullptr;
    cfg.flags = WDT_FLAG_RESET_SOC;

    channel_id_ = wdt_install_timeout(wdt_dev_, &cfg);
    if (channel_id_ < 0) {
        LOG_ERR("Failed to install hardware watchdog timeout: %d", channel_id_);
        return channel_id_;
    }

    const int rc = wdt_setup(wdt_dev_, WDT_OPT_PAUSE_HALTED_BY_DBG);
    if (rc != 0) {
        LOG_ERR("Failed to start hardware watchdog: %d", rc);
        channel_id_ = -1;
        return rc;
    }

    started_ = true;
    LOG_INF("Hardware IWDG started (timeout=%u ms)", kTimeoutMs);
    return 0;
#else
    return 0;
#endif
}

void HardwareWatchdog::feed() {
#if defined(CONFIG_WATCHDOG)
    if (started_ && wdt_dev_ && channel_id_ >= 0) {
        (void)wdt_feed(wdt_dev_, channel_id_);
    }
#endif
}
