#include "Stm32Watchdog.hpp"

#include <errno.h>
#include <zephyr/devicetree.h>
#include <zephyr/logging/log.h>

#if defined(CONFIG_WATCHDOG)
#include <zephyr/drivers/watchdog.h>
#endif

#if defined(CONFIG_HWINFO)
#include <zephyr/drivers/hwinfo.h>
#endif

LOG_MODULE_REGISTER(stm32_watchdog, LOG_LEVEL_INF);

namespace steering::hal::stm32 {

int Stm32Watchdog::init() {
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
    LOG_ERR("CONFIG_WATCHDOG enabled but 'watchdog0' devicetree alias is missing");
    return -ENODEV;
#endif
#endif

    return 0;
}

int Stm32Watchdog::start() {
#if defined(CONFIG_WATCHDOG)
    if (started_) {
        return 0;
    }
    if (wdt_dev_ == nullptr) {
        LOG_ERR("Cannot start hardware IWDG: device not initialized");
        return -ENODEV;
    }

    struct wdt_timeout_cfg cfg = {};
    cfg.window.min = 0U;
    cfg.window.max = kTimeoutMs;
    cfg.callback   = nullptr;
    cfg.flags      = WDT_FLAG_RESET_SOC;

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
    started_ = true;
    return 0;
#endif
}

void Stm32Watchdog::feed() {
#if defined(CONFIG_WATCHDOG)
    if (started_ && wdt_dev_ != nullptr && channel_id_ >= 0) {
        (void)wdt_feed(wdt_dev_, channel_id_);
    }
#endif
}

} // namespace steering::hal::stm32
