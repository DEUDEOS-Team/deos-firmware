#pragma once

#include <stdint.h>
#include <zephyr/device.h>

/**
 * @brief Hardware Independent Watchdog (STM32 IWDG) manager for BMS Gateway.
 */
class HardwareWatchdog {
public:
    HardwareWatchdog() = default;
    HardwareWatchdog(const HardwareWatchdog &) = delete;
    HardwareWatchdog &operator=(const HardwareWatchdog &) = delete;

    int init();
    void reportBootResetCause() const;
    int start();
    void feed();
    bool isActive() const { return started_; }

private:
    const struct device *wdt_dev_ = nullptr;
    int channel_id_ = -1;
    bool reset_by_watchdog_ = false;
    bool started_ = false;
};
