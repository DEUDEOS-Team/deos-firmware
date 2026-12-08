#pragma once

#include "../AppConfig.hpp"
#include <stdint.h>
#include <zephyr/device.h>

/**
 * @brief Internal MCU hardware watchdog (STM32 IWDG) and reset-cause supervisor.
 */
class HardwareWatchdog {
public:
    HardwareWatchdog() = default;

    HardwareWatchdog(const HardwareWatchdog &) = delete;
    HardwareWatchdog &operator=(const HardwareWatchdog &) = delete;

    int init();
    void report_boot_reset_cause() const;
    int start();
    void feed();
    bool is_active() const { return started_; }

private:
    static constexpr uint32_t kTimeoutMs = AppConfig::kHardwareWatchdogTimeoutMs;

    const struct device *wdt_dev_ = nullptr;
    int channel_id_ = -1;
    bool started_ = false;
    bool reset_by_watchdog_ = false;
};
