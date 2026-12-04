#pragma once

#include "../AppConfig.hpp"
#include <zephyr/device.h>
#include <stdint.h>

/**
 * @brief Internal MCU hardware watchdog (STM32 IWDG) and reset-cause supervisor.
 *
 * Lives under src/system/ as an internal MCU platform service (not external I/O).
 */
class HardwareWatchdog {
public:
    HardwareWatchdog() = default;

    HardwareWatchdog(const HardwareWatchdog&) = delete;
    HardwareWatchdog& operator=(const HardwareWatchdog&) = delete;

    /**
     * @brief Probe the STM32 IWDG peripheral and capture hardware reset cause via hwinfo.
     */
    int init();

    /**
     * @brief Raise DEOS_FAULT_WATCHDOG_RESET if the MCU recovered from a watchdog reset.
     * Must be called after deos_init().
     */
    void report_boot_reset_cause() const;

    /**
     * @brief Arm the hardware IWDG timer (call right before entering the supervisor loop).
     * @return 0 on success, negative errno on failure.
     */
    int start();

    /**
     * @brief Feed the hardware IWDG from the supervisor loop.
     */
    void feed();

    /**
     * @brief True once the hardware IWDG timer is actively running.
     */
    bool is_active() const { return started_; }

private:
    static constexpr uint32_t kTimeoutMs = AppConfig::kHardwareWatchdogTimeoutMs;

    const struct device *wdt_dev_ = nullptr;
    int channel_id_ = -1;
    bool started_ = false;
    bool reset_by_watchdog_ = false;
};
