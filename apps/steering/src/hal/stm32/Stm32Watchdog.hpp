#pragma once

#include <stdint.h>
#include <zephyr/device.h>

#include "../IWatchdog.hpp"

namespace steering::hal::stm32 {

/**
 * @brief STM32 Independent Watchdog (IWDG) & hwinfo reset-cause monitor.
 */
class Stm32Watchdog final : public IWatchdog {
public:
    static constexpr uint32_t kTimeoutMs = 500U;

    Stm32Watchdog() = default;

    int init() override;
    bool was_reset_by_watchdog() const override { return reset_by_watchdog_; }
    int start() override;
    void feed() override;
    bool is_active() const override { return started_; }

private:
    const struct device *wdt_dev_{nullptr};
    int channel_id_{-1};
    bool started_{false};
    bool reset_by_watchdog_{false};
};

} // namespace steering::hal::stm32
