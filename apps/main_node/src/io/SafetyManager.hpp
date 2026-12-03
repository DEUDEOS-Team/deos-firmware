#pragma once

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <stdint.h>

/**
 * @brief Hardware safety & supervisor manager:
 *        - Interrupt-driven (GPIO EXTI) E-STOP monitoring with instant wake semaphore
 *        - STM32 independent hardware watchdog (IWDG) setup, feeding, and reset-cause check
 */
class SafetyManager {
public:
    SafetyManager();

    int init();

    /**
     * @brief Check reset cause after deos_init() and raise DEOS_FAULT_WATCHDOG_RESET if IWDG reset occurred.
     */
    void report_boot_reset_cause() const;

    /**
     * @brief Start hardware watchdog (call right before entering the main supervisor loop).
     */
    void start_watchdog();

    /**
     * @brief Feed hardware watchdog from the main loop.
     */
    void feed_watchdog();

    /**
     * @brief Sleep for up to timeout_ms, waking immediately on any E-STOP GPIO edge interrupt.
     */
    void wait_or_estop_event(uint32_t timeout_ms);

    bool is_estop_triggered() const;

private:
    static constexpr uint32_t kWatchdogTimeoutMs = 2000U;

    static void estop_isr_cb(const struct device *port,
                             struct gpio_callback *cb,
                             gpio_port_pins_t pins);

    struct gpio_dt_spec estop_pin_;
    struct gpio_callback estop_cb_data_{};
    struct k_sem estop_event_sem_{};

    const struct device *wdt_dev_ = nullptr;
    int wdt_channel_id_ = -1;
    bool wdt_started_ = false;
    bool reset_by_watchdog_ = false;
};
