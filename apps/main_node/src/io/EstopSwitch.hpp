#pragma once

#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <stdint.h>

/**
 * @brief Physical Emergency-Stop (E-STOP) switch input driver (GPIO + EXTI interrupt).
 *
 * Lives under src/io/ as a dedicated physical input device. Does not make policy
 * decisions; reports live switch state and provides sub-millisecond EXTI wakeups.
 */
class EstopSwitch {
public:
    EstopSwitch();

    EstopSwitch(const EstopSwitch&) = delete;
    EstopSwitch& operator=(const EstopSwitch&) = delete;

    /**
     * @brief Configure the E-STOP GPIO input and arm its GPIO_INT_EDGE_BOTH EXTI interrupt.
     */
    int init();

    /**
     * @brief True once the E-STOP GPIO hardware has been initialized successfully.
     */
    bool is_ready() const { return ready_; }

    /**
     * @brief True if EXTI interrupt setup failed and E-STOP fell back to polling.
     */
    bool is_polling_fallback() const { return polling_fallback_; }

    /**
     * @brief Read live physical E-STOP switch state (fail-safe: returns true on uninitialized/read error).
     */
    bool is_triggered() const;

    /**
     * @brief Sleep up to timeout_ms, waking immediately (<1 ms) on any E-STOP GPIO edge.
     */
    void wait_for_edge(uint32_t timeout_ms);

private:
    static void edge_isr_cb(const struct device *port,
                            struct gpio_callback *cb,
                            gpio_port_pins_t pins);

    struct gpio_dt_spec pin_;
    struct gpio_callback cb_data_{};
    struct k_sem edge_sem_{};
    bool ready_ = false;
    bool polling_fallback_ = false;
    mutable atomic_t read_fault_logged_ = ATOMIC_INIT(0);
};
