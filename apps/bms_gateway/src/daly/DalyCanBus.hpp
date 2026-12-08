#pragma once

#include "../AppConfig.hpp"
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

/**
 * @brief Asynchronous Classic CAN (250 kbps) bus interface for Daly BMS units.
 *
 * Implements non-blocking TX queueing, ISR-to-queue RX capture, and
 * Bus-Off / protocol error monitoring on the secondary CAN controller.
 */
class DalyCanBus {
public:
    using FrameCallback = void (*)(const struct can_frame &frame, void *ctx);

    explicit DalyCanBus(const struct device *can_dev);

    DalyCanBus(const DalyCanBus &) = delete;
    DalyCanBus &operator=(const DalyCanBus &) = delete;

    /**
     * @brief Phase 1: Verify CAN device, install Daly RX filter, attach state callback, start controller.
     */
    int init(FrameCallback on_rx, void *ctx);

    /**
     * @brief Phase 2: Spawn dedicated RX and TX worker threads.
     */
    int start();

    /**
     * @brief Non-blocking enqueue of a Daly 8-byte poll request frame (K_NO_WAIT).
     */
    int enqueue_request(uint8_t data_id, uint8_t board_id);

    /**
     * @brief Service deferred Bus-Off, TX error, and RX overflow flags from the supervisor loop.
     */
    void poll_bus_health();

    bool is_bus_off() const { return atomic_get(&bus_off_flag_) != 0; }

private:
    static void rx_isr_cb(const struct device *dev, struct can_frame *frame, void *user_data);
    static void state_change_cb(const struct device *dev, enum can_state state,
                                struct can_bus_err_cnt err_cnt, void *user_data);
    static void rx_thread_entry(void *p1, void *p2, void *p3);
    static void tx_thread_entry(void *p1, void *p2, void *p3);

    void rx_loop();
    void tx_loop();

    const struct device *can_dev_ = nullptr;
    FrameCallback rx_cb_ = nullptr;
    void *rx_ctx_ = nullptr;
    int rx_filter_id_ = -1;

    bool initialized_ = false;
    bool started_ = false;
    bool bus_off_fault_active_ = false;

    atomic_t rx_overflow_flag_ = ATOMIC_INIT(0);
    atomic_t tx_error_flag_ = ATOMIC_INIT(0);
    atomic_t bus_off_flag_ = ATOMIC_INIT(0);

    struct k_thread rx_thread_data_{};
    struct k_thread tx_thread_data_{};
};
