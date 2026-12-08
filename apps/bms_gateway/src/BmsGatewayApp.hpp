#pragma once

#include "AppConfig.hpp"
#include "bms/BmsDevice.hpp"
#include "bms/ListTransferScheduler.hpp"
#include "daly/DalyCanBus.hpp"
#include "io/StatusLeds.hpp"
#include "system/HardwareWatchdog.hpp"

#include <deos/deos.h>
#include <stddef.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/sys/atomic.h>

/**
 * @brief Top-level DEOS BMS Gateway application orchestrator.
 *
 * Hosts DEOS_NODE_BMS_GATEWAY (0x30) as primary node and DEOS_NODE_BMS_MAIN (0x20)
 * + DEOS_NODE_BMS_AUX (0x21) as logical hosted nodes over CAN-FD (fdcan1),
 * bridging them to Daly BMS units on Classic CAN (fdcan2).
 */
class BmsGatewayApp {
public:
    BmsGatewayApp();

    BmsGatewayApp(const BmsGatewayApp &) = delete;
    BmsGatewayApp &operator=(const BmsGatewayApp &) = delete;

    int init();
    void run();

private:
    static void daly_rx_cb(const struct can_frame &frame, void *ctx);
    static void deos_can_state_cb(const struct device *dev, enum can_state state,
                                  struct can_bus_err_cnt err_cnt, void *user_data);
    static void node_state_change_cb(deos_state_t old_state, deos_state_t new_state,
                                     deos_node_id_t requester, bool from_global_broadcast,
                                     void *ctx);

    static int bms_request_handler(const deos_message_t *msg, void *user_data);
    static int bms_status_sub_handler(const deos_message_t *msg, void *user_data);
    static int reset_node_handler(const deos_message_t *msg, void *user_data);
    static int get_health_handler(const deos_message_t *msg, void *user_data);

    void register_node_metadata();
    void configure_state_machines();
    void register_protocol_handlers();

    void handle_daly_frame(const struct can_frame &frame);
    void execute_rx_side_effects(size_t bms_index, BmsDevice &dev,
                                 const BmsDevice::RxSideEffects &effects);
    void handle_bms_request(const deos_message_t *msg);
    void handle_bms_status_subscription(const deos_message_t *msg);
    void handle_reset_node(const deos_message_t *msg);

    void send_bms_status(deos_node_id_t source_node, deos_node_id_t target_node,
                         deos_message_class_t msg_class,
                         const struct deos_bms_status_payload &payload);

    void step_daly_polling(int64_t now_ms);
    void poll_deos_can_health();

    int find_bms_index_by_node(deos_node_id_t node_id) const;
    int find_bms_index_by_board(uint8_t board_id) const;
    static bool is_reset_authorized(deos_node_id_t source_node);

    const struct device *deos_can_dev_ = nullptr;
    DalyCanBus daly_bus_;
    BmsDevice devices_[AppConfig::kBmsCount];
    ListTransferScheduler list_scheduler_{};
    HardwareWatchdog watchdog_{};
    StatusLeds leds_{};

    int64_t boot_uptime_ms_ = 0;
    int64_t last_poll_step_ms_ = 0;
    size_t poll_cursor_ = 0U;

    atomic_t fd_bus_off_flag_ = ATOMIC_INIT(0);
    bool fd_bus_off_fault_active_ = false;

    atomic_t soft_reboot_requested_ = ATOMIC_INIT(0);
    int64_t soft_reboot_deadline_ms_ = 0;
};
