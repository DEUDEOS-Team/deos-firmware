#pragma once

#include "bms_device.hpp"
#include <deos/deos.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

/**
 * @brief Bidirectional DEOS CAN-FD <-> Daly Classic CAN BMS Gateway.
 *
 * Two-phase lifecycle prevents boot race conditions:
 *   1. init()  : validates Daly CAN and registers DEOS handlers (before deos_start()).
 *   2. start() : installs CAN RX filter & Bus-Off hooks, starts Daly CAN, and
 *                spawns named worker threads (after deos_can_transport_init() + deos_start()).
 *   3. supervise(): called periodically from main() to handle Bus-Off recovery
 *                   and deferred ISR counters outside interrupt context.
 */
class BmsGateway {
public:
    BmsGateway();
    BmsGateway(const BmsGateway &) = delete;
    BmsGateway &operator=(const BmsGateway &) = delete;

    int init(const struct device *deos_can_dev);
    int start();
    void supervise();

private:
    enum class ListJob : uint8_t {
        CellVoltages = 0,
        Temperatures,
        Balancing,
    };

    struct ListRequest {
        BmsDevice *device;
        deos_node_id_t target;
        ListJob job;
    };

    BmsDevice *findBmsByNodeId(deos_node_id_t node_id);
    BmsDevice *findBmsByBoardId(uint8_t board_id);

    int registerHandlersForNode(deos_node_id_t node_id);
    void sendDalyRequest(uint8_t data_id, uint8_t board_num, k_timeout_t timeout);
    void queueList(BmsDevice *device, deos_node_id_t target, ListJob job);

    void sendBmsStatus(BmsDevice *device, deos_node_id_t target_node);
    void sendCellVoltages(BmsDevice *device, deos_node_id_t target_node);
    void sendTemperatures(BmsDevice *device, deos_node_id_t target_node);
    void sendBalancing(BmsDevice *device, deos_node_id_t target_node);

    void handleDalyFrame(const struct can_frame &frame);
    void dalyRxLoop();
    void dalyPollingLoop();
    void listSenderLoop();

    static int bmsStateValidateCb(deos_state_t current_state, deos_state_t requested_state,
                                  deos_node_id_t requester, void *ctx);
    static int deosMsgHandler(const deos_message_t *msg, void *user_data);
    static void dalyRxIsr(const struct device *dev, struct can_frame *frame, void *user_data);
    static void deosCanStateChangeIsr(const struct device *dev, enum can_state state,
                                      struct can_bus_err_cnt err_cnt, void *user_data);
    static void dalyCanStateChangeIsr(const struct device *dev, enum can_state state,
                                      struct can_bus_err_cnt err_cnt, void *user_data);
    static void dalyRxThreadEntry(void *p1, void *p2, void *p3);
    static void dalyPollThreadEntry(void *p1, void *p2, void *p3);
    static void listSenderThreadEntry(void *p1, void *p2, void *p3);

    BmsDevice devices_[2];
    const struct device *can_deos_ = nullptr;
    const struct device *can_daly_ = nullptr;
    int64_t start_time_ms_ = 0;
#if defined(CONFIG_CAN_MANUAL_RECOVERY_MODE)
    int64_t last_deos_recover_ms_ = 0;
    int64_t last_daly_recover_ms_ = 0;
#endif
    bool initialized_ = false;
    bool started_ = false;

    struct k_msgq daly_rx_q_{};
    alignas(4) char daly_rx_q_buf_[32 * sizeof(struct can_frame)]{};

    struct k_msgq list_job_q_{};
    alignas(4) char list_job_q_buf_[8 * sizeof(ListRequest)]{};

    atomic_t daly_rx_drop_count_ = ATOMIC_INIT(0);
    atomic_t deos_bus_off_flag_  = ATOMIC_INIT(0);
    atomic_t daly_bus_off_flag_  = ATOMIC_INIT(0);
    bool deos_bus_off_active_ = false;
    bool daly_bus_off_active_ = false;
};
