#include "DalyCanBus.hpp"
#include "DalyProtocol.hpp"

#include <deos/deos_fault.h>
#include <errno.h>
#include <string.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(bms_gateway_app);

namespace {

constexpr size_t kDalyRxThreadStackSize = 2048U;
constexpr size_t kDalyTxThreadStackSize = 1536U;
constexpr int kDalyWorkerPriority = 5;

K_MSGQ_DEFINE(g_daly_rx_msgq, sizeof(struct can_frame), AppConfig::kDalyRxQueueDepth, 4);
K_MSGQ_DEFINE(g_daly_tx_msgq, sizeof(struct can_frame), AppConfig::kDalyTxQueueDepth, 4);

K_THREAD_STACK_DEFINE(g_daly_rx_stack, kDalyRxThreadStackSize);
K_THREAD_STACK_DEFINE(g_daly_tx_stack, kDalyTxThreadStackSize);

} // namespace

DalyCanBus::DalyCanBus(const struct device *can_dev) : can_dev_(can_dev) {}

void DalyCanBus::rx_isr_cb(const struct device *dev, struct can_frame *frame, void *user_data) {
    ARG_UNUSED(dev);
    auto *self = static_cast<DalyCanBus *>(user_data);
    if (!self || !frame) {
        return;
    }

    if (k_msgq_put(&g_daly_rx_msgq, frame, K_NO_WAIT) != 0) {
        atomic_set(&self->rx_overflow_flag_, 1);
    }
}

void DalyCanBus::state_change_cb(const struct device *dev, enum can_state state,
                                 struct can_bus_err_cnt err_cnt, void *user_data) {
    ARG_UNUSED(dev);
    ARG_UNUSED(err_cnt);
    auto *self = static_cast<DalyCanBus *>(user_data);
    if (!self) {
        return;
    }

    atomic_set(&self->bus_off_flag_, (state == CAN_STATE_BUS_OFF) ? 1 : 0);
}

int DalyCanBus::init(FrameCallback on_rx, void *ctx) {
    if (initialized_) {
        return 0;
    }
    if (!can_dev_ || !device_is_ready(can_dev_)) {
        LOG_ERR("Daly Classic CAN device is not ready");
        return -ENODEV;
    }
    if (!on_rx) {
        return -EINVAL;
    }

    rx_cb_ = on_rx;
    rx_ctx_ = ctx;

    can_set_state_change_callback(can_dev_, state_change_cb, this);

    /* Accept only Daly extended response frames addressed to gateway host ID (0x18XX40XX) */
    struct can_filter filter = {};
    filter.flags = CAN_FILTER_IDE;
    filter.id = DalyProtocol::kCanIdPrefix |
                (static_cast<uint32_t>(AppConfig::kDalyHostAddress) << 8);
    filter.mask = 0xFF00FF00U;

    rx_filter_id_ = can_add_rx_filter(can_dev_, rx_isr_cb, this, &filter);
    if (rx_filter_id_ < 0) {
        LOG_ERR("Failed to install Daly CAN RX filter: %d", rx_filter_id_);
        return rx_filter_id_;
    }

    const int rc = can_start(can_dev_);
    if (rc != 0 && rc != -EALREADY) {
        LOG_ERR("Failed to start Daly CAN controller: %d", rc);
        return rc;
    }

    initialized_ = true;
    LOG_INF("Daly Classic CAN bus initialized (%s, filter=%d)", can_dev_->name, rx_filter_id_);
    return 0;
}

int DalyCanBus::start() {
    if (!initialized_) {
        return -ENODEV;
    }
    if (started_) {
        return 0;
    }

    k_thread_create(&rx_thread_data_, g_daly_rx_stack,
                    K_THREAD_STACK_SIZEOF(g_daly_rx_stack),
                    rx_thread_entry, this, nullptr, nullptr,
                    kDalyWorkerPriority, 0, K_NO_WAIT);
    k_thread_name_set(&rx_thread_data_, "daly_rx");

    k_thread_create(&tx_thread_data_, g_daly_tx_stack,
                    K_THREAD_STACK_SIZEOF(g_daly_tx_stack),
                    tx_thread_entry, this, nullptr, nullptr,
                    kDalyWorkerPriority, 0, K_NO_WAIT);
    k_thread_name_set(&tx_thread_data_, "daly_tx");

    started_ = true;
    LOG_INF("Daly Classic CAN worker threads started");
    return 0;
}

int DalyCanBus::enqueue_request(uint8_t data_id, uint8_t board_id) {
    if (!initialized_) {
        return -ENODEV;
    }

    struct can_frame frame = {};
    frame.flags = CAN_FRAME_IDE;
    frame.id = DalyProtocol::build_request_can_id(data_id, board_id, AppConfig::kDalyHostAddress);
    frame.dlc = 8U;

    const int rc = k_msgq_put(&g_daly_tx_msgq, &frame, K_NO_WAIT);
    if (rc != 0) {
        atomic_set(&tx_error_flag_, 1);
    }
    return rc;
}

void DalyCanBus::rx_thread_entry(void *p1, void *p2, void *p3) {
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    auto *self = static_cast<DalyCanBus *>(p1);
    if (self) {
        self->rx_loop();
    }
}

void DalyCanBus::tx_thread_entry(void *p1, void *p2, void *p3) {
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    auto *self = static_cast<DalyCanBus *>(p1);
    if (self) {
        self->tx_loop();
    }
}

void DalyCanBus::rx_loop() {
    struct can_frame frame = {};
    while (true) {
        if (k_msgq_get(&g_daly_rx_msgq, &frame, K_FOREVER) == 0) {
            if (rx_cb_) {
                rx_cb_(frame, rx_ctx_);
            }
        }
    }
}

void DalyCanBus::tx_loop() {
    struct can_frame frame = {};
    while (true) {
        if (k_msgq_get(&g_daly_tx_msgq, &frame, K_FOREVER) == 0) {
            if (atomic_get(&bus_off_flag_) != 0) {
                continue;
            }
            const int rc = can_send(can_dev_, &frame,
                                    K_MSEC(AppConfig::kDalyCanTxTimeoutMs),
                                    nullptr, nullptr);
            if (rc != 0) {
                atomic_set(&tx_error_flag_, 1);
            }
        }
    }
}

void DalyCanBus::poll_bus_health() {
    if (!initialized_) {
        return;
    }

    const bool bus_off_now = (atomic_get(&bus_off_flag_) != 0);
    if (bus_off_now && !bus_off_fault_active_) {
        bus_off_fault_active_ = true;
        LOG_ERR("Daly Classic CAN entered BUS-OFF state!");
        deos_fault_raise_for_node(DEOS_NODE_BMS_GATEWAY,
                                  DEOS_FAULT_GW_CAN_BUS_OFF,
                                  DEOS_FAULT_SEVERITY_ERROR);
    } else if (!bus_off_now && bus_off_fault_active_) {
        bus_off_fault_active_ = false;
        LOG_INF("Daly Classic CAN recovered from BUS-OFF state");
        deos_fault_set_inactive_for_node(DEOS_NODE_BMS_GATEWAY,
                                         DEOS_FAULT_GW_CAN_BUS_OFF);
    }

#if defined(CONFIG_CAN_MANUAL_RECOVERY_MODE)
    if (bus_off_now) {
        (void)can_recover(can_dev_, K_MSEC(50));
    }
#endif

    if (atomic_cas(&rx_overflow_flag_, 1, 0)) {
        LOG_WRN("Daly CAN RX queue overflow");
        deos_fault_raise_for_node(DEOS_NODE_BMS_GATEWAY,
                                  DEOS_FAULT_GW_PROTOCOL_ERROR,
                                  DEOS_FAULT_SEVERITY_WARNING);
    }

    if (atomic_cas(&tx_error_flag_, 1, 0)) {
        LOG_WRN("Daly CAN TX error or queue saturation");
        deos_fault_raise_for_node(DEOS_NODE_BMS_GATEWAY,
                                  DEOS_FAULT_GW_PROTOCOL_ERROR,
                                  DEOS_FAULT_SEVERITY_WARNING);
    }
}
