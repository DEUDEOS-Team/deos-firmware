#include "bms_gateway.h"

#include "config.h"
#include "daly_parser.h"
#include <deos/deos.h>
#include <deos/deos_fault.h>
#include <deos/deos_state.h>
#include <errno.h>
#include <string.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(bms_gateway, LOG_LEVEL_INF);

namespace {

constexpr size_t kDalyRxStackSize    = 2048U;
constexpr size_t kDalyPollStackSize  = 2048U;
constexpr size_t kListSenderStackSize = 2048U;
constexpr int    kDalyRxPrio         = 5;
constexpr int    kDalyPollPrio       = 6;
constexpr int    kListSenderPrio     = 7;

K_KERNEL_STACK_DEFINE(daly_rx_stack, kDalyRxStackSize);
K_KERNEL_STACK_DEFINE(daly_poll_stack, kDalyPollStackSize);
K_KERNEL_STACK_DEFINE(list_sender_stack, kListSenderStackSize);

struct k_thread daly_rx_thread_data;
struct k_thread daly_poll_thread_data;
struct k_thread list_sender_thread_data;

uint32_t build_daly_req_id(uint8_t data_id, uint8_t board_num) {
    return 0x18000000U |
           (static_cast<uint32_t>(data_id) << 16U) |
           (static_cast<uint32_t>(board_num) << 8U) |
           DALY_HOST_ADDRESS;
}

} // namespace

BmsGateway::BmsGateway()
    : devices_{
          BmsDevice(DEOS_NODE_BMS_MAIN, DALY_BOARD_MAIN, DALY_MAIN_CELL_COUNT,
                    DALY_MAIN_NOMINAL_VOLT_CV),
          BmsDevice(DEOS_NODE_BMS_AUX, DALY_BOARD_AUX, DALY_AUX_CELL_COUNT,
                    DALY_AUX_NOMINAL_VOLT_CV),
      },
      can_daly_(DEVICE_DT_GET(DALY_CAN_NODE)) {
    k_msgq_init(&daly_rx_q_, daly_rx_q_buf_, sizeof(struct can_frame), 32U);
    k_msgq_init(&list_job_q_, list_job_q_buf_, sizeof(ListRequest), 8U);
}

BmsDevice *BmsGateway::findBmsByNodeId(deos_node_id_t node_id) {
    for (auto &dev : devices_) {
        if (dev.getNodeId() == node_id) {
            return &dev;
        }
    }
    return nullptr;
}

BmsDevice *BmsGateway::findBmsByBoardId(uint8_t board_id) {
    for (auto &dev : devices_) {
        if (dev.getBoardId() == board_id) {
            return &dev;
        }
    }
    return nullptr;
}

int BmsGateway::registerHandlersForNode(deos_node_id_t node_id) {
    static constexpr uint8_t kCommands[] = {
        DEOS_CMD_BMS_GET_STATUS,
        DEOS_CMD_BMS_GET_CELL_VOLTAGES,
        DEOS_CMD_BMS_GET_TEMPERATURES,
        DEOS_CMD_BMS_GET_BALANCING,
    };

    for (uint8_t cmd : kCommands) {
        const int rc = deos_register_handler_for_node(
            node_id, DEOS_CLASS_REQUEST, DEOS_SERVICE_BMS, cmd, deosMsgHandler, this);
        if (rc != 0) {
            LOG_ERR("Failed to register BMS handler (node=0x%02X cmd=0x%02X): %d",
                    static_cast<unsigned>(node_id), cmd, rc);
            return rc;
        }
    }
    return 0;
}

int BmsGateway::init(const struct device *deos_can_dev) {
    if (initialized_) {
        return 0;
    }

    can_deos_ = deos_can_dev;

    if (!can_daly_ || !device_is_ready(can_daly_)) {
        LOG_ERR("Daly Classic CAN device is not ready");
        return -ENODEV;
    }

    int rc = registerHandlersForNode(DEOS_NODE_BMS_MAIN);
    if (rc != 0) {
        return rc;
    }
    rc = registerHandlersForNode(DEOS_NODE_BMS_AUX);
    if (rc != 0) {
        return rc;
    }

    /* Guard hosted BMS nodes against broadcast SET_STATE -> STANDBY/READY/ACTIVE while offline/faulted */
    for (auto &dev : devices_) {
        rc = deos_state_set_callbacks_for_node(dev.getNodeId(), bmsStateValidateCb, nullptr, &dev);
        if (rc != 0) {
            LOG_ERR("Failed to register state guard for BMS 0x%02X: %d",
                    static_cast<unsigned>(dev.getNodeId()), rc);
            return rc;
        }
    }

    /* Arm DEOS CAN-FD Bus-Off ISR hook before deos_can_transport_init() starts the controller */
    if (can_deos_ && device_is_ready(can_deos_)) {
        can_set_state_change_callback(can_deos_, deosCanStateChangeIsr, this);
    }

    initialized_ = true;
    return 0;
}

int BmsGateway::start() {
    if (!initialized_) {
        return -EINVAL;
    }
    if (started_) {
        return 0;
    }

    can_set_state_change_callback(can_daly_, dalyCanStateChangeIsr, this);

    struct can_filter filter = {};
    filter.flags = CAN_FILTER_IDE;
    filter.id = 0U;
    filter.mask = 0U;

    const int filter_id = can_add_rx_filter(can_daly_, dalyRxIsr, this, &filter);
    if (filter_id < 0) {
        LOG_ERR("Failed to install Daly CAN RX filter: %d", filter_id);
        return filter_id;
    }

    const int start_rc = can_start(can_daly_);
    if (start_rc != 0 && start_rc != -EALREADY) {
        LOG_ERR("Failed to start Daly CAN controller: %d", start_rc);
        return start_rc;
    }

    start_time_ms_ = k_uptime_get();
    started_ = true;

    k_thread_create(&daly_rx_thread_data, daly_rx_stack,
                    K_KERNEL_STACK_SIZEOF(daly_rx_stack),
                    dalyRxThreadEntry, this, nullptr, nullptr,
                    kDalyRxPrio, 0, K_NO_WAIT);
    k_thread_name_set(&daly_rx_thread_data, "daly_rx");

    k_thread_create(&daly_poll_thread_data, daly_poll_stack,
                    K_KERNEL_STACK_SIZEOF(daly_poll_stack),
                    dalyPollThreadEntry, this, nullptr, nullptr,
                    kDalyPollPrio, 0, K_NO_WAIT);
    k_thread_name_set(&daly_poll_thread_data, "daly_poll");

    k_thread_create(&list_sender_thread_data, list_sender_stack,
                    K_KERNEL_STACK_SIZEOF(list_sender_stack),
                    listSenderThreadEntry, this, nullptr, nullptr,
                    kListSenderPrio, 0, K_NO_WAIT);
    k_thread_name_set(&list_sender_thread_data, "bms_list_tx");

    LOG_INF("BMS Gateway workers started (Daly=%s, DEOS=%s)",
            can_daly_->name, can_deos_ ? can_deos_->name : "none");
    return 0;
}

void BmsGateway::supervise() {
    if (!started_) {
        return;
    }

    const int64_t now_ms = k_uptime_get();

    /* Report deferred Daly RX queue overflows outside ISR */
    const atomic_val_t rx_drops = atomic_set(&daly_rx_drop_count_, 0);
    if (rx_drops > 0) {
        LOG_WRN("Daly CAN RX queue overflow: dropped %ld frame(s)", static_cast<long>(rx_drops));
    }

    /* Handle DEOS CAN-FD Bus-Off state & recovery outside ISR */
    const bool deos_off = (atomic_get(&deos_bus_off_flag_) != 0);
    if (deos_off && !deos_bus_off_active_) {
        deos_bus_off_active_ = true;
        LOG_ERR("DEOS CAN-FD Bus-Off detected!");
        deos_fault_raise_for_node(DEOS_NODE_BMS_GATEWAY, DEOS_FAULT_GW_FD_BUS_OFF,
                                  DEOS_FAULT_SEVERITY_ERROR);
    } else if (!deos_off && deos_bus_off_active_) {
        deos_bus_off_active_ = false;
        LOG_INF("DEOS CAN-FD recovered from Bus-Off");
        deos_fault_set_inactive_for_node(DEOS_NODE_BMS_GATEWAY, DEOS_FAULT_GW_FD_BUS_OFF);
    }
#if defined(CONFIG_CAN_MANUAL_RECOVERY_MODE)
    if (deos_off && can_deos_ && (now_ms - last_deos_recover_ms_) >= BMS_CAN_RECOVERY_COOLDOWN_MS) {
        last_deos_recover_ms_ = now_ms;
        (void)can_recover(can_deos_, K_MSEC(50));
    }
#endif

    /* Handle Daly Classic CAN Bus-Off state & recovery outside ISR */
    const bool daly_off = (atomic_get(&daly_bus_off_flag_) != 0);
    if (daly_off && !daly_bus_off_active_) {
        daly_bus_off_active_ = true;
        LOG_ERR("Daly Classic CAN Bus-Off detected!");
        deos_fault_raise_for_node(DEOS_NODE_BMS_GATEWAY, DEOS_FAULT_GW_CAN_BUS_OFF,
                                  DEOS_FAULT_SEVERITY_ERROR);
    } else if (!daly_off && daly_bus_off_active_) {
        daly_bus_off_active_ = false;
        LOG_INF("Daly Classic CAN recovered from Bus-Off");
        deos_fault_set_inactive_for_node(DEOS_NODE_BMS_GATEWAY, DEOS_FAULT_GW_CAN_BUS_OFF);
    }
#if defined(CONFIG_CAN_MANUAL_RECOVERY_MODE)
    if (daly_off && can_daly_ && (now_ms - last_daly_recover_ms_) >= BMS_CAN_RECOVERY_COOLDOWN_MS) {
        last_daly_recover_ms_ = now_ms;
        (void)can_recover(can_daly_, K_MSEC(50));
    }
#else
    ARG_UNUSED(now_ms);
#endif
}

void BmsGateway::sendDalyRequest(uint8_t data_id, uint8_t board_num, k_timeout_t timeout) {
    struct can_frame frame = {};
    frame.flags = CAN_FRAME_IDE;
    frame.id = build_daly_req_id(data_id, board_num);
    frame.dlc = 8U;

    const int rc = can_send(can_daly_, &frame, timeout, nullptr, nullptr);
    if (rc != 0) {
        LOG_DBG("Daly CAN TX failed (board=0x%02X cmd=0x%02X): %d", board_num, data_id, rc);
    }
}

void BmsGateway::queueList(BmsDevice *device, deos_node_id_t target, ListJob job) {
    if (!device || target == DEOS_NODE_INVALID) {
        return;
    }
    const ListRequest req = {device, target, job};
    if (k_msgq_put(&list_job_q_, &req, K_NO_WAIT) != 0) {
        LOG_WRN("BMS list TX queue full, dropping job=%u for dst=0x%02X",
                static_cast<unsigned>(job), static_cast<unsigned>(target));
    }
}

void BmsGateway::sendBmsStatus(BmsDevice *device, deos_node_id_t target_node) {
    const DeosBmsStatus snap = device->getStatusSnapshot();

    struct deos_bms_status_payload wire = {};
    deos_put_u16_le(reinterpret_cast<uint8_t *>(&wire.pack_voltage), snap.pack_info.pack_voltage);
    deos_put_i16_le(reinterpret_cast<uint8_t *>(&wire.pack_current), snap.pack_info.pack_current);
    deos_put_u16_le(reinterpret_cast<uint8_t *>(&wire.state_of_charge), snap.pack_info.state_of_charge);
    deos_put_i16_le(reinterpret_cast<uint8_t *>(&wire.bms_temperature), snap.pack_info.bms_temperature);
    deos_put_u16_le(reinterpret_cast<uint8_t *>(&wire.minimum_cell_voltage),
                    snap.pack_info.minimum_cell_voltage);
    deos_put_u16_le(reinterpret_cast<uint8_t *>(&wire.maximum_cell_voltage),
                    snap.pack_info.maximum_cell_voltage);
    deos_put_u16_le(reinterpret_cast<uint8_t *>(&wire.nominal_pack_voltage),
                    snap.pack_info.nominal_pack_voltage);
    wire.cell_count = snap.pack_info.cell_count;
    wire.temperature_sensor_count = snap.pack_info.temperature_sensor_count;

    (void)deos_send_from_node(device->getNodeId(), target_node, DEOS_PRIO_STATUS,
                              DEOS_CLASS_RESPONSE, DEOS_SERVICE_BMS,
                              DEOS_CMD_BMS_STATUS, &wire, sizeof(wire));
}

void BmsGateway::sendCellVoltages(BmsDevice *device, deos_node_id_t target_node) {
    const DeosBmsStatus snap = device->getStatusSnapshot();
    const uint8_t count = (snap.pack_info.cell_count <= BMS_MAX_CELLS)
                              ? snap.pack_info.cell_count
                              : BMS_MAX_CELLS;

    for (uint8_t i = 0U; i < count; i++) {
        struct deos_bms_cell_voltage_payload pl = {};
        pl.cell_index = static_cast<uint8_t>(i + 1U); /* 1-based index per ICD */
        deos_put_u16_le(reinterpret_cast<uint8_t *>(&pl.cell_voltage), snap.cell_voltages_mV[i]);

        (void)deos_send_from_node(device->getNodeId(), target_node, DEOS_PRIO_STATUS,
                                  DEOS_CLASS_RESPONSE, DEOS_SERVICE_BMS,
                                  DEOS_CMD_BMS_CELL_VOLTAGE, &pl, sizeof(pl));
        k_msleep(BMS_LIST_ITEM_PERIOD_MS);
    }

    struct deos_bms_cell_voltage_payload end_pl = {};
    end_pl.cell_index = 0x00U;
    (void)deos_send_from_node(device->getNodeId(), target_node, DEOS_PRIO_STATUS,
                              DEOS_CLASS_RESPONSE, DEOS_SERVICE_BMS,
                              DEOS_CMD_BMS_CELL_VOLTAGE, &end_pl, sizeof(end_pl));
}

void BmsGateway::sendTemperatures(BmsDevice *device, deos_node_id_t target_node) {
    const DeosBmsStatus snap = device->getStatusSnapshot();
    const uint8_t count = (snap.pack_info.temperature_sensor_count <= BMS_MAX_TEMP_SENSORS)
                              ? snap.pack_info.temperature_sensor_count
                              : BMS_MAX_TEMP_SENSORS;

    for (uint8_t i = 0U; i < count; i++) {
        if (!snap.temp_valid[i]) {
            continue;
        }
        struct deos_bms_temperature_payload pl = {};
        pl.sensor_index = static_cast<uint8_t>(i + 1U); /* 1-based index per ICD */
        deos_put_i16_le(reinterpret_cast<uint8_t *>(&pl.temperature), snap.temperatures_dC[i]);

        (void)deos_send_from_node(device->getNodeId(), target_node, DEOS_PRIO_STATUS,
                                  DEOS_CLASS_RESPONSE, DEOS_SERVICE_BMS,
                                  DEOS_CMD_BMS_TEMPERATURE, &pl, sizeof(pl));
        k_msleep(BMS_LIST_ITEM_PERIOD_MS);
    }

    struct deos_bms_temperature_payload end_pl = {};
    end_pl.sensor_index = 0x00U;
    (void)deos_send_from_node(device->getNodeId(), target_node, DEOS_PRIO_STATUS,
                              DEOS_CLASS_RESPONSE, DEOS_SERVICE_BMS,
                              DEOS_CMD_BMS_TEMPERATURE, &end_pl, sizeof(end_pl));
}

void BmsGateway::sendBalancing(BmsDevice *device, deos_node_id_t target_node) {
    const DeosBmsStatus snap = device->getStatusSnapshot();
    const uint8_t count = (snap.pack_info.cell_count <= BMS_MAX_CELLS)
                              ? snap.pack_info.cell_count
                              : BMS_MAX_CELLS;

    for (uint8_t i = 0U; i < count; i++) {
        struct deos_bms_balancing_payload pl = {};
        pl.cell_index = static_cast<uint8_t>(i + 1U); /* 1-based index per ICD */
        pl.balancing_state = ((snap.balancing_mask & (1UL << i)) != 0UL) ? 1U : 0U;

        (void)deos_send_from_node(device->getNodeId(), target_node, DEOS_PRIO_STATUS,
                                  DEOS_CLASS_RESPONSE, DEOS_SERVICE_BMS,
                                  DEOS_CMD_BMS_BALANCING, &pl, sizeof(pl));
        k_msleep(BMS_LIST_ITEM_PERIOD_MS);
    }

    struct deos_bms_balancing_payload end_pl = {};
    end_pl.cell_index = 0x00U;
    end_pl.balancing_state = 0x00U;
    (void)deos_send_from_node(device->getNodeId(), target_node, DEOS_PRIO_STATUS,
                              DEOS_CLASS_RESPONSE, DEOS_SERVICE_BMS,
                              DEOS_CMD_BMS_BALANCING, &end_pl, sizeof(end_pl));
}

int BmsGateway::bmsStateValidateCb(deos_state_t current_state,
                                   deos_state_t requested_state,
                                   deos_node_id_t requester,
                                   void *ctx) {
    ARG_UNUSED(requester);
    const auto *dev = static_cast<const BmsDevice *>(ctx);
    if (!dev) {
        return -EINVAL;
    }
    return dev->validateStateTransition(current_state, requested_state);
}

int BmsGateway::deosMsgHandler(const deos_message_t *msg, void *user_data) {
    auto *gw = static_cast<BmsGateway *>(user_data);
    if (!gw || !msg) {
        return -EINVAL;
    }

    BmsDevice *device = gw->findBmsByNodeId(msg->destination);
    if (!device) {
        return 0;
    }

    if (msg->message_class != DEOS_CLASS_REQUEST || msg->service != DEOS_SERVICE_BMS) {
        return 0;
    }

    if (msg->payload_len != 0U) {
        LOG_WRN("BMS request cmd=0x%02X from 0x%02X has unexpected payload_len=%u",
                msg->command, static_cast<unsigned>(msg->source), msg->payload_len);
        (void)deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0);
        return -EINVAL;
    }

    const int64_t now_ms = k_uptime_get();
    const bool cache_fresh = device->isCacheFresh(now_ms);

    switch (msg->command) {
    case DEOS_CMD_BMS_GET_STATUS:
        if (cache_fresh) {
            gw->sendBmsStatus(device, msg->source);
        } else {
            device->setPendingStatusRequester(msg->source);
            gw->sendDalyRequest(DALY_CMD_PACK_INFO, device->getBoardId(), K_NO_WAIT);
        }
        break;

    case DEOS_CMD_BMS_GET_CELL_VOLTAGES:
        if (cache_fresh) {
            gw->queueList(device, msg->source, ListJob::CellVoltages);
        } else {
            device->setPendingCellsRequester(msg->source);
            gw->sendDalyRequest(DALY_CMD_CELL_VOLTAGES, device->getBoardId(), K_NO_WAIT);
        }
        break;

    case DEOS_CMD_BMS_GET_TEMPERATURES:
        if (cache_fresh) {
            gw->queueList(device, msg->source, ListJob::Temperatures);
        } else {
            device->setPendingTempsRequester(msg->source);
            gw->sendDalyRequest(DALY_CMD_CELL_TEMPERATURES, device->getBoardId(), K_NO_WAIT);
            gw->sendDalyRequest(DALY_CMD_MIN_MAX_TEMP, device->getBoardId(), K_NO_WAIT);
        }
        break;

    case DEOS_CMD_BMS_GET_BALANCING:
        if (cache_fresh) {
            gw->queueList(device, msg->source, ListJob::Balancing);
        } else {
            device->setPendingBalancingRequester(msg->source);
            gw->sendDalyRequest(DALY_CMD_BALANCING_STATE, device->getBoardId(), K_NO_WAIT);
            gw->sendDalyRequest(DALY_CMD_BALANCING_CELLS, device->getBoardId(), K_NO_WAIT);
        }
        break;

    default:
        break;
    }

    return 0;
}

void BmsGateway::handleDalyFrame(const struct can_frame &frame) {
    if ((frame.flags & CAN_FRAME_IDE) == 0U || frame.dlc != 8U) {
        return;
    }

    const uint8_t data_id      = static_cast<uint8_t>((frame.id >> 16U) & 0xFFU);
    const uint8_t target_host  = static_cast<uint8_t>((frame.id >> 8U) & 0xFFU);
    const uint8_t source_board = static_cast<uint8_t>(frame.id & 0xFFU);

    if (target_host != DALY_HOST_ADDRESS) {
        return;
    }

    BmsDevice *device = findBmsByBoardId(source_board);
    if (!device) {
        return;
    }

    switch (data_id) {
    case DALY_CMD_PACK_INFO: {
        DalyPackInfo info{};
        if (DalyParser::parsePackInfo(frame.data, info)) {
            const deos_node_id_t req = device->updatePackStatus(info);
            if (req != DEOS_NODE_INVALID) {
                sendBmsStatus(device, req);
            }
        }
        break;
    }

    case DALY_CMD_MIN_MAX_TEMP: {
        DalyMinMaxTemp info{};
        if (DalyParser::parseMinMaxTemp(frame.data, info)) {
            const deos_node_id_t req = device->updateMinMaxTemp(info);
            if (req != DEOS_NODE_INVALID) {
                queueList(device, req, ListJob::Temperatures);
            }
        }
        break;
    }

    case DALY_CMD_CELL_VOLTAGES: {
        DalyCellInfo info{};
        if (DalyParser::parseCellInfo(frame.data, info)) {
            const deos_node_id_t req = device->updateCellStatus(info);
            if (req != DEOS_NODE_INVALID) {
                queueList(device, req, ListJob::CellVoltages);
            }
        }
        break;
    }

    case DALY_CMD_CELL_TEMPERATURES: {
        DalyCellTemps info{};
        if (DalyParser::parseCellTemps(frame.data, info)) {
            const deos_node_id_t req = device->updateCellTemps(info);
            if (req != DEOS_NODE_INVALID) {
                queueList(device, req, ListJob::Temperatures);
            }
        }
        break;
    }

    case DALY_CMD_BALANCING_STATE: {
        DalyBalancingState info{};
        LOG_DBG("Raw 0x4D [Board %u]: %02X %02X %02X %02X %02X %02X %02X %02X",
                source_board, frame.data[0], frame.data[1], frame.data[2], frame.data[3],
                frame.data[4], frame.data[5], frame.data[6], frame.data[7]);
        if (DalyParser::parseBalancingState(frame.data, info)) {
            device->updateBalancingState(info);
        }
        break;
    }

    case DALY_CMD_BALANCING_CELLS: {
        DalyBalancingCells info{};
        LOG_DBG("Raw 0x4F [Board %u]: %02X %02X %02X %02X %02X %02X %02X %02X",
                source_board, frame.data[0], frame.data[1], frame.data[2], frame.data[3],
                frame.data[4], frame.data[5], frame.data[6], frame.data[7]);
        if (DalyParser::parseBalancingCells(frame.data, info)) {
            const deos_node_id_t req = device->updateBalancingCells(info);
            if (req != DEOS_NODE_INVALID) {
                queueList(device, req, ListJob::Balancing);
            }
        }
        break;
    }

    case DALY_CMD_ALARMS: {
        DalyAlarmInfo info{};
        if (DalyParser::parseAlarms(frame.data, info)) {
            device->updateAlarms(info);
        }
        break;
    }

    default:
        break;
    }
}

void BmsGateway::dalyRxIsr(const struct device *dev, struct can_frame *frame, void *user_data) {
    ARG_UNUSED(dev);
    auto *self = static_cast<BmsGateway *>(user_data);
    if (!self || !frame) {
        return;
    }
    if (k_msgq_put(&self->daly_rx_q_, frame, K_NO_WAIT) != 0) {
        atomic_inc(&self->daly_rx_drop_count_);
    }
}

void BmsGateway::deosCanStateChangeIsr(const struct device *dev, enum can_state state,
                                       struct can_bus_err_cnt err_cnt, void *user_data) {
    ARG_UNUSED(dev);
    ARG_UNUSED(err_cnt);
    auto *self = static_cast<BmsGateway *>(user_data);
    if (self) {
        atomic_set(&self->deos_bus_off_flag_, (state == CAN_STATE_BUS_OFF) ? 1 : 0);
    }
}

void BmsGateway::dalyCanStateChangeIsr(const struct device *dev, enum can_state state,
                                       struct can_bus_err_cnt err_cnt, void *user_data) {
    ARG_UNUSED(dev);
    ARG_UNUSED(err_cnt);
    auto *self = static_cast<BmsGateway *>(user_data);
    if (self) {
        atomic_set(&self->daly_bus_off_flag_, (state == CAN_STATE_BUS_OFF) ? 1 : 0);
    }
}

void BmsGateway::dalyRxThreadEntry(void *p1, void *p2, void *p3) {
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    static_cast<BmsGateway *>(p1)->dalyRxLoop();
}

void BmsGateway::dalyPollThreadEntry(void *p1, void *p2, void *p3) {
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    static_cast<BmsGateway *>(p1)->dalyPollingLoop();
}

void BmsGateway::listSenderThreadEntry(void *p1, void *p2, void *p3) {
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    static_cast<BmsGateway *>(p1)->listSenderLoop();
}

void BmsGateway::dalyRxLoop() {
    struct can_frame frame{};
    while (1) {
        if (k_msgq_get(&daly_rx_q_, &frame, K_FOREVER) == 0) {
            handleDalyFrame(frame);
        }
    }
}

void BmsGateway::listSenderLoop() {
    ListRequest req{};
    while (1) {
        if (k_msgq_get(&list_job_q_, &req, K_FOREVER) != 0 || !req.device) {
            continue;
        }
        switch (req.job) {
        case ListJob::CellVoltages:
            sendCellVoltages(req.device, req.target);
            break;
        case ListJob::Temperatures:
            sendTemperatures(req.device, req.target);
            break;
        case ListJob::Balancing:
            sendBalancing(req.device, req.target);
            break;
        }
    }
}

void BmsGateway::dalyPollingLoop() {
    static constexpr uint8_t kPollCmds[] = {
        DALY_CMD_PACK_INFO,
        DALY_CMD_MIN_MAX_TEMP,
        DALY_CMD_CELL_VOLTAGES,
        DALY_CMD_CELL_TEMPERATURES,
        DALY_CMD_BALANCING_STATE,
        DALY_CMD_BALANCING_CELLS,
        DALY_CMD_ALARMS,
    };

    while (1) {
        const int64_t now_ms = k_uptime_get();
        for (auto &dev : devices_) {
            dev.checkCommStatus(now_ms, start_time_ms_);
        }

        for (auto &dev : devices_) {
            for (uint8_t cmd : kPollCmds) {
                sendDalyRequest(cmd, dev.getBoardId(), K_MSEC(50));
                k_msleep(100);
            }
            k_msleep(100);
        }
    }
}
