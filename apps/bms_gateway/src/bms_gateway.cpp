#include "bms_gateway.h"

#include "config.h"
#include "daly_parser.h"
#include <deos/deos.h>
#include <deos/deos_codec.h>
#include <deos/deos_dtc.h>
#include <deos/deos_state.h>
#include <errno.h>
#include <limits.h>
#include <string.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(bms_gateway, LOG_LEVEL_INF);

namespace {

constexpr size_t kDalyRxStackSize   = 2048U;
constexpr size_t kDalyPollStackSize = 2048U;
constexpr int    kDalyRxPrio        = 5;
constexpr int    kDalyPollPrio      = 6;

K_KERNEL_STACK_DEFINE(daly_rx_stack, kDalyRxStackSize);
K_KERNEL_STACK_DEFINE(daly_poll_stack, kDalyPollStackSize);

struct k_thread daly_rx_thread_data;
struct k_thread daly_poll_thread_data;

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
        DEOS_CMD_BMS_STATUS,
        DEOS_CMD_BMS_CELL_VOLTAGES,
        DEOS_CMD_BMS_TEMPERATURES,
        DEOS_CMD_BMS_BALANCING,
    };

    for (uint8_t cmd : kCommands) {
        const int rc = deos_register_telemetry_handler_for_node(
            node_id, DEOS_SERVICE_BMS, cmd, telemetryProviderCb, this);
        if (rc != 0) {
            LOG_ERR("Failed to register BMS telemetry provider (node=0x%02X cmd=0x%02X): %d",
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
        deos_dtc_raise_for_node(DEOS_NODE_BMS_GATEWAY,
                                DEOS_DTC_CAN_DEV_NOT_READY,
                                DEOS_DTC_SEVERITY_ERROR);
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

    /* Guard hosted BMS nodes against broadcast STATE -> STANDBY/READY/ACTIVE while offline/faulted */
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
        deos_dtc_raise_for_node(DEOS_NODE_BMS_GATEWAY, DEOS_DTC_GW_PROTOCOL_ERROR,
                                DEOS_DTC_SEVERITY_WARNING);
    }

    /* Handle DEOS CAN-FD Bus-Off state & recovery outside ISR */
    const bool deos_off = (atomic_get(&deos_bus_off_flag_) != 0);
    if (deos_off && !deos_bus_off_active_) {
        deos_bus_off_active_ = true;
        LOG_ERR("DEOS CAN-FD Bus-Off detected!");
        deos_dtc_raise_for_node(DEOS_NODE_BMS_GATEWAY, DEOS_DTC_GW_FD_BUS_OFF,
                                  DEOS_DTC_SEVERITY_ERROR);
    } else if (!deos_off && deos_bus_off_active_) {
        deos_bus_off_active_ = false;
        LOG_INF("DEOS CAN-FD recovered from Bus-Off");
        deos_dtc_set_inactive_for_node(DEOS_NODE_BMS_GATEWAY, DEOS_DTC_GW_FD_BUS_OFF);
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
        deos_dtc_raise_for_node(DEOS_NODE_BMS_GATEWAY, DEOS_DTC_GW_CAN_BUS_OFF,
                                  DEOS_DTC_SEVERITY_ERROR);
    } else if (!daly_off && daly_bus_off_active_) {
        daly_bus_off_active_ = false;
        LOG_INF("Daly Classic CAN recovered from Bus-Off");
        deos_dtc_set_inactive_for_node(DEOS_NODE_BMS_GATEWAY, DEOS_DTC_GW_CAN_BUS_OFF);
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

deos_result_t BmsGateway::fillStatusPayload(BmsDevice *device, uint8_t *out_buf, uint8_t *out_len) {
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

    memcpy(out_buf, &wire, sizeof(wire));
    *out_len = static_cast<uint8_t>(sizeof(wire));
    return DEOS_RESULT_SUCCESS;
}

deos_result_t BmsGateway::fillCellVoltagesPayload(BmsDevice *device, uint8_t *out_buf, uint8_t *out_len) {
    const DeosBmsStatus snap = device->getStatusSnapshot();
    uint8_t count = (snap.pack_info.cell_count <= BMS_MAX_CELLS)
                        ? snap.pack_info.cell_count
                        : BMS_MAX_CELLS;
    if (count > DEOS_BMS_MAX_BATCH_ITEMS) {
        count = DEOS_BMS_MAX_BATCH_ITEMS;
    }

    /* v2.0 Batched Cell Voltages: [start_index: u8 (1-based), count: u8, u16 LE voltages_mv[]] */
    out_buf[0] = (count > 0U) ? 1U : 0U;
    out_buf[1] = count;
    for (uint8_t i = 0U; i < count; i++) {
        deos_put_u16_le(&out_buf[2U + (i * 2U)], snap.cell_voltages_mV[i]);
    }
    *out_len = static_cast<uint8_t>(2U + (count * 2U));
    return DEOS_RESULT_SUCCESS;
}

deos_result_t BmsGateway::fillTemperaturesPayload(BmsDevice *device, uint8_t *out_buf, uint8_t *out_len) {
    const DeosBmsStatus snap = device->getStatusSnapshot();
    const uint8_t max_sensors = (snap.pack_info.temperature_sensor_count <= BMS_MAX_TEMP_SENSORS)
                                    ? snap.pack_info.temperature_sensor_count
                                    : BMS_MAX_TEMP_SENSORS;

    /* v2.0 Batched Temperatures: [start_index: u8 (1-based), count: u8, i16 LE temps_dC[]]
     * Preserve absolute sensor slots between first_valid and last_valid (INT16_MIN = gap). */
    int first_valid = -1;
    int last_valid = -1;
    for (uint8_t i = 0U; i < max_sensors; i++) {
        if (snap.temp_valid[i]) {
            if (first_valid < 0) {
                first_valid = static_cast<int>(i);
            }
            last_valid = static_cast<int>(i);
        }
    }

    if (first_valid < 0) {
        out_buf[0] = 0U;
        out_buf[1] = 0U;
        *out_len = 2U;
        return DEOS_RESULT_SUCCESS;
    }

    uint8_t count = static_cast<uint8_t>(last_valid - first_valid + 1);
    if (count > DEOS_BMS_MAX_BATCH_ITEMS) {
        count = DEOS_BMS_MAX_BATCH_ITEMS;
    }

    out_buf[0] = static_cast<uint8_t>(first_valid + 1);
    out_buf[1] = count;
    for (uint8_t k = 0U; k < count; k++) {
        const uint8_t slot = static_cast<uint8_t>(first_valid + k);
        const int16_t val = snap.temp_valid[slot] ? snap.temperatures_dC[slot] : INT16_MIN;
        deos_put_i16_le(&out_buf[2U + (k * 2U)], val);
    }
    *out_len = static_cast<uint8_t>(2U + (count * 2U));
    return DEOS_RESULT_SUCCESS;
}

deos_result_t BmsGateway::fillBalancingPayload(BmsDevice *device, uint8_t *out_buf, uint8_t *out_len) {
    const DeosBmsStatus snap = device->getStatusSnapshot();
    const uint8_t count = (snap.pack_info.cell_count <= BMS_MAX_CELLS)
                              ? snap.pack_info.cell_count
                              : BMS_MAX_CELLS;

    /* v2.0 Single-Frame Balancing Bitmask: 5 B [cell_count: u8, balancing_mask: u32 LE] */
    static_assert(sizeof(struct deos_bms_balancing_payload) == 5U,
                  "deos_bms_balancing_payload must be 5 bytes");
    out_buf[0] = count;
    deos_put_u32_le(&out_buf[1], snap.balancing_mask);
    *out_len = static_cast<uint8_t>(sizeof(struct deos_bms_balancing_payload));
    return DEOS_RESULT_SUCCESS;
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

deos_result_t BmsGateway::telemetryProviderCb(const deos_message_t *req,
                                              uint8_t *out_buf,
                                              uint8_t *out_len,
                                              void *user_data) {
    auto *gw = static_cast<BmsGateway *>(user_data);
    if (!gw || !req) {
        return DEOS_RESULT_INTERNAL_ERROR;
    }

    BmsDevice *device = gw->findBmsByNodeId(req->destination);
    if (!device) {
        return DEOS_RESULT_UNSUPPORTED;
    }

    if (req->payload_len != 0U) {
        LOG_WRN("BMS request cmd=0x%02X from 0x%02X has unexpected payload_len=%u",
                req->command, static_cast<unsigned>(req->source), req->payload_len);
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    const int64_t now_ms = k_uptime_get();
    if (!device->isOnline(now_ms)) {
        /* Kick an immediate Daly refresh and honestly signal NOT_READY until Daly responds */
        switch (req->command) {
        case DEOS_CMD_BMS_STATUS:
            gw->sendDalyRequest(DALY_CMD_PACK_INFO, device->getBoardId(), K_NO_WAIT);
            break;
        case DEOS_CMD_BMS_CELL_VOLTAGES:
            gw->sendDalyRequest(DALY_CMD_CELL_VOLTAGES, device->getBoardId(), K_NO_WAIT);
            break;
        case DEOS_CMD_BMS_TEMPERATURES:
            gw->sendDalyRequest(DALY_CMD_CELL_TEMPERATURES, device->getBoardId(), K_NO_WAIT);
            gw->sendDalyRequest(DALY_CMD_MIN_MAX_TEMP, device->getBoardId(), K_NO_WAIT);
            break;
        case DEOS_CMD_BMS_BALANCING:
            gw->sendDalyRequest(DALY_CMD_BALANCING_STATE, device->getBoardId(), K_NO_WAIT);
            gw->sendDalyRequest(DALY_CMD_BALANCING_CELLS, device->getBoardId(), K_NO_WAIT);
            break;
        default:
            return DEOS_RESULT_UNSUPPORTED;
        }
        return DEOS_RESULT_NOT_READY;
    }

    switch (req->command) {
    case DEOS_CMD_BMS_STATUS:
        return gw->fillStatusPayload(device, out_buf, out_len);
    case DEOS_CMD_BMS_CELL_VOLTAGES:
        return gw->fillCellVoltagesPayload(device, out_buf, out_len);
    case DEOS_CMD_BMS_TEMPERATURES:
        return gw->fillTemperaturesPayload(device, out_buf, out_len);
    case DEOS_CMD_BMS_BALANCING:
        return gw->fillBalancingPayload(device, out_buf, out_len);
    default:
        return DEOS_RESULT_UNSUPPORTED;
    }
}

void BmsGateway::handleDalyFrame(const struct can_frame &frame) {
    if ((frame.flags & CAN_FRAME_IDE) == 0U) {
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

    if (frame.dlc != 8U) {
        LOG_WRN("Invalid Daly frame DLC=%u from board %u (cmd=0x%02X)",
                frame.dlc, source_board, data_id);
        deos_dtc_raise_for_node(DEOS_NODE_BMS_GATEWAY, DEOS_DTC_GW_INVALID_FRAME,
                                DEOS_DTC_SEVERITY_WARNING);
        return;
    }

    bool parsed_ok = true;
    switch (data_id) {
    case DALY_CMD_PACK_INFO: {
        DalyPackInfo info{};
        parsed_ok = DalyParser::parsePackInfo(frame.data, info);
        if (parsed_ok) {
            device->updatePackStatus(info);
        }
        break;
    }

    case DALY_CMD_MIN_MAX_TEMP: {
        DalyMinMaxTemp info{};
        parsed_ok = DalyParser::parseMinMaxTemp(frame.data, info);
        if (parsed_ok) {
            device->updateMinMaxTemp(info);
        }
        break;
    }

    case DALY_CMD_CELL_VOLTAGES: {
        DalyCellInfo info{};
        parsed_ok = DalyParser::parseCellInfo(frame.data, info);
        if (parsed_ok) {
            device->updateCellStatus(info);
        }
        break;
    }

    case DALY_CMD_CELL_TEMPERATURES: {
        DalyCellTemps info{};
        parsed_ok = DalyParser::parseCellTemps(frame.data, info);
        if (parsed_ok) {
            device->updateCellTemps(info);
        }
        break;
    }

    case DALY_CMD_BALANCING_STATE: {
        DalyBalancingState info{};
        LOG_DBG("Raw 0x4D [Board %u]: %02X %02X %02X %02X %02X %02X %02X %02X",
                source_board, frame.data[0], frame.data[1], frame.data[2], frame.data[3],
                frame.data[4], frame.data[5], frame.data[6], frame.data[7]);
        parsed_ok = DalyParser::parseBalancingState(frame.data, info);
        if (parsed_ok) {
            device->updateBalancingState(info);
        }
        break;
    }

    case DALY_CMD_BALANCING_CELLS: {
        DalyBalancingCells info{};
        LOG_DBG("Raw 0x4F [Board %u]: %02X %02X %02X %02X %02X %02X %02X %02X",
                source_board, frame.data[0], frame.data[1], frame.data[2], frame.data[3],
                frame.data[4], frame.data[5], frame.data[6], frame.data[7]);
        parsed_ok = DalyParser::parseBalancingCells(frame.data, info);
        if (parsed_ok) {
            device->updateBalancingCells(info);
        }
        break;
    }

    case DALY_CMD_ALARMS: {
        DalyAlarmInfo info{};
        parsed_ok = DalyParser::parseAlarms(frame.data, info);
        if (parsed_ok) {
            device->updateAlarms(info);
        }
        break;
    }

    default:
        LOG_DBG("Unexpected Daly cmd=0x%02X from board %u", data_id, source_board);
        deos_dtc_raise_for_node(DEOS_NODE_BMS_GATEWAY, DEOS_DTC_GW_PROTOCOL_ERROR,
                                DEOS_DTC_SEVERITY_WARNING);
        return;
    }

    if (!parsed_ok) {
        LOG_WRN("Malformed Daly frame payload (board=%u cmd=0x%02X)", source_board, data_id);
        deos_dtc_raise_for_node(DEOS_NODE_BMS_GATEWAY, DEOS_DTC_GW_INVALID_FRAME,
                                DEOS_DTC_SEVERITY_WARNING);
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

void BmsGateway::dalyRxLoop() {
    struct can_frame frame{};
    while (1) {
        if (k_msgq_get(&daly_rx_q_, &frame, K_FOREVER) == 0) {
            handleDalyFrame(frame);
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
