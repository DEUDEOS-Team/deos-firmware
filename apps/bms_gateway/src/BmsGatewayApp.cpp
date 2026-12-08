#include "BmsGatewayApp.hpp"

#include "daly/DalyParser.hpp"
#include "daly/DalyProtocol.hpp"

#include <deos/deos_can.h>
#include <deos/deos_fault.h>
#include <deos/deos_frame.h>
#include <deos/deos_state.h>
#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/reboot.h>

LOG_MODULE_REGISTER(bms_gateway_app, LOG_LEVEL_INF);

namespace {

#if defined(CONFIG_SOC_SERIES_STM32H5X)
constexpr uint8_t kPlatformHwType = DEOS_HW_TYPE_STM32H5;
#elif defined(CONFIG_SOC_SERIES_STM32F4X)
constexpr uint8_t kPlatformHwType = DEOS_HW_TYPE_STM32F4;
#else
constexpr uint8_t kPlatformHwType = DEOS_HW_TYPE_UNKNOWN;
#endif

constexpr uint8_t kDalyPollCommands[] = {
    DalyProtocol::kCmdPackStatus,
    DalyProtocol::kCmdCellExtremes,
    DalyProtocol::kCmdTempExtremes,
    DalyProtocol::kCmdStatusInfo1,
    DalyProtocol::kCmdCellVoltages,
    DalyProtocol::kCmdTemperatures,
    DalyProtocol::kCmdBalancingMode,
    DalyProtocol::kCmdBalancingMask,
    DalyProtocol::kCmdAlarms,
};

constexpr size_t kDalyPollCmdCount =
    sizeof(kDalyPollCommands) / sizeof(kDalyPollCommands[0]);

constexpr deos_node_id_t kAllLocalNodes[] = {
    DEOS_NODE_BMS_GATEWAY,
    DEOS_NODE_BMS_MAIN,
    DEOS_NODE_BMS_AUX,
};

} // namespace

BmsGatewayApp::BmsGatewayApp()
    : deos_can_dev_(DEVICE_DT_GET(DEOS_CAN_NODE)),
      daly_bus_(DEVICE_DT_GET(DALY_CAN_NODE)),
      devices_{BmsDevice(AppConfig::kBmsProfiles[0]),
               BmsDevice(AppConfig::kBmsProfiles[1])} {}

int BmsGatewayApp::find_bms_index_by_node(deos_node_id_t node_id) const {
    for (size_t i = 0U; i < AppConfig::kBmsCount; i++) {
        if (devices_[i].node_id() == node_id) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

int BmsGatewayApp::find_bms_index_by_board(uint8_t board_id) const {
    for (size_t i = 0U; i < AppConfig::kBmsCount; i++) {
        if (devices_[i].daly_board_id() == board_id) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

bool BmsGatewayApp::is_reset_authorized(deos_node_id_t source_node) {
    return (source_node == DEOS_NODE_MAIN_STM32 ||
            source_node == DEOS_NODE_GROUND_CONTROL ||
            source_node == DEOS_NODE_TEXTUAL ||
            source_node == DEOS_NODE_DIAG_TOOL);
}

void BmsGatewayApp::register_node_metadata() {
    const uint32_t gw_services = (1U << DEOS_SERVICE_SYSTEM) |
                                 (1U << DEOS_SERVICE_DIAGNOSTIC);
    const uint32_t bms_services = (1U << DEOS_SERVICE_SYSTEM) |
                                  (1U << DEOS_SERVICE_BMS) |
                                  (1U << DEOS_SERVICE_DIAGNOSTIC);

    (void)deos_set_node_info_for_node(DEOS_NODE_BMS_GATEWAY, kPlatformHwType,
                                      AppConfig::kFwVersionMajor,
                                      AppConfig::kFwVersionMinor,
                                      AppConfig::kFwVersionPatch,
                                      AppConfig::kFwGitTag, gw_services);

    for (size_t i = 0U; i < AppConfig::kBmsCount; i++) {
        (void)deos_set_node_info_for_node(devices_[i].node_id(), kPlatformHwType,
                                          AppConfig::kFwVersionMajor,
                                          AppConfig::kFwVersionMinor,
                                          AppConfig::kFwVersionPatch,
                                          AppConfig::kFwGitTag, bms_services);
    }
}

void BmsGatewayApp::configure_state_machines() {
    for (deos_node_id_t node : kAllLocalNodes) {
        (void)deos_state_allow_source_for_node(node, DEOS_NODE_MAIN_STM32);
        (void)deos_state_allow_source_for_node(node, DEOS_NODE_GROUND_CONTROL);
        (void)deos_state_allow_source_for_node(node, DEOS_NODE_TEXTUAL);
        (void)deos_state_allow_source_for_node(node, DEOS_NODE_DIAG_TOOL);
        (void)deos_state_set_callbacks_for_node(node, nullptr, node_state_change_cb, this);
    }
}

void BmsGatewayApp::register_protocol_handlers() {
    /* BMS Service (0x04) is strictly supported ONLY on BMS_MAIN and BMS_AUX (ICD_BMS §2-§3) */
    for (size_t i = 0U; i < AppConfig::kBmsCount; i++) {
        const deos_node_id_t node = devices_[i].node_id();
        (void)deos_register_handler_for_node(node, DEOS_CLASS_REQUEST, DEOS_SERVICE_BMS,
                                             DEOS_CMD_BMS_GET_STATUS, bms_request_handler, this);
        (void)deos_register_handler_for_node(node, DEOS_CLASS_REQUEST, DEOS_SERVICE_BMS,
                                             DEOS_CMD_BMS_STATUS, bms_status_sub_handler, this);
        (void)deos_register_handler_for_node(node, DEOS_CLASS_REQUEST, DEOS_SERVICE_BMS,
                                             DEOS_CMD_BMS_GET_CELL_VOLTAGES, bms_request_handler, this);
        (void)deos_register_handler_for_node(node, DEOS_CLASS_REQUEST, DEOS_SERVICE_BMS,
                                             DEOS_CMD_BMS_GET_TEMPERATURES, bms_request_handler, this);
        (void)deos_register_handler_for_node(node, DEOS_CLASS_REQUEST, DEOS_SERVICE_BMS,
                                             DEOS_CMD_BMS_GET_BALANCING, bms_request_handler, this);
    }

    /* SYSTEM RESET_NODE (0x05) and DIAGNOSTIC GET_HEALTH (0x01) on all 3 logical nodes */
    for (deos_node_id_t node : kAllLocalNodes) {
        (void)deos_register_handler_for_node(node, DEOS_CLASS_COMMAND, DEOS_SERVICE_SYSTEM,
                                             DEOS_CMD_SYSTEM_RESET_NODE, reset_node_handler, this);
        (void)deos_register_handler_for_node(node, DEOS_CLASS_REQUEST, DEOS_SERVICE_SYSTEM,
                                             DEOS_CMD_SYSTEM_RESET_NODE, reset_node_handler, this);
        (void)deos_register_handler_for_node(node, DEOS_CLASS_REQUEST, DEOS_SERVICE_DIAGNOSTIC,
                                             DEOS_CMD_DIAG_GET_HEALTH, get_health_handler, this);
    }
}

int BmsGatewayApp::init() {
    LOG_INF("=================================================================");
    LOG_INF("   DEOS BMS Gateway (0x30) + Hosted BMS_MAIN (0x20) / AUX (0x21)");
    LOG_INF("   Protocol: v1.2 (0x%02X) | FW: %u.%u.%u",
            DEOS_PROTOCOL_VERSION,
            AppConfig::kFwVersionMajor, AppConfig::kFwVersionMinor, AppConfig::kFwVersionPatch);
    LOG_INF("=================================================================");

    leds_.init();
    const int wdt_init_rc = watchdog_.init();
    if (wdt_init_rc != 0) {
        LOG_WRN("HardwareWatchdog init warning: %d", wdt_init_rc);
    }

    for (size_t i = 0U; i < AppConfig::kBmsCount; i++) {
        devices_[i].init();
    }
    list_scheduler_.init();

    /* 1. Initialize DEOS Core as primary node BMS_GATEWAY with hosted nodes enabled */
    struct deos_config cfg = {
        .node_id = DEOS_NODE_BMS_GATEWAY,
        .router_enabled = false,
        .hosted_nodes_enabled = true,
    };

    int rc = deos_init(&cfg);
    if (rc != 0) {
        LOG_ERR("DEOS Core init failed: %d", rc);
        return rc;
    }

    watchdog_.report_boot_reset_cause();

    /* 2. Register hosted logical BMS nodes BEFORE transport & handler registration */
    for (size_t i = 0U; i < AppConfig::kBmsCount; i++) {
        rc = deos_register_local_node(devices_[i].node_id());
        if (rc != 0) {
            LOG_ERR("Failed to register hosted node 0x%02X: %d", devices_[i].node_id(), rc);
            return rc;
        }
    }

    /* 3. Node metadata, state machines, and application handlers */
    register_node_metadata();
    configure_state_machines();
    register_protocol_handlers();

    /* 4. Initialize DEOS CAN-FD transport (installs hardware RX filters for 0x30, 0x20, 0x21 + broadcasts) */
    if (!device_is_ready(deos_can_dev_)) {
        LOG_ERR("DEOS CAN-FD device is not ready");
        deos_fault_raise_for_node(DEOS_NODE_BMS_GATEWAY,
                                  DEOS_FAULT_CAN_DEV_NOT_READY,
                                  DEOS_FAULT_SEVERITY_CRITICAL);
        return -ENODEV;
    }

    rc = deos_can_transport_init(deos_can_dev_);
    if (rc != 0) {
        LOG_ERR("DEOS CAN-FD transport init failed: %d", rc);
        return rc;
    }
    can_set_state_change_callback(deos_can_dev_, deos_can_state_cb, this);

    /* 5. Start DEOS Core scheduler */
    rc = deos_start();
    if (rc != 0) {
        LOG_ERR("DEOS Core start failed: %d", rc);
        return rc;
    }

    /* 6. Initialize & start Daly Classic CAN bus (fdcan2) */
    rc = daly_bus_.init(daly_rx_cb, this);
    if (rc != 0) {
        LOG_ERR("Daly Classic CAN init failed: %d", rc);
        deos_fault_raise_for_node(DEOS_NODE_BMS_GATEWAY,
                                  DEOS_FAULT_GW_CAN_BUS_OFF,
                                  DEOS_FAULT_SEVERITY_ERROR);
        return rc;
    }

    rc = daly_bus_.start();
    if (rc != 0) {
        LOG_ERR("Daly Classic CAN start failed: %d", rc);
        return rc;
    }

    /* 7. Transition gateway node INIT -> STANDBY and emit boot heartbeat */
    (void)deos_state_set_for_node(DEOS_NODE_BMS_GATEWAY, DEOS_STATE_STANDBY);
    (void)deos_send_heartbeat_from_node(DEOS_NODE_BMS_GATEWAY, DEOS_STATE_STANDBY);

    boot_uptime_ms_ = k_uptime_get();
    last_poll_step_ms_ = boot_uptime_ms_;

    LOG_INF("BMS Gateway initialized. Waiting for Daly BMS units (Main=0x%02X, Aux=0x%02X)...",
            AppConfig::kDalyBoardMain, AppConfig::kDalyBoardAux);
    return 0;
}

void BmsGatewayApp::run() {
    const int wdt_rc = watchdog_.start();
    if (wdt_rc != 0) {
        LOG_ERR("Hardware watchdog failed to start (%d) -> raising WATCHDOG_INIT_FAILED", wdt_rc);
        deos_fault_raise_for_node(DEOS_NODE_BMS_GATEWAY,
                                  DEOS_FAULT_WATCHDOG_INIT_FAILED,
                                  DEOS_FAULT_SEVERITY_ERROR);
    }

    while (true) {
        const int64_t now = k_uptime_get();

        watchdog_.feed();

        /* Execute deferred soft reboot requested via RESET_NODE(BMS_GATEWAY) */
        if (atomic_get(&soft_reboot_requested_) != 0 && now >= soft_reboot_deadline_ms_) {
            LOG_WRN("Executing cold reboot requested via DEOS RESET_NODE...");
            sys_reboot(SYS_REBOOT_COLD);
        }

        /* Non-blocking staggered Daly polling */
        step_daly_polling(now);

        /* Supervise physical Daly link timeouts and CAN controller Bus-Off states */
        for (size_t i = 0U; i < AppConfig::kBmsCount; i++) {
            devices_[i].check_comm_status(boot_uptime_ms_);
        }
        daly_bus_.poll_bus_health();
        poll_deos_can_health();

        /* Update status LEDs */
        leds_.update(deos_state_get_for_node(DEOS_NODE_BMS_GATEWAY),
                     devices_[0].is_online(),
                     devices_[1].is_online(),
                     static_cast<uint32_t>(now));

        k_sleep(K_MSEC(AppConfig::kMainLoopPeriodMs));
    }
}

void BmsGatewayApp::step_daly_polling(int64_t now_ms) {
    if ((now_ms - last_poll_step_ms_) < AppConfig::kDalyPollStepMs) {
        return;
    }
    last_poll_step_ms_ = now_ms;

    const size_t total_steps = AppConfig::kBmsCount * kDalyPollCmdCount;
    const size_t bms_idx = poll_cursor_ / kDalyPollCmdCount;
    const size_t cmd_idx = poll_cursor_ % kDalyPollCmdCount;
    poll_cursor_ = (poll_cursor_ + 1U) % total_steps;

    (void)daly_bus_.enqueue_request(kDalyPollCommands[cmd_idx],
                                    devices_[bms_idx].daly_board_id());
}

void BmsGatewayApp::deos_can_state_cb(const struct device *dev, enum can_state state,
                                      struct can_bus_err_cnt err_cnt, void *user_data) {
    ARG_UNUSED(dev);
    ARG_UNUSED(err_cnt);
    auto *self = static_cast<BmsGatewayApp *>(user_data);
    if (!self) {
        return;
    }
    atomic_set(&self->fd_bus_off_flag_, (state == CAN_STATE_BUS_OFF) ? 1 : 0);
}

void BmsGatewayApp::poll_deos_can_health() {
    const bool bus_off_now = (atomic_get(&fd_bus_off_flag_) != 0);
    if (bus_off_now && !fd_bus_off_fault_active_) {
        fd_bus_off_fault_active_ = true;
        LOG_ERR("DEOS CAN-FD backbone entered BUS-OFF state!");
        deos_fault_raise_for_node(DEOS_NODE_BMS_GATEWAY,
                                  DEOS_FAULT_GW_FD_BUS_OFF,
                                  DEOS_FAULT_SEVERITY_ERROR);
    } else if (!bus_off_now && fd_bus_off_fault_active_) {
        fd_bus_off_fault_active_ = false;
        LOG_INF("DEOS CAN-FD backbone recovered from BUS-OFF state");
        deos_fault_set_inactive_for_node(DEOS_NODE_BMS_GATEWAY,
                                         DEOS_FAULT_GW_FD_BUS_OFF);
    }

#if defined(CONFIG_CAN_MANUAL_RECOVERY_MODE)
    if (bus_off_now) {
        (void)can_recover(deos_can_dev_, K_MSEC(50));
    }
#endif
}

void BmsGatewayApp::node_state_change_cb(deos_state_t old_state, deos_state_t new_state,
                                         deos_node_id_t requester, bool from_global_broadcast,
                                         void *ctx) {
    ARG_UNUSED(from_global_broadcast);
    auto *self = static_cast<BmsGatewayApp *>(ctx);
    LOG_INF("[STATE] %s -> %s (by %s)",
            deos_state_name(old_state), deos_state_name(new_state),
            deos_node_name(requester));

    if (self && (new_state == DEOS_STATE_SAFE || new_state == DEOS_STATE_FAULT)) {
        for (size_t i = 0U; i < AppConfig::kBmsCount; i++) {
            self->list_scheduler_.cancel_for_bms(i);
        }
    }
}

void BmsGatewayApp::daly_rx_cb(const struct can_frame &frame, void *ctx) {
    auto *self = static_cast<BmsGatewayApp *>(ctx);
    if (self) {
        self->handle_daly_frame(frame);
    }
}

void BmsGatewayApp::handle_daly_frame(const struct can_frame &frame) {
    if ((frame.flags & CAN_FRAME_IDE) == 0U || frame.dlc != 8U) {
        deos_fault_raise_for_node(DEOS_NODE_BMS_GATEWAY,
                                  DEOS_FAULT_GW_INVALID_FRAME,
                                  DEOS_FAULT_SEVERITY_WARNING);
        return;
    }

    const uint8_t target_host = DalyProtocol::extract_target_id(frame.id);
    if (target_host != AppConfig::kDalyHostAddress) {
        return;
    }

    const uint8_t source_board = DalyProtocol::extract_source_id(frame.id);
    const int bms_idx = find_bms_index_by_board(source_board);
    if (bms_idx < 0) {
        LOG_WRN("Received Daly frame from unknown board ID 0x%02X", source_board);
        deos_fault_raise_for_node(DEOS_NODE_BMS_GATEWAY,
                                  DEOS_FAULT_GW_INVALID_FRAME,
                                  DEOS_FAULT_SEVERITY_WARNING);
        return;
    }

    BmsDevice &dev = devices_[bms_idx];
    const uint8_t data_id = DalyProtocol::extract_data_id(frame.id);
    BmsDevice::RxSideEffects effects{};
    bool parsed = false;

    switch (data_id) {
    case DalyProtocol::kCmdPackStatus: {
        DalyProtocol::PackInfo info{};
        parsed = DalyParser::parse_pack_info(frame.data, frame.dlc, info);
        if (parsed) {
            effects = dev.on_pack_info(info);
        }
        break;
    }

    case DalyProtocol::kCmdCellExtremes: {
        DalyProtocol::CellExtremes info{};
        parsed = DalyParser::parse_cell_extremes(frame.data, frame.dlc, info);
        if (parsed) {
            effects = dev.on_cell_extremes(info);
        }
        break;
    }

    case DalyProtocol::kCmdTempExtremes: {
        DalyProtocol::TempExtremes info{};
        parsed = DalyParser::parse_temp_extremes(frame.data, frame.dlc, info);
        if (parsed) {
            effects = dev.on_temp_extremes(info);
        }
        break;
    }

    case DalyProtocol::kCmdStatusInfo1: {
        DalyProtocol::StatusInfo1 info{};
        parsed = DalyParser::parse_status_info1(frame.data, frame.dlc, info);
        if (parsed) {
            effects = dev.on_status_info1(info);
        }
        break;
    }

    case DalyProtocol::kCmdCellVoltages: {
        DalyProtocol::CellFrame info{};
        parsed = DalyParser::parse_cell_frame(frame.data, frame.dlc, info);
        if (parsed) {
            effects = dev.on_cell_frame(info);
        }
        break;
    }

    case DalyProtocol::kCmdTemperatures: {
        DalyProtocol::TempFrame info{};
        parsed = DalyParser::parse_temp_frame(frame.data, frame.dlc, info);
        if (parsed) {
            effects = dev.on_temp_frame(info);
        }
        break;
    }

    case DalyProtocol::kCmdBalancingMode: {
        DalyProtocol::BalancingState info{};
        parsed = DalyParser::parse_balancing_state(frame.data, frame.dlc, info);
        if (parsed) {
            effects = dev.on_balancing_state(info);
        }
        break;
    }

    case DalyProtocol::kCmdBalancingMask: {
        DalyProtocol::BalancingCells info{};
        parsed = DalyParser::parse_balancing_cells(frame.data, frame.dlc, info);
        if (parsed) {
            effects = dev.on_balancing_cells(info);
        }
        break;
    }

    case DalyProtocol::kCmdAlarms: {
        DalyProtocol::AlarmInfo info{};
        parsed = DalyParser::parse_alarms(frame.data, frame.dlc, info);
        if (parsed) {
            effects = dev.on_alarms(info);
        }
        break;
    }

    default:
        /* Ignore unrecognized optional Daly command IDs without raising noise */
        return;
    }

    if (!parsed) {
        LOG_WRN("Malformed Daly payload (DataID=0x%02X, Board=0x%02X)", data_id, source_board);
        deos_fault_raise_for_node(DEOS_NODE_BMS_GATEWAY,
                                  DEOS_FAULT_GW_INVALID_FRAME,
                                  DEOS_FAULT_SEVERITY_WARNING);
        return;
    }

    execute_rx_side_effects(static_cast<size_t>(bms_idx), dev, effects);
}

void BmsGatewayApp::execute_rx_side_effects(size_t bms_index, BmsDevice &dev,
                                            const BmsDevice::RxSideEffects &effects) {
    if (effects.announce_standby) {
        LOG_INF("[%s] First valid Daly telemetry received -> transitioning INIT -> STANDBY",
                deos_node_name(dev.node_id()));
        if (deos_state_set_for_node(dev.node_id(), DEOS_STATE_STANDBY) == 0) {
            (void)deos_send_heartbeat_from_node(dev.node_id(), DEOS_STATE_STANDBY);
        }
    }

    if (effects.status_requester != DEOS_NODE_INVALID) {
        send_bms_status(dev.node_id(), effects.status_requester,
                        DEOS_CLASS_RESPONSE, effects.status_payload);
    }

    if (effects.cells_requester != DEOS_NODE_INVALID) {
        const int rc = list_scheduler_.start_cell_voltages(
            bms_index, dev.node_id(), effects.cells_requester, effects.cells_snapshot);
        if (rc == -EBUSY) {
            LOG_WRN("[%s] CELL_VOLTAGE list transfer already active; skipping duplicate start",
                    deos_node_name(dev.node_id()));
        }
    }

    if (effects.temps_requester != DEOS_NODE_INVALID) {
        const int rc = list_scheduler_.start_temperatures(
            bms_index, dev.node_id(), effects.temps_requester, effects.temps_snapshot);
        if (rc == -EBUSY) {
            LOG_WRN("[%s] TEMPERATURE list transfer already active; skipping duplicate start",
                    deos_node_name(dev.node_id()));
        }
    }

    if (effects.balancing_requester != DEOS_NODE_INVALID) {
        const int rc = list_scheduler_.start_balancing(
            bms_index, dev.node_id(), effects.balancing_requester, effects.balancing_snapshot);
        if (rc == -EBUSY) {
            LOG_WRN("[%s] BALANCING list transfer already active; skipping duplicate start",
                    deos_node_name(dev.node_id()));
        }
    }
}

void BmsGatewayApp::send_bms_status(deos_node_id_t source_node, deos_node_id_t target_node,
                                    deos_message_class_t msg_class,
                                    const struct deos_bms_status_payload &payload) {
    uint8_t wire[sizeof(struct deos_bms_status_payload)];
    BmsDevice::serialize_status_payload(payload, wire);
    (void)deos_send_from_node(source_node, target_node, DEOS_PRIO_STATUS,
                              msg_class, DEOS_SERVICE_BMS,
                              DEOS_CMD_BMS_STATUS, wire, sizeof(wire));
}

int BmsGatewayApp::bms_request_handler(const deos_message_t *msg, void *user_data) {
    auto *self = static_cast<BmsGatewayApp *>(user_data);
    if (self && msg) {
        self->handle_bms_request(msg);
    }
    return 0;
}

int BmsGatewayApp::bms_status_sub_handler(const deos_message_t *msg, void *user_data) {
    auto *self = static_cast<BmsGatewayApp *>(user_data);
    if (self && msg) {
        self->handle_bms_status_subscription(msg);
    }
    return 0;
}

int BmsGatewayApp::reset_node_handler(const deos_message_t *msg, void *user_data) {
    auto *self = static_cast<BmsGatewayApp *>(user_data);
    if (self && msg) {
        self->handle_reset_node(msg);
    }
    return 0;
}

int BmsGatewayApp::get_health_handler(const deos_message_t *msg, void *user_data) {
    ARG_UNUSED(user_data);
    if (!msg) {
        return -EINVAL;
    }
    /* Wire payload for DEOS_CMD_DIAG_GET_HEALTH is not yet specified in ICD v1.2 */
    (void)deos_send_response(msg, DEOS_RESULT_UNSUPPORTED, nullptr, 0U);
    return 0;
}

void BmsGatewayApp::handle_bms_status_subscription(const deos_message_t *msg) {
    const int bms_idx = find_bms_index_by_node(msg->destination);
    if (bms_idx < 0) {
        return;
    }

    const BmsDevice::StatusSnapshot snap = devices_[bms_idx].copy_status_snapshot();
    send_bms_status(devices_[bms_idx].node_id(), msg->source,
                    DEOS_CLASS_STATUS, snap.pack_info);
}

void BmsGatewayApp::handle_bms_request(const deos_message_t *msg) {
    const int bms_idx = find_bms_index_by_node(msg->destination);
    if (bms_idx < 0) {
        return;
    }

    BmsDevice &dev = devices_[bms_idx];
    const size_t idx = static_cast<size_t>(bms_idx);

    switch (msg->command) {
    case DEOS_CMD_BMS_GET_STATUS: {
        const BmsDevice::StatusSnapshot snap = dev.copy_status_snapshot();
        if (snap.cache_fresh) {
            send_bms_status(dev.node_id(), msg->source, DEOS_CLASS_RESPONSE, snap.pack_info);
        } else {
            dev.set_pending_status_requester(msg->source);
            (void)daly_bus_.enqueue_request(DalyProtocol::kCmdPackStatus, dev.daly_board_id());
        }
        break;
    }

    case DEOS_CMD_BMS_GET_CELL_VOLTAGES: {
        if (dev.is_cache_fresh()) {
            const BmsDevice::CellListSnapshot snap = dev.copy_cells_snapshot();
            const int rc = list_scheduler_.start_cell_voltages(idx, dev.node_id(), msg->source, snap);
            if (rc == -EBUSY) {
                LOG_WRN("[%s] GET_CELL_VOLTAGES ignored: transfer already in progress",
                        deos_node_name(dev.node_id()));
            }
        } else {
            dev.set_pending_cells_requester(msg->source);
            (void)daly_bus_.enqueue_request(DalyProtocol::kCmdCellVoltages, dev.daly_board_id());
        }
        break;
    }

    case DEOS_CMD_BMS_GET_TEMPERATURES: {
        if (dev.is_cache_fresh()) {
            const BmsDevice::TempListSnapshot snap = dev.copy_temps_snapshot();
            const int rc = list_scheduler_.start_temperatures(idx, dev.node_id(), msg->source, snap);
            if (rc == -EBUSY) {
                LOG_WRN("[%s] GET_TEMPERATURES ignored: transfer already in progress",
                        deos_node_name(dev.node_id()));
            }
        } else {
            dev.set_pending_temps_requester(msg->source);
            (void)daly_bus_.enqueue_request(DalyProtocol::kCmdTemperatures, dev.daly_board_id());
        }
        break;
    }

    case DEOS_CMD_BMS_GET_BALANCING: {
        if (dev.is_cache_fresh()) {
            const BmsDevice::BalancingListSnapshot snap = dev.copy_balancing_snapshot();
            const int rc = list_scheduler_.start_balancing(idx, dev.node_id(), msg->source, snap);
            if (rc == -EBUSY) {
                LOG_WRN("[%s] GET_BALANCING ignored: transfer already in progress",
                        deos_node_name(dev.node_id()));
            }
        } else {
            dev.set_pending_balancing_requester(msg->source);
            (void)daly_bus_.enqueue_request(DalyProtocol::kCmdBalancingMode, dev.daly_board_id());
            (void)daly_bus_.enqueue_request(DalyProtocol::kCmdBalancingMask, dev.daly_board_id());
        }
        break;
    }

    default:
        break;
    }
}

void BmsGatewayApp::handle_reset_node(const deos_message_t *msg) {
    if (!is_reset_authorized(msg->source)) {
        LOG_WRN("Unauthorized RESET_NODE on %s from %s",
                deos_node_name(msg->destination), deos_node_name(msg->source));
        (void)deos_send_response(msg, DEOS_RESULT_NOT_ALLOWED, nullptr, 0U);
        return;
    }

    if (msg->destination == DEOS_NODE_BMS_GATEWAY) {
        LOG_WRN("RESET_NODE accepted for BMS_GATEWAY from %s -> scheduling cold reboot",
                deos_node_name(msg->source));
        (void)deos_send_response(msg, DEOS_RESULT_SUCCESS, nullptr, 0U);
        soft_reboot_deadline_ms_ = k_uptime_get() + static_cast<int64_t>(AppConfig::kSoftRebootDelayMs);
        atomic_set(&soft_reboot_requested_, 1);
        return;
    }

    const int bms_idx = find_bms_index_by_node(msg->destination);
    if (bms_idx < 0) {
        (void)deos_send_response(msg, DEOS_RESULT_UNSUPPORTED, nullptr, 0U);
        return;
    }

    LOG_WRN("RESET_NODE accepted for hosted node %s from %s -> resetting cache & faults",
            deos_node_name(msg->destination), deos_node_name(msg->source));
    list_scheduler_.cancel_for_bms(static_cast<size_t>(bms_idx));
    devices_[bms_idx].reset_runtime_cache();
    (void)deos_fault_clear_all_for_node(msg->destination);
    (void)deos_send_response(msg, DEOS_RESULT_SUCCESS, nullptr, 0U);
}
