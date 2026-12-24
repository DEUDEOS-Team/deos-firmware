#include "NodeSupervisor.hpp"

#include <deos/deos_dtc.h>
#include <deos/deos_state.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(main_node_app);

namespace {

struct DeferredTickAction {
    EcuSession::TickAction action = EcuSession::TickAction::NONE;
    deos_node_id_t node_id = DEOS_NODE_INVALID;
    int64_t watchdog_timeout_ms = 0;
    int64_t recovery_window_ms = 0;
};

uint16_t ecu_timeout_fault_id(deos_node_id_t node_id) {
    switch (node_id) {
    case DEOS_NODE_TRACTION: return DEOS_DTC_ECU_TIMEOUT_TRACTION;
    case DEOS_NODE_STEERING: return DEOS_DTC_ECU_TIMEOUT_STEERING;
    case DEOS_NODE_BRAKE:    return DEOS_DTC_ECU_TIMEOUT_BRAKE;
    case DEOS_NODE_BMS_MAIN: return DEOS_DTC_ECU_TIMEOUT_BMS_MAIN;
    case DEOS_NODE_BMS_AUX:  return DEOS_DTC_ECU_TIMEOUT_BMS_AUX;
    default:                 return DEOS_DTC_COMMUNICATION_TIMEOUT;
    }
}

} // namespace

NodeSupervisor::NodeSupervisor() {
    for (size_t i = 0; i < kCriticalNodeCount; i++) {
        const auto &profile = AppConfig::kCriticalEcuProfiles[i];
        sessions_[i].reset(profile, AppConfig::is_estop_owner_node(profile.node_id));
    }
}

void NodeSupervisor::init(const IVehicleModeProvider &mode_provider) {
    k_mutex_init(&lock_);
    mode_provider_ = &mode_provider;
    autonomy_monitor_.set_mode_provider(&mode_provider);

    k_mutex_lock(&lock_, K_FOREVER);
    for (size_t i = 0; i < kCriticalNodeCount; i++) {
        const auto &profile = AppConfig::kCriticalEcuProfiles[i];
        sessions_[i].reset(profile, AppConfig::is_estop_owner_node(profile.node_id));
    }
    k_mutex_unlock(&lock_);

    deos_register_handler(DEOS_CLASS_STATUS, DEOS_SERVICE_SYSTEM,
                          DEOS_CMD_SYSTEM_HEARTBEAT, heartbeat_rx_cb, this);
    deos_register_handler(DEOS_CLASS_RESPONSE, DEOS_SERVICE_SYSTEM,
                          DEOS_CMD_SYSTEM_STATE, get_state_resp_rx_cb, this);
    deos_register_handler(DEOS_CLASS_RESPONSE, DEOS_SERVICE_SYSTEM,
                          DEOS_CMD_SYSTEM_SUBSCRIBE, subscribe_resp_rx_cb, this);
}

void NodeSupervisor::begin_boot_discovery() {
    const int64_t now = k_uptime_get();
    /* Stagger subsequent discovery polls evenly across ECUs to avoid CAN TX bursts */
    const int64_t stagger_step_ms =
        EcuSession::kDiscoveryPollMs / static_cast<int64_t>(kCriticalNodeCount);

    k_mutex_lock(&lock_, K_FOREVER);
    for (size_t i = 0; i < kCriticalNodeCount; i++) {
        sessions_[i].seed_boot_probe(now, static_cast<int64_t>(i) * stagger_step_ms);
    }
    k_mutex_unlock(&lock_);

    LOG_INF("NodeSupervisor: Starting boot GET_STATE discovery for %u critical ECUs",
            static_cast<unsigned int>(kCriticalNodeCount));
    for (size_t i = 0; i < kCriticalNodeCount; i++) {
        send_get_state(AppConfig::kCriticalEcuProfiles[i].node_id);
    }
}

int NodeSupervisor::heartbeat_rx_cb(const deos_message_t *msg, void *user_data) {
    auto *self = static_cast<NodeSupervisor *>(user_data);
    if (self && msg) {
        self->on_heartbeat(msg);
    }
    return 0;
}

int NodeSupervisor::get_state_resp_rx_cb(const deos_message_t *msg, void *user_data) {
    auto *self = static_cast<NodeSupervisor *>(user_data);
    if (self && msg) {
        self->on_get_state_response(msg);
    }
    return 0;
}

int NodeSupervisor::subscribe_resp_rx_cb(const deos_message_t *msg, void *user_data) {
    auto *self = static_cast<NodeSupervisor *>(user_data);
    if (self && msg) {
        self->on_subscribe_response(msg);
    }
    return 0;
}

EcuSession *NodeSupervisor::find_session_locked(deos_node_id_t node_id) {
    for (size_t i = 0; i < kCriticalNodeCount; i++) {
        if (sessions_[i].node_id() == node_id) {
            return &sessions_[i];
        }
    }
    return nullptr;
}

const EcuSession *NodeSupervisor::find_session_locked(deos_node_id_t node_id) const {
    for (size_t i = 0; i < kCriticalNodeCount; i++) {
        if (sessions_[i].node_id() == node_id) {
            return &sessions_[i];
        }
    }
    return nullptr;
}

void NodeSupervisor::send_get_state(deos_node_id_t node_id) {
    int ret = deos_send(node_id, DEOS_PRIO_NETWORK, DEOS_CLASS_REQUEST,
                        DEOS_SERVICE_SYSTEM, DEOS_CMD_SYSTEM_STATE, nullptr, 0);
    if (ret != 0) {
        LOG_WRN("Failed to send STATE request to %s (0x%02X): %d",
                deos_node_name(node_id), node_id, ret);
    }
}

void NodeSupervisor::send_heartbeat_subscribe(deos_node_id_t node_id, uint16_t interval_ms) {
    int ret = deos_subscribe(node_id, DEOS_SERVICE_SYSTEM,
                             DEOS_CMD_SYSTEM_HEARTBEAT,
                             interval_ms, 0);
    if (ret == 0) {
        LOG_INF("Sent HEARTBEAT SUBSCRIBE to %s (0x%02X) @ %u ms",
                deos_node_name(node_id), node_id, interval_ms);
    } else {
        LOG_WRN("Failed to send HEARTBEAT SUBSCRIBE to %s (0x%02X): %d",
                deos_node_name(node_id), node_id, ret);
    }
}

void NodeSupervisor::send_state_enforcement(deos_node_id_t node_id, deos_state_t target_state) {
    deos_priority_t prio = (target_state == DEOS_STATE_SAFE || target_state == DEOS_STATE_FAULT)
                               ? DEOS_PRIO_EMERGENCY
                               : DEOS_PRIO_CRITICAL_CONTROL;
    uint8_t state_byte = static_cast<uint8_t>(target_state);
    int ret = deos_send(node_id, prio, DEOS_CLASS_COMMAND,
                        DEOS_SERVICE_SYSTEM, DEOS_CMD_SYSTEM_STATE,
                        &state_byte, sizeof(state_byte));
    if (ret != 0) {
        LOG_WRN("Failed to enforce state %s on %s (0x%02X): %d",
                deos_state_name(target_state), deos_node_name(node_id), node_id, ret);
    }
}

void NodeSupervisor::execute_event_decision(deos_node_id_t node_id,
                                            deos_state_t global_state,
                                            const EcuSession::EventDecision &decision,
                                            deos_result_t sub_result) {
    if (decision.waiting_in_init) {
        LOG_DBG("ECU %s (0x%02X) still in INIT; deferring HEARTBEAT subscription",
                deos_node_name(node_id), node_id);
    }

    if (decision.escalate_fault) {
        LOG_ERR("!!! FAIL-SAFE ESCALATION !!! Critical ECU %s (0x%02X) reported FAULT -> FAULT",
                deos_node_name(node_id), node_id);
        deos_dtc_raise(DEOS_DTC_REMOTE_ECU_FAULT_ESCALATION, DEOS_DTC_SEVERITY_ERROR);
        deos_state_set(DEOS_STATE_FAULT);
        return;
    }

    if (decision.escalate_safe) {
        LOG_ERR("!!! REMOTE E-STOP ESCALATION !!! E-STOP owner %s (0x%02X) reported SAFE -> SAFE",
                deos_node_name(node_id), node_id);
        deos_dtc_raise(DEOS_DTC_REMOTE_ESTOP_ESCALATION, DEOS_DTC_SEVERITY_ERROR);
        deos_state_set(DEOS_STATE_SAFE);
        return;
    }

    if (decision.subscribe_accepted) {
        if (decision.recovered) {
            LOG_INF("[RECOVERY OK] ECU %s (0x%02X) re-subscribed to HEARTBEAT -> SUBSCRIBED",
                    deos_node_name(node_id), node_id);
        } else {
            LOG_INF("ECU %s (0x%02X) HEARTBEAT subscription ACKed -> SUBSCRIBED (state=%s)",
                    deos_node_name(node_id), node_id,
                    deos_state_name(decision.reported_state));
        }
    } else if (decision.subscribe_rejected) {
        LOG_WRN("ECU %s (0x%02X) rejected HEARTBEAT SUBSCRIBE (result=0x%02X)",
                deos_node_name(node_id), node_id, static_cast<unsigned int>(sub_result));
        deos_dtc_raise(DEOS_DTC_ECU_SUBSCRIBE_REJECTED, DEOS_DTC_SEVERITY_WARNING);
    } else if (decision.recovered) {
        LOG_INF("[RECOVERY OK] ECU %s (0x%02X) heartbeat resumed within grace window -> SUBSCRIBED",
                deos_node_name(node_id), node_id);
    }

    if (decision.send_subscribe) {
        if (decision.announced_standby) {
            LOG_INF("ECU %s (0x%02X) announced STANDBY -> opening HEARTBEAT subscription",
                    deos_node_name(node_id), node_id);
        }
        send_heartbeat_subscribe(node_id, decision.subscribe_interval_ms);
    }

    if (decision.enforce_state != DEOS_STATE_UNKNOWN) {
        LOG_WRN("ECU %s (0x%02X) state alignment (ecu=%s -> %s, global=%s)",
                deos_node_name(node_id), node_id,
                deos_state_name(decision.reported_state),
                deos_state_name(decision.enforce_state),
                deos_state_name(global_state));
        send_state_enforcement(node_id, decision.enforce_state);
    }
}

void NodeSupervisor::on_get_state_response(const deos_message_t *msg) {
    if (msg->payload_len < 2U) {
        return;
    }

    const auto result = static_cast<deos_result_t>(msg->payload[0]);
    if (result != DEOS_RESULT_SUCCESS) {
        LOG_WRN("GET_STATE response error from %s (0x%02X): result=0x%02X",
                deos_node_name(msg->source), msg->source, static_cast<unsigned int>(result));
        return;
    }

    const auto reported_state = static_cast<deos_state_t>(msg->payload[1]);
    if (reported_state == DEOS_STATE_UNKNOWN) {
        return;
    }

    const int64_t now = k_uptime_get();
    const deos_state_t global_state = deos_state_get();

    EcuSession::EventDecision decision{};
    bool tracked = false;

    k_mutex_lock(&lock_, K_FOREVER);
    EcuSession *session = find_session_locked(msg->source);
    if (session) {
        decision = session->on_get_state_response(reported_state, global_state, now);
        tracked = true;
    }
    k_mutex_unlock(&lock_);

    if (!tracked) {
        if (reported_state == DEOS_STATE_FAULT && global_state != DEOS_STATE_FAULT) {
            LOG_ERR("!!! FAIL-SAFE ESCALATION !!! Node 0x%02X reported FAULT -> FAULT", msg->source);
            deos_dtc_raise(DEOS_DTC_REMOTE_ECU_FAULT_ESCALATION, DEOS_DTC_SEVERITY_ERROR);
            deos_state_set(DEOS_STATE_FAULT);
        }
        return;
    }

    execute_event_decision(msg->source, global_state, decision);
}

void NodeSupervisor::on_subscribe_response(const deos_message_t *msg) {
    if (msg->payload_len < sizeof(struct deos_subscribe_resp_payload)) {
        return;
    }

    const auto *resp = reinterpret_cast<const struct deos_subscribe_resp_payload *>(msg->payload);
    if (resp->target_service != DEOS_SERVICE_SYSTEM ||
        resp->target_command != DEOS_CMD_SYSTEM_HEARTBEAT) {
        return;
    }

    const auto result = static_cast<deos_result_t>(resp->result_code);
    const int64_t now = k_uptime_get();
    const deos_state_t global_state = deos_state_get();

    EcuSession::EventDecision decision{};
    bool tracked = false;

    k_mutex_lock(&lock_, K_FOREVER);
    EcuSession *session = find_session_locked(msg->source);
    if (session) {
        decision = session->on_subscribe_response(result, global_state, now);
        tracked = true;
    }
    k_mutex_unlock(&lock_);

    if (tracked) {
        execute_event_decision(msg->source, global_state, decision, result);
    }
}

void NodeSupervisor::on_heartbeat(const deos_message_t *msg) {
    const int64_t now = k_uptime_get();
    if (msg->source == DEOS_NODE_ROS_BRIDGE) {
        autonomy_monitor_.record_liveness(now);
    }

    deos_state_t reported_state = DEOS_STATE_UNKNOWN;
    if (msg->payload_len == sizeof(struct deos_heartbeat_payload)) {
        const auto *pl = reinterpret_cast<const struct deos_heartbeat_payload *>(msg->payload);
        reported_state = static_cast<deos_state_t>(pl->current_state);
    }

    if (reported_state == DEOS_STATE_UNKNOWN) {
        return;
    }

    const deos_state_t global_state = deos_state_get();

    EcuSession::EventDecision decision{};
    bool tracked = false;

    k_mutex_lock(&lock_, K_FOREVER);
    EcuSession *session = find_session_locked(msg->source);
    if (session) {
        decision = session->on_heartbeat(reported_state, global_state, now);
        tracked = true;
    }
    k_mutex_unlock(&lock_);

    if (!tracked) {
        if (reported_state == DEOS_STATE_FAULT && global_state != DEOS_STATE_FAULT) {
            LOG_ERR("!!! FAIL-SAFE ESCALATION !!! Node 0x%02X reported FAULT -> FAULT", msg->source);
            deos_dtc_raise(DEOS_DTC_REMOTE_ECU_FAULT_ESCALATION, DEOS_DTC_SEVERITY_ERROR);
            deos_state_set(DEOS_STATE_FAULT);
        }
        return;
    }

    execute_event_decision(msg->source, global_state, decision);
}

void NodeSupervisor::record_autonomy_liveness(int64_t now_ms) {
    autonomy_monitor_.record_liveness(now_ms);
}

bool NodeSupervisor::is_autonomy_link_alive() const {
    return autonomy_monitor_.is_link_alive(k_uptime_get(), AppConfig::kAutonomyReadyTimeoutMs);
}

void NodeSupervisor::tick() {
    const int64_t now = k_uptime_get();
    const deos_state_t global_state = deos_state_get();

    DeferredTickAction actions[kCriticalNodeCount];
    size_t action_count = 0;

    k_mutex_lock(&lock_, K_FOREVER);
    for (size_t i = 0; i < kCriticalNodeCount; i++) {
        EcuSession::TickAction act = sessions_[i].tick(global_state, now);
        if (act != EcuSession::TickAction::NONE) {
            actions[action_count++] = {
                .action = act,
                .node_id = sessions_[i].node_id(),
                .watchdog_timeout_ms = sessions_[i].watchdog_timeout_ms(),
                .recovery_window_ms = sessions_[i].recovery_window_ms(),
            };
        }
    }
    k_mutex_unlock(&lock_);

    const AutonomyLinkMonitor::TickEvent autonomy_ev =
        autonomy_monitor_.tick(global_state, now);
    switch (autonomy_ev.action) {
    case AutonomyLinkMonitor::TickAction::RAISE_CRITICAL_TIMEOUT:
        LOG_ERR("!!! AUTONOMY WATCHDOG CRITICAL FAULT !!! ROS_BRIDGE silent >%lld ms "
                "in AUTONOMOUS/%s -> FAULT",
                static_cast<long long>(autonomy_ev.applied_timeout_ms),
                deos_state_name(autonomy_ev.state));
        deos_dtc_raise(DEOS_DTC_AUTONOMY_TIMEOUT, DEOS_DTC_SEVERITY_CRITICAL);
        break;

    case AutonomyLinkMonitor::TickAction::RAISE_MANUAL_ERROR:
        LOG_ERR("[AUTONOMY] ROS_BRIDGE link absent >%lld ms in MANUAL mode (non-critical ERROR)",
                static_cast<long long>(autonomy_ev.applied_timeout_ms));
        deos_dtc_raise(DEOS_DTC_AUTONOMY_LINK_ABSENT, DEOS_DTC_SEVERITY_ERROR);
        break;

    case AutonomyLinkMonitor::TickAction::CLEAR_MANUAL_ERROR:
        (void)deos_dtc_set_inactive(DEOS_DTC_AUTONOMY_LINK_ABSENT);
        LOG_INF("[AUTONOMY] ROS_BRIDGE link restored -> DEOS_DTC_AUTONOMY_LINK_ABSENT INACTIVE");
        break;

    case AutonomyLinkMonitor::TickAction::NONE:
        break;
    }

    for (size_t i = 0; i < action_count; i++) {
        switch (actions[i].action) {
        case EcuSession::TickAction::SEND_GET_STATE:
            send_get_state(actions[i].node_id);
            break;

        case EcuSession::TickAction::START_RECOVERY_PROBE:
            LOG_WRN("[WATCHDOG] ECU %s (0x%02X) heartbeat lost (>%lld ms) -> %lld ms self-recovery probe",
                    deos_node_name(actions[i].node_id), actions[i].node_id,
                    static_cast<long long>(actions[i].watchdog_timeout_ms),
                    static_cast<long long>(actions[i].recovery_window_ms));
            send_get_state(actions[i].node_id);
            break;

        case EcuSession::TickAction::RAISE_CRITICAL_TIMEOUT_FAULT:
            if (mode_provider_ && mode_provider_->get_mode() == DEOS_MODE_SERVICE) {
                LOG_WRN("[WATCHDOG] ECU %s (0x%02X) silent in SERVICE mode (possible OTA reboot) -> WARNING + re-probe",
                        deos_node_name(actions[i].node_id), actions[i].node_id);
                deos_dtc_raise(ecu_timeout_fault_id(actions[i].node_id), DEOS_DTC_SEVERITY_WARNING);
                send_get_state(actions[i].node_id);
                break;
            }
            LOG_ERR("!!! ECU WATCHDOG CRITICAL FAULT !!! %s (0x%02X) failed %lld ms recovery -> FAULT",
                    deos_node_name(actions[i].node_id), actions[i].node_id,
                    static_cast<long long>(actions[i].recovery_window_ms));
            /*
             * Raises node-specific CRITICAL fault -> deos_core automatically transitions
             * MAIN_STM32 to FAULT (never SAFE) and emits PRIO_EMERGENCY GLOBAL_BROADCAST
             * SET_STATE(FAULT). Operator must CLEAR_FAULTS before returning to STANDBY.
             */
            deos_dtc_raise(ecu_timeout_fault_id(actions[i].node_id), DEOS_DTC_SEVERITY_CRITICAL);
            break;

        case EcuSession::TickAction::NONE:
            break;
        }
    }
}

bool NodeSupervisor::are_all_critical_nodes_ready() const {
    const int64_t now = k_uptime_get();
    NodeStatus snapshot[kCriticalNodeCount];
    bool ready_flags[kCriticalNodeCount];
    bool all_ready = true;

    k_mutex_lock(&lock_, K_FOREVER);
    for (size_t i = 0; i < kCriticalNodeCount; i++) {
        snapshot[i] = sessions_[i].snapshot(now);
        ready_flags[i] = sessions_[i].is_ready_for_arming(now);
        if (!ready_flags[i]) {
            all_ready = false;
        }
    }
    k_mutex_unlock(&lock_);

    if (!all_ready) {
        for (size_t i = 0; i < kCriticalNodeCount; i++) {
            if (!ready_flags[i]) {
                const NodeStatus &s = snapshot[i];
                LOG_WRN("Arming blocked by %s (0x%02X): link=%s, state=%s, hb_fresh=%d",
                        deos_node_name(s.node_id), s.node_id,
                        EcuSession::link_state_name(s.link_state),
                        deos_state_name(s.reported_state),
                        s.heartbeat_fresh ? 1 : 0);
            }
        }
    }

    return all_ready;
}

bool NodeSupervisor::is_remote_estop_active() const {
    bool active = false;
    k_mutex_lock(&lock_, K_FOREVER);
    for (size_t i = 0; i < kCriticalNodeCount; i++) {
        if (sessions_[i].is_estop_owner() && sessions_[i].is_reporting_safe()) {
            active = true;
            break;
        }
    }
    k_mutex_unlock(&lock_);
    return active;
}

bool NodeSupervisor::get_node_status(deos_node_id_t node_id, NodeStatus &out) const {
    const int64_t now = k_uptime_get();

    k_mutex_lock(&lock_, K_FOREVER);
    const EcuSession *session = find_session_locked(node_id);
    if (!session) {
        k_mutex_unlock(&lock_);
        return false;
    }
    out = session->snapshot(now);
    k_mutex_unlock(&lock_);
    return true;
}
