#include "NetworkMonitor.hpp"
#include "../MainApp.hpp"

#include <deos/deos_fault.h>
#include <deos/deos_state.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(main_node_app);

namespace {

constexpr deos_node_id_t kCriticalNodeIds[NetworkMonitor::kCriticalNodeCount] = {
    DEOS_NODE_BMS_MAIN,
    DEOS_NODE_BMS_AUX,
    DEOS_NODE_TRACTION,
    DEOS_NODE_BRAKE,
    DEOS_NODE_STEERING,
};

enum class TickActionKind : uint8_t {
    NONE = 0,
    SEND_GET_STATE,
    START_RECOVERY_PROBE,
    RAISE_CRITICAL_TIMEOUT_FAULT,
};

struct TickAction {
    TickActionKind kind = TickActionKind::NONE;
    deos_node_id_t node_id = DEOS_NODE_INVALID;
};

} // namespace

NetworkMonitor::NetworkMonitor() {
    for (size_t i = 0; i < kCriticalNodeCount; i++) {
        nodes_[i] = CriticalNodeEntry{
            .node_id = kCriticalNodeIds[i],
            .link = LinkState::DISCOVERING,
            .reported_state = DEOS_STATE_UNKNOWN,
            .last_heartbeat_ms = 0,
            .last_probe_ms = 0,
            .last_subscribe_req_ms = 0,
            .recovery_started_ms = 0,
        };
    }
}

void NetworkMonitor::init(MainApp &app) {
    app_ = &app;
    k_mutex_init(&lock_);

    k_mutex_lock(&lock_, K_FOREVER);
    for (size_t i = 0; i < kCriticalNodeCount; i++) {
        nodes_[i].node_id = kCriticalNodeIds[i];
        nodes_[i].link = LinkState::DISCOVERING;
        nodes_[i].reported_state = DEOS_STATE_UNKNOWN;
        nodes_[i].last_heartbeat_ms = 0;
        nodes_[i].last_probe_ms = 0;
        nodes_[i].last_subscribe_req_ms = 0;
        nodes_[i].recovery_started_ms = 0;
    }
    k_mutex_unlock(&lock_);

    deos_register_handler(DEOS_CLASS_NETWORK, DEOS_SERVICE_SYSTEM,
                          DEOS_CMD_SYSTEM_HEARTBEAT, heartbeat_rx_cb, this);
    deos_register_handler(DEOS_CLASS_RESPONSE, DEOS_SERVICE_SYSTEM,
                          DEOS_CMD_SYSTEM_GET_STATE, get_state_resp_rx_cb, this);
    deos_register_handler(DEOS_CLASS_RESPONSE, DEOS_SERVICE_SYSTEM,
                          DEOS_CMD_SYSTEM_SUBSCRIBE, subscribe_resp_rx_cb, this);
}

void NetworkMonitor::begin_boot_discovery() {
    const int64_t now = k_uptime_get();
    /* Stagger subsequent 500 ms discovery polls by 100 ms/node to avoid CAN TX bursts */
    const int64_t stagger_step_ms = kDiscoveryPollMs / static_cast<int64_t>(kCriticalNodeCount);

    k_mutex_lock(&lock_, K_FOREVER);
    for (size_t i = 0; i < kCriticalNodeCount; i++) {
        nodes_[i].last_probe_ms = now - (static_cast<int64_t>(i) * stagger_step_ms);
    }
    k_mutex_unlock(&lock_);

    LOG_INF("NetworkMonitor: Starting boot GET_STATE discovery for %u critical nodes",
            static_cast<unsigned int>(kCriticalNodeCount));
    for (size_t i = 0; i < kCriticalNodeCount; i++) {
        send_get_state(kCriticalNodeIds[i]);
    }
}

int NetworkMonitor::heartbeat_rx_cb(const deos_message_t *msg, void *user_data) {
    auto *self = static_cast<NetworkMonitor *>(user_data);
    if (self && msg) {
        self->on_heartbeat(msg);
    }
    return 0;
}

int NetworkMonitor::get_state_resp_rx_cb(const deos_message_t *msg, void *user_data) {
    auto *self = static_cast<NetworkMonitor *>(user_data);
    if (self && msg) {
        self->on_get_state_response(msg);
    }
    return 0;
}

int NetworkMonitor::subscribe_resp_rx_cb(const deos_message_t *msg, void *user_data) {
    auto *self = static_cast<NetworkMonitor *>(user_data);
    if (self && msg) {
        self->on_subscribe_response(msg);
    }
    return 0;
}

NetworkMonitor::CriticalNodeEntry *NetworkMonitor::find_node_locked(deos_node_id_t node_id) {
    for (size_t i = 0; i < kCriticalNodeCount; i++) {
        if (nodes_[i].node_id == node_id) {
            return &nodes_[i];
        }
    }
    return nullptr;
}

const NetworkMonitor::CriticalNodeEntry *
NetworkMonitor::find_node_locked(deos_node_id_t node_id) const {
    for (size_t i = 0; i < kCriticalNodeCount; i++) {
        if (nodes_[i].node_id == node_id) {
            return &nodes_[i];
        }
    }
    return nullptr;
}

const char *NetworkMonitor::link_state_name(LinkState state) {
    switch (state) {
    case LinkState::DISCOVERING: return "DISCOVERING";
    case LinkState::SUBSCRIBING: return "SUBSCRIBING";
    case LinkState::ONLINE:      return "ONLINE";
    case LinkState::RECOVERING:  return "RECOVERING";
    default:                     return "UNKNOWN";
    }
}

deos_state_t NetworkMonitor::next_state_step(deos_state_t node_state, deos_state_t target_state) {
    if (node_state == target_state ||
        node_state == DEOS_STATE_INIT ||
        node_state == DEOS_STATE_UNKNOWN ||
        target_state == DEOS_STATE_INIT ||
        target_state == DEOS_STATE_UNKNOWN) {
        return DEOS_STATE_UNKNOWN;
    }

    if (deos_state_is_transition_allowed(node_state, target_state)) {
        return target_state;
    }

    /* Multi-hop valid state alignment (e.g. recovered node rebooted to STANDBY while global is ACTIVE) */
    if (node_state == DEOS_STATE_STANDBY && target_state == DEOS_STATE_ACTIVE) {
        return DEOS_STATE_READY;
    }
    if ((node_state == DEOS_STATE_ACTIVE || node_state == DEOS_STATE_READY) &&
        target_state == DEOS_STATE_CALIBRATING) {
        return DEOS_STATE_STANDBY;
    }

    return DEOS_STATE_UNKNOWN;
}

void NetworkMonitor::send_get_state(deos_node_id_t node_id) {
    int ret = deos_send(node_id, DEOS_PRIO_NETWORK, DEOS_CLASS_REQUEST,
                        DEOS_SERVICE_SYSTEM, DEOS_CMD_SYSTEM_GET_STATE, nullptr, 0);
    if (ret != 0) {
        LOG_WRN("Failed to send GET_STATE to %s (0x%02X): %d",
                deos_node_name(node_id), node_id, ret);
    }
}

void NetworkMonitor::send_heartbeat_subscribe(deos_node_id_t node_id) {
    int ret = deos_subscribe(node_id, DEOS_SERVICE_SYSTEM,
                             DEOS_CMD_SYSTEM_HEARTBEAT, kHeartbeatIntervalMs, 0);
    if (ret == 0) {
        LOG_INF("Sent HEARTBEAT SUBSCRIBE to %s (0x%02X) @ %u ms",
                deos_node_name(node_id), node_id, kHeartbeatIntervalMs);
    } else {
        LOG_WRN("Failed to send HEARTBEAT SUBSCRIBE to %s (0x%02X): %d",
                deos_node_name(node_id), node_id, ret);
    }
}

void NetworkMonitor::send_state_enforcement(deos_node_id_t node_id, deos_state_t target_state) {
    deos_priority_t prio = (target_state == DEOS_STATE_SAFE || target_state == DEOS_STATE_FAULT)
                               ? DEOS_PRIO_EMERGENCY
                               : DEOS_PRIO_CRITICAL_CONTROL;
    uint8_t state_byte = static_cast<uint8_t>(target_state);
    int ret = deos_send(node_id, prio, DEOS_CLASS_COMMAND,
                        DEOS_SERVICE_SYSTEM, DEOS_CMD_SYSTEM_SET_STATE,
                        &state_byte, sizeof(state_byte));
    if (ret != 0) {
        LOG_WRN("Failed to enforce state %s on %s (0x%02X): %d",
                deos_state_name(target_state), deos_node_name(node_id), node_id, ret);
    }
}

void NetworkMonitor::on_get_state_response(const deos_message_t *msg) {
    if (!app_ || msg->payload_len < 2U) {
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
    const deos_state_t global_state = app_->get_state();

    bool escalate_fault = false;
    bool send_sub = false;
    deos_state_t enforce_target = DEOS_STATE_UNKNOWN;
    bool log_waiting_init = false;

    k_mutex_lock(&lock_, K_FOREVER);
    CriticalNodeEntry *entry = find_node_locked(msg->source);
    if (!entry) {
        k_mutex_unlock(&lock_);
        if (reported_state == DEOS_STATE_FAULT && global_state != DEOS_STATE_FAULT) {
            LOG_ERR("!!! FAIL-SAFE ESCALATION !!! Node 0x%02X reported FAULT -> FAULT", msg->source);
            app_->set_state(DEOS_STATE_FAULT);
        }
        return;
    }

    entry->reported_state = reported_state;

    if (reported_state == DEOS_STATE_FAULT && global_state != DEOS_STATE_FAULT) {
        escalate_fault = true;
    } else {
        switch (entry->link) {
        case LinkState::DISCOVERING:
        case LinkState::SUBSCRIBING:
            if (reported_state == DEOS_STATE_INIT) {
                /* Node is still initializing; do NOT subscribe and do NOT force STANDBY */
                entry->link = LinkState::DISCOVERING;
                log_waiting_init = true;
            } else if (reported_state == DEOS_STATE_STANDBY) {
                if (entry->link != LinkState::SUBSCRIBING ||
                    (now - entry->last_subscribe_req_ms >= kSubscribeMinRetryMs)) {
                    entry->link = LinkState::SUBSCRIBING;
                    entry->last_subscribe_req_ms = now;
                    send_sub = true;
                }
            } else if (global_state == DEOS_STATE_STANDBY &&
                       reported_state != DEOS_STATE_FAULT) {
                /* Node came up out of sync (e.g. Main rebooted); align back to STANDBY first */
                enforce_target = next_state_step(reported_state, DEOS_STATE_STANDBY);
            }
            break;

        case LinkState::RECOVERING:
            /*
             * Self-recovery during 1000 ms grace window:
             * If the node responds healthy (not INIT/FAULT), immediately re-open
             * its HEARTBEAT subscription so the vehicle continues without operator intervention.
             */
            if (reported_state != DEOS_STATE_INIT && reported_state != DEOS_STATE_FAULT) {
                if (now - entry->last_subscribe_req_ms >= kSubscribeMinRetryMs) {
                    entry->last_subscribe_req_ms = now;
                    send_sub = true;
                }
            }
            break;

        case LinkState::ONLINE:
            if (reported_state != DEOS_STATE_INIT && reported_state != global_state) {
                enforce_target = next_state_step(reported_state, global_state);
            }
            break;
        }
    }
    k_mutex_unlock(&lock_);

    if (log_waiting_init) {
        LOG_DBG("Node %s (0x%02X) still in INIT; deferring HEARTBEAT subscription",
                deos_node_name(msg->source), msg->source);
    }

    if (escalate_fault) {
        LOG_ERR("!!! FAIL-SAFE ESCALATION !!! Critical node %s (0x%02X) reported FAULT -> FAULT",
                deos_node_name(msg->source), msg->source);
        app_->set_state(DEOS_STATE_FAULT);
        return;
    }

    if (send_sub) {
        send_heartbeat_subscribe(msg->source);
    }

    if (enforce_target != DEOS_STATE_UNKNOWN) {
        LOG_WRN("Node %s (0x%02X) state mismatch (node=%s, global=%s) -> enforcing %s",
                deos_node_name(msg->source), msg->source,
                deos_state_name(reported_state), deos_state_name(global_state),
                deos_state_name(enforce_target));
        send_state_enforcement(msg->source, enforce_target);
    }
}

void NetworkMonitor::on_subscribe_response(const deos_message_t *msg) {
    if (!app_ || msg->payload_len < sizeof(struct deos_subscribe_resp_payload)) {
        return;
    }

    const auto *resp = reinterpret_cast<const struct deos_subscribe_resp_payload *>(msg->payload);
    if (resp->target_service != DEOS_SERVICE_SYSTEM ||
        resp->target_command != DEOS_CMD_SYSTEM_HEARTBEAT) {
        return;
    }

    const auto result = static_cast<deos_result_t>(resp->result_code);
    const int64_t now = k_uptime_get();
    const deos_state_t global_state = app_->get_state();

    bool accepted = false;
    bool was_recovering = false;
    deos_state_t enforce_target = DEOS_STATE_UNKNOWN;
    deos_state_t node_state_snapshot = DEOS_STATE_UNKNOWN;

    k_mutex_lock(&lock_, K_FOREVER);
    CriticalNodeEntry *entry = find_node_locked(msg->source);
    if (!entry) {
        k_mutex_unlock(&lock_);
        return;
    }

    if (result == DEOS_RESULT_SUCCESS) {
        was_recovering = (entry->link == LinkState::RECOVERING);
        entry->link = LinkState::ONLINE;
        entry->last_heartbeat_ms = now;
        entry->recovery_started_ms = 0;
        node_state_snapshot = entry->reported_state;
        accepted = true;

        if (node_state_snapshot != DEOS_STATE_INIT &&
            node_state_snapshot != DEOS_STATE_UNKNOWN &&
            node_state_snapshot != global_state) {
            enforce_target = next_state_step(node_state_snapshot, global_state);
        }
    } else if (entry->link == LinkState::SUBSCRIBING) {
        entry->link = LinkState::DISCOVERING;
        entry->last_probe_ms = now;
    }
    k_mutex_unlock(&lock_);

    if (accepted) {
        if (was_recovering) {
            LOG_INF("[RECOVERY OK] Node %s (0x%02X) re-subscribed to HEARTBEAT -> ONLINE",
                    deos_node_name(msg->source), msg->source);
        } else {
            LOG_INF("Node %s (0x%02X) HEARTBEAT subscription ACKed -> ONLINE (state=%s)",
                    deos_node_name(msg->source), msg->source,
                    deos_state_name(node_state_snapshot));
        }

        if (enforce_target != DEOS_STATE_UNKNOWN) {
            LOG_INF("Aligning recovered node %s (0x%02X): %s -> %s (global=%s)",
                    deos_node_name(msg->source), msg->source,
                    deos_state_name(node_state_snapshot),
                    deos_state_name(enforce_target),
                    deos_state_name(global_state));
            send_state_enforcement(msg->source, enforce_target);
        }
    } else {
        LOG_WRN("Node %s (0x%02X) rejected HEARTBEAT SUBSCRIBE (result=0x%02X)",
                deos_node_name(msg->source), msg->source, static_cast<unsigned int>(result));
    }
}

void NetworkMonitor::on_heartbeat(const deos_message_t *msg) {
    if (!app_) {
        return;
    }

    deos_state_t reported_state = DEOS_STATE_UNKNOWN;
    if (msg->payload_len == sizeof(struct deos_heartbeat_payload)) {
        const auto *pl = reinterpret_cast<const struct deos_heartbeat_payload *>(msg->payload);
        reported_state = static_cast<deos_state_t>(pl->current_state);
    }

    if (reported_state == DEOS_STATE_UNKNOWN) {
        return;
    }

    const int64_t now = k_uptime_get();
    const deos_state_t global_state = app_->get_state();

    bool escalate_fault = false;
    bool send_sub = false;
    bool recovered = false;
    deos_state_t enforce_target = DEOS_STATE_UNKNOWN;

    k_mutex_lock(&lock_, K_FOREVER);
    CriticalNodeEntry *entry = find_node_locked(msg->source);
    if (!entry) {
        k_mutex_unlock(&lock_);
        if (reported_state == DEOS_STATE_FAULT && global_state != DEOS_STATE_FAULT) {
            LOG_ERR("!!! FAIL-SAFE ESCALATION !!! Node 0x%02X reported FAULT -> FAULT", msg->source);
            app_->set_state(DEOS_STATE_FAULT);
        }
        return;
    }

    entry->reported_state = reported_state;

    /*
     * Only FAULT triggers fail-safe escalation from remote nodes.
     * SAFE is strictly operator / physical E-STOP controlled and is never raised by endpoints.
     */
    if (reported_state == DEOS_STATE_FAULT && global_state != DEOS_STATE_FAULT) {
        escalate_fault = true;
    } else {
        switch (entry->link) {
        case LinkState::DISCOVERING:
        case LinkState::SUBSCRIBING:
            /*
             * Do NOT mark ONLINE from a standalone HEARTBEAT (subscription must be ACKed).
             * If an unsubscribed node self-announces STANDBY, immediately request SUBSCRIBE.
             */
            if (reported_state == DEOS_STATE_STANDBY &&
                (entry->link != LinkState::SUBSCRIBING ||
                 (now - entry->last_subscribe_req_ms >= kSubscribeMinRetryMs))) {
                entry->link = LinkState::SUBSCRIBING;
                entry->last_subscribe_req_ms = now;
                send_sub = true;
            }
            break;

        case LinkState::ONLINE:
            entry->last_heartbeat_ms = now;
            if (reported_state != DEOS_STATE_INIT && reported_state != global_state) {
                enforce_target = next_state_step(reported_state, global_state);
            }
            break;

        case LinkState::RECOVERING:
            /* Live subscribed heartbeat arrived inside 1000 ms recovery window -> self-recovered */
            entry->link = LinkState::ONLINE;
            entry->last_heartbeat_ms = now;
            entry->recovery_started_ms = 0;
            recovered = true;
            if (reported_state != DEOS_STATE_INIT && reported_state != global_state) {
                enforce_target = next_state_step(reported_state, global_state);
            }
            break;
        }
    }
    k_mutex_unlock(&lock_);

    if (escalate_fault) {
        LOG_ERR("!!! FAIL-SAFE ESCALATION !!! Critical node %s (0x%02X) reported FAULT -> FAULT",
                deos_node_name(msg->source), msg->source);
        app_->set_state(DEOS_STATE_FAULT);
        return;
    }

    if (recovered) {
        LOG_INF("[RECOVERY OK] Node %s (0x%02X) heartbeat resumed within grace window -> ONLINE",
                deos_node_name(msg->source), msg->source);
    }

    if (send_sub) {
        LOG_INF("Node %s (0x%02X) announced STANDBY -> opening HEARTBEAT subscription",
                deos_node_name(msg->source), msg->source);
        send_heartbeat_subscribe(msg->source);
    }

    if (enforce_target != DEOS_STATE_UNKNOWN) {
        LOG_WRN("Node %s (0x%02X) state mismatch (node=%s, global=%s) -> enforcing %s",
                deos_node_name(msg->source), msg->source,
                deos_state_name(reported_state), deos_state_name(global_state),
                deos_state_name(enforce_target));
        send_state_enforcement(msg->source, enforce_target);
    }
}

void NetworkMonitor::tick() {
    if (!app_) {
        return;
    }

    const int64_t now = k_uptime_get();
    const deos_state_t global_state = app_->get_state();

    TickAction actions[kCriticalNodeCount];
    size_t action_count = 0;

    k_mutex_lock(&lock_, K_FOREVER);
    for (size_t i = 0; i < kCriticalNodeCount; i++) {
        CriticalNodeEntry &entry = nodes_[i];

        switch (entry.link) {
        case LinkState::DISCOVERING:
            if (global_state == DEOS_STATE_STANDBY &&
                (now - entry.last_probe_ms >= kDiscoveryPollMs)) {
                entry.last_probe_ms = now;
                actions[action_count++] = {TickActionKind::SEND_GET_STATE, entry.node_id};
            }
            break;

        case LinkState::SUBSCRIBING:
            if (global_state == DEOS_STATE_STANDBY &&
                (now - entry.last_subscribe_req_ms >= kSubscribeAckTimeoutMs)) {
                entry.link = LinkState::DISCOVERING;
                entry.last_probe_ms = now;
                actions[action_count++] = {TickActionKind::SEND_GET_STATE, entry.node_id};
            }
            break;

        case LinkState::ONLINE:
            if (entry.last_heartbeat_ms != 0 &&
                (now - entry.last_heartbeat_ms > kWatchdogTimeoutMs)) {
                entry.link = LinkState::RECOVERING;
                entry.recovery_started_ms = now;
                entry.last_probe_ms = now;
                entry.last_subscribe_req_ms = 0;
                actions[action_count++] = {TickActionKind::START_RECOVERY_PROBE, entry.node_id};
            }
            break;

        case LinkState::RECOVERING:
            if (now - entry.recovery_started_ms >= kRecoveryWindowMs) {
                entry.link = LinkState::DISCOVERING;
                entry.reported_state = DEOS_STATE_UNKNOWN;
                entry.last_heartbeat_ms = 0;
                entry.recovery_started_ms = 0;
                entry.last_probe_ms = now;
                actions[action_count++] = {TickActionKind::RAISE_CRITICAL_TIMEOUT_FAULT, entry.node_id};
            } else if (now - entry.last_probe_ms >= kRecoveryProbeIntervalMs) {
                entry.last_probe_ms = now;
                actions[action_count++] = {TickActionKind::SEND_GET_STATE, entry.node_id};
            }
            break;
        }
    }
    k_mutex_unlock(&lock_);

    for (size_t i = 0; i < action_count; i++) {
        switch (actions[i].kind) {
        case TickActionKind::SEND_GET_STATE:
            send_get_state(actions[i].node_id);
            break;

        case TickActionKind::START_RECOVERY_PROBE:
            LOG_WRN("[WATCHDOG] Node %s (0x%02X) heartbeat lost (>%lld ms) -> 1000 ms self-recovery probe",
                    deos_node_name(actions[i].node_id), actions[i].node_id,
                    static_cast<long long>(kWatchdogTimeoutMs));
            send_get_state(actions[i].node_id);
            break;

        case TickActionKind::RAISE_CRITICAL_TIMEOUT_FAULT:
            LOG_ERR("!!! NETWORK WATCHDOG CRITICAL FAULT !!! Node %s (0x%02X) failed 1000 ms recovery -> FAULT",
                    deos_node_name(actions[i].node_id), actions[i].node_id);
            /*
             * Raises CRITICAL fault -> deos_core automatically transitions MAIN_STM32 to FAULT
             * (never SAFE) and emits PRIO_EMERGENCY GLOBAL_BROADCAST SET_STATE(FAULT).
             * Operator must CLEAR_FAULTS before returning to STANDBY.
             */
            deos_fault_raise(DEOS_FAULT_COMMUNICATION_TIMEOUT, DEOS_FAULT_SEVERITY_CRITICAL);
            break;

        case TickActionKind::NONE:
            break;
        }
    }
}

bool NetworkMonitor::are_all_critical_nodes_ready() const {
    const int64_t now = k_uptime_get();
    NodeStatus snapshot[kCriticalNodeCount];

    k_mutex_lock(&lock_, K_FOREVER);
    for (size_t i = 0; i < kCriticalNodeCount; i++) {
        snapshot[i] = NodeStatus{
            .node_id = nodes_[i].node_id,
            .link_state = nodes_[i].link,
            .reported_state = nodes_[i].reported_state,
            .last_heartbeat_ms = nodes_[i].last_heartbeat_ms,
        };
    }
    k_mutex_unlock(&lock_);

    bool all_ready = true;
    for (size_t i = 0; i < kCriticalNodeCount; i++) {
        const NodeStatus &s = snapshot[i];
        const bool hb_fresh = (s.last_heartbeat_ms != 0) &&
                              ((now - s.last_heartbeat_ms) <= kWatchdogTimeoutMs);
        const bool node_ready = (s.link_state == LinkState::ONLINE) &&
                                hb_fresh &&
                                (s.reported_state == DEOS_STATE_STANDBY);
        if (!node_ready) {
            LOG_WRN("Arming blocked by %s (0x%02X): link=%s, state=%s, hb_fresh=%d",
                    deos_node_name(s.node_id), s.node_id,
                    link_state_name(s.link_state),
                    deos_state_name(s.reported_state),
                    hb_fresh ? 1 : 0);
            all_ready = false;
        }
    }

    return all_ready;
}

bool NetworkMonitor::get_node_status(deos_node_id_t node_id, NodeStatus &out) const {
    k_mutex_lock(&lock_, K_FOREVER);
    const CriticalNodeEntry *entry = find_node_locked(node_id);
    if (!entry) {
        k_mutex_unlock(&lock_);
        return false;
    }
    out = NodeStatus{
        .node_id = entry->node_id,
        .link_state = entry->link,
        .reported_state = entry->reported_state,
        .last_heartbeat_ms = entry->last_heartbeat_ms,
    };
    k_mutex_unlock(&lock_);
    return true;
}
