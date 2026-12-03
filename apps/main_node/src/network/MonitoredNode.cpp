#include "MonitoredNode.hpp"

#include <deos/deos_state.h>

MonitoredNode::MonitoredNode(deos_node_id_t node_id) {
    reset(node_id);
}

void MonitoredNode::reset(deos_node_id_t node_id) {
    node_id_ = node_id;
    link_ = LinkState::DISCOVERING;
    reported_state_ = DEOS_STATE_UNKNOWN;
    last_heartbeat_ms_ = 0;
    last_probe_ms_ = 0;
    last_subscribe_req_ms_ = 0;
    recovery_started_ms_ = 0;
}

void MonitoredNode::seed_boot_probe(int64_t now_ms, int64_t stagger_offset_ms) {
    last_probe_ms_ = now_ms - stagger_offset_ms;
}

const char *MonitoredNode::link_state_name(LinkState state) {
    switch (state) {
    case LinkState::DISCOVERING: return "DISCOVERING";
    case LinkState::SUBSCRIBING: return "SUBSCRIBING";
    case LinkState::SUBSCRIBED:  return "SUBSCRIBED";
    case LinkState::RECOVERING:  return "RECOVERING";
    default:                     return "UNKNOWN";
    }
}

bool MonitoredNode::is_heartbeat_fresh(int64_t now_ms) const {
    return (last_heartbeat_ms_ != 0) &&
           ((now_ms - last_heartbeat_ms_) <= kWatchdogTimeoutMs);
}

void MonitoredNode::transition_to_subscribed(int64_t now_ms) {
    link_ = LinkState::SUBSCRIBED;
    last_heartbeat_ms_ = now_ms;
    recovery_started_ms_ = 0;
}

void MonitoredNode::transition_to_recovering(int64_t now_ms) {
    link_ = LinkState::RECOVERING;
    recovery_started_ms_ = now_ms;
    last_probe_ms_ = now_ms;
    last_subscribe_req_ms_ = 0;
}

void MonitoredNode::transition_to_discovering(int64_t now_ms, bool clear_reported_state) {
    link_ = LinkState::DISCOVERING;
    last_probe_ms_ = now_ms;
    last_subscribe_req_ms_ = 0;
    recovery_started_ms_ = 0;
    if (clear_reported_state) {
        reported_state_ = DEOS_STATE_UNKNOWN;
        last_heartbeat_ms_ = 0;
    }
}

deos_state_t MonitoredNode::next_state_step(deos_state_t node_state, deos_state_t target_state) {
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

    /* Multi-hop valid alignment (e.g. recovered node rebooted to STANDBY while global is ACTIVE) */
    if (node_state == DEOS_STATE_STANDBY && target_state == DEOS_STATE_ACTIVE) {
        return DEOS_STATE_READY;
    }
    if ((node_state == DEOS_STATE_ACTIVE || node_state == DEOS_STATE_READY) &&
        target_state == DEOS_STATE_CALIBRATING) {
        return DEOS_STATE_STANDBY;
    }

    return DEOS_STATE_UNKNOWN;
}

MonitoredNode::EventDecision MonitoredNode::on_get_state_response(deos_state_t reported_state,
                                                                  deos_state_t global_state,
                                                                  int64_t now_ms) {
    EventDecision decision{};
    decision.reported_state = reported_state;
    reported_state_ = reported_state;

    if (reported_state == DEOS_STATE_FAULT && global_state != DEOS_STATE_FAULT) {
        decision.escalate_fault = true;
        return decision;
    }

    switch (link_) {
    case LinkState::DISCOVERING:
    case LinkState::SUBSCRIBING:
        if (reported_state == DEOS_STATE_INIT) {
            /* Node still initializing: do NOT subscribe and do NOT force STANDBY */
            link_ = LinkState::DISCOVERING;
            decision.waiting_in_init = true;
        } else if (reported_state == DEOS_STATE_STANDBY) {
            if (link_ != LinkState::SUBSCRIBING ||
                (now_ms - last_subscribe_req_ms_ >= kSubscribeMinRetryMs)) {
                link_ = LinkState::SUBSCRIBING;
                last_subscribe_req_ms_ = now_ms;
                decision.send_subscribe = true;
            }
        } else if (global_state == DEOS_STATE_STANDBY) {
            /* Node is running out-of-sync (e.g. Main rebooted); align back to STANDBY first */
            decision.enforce_state = next_state_step(reported_state, DEOS_STATE_STANDBY);
        }
        break;

    case LinkState::RECOVERING:
        /* Self-recovery: healthy response inside 1000 ms grace window -> re-open subscription */
        if (reported_state != DEOS_STATE_INIT && reported_state != DEOS_STATE_FAULT) {
            if (now_ms - last_subscribe_req_ms_ >= kSubscribeMinRetryMs) {
                last_subscribe_req_ms_ = now_ms;
                decision.send_subscribe = true;
            }
        }
        break;

    case LinkState::SUBSCRIBED:
        if (reported_state != DEOS_STATE_INIT && reported_state != global_state) {
            decision.enforce_state = next_state_step(reported_state, global_state);
        }
        break;
    }

    return decision;
}

MonitoredNode::EventDecision MonitoredNode::on_subscribe_response(deos_result_t result,
                                                                  deos_state_t global_state,
                                                                  int64_t now_ms) {
    EventDecision decision{};
    decision.reported_state = reported_state_;

    if (result == DEOS_RESULT_SUCCESS) {
        decision.recovered = (link_ == LinkState::RECOVERING);
        decision.subscribe_accepted = true;
        transition_to_subscribed(now_ms);

        if (reported_state_ != DEOS_STATE_INIT &&
            reported_state_ != DEOS_STATE_UNKNOWN &&
            reported_state_ != global_state) {
            decision.enforce_state = next_state_step(reported_state_, global_state);
        }
    } else {
        decision.subscribe_rejected = true;
        if (link_ == LinkState::SUBSCRIBING) {
            transition_to_discovering(now_ms, false);
        }
    }

    return decision;
}

MonitoredNode::EventDecision MonitoredNode::on_heartbeat(deos_state_t reported_state,
                                                         deos_state_t global_state,
                                                         int64_t now_ms) {
    EventDecision decision{};
    decision.reported_state = reported_state;
    reported_state_ = reported_state;

    /* Only FAULT triggers fail-safe escalation; SAFE is strictly operator/E-STOP only */
    if (reported_state == DEOS_STATE_FAULT && global_state != DEOS_STATE_FAULT) {
        decision.escalate_fault = true;
        return decision;
    }

    switch (link_) {
    case LinkState::DISCOVERING:
    case LinkState::SUBSCRIBING:
        /*
         * Standalone HEARTBEAT never marks SUBSCRIBED (explicit SUBSCRIBE ACK required).
         * If the node self-announces STANDBY, immediately request SUBSCRIBE(HEARTBEAT).
         */
        if (reported_state == DEOS_STATE_STANDBY &&
            (link_ != LinkState::SUBSCRIBING ||
             (now_ms - last_subscribe_req_ms_ >= kSubscribeMinRetryMs))) {
            link_ = LinkState::SUBSCRIBING;
            last_subscribe_req_ms_ = now_ms;
            decision.send_subscribe = true;
            decision.announced_standby = true;
        }
        break;

    case LinkState::SUBSCRIBED:
        last_heartbeat_ms_ = now_ms;
        if (reported_state != DEOS_STATE_INIT && reported_state != global_state) {
            decision.enforce_state = next_state_step(reported_state, global_state);
        }
        break;

    case LinkState::RECOVERING:
        /* Live heartbeat arrived within 1000 ms recovery window -> self-recovered */
        transition_to_subscribed(now_ms);
        decision.recovered = true;
        if (reported_state != DEOS_STATE_INIT && reported_state != global_state) {
            decision.enforce_state = next_state_step(reported_state, global_state);
        }
        break;
    }

    return decision;
}

MonitoredNode::TickAction MonitoredNode::tick(deos_state_t global_state, int64_t now_ms) {
    switch (link_) {
    case LinkState::DISCOVERING:
        if (global_state == DEOS_STATE_STANDBY &&
            (now_ms - last_probe_ms_ >= kDiscoveryPollMs)) {
            last_probe_ms_ = now_ms;
            return TickAction::SEND_GET_STATE;
        }
        return TickAction::NONE;

    case LinkState::SUBSCRIBING:
        if (global_state == DEOS_STATE_STANDBY &&
            (now_ms - last_subscribe_req_ms_ >= kSubscribeAckTimeoutMs)) {
            transition_to_discovering(now_ms, false);
            return TickAction::SEND_GET_STATE;
        }
        return TickAction::NONE;

    case LinkState::SUBSCRIBED:
        if (last_heartbeat_ms_ != 0 &&
            (now_ms - last_heartbeat_ms_ > kWatchdogTimeoutMs)) {
            transition_to_recovering(now_ms);
            return TickAction::START_RECOVERY_PROBE;
        }
        return TickAction::NONE;

    case LinkState::RECOVERING:
        if (now_ms - recovery_started_ms_ >= kRecoveryWindowMs) {
            transition_to_discovering(now_ms, true);
            return TickAction::RAISE_CRITICAL_TIMEOUT_FAULT;
        }
        if (now_ms - last_probe_ms_ >= kRecoveryProbeIntervalMs) {
            last_probe_ms_ = now_ms;
            return TickAction::SEND_GET_STATE;
        }
        return TickAction::NONE;
    }

    return TickAction::NONE;
}

bool MonitoredNode::is_ready_for_arming(int64_t now_ms) const {
    return (link_ == LinkState::SUBSCRIBED) &&
           is_heartbeat_fresh(now_ms) &&
           (reported_state_ == DEOS_STATE_STANDBY);
}

MonitoredNode::Snapshot MonitoredNode::snapshot(int64_t now_ms) const {
    return Snapshot{
        .node_id = node_id_,
        .link_state = link_,
        .reported_state = reported_state_,
        .last_heartbeat_ms = last_heartbeat_ms_,
        .heartbeat_fresh = is_heartbeat_fresh(now_ms),
    };
}
