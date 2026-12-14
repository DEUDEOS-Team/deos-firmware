#include "EcuSession.hpp"

#include <deos/deos_state.h>

EcuSession::EcuSession(const AppConfig::EcuMonitoringProfile &profile,
                       bool is_estop_owner) {
    reset(profile, is_estop_owner);
}

void EcuSession::reset(const AppConfig::EcuMonitoringProfile &profile,
                       bool is_estop_owner) {
    profile_ = profile;
    is_estop_owner_ = is_estop_owner;
    link_ = LinkState::DISCOVERING;
    reported_state_ = DEOS_STATE_UNKNOWN;
    last_heartbeat_ms_ = 0;
    last_probe_ms_ = 0;
    last_subscribe_req_ms_ = 0;
    recovery_started_ms_ = 0;
}

void EcuSession::seed_boot_probe(int64_t now_ms, int64_t stagger_offset_ms) {
    last_probe_ms_ = now_ms - stagger_offset_ms;
}

const char *EcuSession::link_state_name(LinkState state) {
    switch (state) {
    case LinkState::DISCOVERING: return "DISCOVERING";
    case LinkState::SUBSCRIBING: return "SUBSCRIBING";
    case LinkState::SUBSCRIBED:  return "SUBSCRIBED";
    case LinkState::RECOVERING:  return "RECOVERING";
    default:                     return "UNKNOWN";
    }
}

bool EcuSession::is_heartbeat_fresh(int64_t now_ms) const {
    return (last_heartbeat_ms_ != 0) &&
           ((now_ms - last_heartbeat_ms_) <= profile_.watchdog_timeout_ms);
}

void EcuSession::transition_to_subscribed(int64_t now_ms) {
    link_ = LinkState::SUBSCRIBED;
    last_heartbeat_ms_ = now_ms;
    recovery_started_ms_ = 0;
}

void EcuSession::transition_to_recovering(int64_t now_ms) {
    link_ = LinkState::RECOVERING;
    recovery_started_ms_ = now_ms;
    last_probe_ms_ = now_ms;
    last_subscribe_req_ms_ = 0;
}

void EcuSession::transition_to_discovering(int64_t now_ms, bool clear_reported_state) {
    link_ = LinkState::DISCOVERING;
    last_probe_ms_ = now_ms;
    last_subscribe_req_ms_ = 0;
    recovery_started_ms_ = 0;
    if (clear_reported_state) {
        reported_state_ = DEOS_STATE_UNKNOWN;
        last_heartbeat_ms_ = 0;
    }
}

deos_state_t EcuSession::next_state_step(deos_state_t node_state, deos_state_t target_state) {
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

    /* Multi-hop valid alignment (e.g. recovered ECU rebooted to STANDBY while global is ACTIVE) */
    if (node_state == DEOS_STATE_STANDBY && target_state == DEOS_STATE_ACTIVE) {
        return DEOS_STATE_READY;
    }
    if ((node_state == DEOS_STATE_ACTIVE || node_state == DEOS_STATE_READY) &&
        target_state == DEOS_STATE_CALIBRATING) {
        return DEOS_STATE_STANDBY;
    }

    return DEOS_STATE_UNKNOWN;
}

EcuSession::EventDecision EcuSession::on_get_state_response(deos_state_t reported_state,
                                                            deos_state_t global_state,
                                                            int64_t now_ms) {
    EventDecision decision{};
    decision.reported_state = reported_state;
    reported_state_ = reported_state;

    if (reported_state == DEOS_STATE_FAULT && global_state != DEOS_STATE_FAULT) {
        decision.escalate_fault = true;
        return decision;
    }

    /* Remote physical E-STOP owner reporting SAFE always escalates main to SAFE */
    if (is_estop_owner_ && reported_state == DEOS_STATE_SAFE) {
        if (global_state != DEOS_STATE_SAFE && global_state != DEOS_STATE_FAULT) {
            decision.escalate_safe = true;
        }
        return decision;
    }

    switch (link_) {
    case LinkState::DISCOVERING:
    case LinkState::SUBSCRIBING:
        if (reported_state == DEOS_STATE_INIT) {
            /* ECU still initializing: do NOT subscribe and do NOT force STANDBY */
            link_ = LinkState::DISCOVERING;
            decision.waiting_in_init = true;
        } else if (reported_state == DEOS_STATE_STANDBY) {
            if (link_ != LinkState::SUBSCRIBING ||
                (now_ms - last_subscribe_req_ms_ >= kSubscribeMinRetryMs)) {
                link_ = LinkState::SUBSCRIBING;
                last_subscribe_req_ms_ = now_ms;
                decision.send_subscribe = true;
                decision.subscribe_interval_ms = profile_.heartbeat_interval_ms;
            }
        } else if (global_state == DEOS_STATE_STANDBY) {
            /* ECU is running out-of-sync (e.g. Main rebooted); align back to STANDBY first */
            decision.enforce_state = next_state_step(reported_state, DEOS_STATE_STANDBY);
        }
        break;

    case LinkState::RECOVERING:
        /* Self-recovery: healthy response inside recovery window -> re-open subscription */
        if (reported_state != DEOS_STATE_INIT && reported_state != DEOS_STATE_FAULT) {
            if (now_ms - last_subscribe_req_ms_ >= kSubscribeMinRetryMs) {
                last_subscribe_req_ms_ = now_ms;
                decision.send_subscribe = true;
                decision.subscribe_interval_ms = profile_.heartbeat_interval_ms;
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

EcuSession::EventDecision EcuSession::on_subscribe_response(deos_result_t result,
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
            if (is_estop_owner_ && reported_state_ == DEOS_STATE_SAFE) {
                if (global_state != DEOS_STATE_FAULT) {
                    decision.escalate_safe = true;
                }
            } else {
                decision.enforce_state = next_state_step(reported_state_, global_state);
            }
        }
    } else {
        decision.subscribe_rejected = true;
        if (link_ == LinkState::SUBSCRIBING) {
            transition_to_discovering(now_ms, false);
        }
    }

    return decision;
}

EcuSession::EventDecision EcuSession::on_heartbeat(deos_state_t reported_state,
                                                   deos_state_t global_state,
                                                   int64_t now_ms) {
    EventDecision decision{};
    decision.reported_state = reported_state;
    reported_state_ = reported_state;

    /* FAULT escalates globally from any ECU; SAFE escalates ONLY from a configured E-STOP owner */
    if (reported_state == DEOS_STATE_FAULT && global_state != DEOS_STATE_FAULT) {
        decision.escalate_fault = true;
        return decision;
    }

    if (is_estop_owner_ && reported_state == DEOS_STATE_SAFE) {
        if (link_ == LinkState::SUBSCRIBED) {
            last_heartbeat_ms_ = now_ms;
        } else if (link_ == LinkState::RECOVERING) {
            transition_to_subscribed(now_ms);
            decision.recovered = true;
        }
        if (global_state != DEOS_STATE_SAFE && global_state != DEOS_STATE_FAULT) {
            decision.escalate_safe = true;
        }
        return decision;
    }

    switch (link_) {
    case LinkState::DISCOVERING:
    case LinkState::SUBSCRIBING:
        /*
         * Standalone HEARTBEAT never marks SUBSCRIBED (explicit SUBSCRIBE ACK required).
         * If the ECU self-announces STANDBY, immediately request SUBSCRIBE(HEARTBEAT).
         */
        if (reported_state == DEOS_STATE_STANDBY &&
            (link_ != LinkState::SUBSCRIBING ||
             (now_ms - last_subscribe_req_ms_ >= kSubscribeMinRetryMs))) {
            link_ = LinkState::SUBSCRIBING;
            last_subscribe_req_ms_ = now_ms;
            decision.send_subscribe = true;
            decision.subscribe_interval_ms = profile_.heartbeat_interval_ms;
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
        /* Live heartbeat arrived within recovery window -> self-recovered */
        transition_to_subscribed(now_ms);
        decision.recovered = true;
        if (reported_state != DEOS_STATE_INIT && reported_state != global_state) {
            decision.enforce_state = next_state_step(reported_state, global_state);
        }
        break;
    }

    return decision;
}

EcuSession::TickAction EcuSession::tick(deos_state_t global_state, int64_t now_ms) {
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
            (now_ms - last_heartbeat_ms_ > profile_.watchdog_timeout_ms)) {
            transition_to_recovering(now_ms);
            return TickAction::START_RECOVERY_PROBE;
        }
        return TickAction::NONE;

    case LinkState::RECOVERING:
        if (now_ms - recovery_started_ms_ >= profile_.recovery_window_ms) {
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

bool EcuSession::is_ready_for_arming(int64_t now_ms) const {
    return (link_ == LinkState::SUBSCRIBED) &&
           is_heartbeat_fresh(now_ms) &&
           (reported_state_ == DEOS_STATE_STANDBY);
}

EcuSession::Snapshot EcuSession::snapshot(int64_t now_ms) const {
    return Snapshot{
        .node_id = profile_.node_id,
        .link_state = link_,
        .reported_state = reported_state_,
        .last_heartbeat_ms = last_heartbeat_ms_,
        .heartbeat_fresh = is_heartbeat_fresh(now_ms),
    };
}
