#include "AutonomyLinkMonitor.hpp"

AutonomyLinkMonitor::AutonomyLinkMonitor() {
    k_mutex_init(&lock_);
}

void AutonomyLinkMonitor::set_mode_provider(const IVehicleModeProvider *mode_provider) {
    k_mutex_lock(&lock_, K_FOREVER);
    mode_provider_ = mode_provider;
    k_mutex_unlock(&lock_);
}

void AutonomyLinkMonitor::record_liveness(int64_t now_ms) {
    k_mutex_lock(&lock_, K_FOREVER);
    has_received_ = true;
    last_rx_ms_ = now_ms;
    fault_fired_for_session_ = false;
    k_mutex_unlock(&lock_);
}

bool AutonomyLinkMonitor::is_link_alive(int64_t now_ms, int64_t timeout_ms) const {
    k_mutex_lock(&lock_, K_FOREVER);
    const bool alive = has_received_ && ((now_ms - last_rx_ms_) <= timeout_ms);
    k_mutex_unlock(&lock_);
    return alive;
}

AutonomyLinkMonitor::TimeoutEvent AutonomyLinkMonitor::tick(deos_state_t global_state,
                                                            int64_t now_ms) {
    TimeoutEvent event{};

    k_mutex_lock(&lock_, K_FOREVER);

    const bool autonomous = (mode_provider_ != nullptr) && mode_provider_->is_autonomous_mode();
    const bool armed_or_active =
        (global_state == DEOS_STATE_READY || global_state == DEOS_STATE_ACTIVE);

    if (!autonomous || !armed_or_active) {
        last_observed_state_ = global_state;
        active_entered_ms_ = 0;
        fault_fired_for_session_ = false;
        k_mutex_unlock(&lock_);
        return event;
    }

    if (global_state == DEOS_STATE_ACTIVE && last_observed_state_ != DEOS_STATE_ACTIVE) {
        active_entered_ms_ = now_ms;
    }
    last_observed_state_ = global_state;

    if (fault_fired_for_session_) {
        k_mutex_unlock(&lock_);
        return event;
    }

    const int64_t timeout_ms = (global_state == DEOS_STATE_ACTIVE)
                                   ? AppConfig::kAutonomyActiveTimeoutMs
                                   : AppConfig::kAutonomyReadyTimeoutMs;

    bool expired = false;
    if (!has_received_) {
        expired = true;
    } else if (global_state == DEOS_STATE_ACTIVE) {
        const bool ready_stale = (now_ms - last_rx_ms_) > AppConfig::kAutonomyReadyTimeoutMs;
        const bool active_stale = ((now_ms - last_rx_ms_) > timeout_ms) &&
                                  ((now_ms - active_entered_ms_) > timeout_ms);
        expired = ready_stale || active_stale;
    } else {
        expired = (now_ms - last_rx_ms_) > timeout_ms;
    }

    if (expired) {
        fault_fired_for_session_ = true;
        event.timed_out = true;
        event.applied_timeout_ms = timeout_ms;
        event.state = global_state;
    }

    k_mutex_unlock(&lock_);
    return event;
}
