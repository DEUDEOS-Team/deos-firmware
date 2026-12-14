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
    critical_fault_fired_ = false;
    k_mutex_unlock(&lock_);
}

bool AutonomyLinkMonitor::is_link_alive(int64_t now_ms, int64_t timeout_ms) const {
    k_mutex_lock(&lock_, K_FOREVER);
    const bool alive = has_received_ && ((now_ms - last_rx_ms_) <= timeout_ms);
    k_mutex_unlock(&lock_);
    return alive;
}

AutonomyLinkMonitor::TickEvent AutonomyLinkMonitor::tick(deos_state_t global_state,
                                                         int64_t now_ms) {
    TickEvent event{};

    k_mutex_lock(&lock_, K_FOREVER);

    const deos_mode_t mode =
        mode_provider_ ? mode_provider_->get_mode() : AppConfig::kDefaultVehicleMode;
    const bool alive_ready_window =
        has_received_ && ((now_ms - last_rx_ms_) <= AppConfig::kAutonomyReadyTimeoutMs);

    /* Case 1: AUTONOMOUS + ACTIVE -> strict 500 ms CRITICAL watchdog */
    if (mode == DEOS_MODE_AUTONOMOUS && global_state == DEOS_STATE_ACTIVE) {
        if (last_observed_state_ != DEOS_STATE_ACTIVE) {
            active_entered_ms_ = now_ms;
        }
        last_observed_state_ = global_state;

        if (!critical_fault_fired_) {
            const int64_t timeout_ms = AppConfig::kAutonomyActiveTimeoutMs;
            const bool ready_stale = !alive_ready_window;
            const bool active_stale =
                !has_received_ ||
                (((now_ms - last_rx_ms_) > timeout_ms) &&
                 ((now_ms - active_entered_ms_) > timeout_ms));

            if (ready_stale || active_stale) {
                critical_fault_fired_ = true;
                manual_error_active_ = false;
                event.action = TickAction::RAISE_CRITICAL_TIMEOUT;
                event.applied_timeout_ms = timeout_ms;
                event.state = global_state;
                k_mutex_unlock(&lock_);
                return event;
            }
        }

        if (manual_error_active_ && alive_ready_window) {
            manual_error_active_ = false;
            event.action = TickAction::CLEAR_MANUAL_ERROR;
            event.applied_timeout_ms = AppConfig::kAutonomyReadyTimeoutMs;
            event.state = global_state;
        }

        k_mutex_unlock(&lock_);
        return event;
    }

    /* Outside AUTONOMOUS + ACTIVE: reset ACTIVE watchdog epoch */
    last_observed_state_ = global_state;
    active_entered_ms_ = 0;
    critical_fault_fired_ = false;

    const bool emergency_or_boot = (global_state == DEOS_STATE_INIT ||
                                    global_state == DEOS_STATE_SAFE ||
                                    global_state == DEOS_STATE_FAULT);
    if (emergency_or_boot) {
        k_mutex_unlock(&lock_);
        return event;
    }

    /* Case 2: MANUAL mode -> non-critical ERROR when RPi link is absent */
    if (mode == DEOS_MODE_MANUAL) {
        const bool boot_grace_elapsed = (now_ms >= AppConfig::kAutonomyReadyTimeoutMs);
        if (!alive_ready_window && boot_grace_elapsed && !manual_error_active_) {
            manual_error_active_ = true;
            event.action = TickAction::RAISE_MANUAL_ERROR;
            event.applied_timeout_ms = AppConfig::kAutonomyReadyTimeoutMs;
            event.state = global_state;
        } else if (alive_ready_window && manual_error_active_) {
            manual_error_active_ = false;
            event.action = TickAction::CLEAR_MANUAL_ERROR;
            event.applied_timeout_ms = AppConfig::kAutonomyReadyTimeoutMs;
            event.state = global_state;
        }

        k_mutex_unlock(&lock_);
        return event;
    }

    /* Case 3: Other passive modes/states (e.g. AUTONOMOUS STANDBY/READY, TEST, SERVICE, NORMAL) */
    if (manual_error_active_ && alive_ready_window) {
        manual_error_active_ = false;
        event.action = TickAction::CLEAR_MANUAL_ERROR;
        event.applied_timeout_ms = AppConfig::kAutonomyReadyTimeoutMs;
        event.state = global_state;
    }

    k_mutex_unlock(&lock_);
    return event;
}
