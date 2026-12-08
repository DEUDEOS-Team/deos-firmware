#pragma once

#include "../AppConfig.hpp"
#include "../system/IVehicleModeProvider.hpp"

#include <deos/deos_icd.h>
#include <zephyr/kernel.h>
#include <stdint.h>

/**
 * @brief Mode-driven Raspberry Pi (DEOS_NODE_ROS_BRIDGE) link liveness monitor
 *        and autonomy watchdog.
 *
 * Design principles:
 *   1. Content-agnostic liveness: liveness is refreshed whenever ANY wire-valid,
 *      anti-spoofing-verified DEOS message or HEARTBEAT arrives from
 *      DEOS_NODE_ROS_BRIDGE. Message service/command/payload is NEVER inspected
 *      to guess whether autonomy is "active".
 *   2. Mode-driven watchdog authority: watchdog enforcement is controlled
 *      strictly by the explicit ICD operating mode (IVehicleModeProvider) and
 *      vehicle state:
 *        - Non-AUTONOMOUS modes (MANUAL, NORMAL, SERVICE, TEST): passive
 *          liveness tracking only; watchdog never fires.
 *        - AUTONOMOUS mode:
 *            * STANDBY -> READY arming gate queries is_link_alive().
 *            * READY: enforces kAutonomyReadyTimeoutMs (1500 ms).
 *            * ACTIVE: enforces kAutonomyActiveTimeoutMs (500 ms) with a clean
 *              entry grace window on READY -> ACTIVE so nominal 1 Hz heartbeats
 *              do not false-trip on the exact transition millisecond.
 */
class AutonomyLinkMonitor {
public:
    struct TimeoutEvent {
        bool timed_out = false;
        int64_t applied_timeout_ms = 0;
        deos_state_t state = DEOS_STATE_UNKNOWN;
    };

    AutonomyLinkMonitor();
    AutonomyLinkMonitor(const AutonomyLinkMonitor &) = delete;
    AutonomyLinkMonitor &operator=(const AutonomyLinkMonitor &) = delete;

    void set_mode_provider(const IVehicleModeProvider *mode_provider);

    /**
     * @brief Record a verified liveness timestamp for DEOS_NODE_ROS_BRIDGE.
     * Caller guarantees wire format validity and anti-spoofing (Layer 1).
     */
    void record_liveness(int64_t now_ms);

    /**
     * @brief True when a verified message or heartbeat arrived within timeout_ms.
     */
    bool is_link_alive(int64_t now_ms,
                       int64_t timeout_ms = AppConfig::kAutonomyReadyTimeoutMs) const;

    /**
     * @brief Evaluate autonomy watchdog against current vehicle mode and state.
     * Pure state evaluation — caller raises DEOS_FAULT_AUTONOMY_TIMEOUT outside
     * any monitor lock if timed_out is true.
     */
    TimeoutEvent tick(deos_state_t global_state, int64_t now_ms);

private:
    mutable struct k_mutex lock_{};
    const IVehicleModeProvider *mode_provider_ = nullptr;

    bool has_received_ = false;
    int64_t last_rx_ms_ = 0;

    deos_state_t last_observed_state_ = DEOS_STATE_UNKNOWN;
    int64_t active_entered_ms_ = 0;
    bool fault_fired_for_session_ = false;
};
