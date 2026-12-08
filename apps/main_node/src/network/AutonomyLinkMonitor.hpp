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
 *   2. Mode-driven supervision authority (IVehicleModeProvider + deos_state):
 *        - AUTONOMOUS mode:
 *            * STANDBY -> READY checks vehicle hardware only (operator may arm
 *              and wait for RPi to launch ROS 2).
 *            * READY -> ACTIVE gate queries is_link_alive().
 *            * ACTIVE: enforces kAutonomyActiveTimeoutMs (500 ms) -> CRITICAL
 *              fault (DEOS_FAULT_AUTONOMY_TIMEOUT -> FAULT).
 *        - MANUAL mode (outside INIT/SAFE/FAULT):
 *            * Missing RPi liveness (> kAutonomyReadyTimeoutMs) raises a
 *              non-critical ERROR fault (DEOS_FAULT_AUTONOMY_TIMEOUT) once per
 *              loss event without interrupting manual driving, and marks it
 *              INACTIVE automatically when RPi returns.
 *        - NORMAL / SERVICE / TEST modes: passive liveness tracking only.
 */
class AutonomyLinkMonitor {
public:
    enum class TickAction : uint8_t {
        NONE = 0,
        RAISE_CRITICAL_TIMEOUT,
        RAISE_MANUAL_ERROR,
        CLEAR_MANUAL_ERROR,
    };

    struct TickEvent {
        TickAction action = TickAction::NONE;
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
     * @brief Evaluate autonomy supervision against current vehicle mode and state.
     * Pure state evaluation — caller raises/clears DEOS_FAULT_AUTONOMY_TIMEOUT
     * outside any monitor lock based on TickEvent::action.
     */
    TickEvent tick(deos_state_t global_state, int64_t now_ms);

private:
    mutable struct k_mutex lock_{};
    const IVehicleModeProvider *mode_provider_ = nullptr;

    bool has_received_ = false;
    int64_t last_rx_ms_ = 0;

    deos_state_t last_observed_state_ = DEOS_STATE_UNKNOWN;
    int64_t active_entered_ms_ = 0;
    bool critical_fault_fired_ = false;
    bool manual_error_active_ = false;
};
