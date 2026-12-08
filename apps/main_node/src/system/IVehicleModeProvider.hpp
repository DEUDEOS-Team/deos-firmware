#pragma once

#include <deos/deos_icd.h>

/**
 * @brief Minimal read-only vehicle operating mode interface (ISP / DIP).
 *
 * Allows security policies (AccessPolicy), supervisors (AutonomyLinkMonitor /
 * NodeSupervisor), and state transition guards (MainApp) to query the active
 * ICD operating mode (DEOS_MODE_*) without coupling to ModeManager or protocol
 * handler internals.
 */
class IVehicleModeProvider {
public:
    virtual ~IVehicleModeProvider() = default;

    /**
     * @brief Return the current vehicle operating mode (thread-safe).
     */
    virtual deos_mode_t get_mode() const = 0;

    /**
     * @brief Convenience predicate: true iff operating mode is DEOS_MODE_AUTONOMOUS.
     */
    bool is_autonomous_mode() const {
        return get_mode() == DEOS_MODE_AUTONOMOUS;
    }
};
