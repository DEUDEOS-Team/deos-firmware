#pragma once

/**
 * @brief Minimal read-only E-STOP interlock status interface (ISP / DIP).
 *
 * Allows safety consumers such as CalibrationManager to query live E-STOP state
 * without coupling to GPIO hardware drivers or local vs. remote E-STOP topology.
 */
class IEstopStatus {
public:
    virtual ~IEstopStatus() = default;

    /**
     * @brief True when any local or remote physical E-STOP interlock is active or faulted.
     */
    virtual bool is_estop_active() const = 0;
};
