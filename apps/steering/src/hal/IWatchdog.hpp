#pragma once

namespace steering::hal {

/**
 * @brief Hardware-agnostic independent watchdog & reset-cause interface (ISP / DIP).
 */
class IWatchdog {
public:
    virtual ~IWatchdog() = default;

    /**
     * @brief Probe reset cause and verify watchdog peripheral readiness.
     * @return 0 on success, negative errno if watchdog hardware is missing/unready.
     */
    virtual int init() = 0;

    /**
     * @brief True if the previous MCU reset was caused by a hardware watchdog timeout.
     */
    virtual bool was_reset_by_watchdog() const = 0;

    /**
     * @brief Arm and start the hardware watchdog timer.
     * @return 0 on success, negative errno on failure.
     */
    virtual int start() = 0;

    /**
     * @brief Feed (kick) the hardware watchdog from the real-time control loop.
     */
    virtual void feed() = 0;

    /**
     * @brief True once the hardware watchdog channel is installed and running.
     */
    virtual bool is_active() const = 0;
};

} // namespace steering::hal
