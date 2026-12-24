#pragma once

namespace steering::hal {

/**
 * @brief Hardware-agnostic CAN-FD transport & bus-off monitor interface (ISP / DIP).
 */
class ICanTransport {
public:
    virtual ~ICanTransport() = default;

    /**
     * @brief Verify board CAN peripheral readiness, initialize DEOS CAN transport,
     *        and attach the bus-state monitor callback.
     */
    virtual int init() = 0;

    /**
     * @brief Start DEOS CAN-FD RX/TX threads.
     */
    virtual int start() = 0;

    /**
     * @brief Check whether the CAN controller is currently in Bus-Off state.
     */
    virtual bool is_bus_off() const = 0;

    /**
     * @brief Attempt bounded manual Bus-Off recovery when enabled in Kconfig.
     */
    virtual void try_recover() = 0;
};

} // namespace steering::hal
