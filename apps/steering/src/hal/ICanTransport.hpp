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
     * @brief Atomically consume a latched CAN Bus-Off event detected in ISR context.
     * @return true once per Bus-Off transition.
     */
    virtual bool consume_bus_off_event() = 0;
};

} // namespace steering::hal
