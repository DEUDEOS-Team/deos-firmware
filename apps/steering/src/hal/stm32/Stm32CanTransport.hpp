#pragma once

#include <zephyr/drivers/can.h>
#include <zephyr/sys/atomic.h>

#include "../ICanTransport.hpp"

namespace steering::hal::stm32 {

/**
 * @brief STM32 Zephyr CAN-FD transport & Bus-Off monitor (DT_CHOSEN(zephyr_can_primary)).
 */
class Stm32CanTransport final : public ICanTransport {
public:
    Stm32CanTransport() = default;

    int init() override;
    int start() override;
    bool consume_bus_off_event() override;

private:
    struct StateCallbackContext {
        struct can_state_change_callback cb;
        atomic_t *bus_off_flag;
    };

    static void can_state_change_isr(const struct device *dev,
                                     struct can_state_change_callback *callback,
                                     enum can_state state,
                                     struct can_bus_err_cnt err_cnt);

    atomic_t bus_off_flag_{ATOMIC_INIT(0)};
    StateCallbackContext cb_ctx_{{}, nullptr};
};

} // namespace steering::hal::stm32
