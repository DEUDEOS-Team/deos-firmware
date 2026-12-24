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
    static void can_state_change_isr(const struct device *dev,
                                     enum can_state state,
                                     struct can_bus_err_cnt err_cnt,
                                     void *user_data);

    atomic_t bus_off_flag_{ATOMIC_INIT(0)};
};

} // namespace steering::hal::stm32
