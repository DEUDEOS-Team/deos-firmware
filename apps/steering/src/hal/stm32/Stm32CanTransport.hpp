#pragma once

#include <stdint.h>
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
    bool is_bus_off() const override;
    void try_recover() override;

private:
    static void can_state_change_isr(const struct device *dev,
                                     enum can_state state,
                                     struct can_bus_err_cnt err_cnt,
                                     void *user_data);

    const struct device *can_dev_{nullptr};
#if defined(CONFIG_CAN_MANUAL_RECOVERY_MODE)
    static constexpr int64_t kRecoverCooldownMs = 1000;
    int64_t last_recover_ms_{0};
#endif
    atomic_t bus_off_flag_{ATOMIC_INIT(0)};
};

} // namespace steering::hal::stm32
