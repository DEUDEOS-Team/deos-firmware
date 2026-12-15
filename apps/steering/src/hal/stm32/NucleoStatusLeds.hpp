#pragma once

#include "../IStatusIndicator.hpp"

namespace steering::hal::stm32 {

/**
 * @brief NUCLEO-H563ZI onboard tri-color LED status indicator (led0/led1/led2).
 */
class NucleoStatusLeds final : public IStatusIndicator {
public:
    NucleoStatusLeds() = default;

    void init() override;
    void update(deos_state_t current_state, bool hall_active, uint32_t ms_counter) override;
};

} // namespace steering::hal::stm32
