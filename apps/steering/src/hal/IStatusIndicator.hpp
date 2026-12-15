#pragma once

#include <stdint.h>
#include <deos/deos_icd.h>

namespace steering::hal {

/**
 * @brief Hardware-agnostic visual status indicator interface (ISP / DIP).
 */
class IStatusIndicator {
public:
    virtual ~IStatusIndicator() = default;

    virtual void init() = 0;
    virtual void update(deos_state_t current_state, bool hall_active, uint32_t ms_counter) = 0;
};

} // namespace steering::hal
