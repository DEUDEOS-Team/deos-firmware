#pragma once

#include <deos/deos_icd.h>
#include <stdint.h>

/**
 * @brief Non-blocking onboard status LED indicator for BMS Gateway state & link health.
 */
class StatusLeds {
public:
    StatusLeds() = default;

    StatusLeds(const StatusLeds &) = delete;
    StatusLeds &operator=(const StatusLeds &) = delete;

    void init();
    void update(deos_state_t gateway_state, bool main_online, bool aux_online, uint32_t uptime_ms);

private:
    bool last_g_ = false;
    bool last_y_ = false;
    bool last_r_ = false;
    bool initialized_ = false;
};
