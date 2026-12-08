#pragma once

#include "DalyProtocol.hpp"
#include <stddef.h>
#include <stdint.h>

/**
 * @brief Stateless parser for 8-byte Daly Classic CAN payload frames.
 */
class DalyParser {
public:
    static bool parse_pack_info(const uint8_t *data, size_t len, DalyProtocol::PackInfo &out);
    static bool parse_cell_extremes(const uint8_t *data, size_t len, DalyProtocol::CellExtremes &out);
    static bool parse_temp_extremes(const uint8_t *data, size_t len, DalyProtocol::TempExtremes &out);
    static bool parse_status_info1(const uint8_t *data, size_t len, DalyProtocol::StatusInfo1 &out);
    static bool parse_cell_frame(const uint8_t *data, size_t len, DalyProtocol::CellFrame &out);
    static bool parse_temp_frame(const uint8_t *data, size_t len, DalyProtocol::TempFrame &out);
    static bool parse_balancing_state(const uint8_t *data, size_t len, DalyProtocol::BalancingState &out);
    static bool parse_balancing_cells(const uint8_t *data, size_t len, DalyProtocol::BalancingCells &out);
    static bool parse_alarms(const uint8_t *data, size_t len, DalyProtocol::AlarmInfo &out);
};
