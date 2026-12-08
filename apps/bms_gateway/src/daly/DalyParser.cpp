#include "DalyParser.hpp"

namespace {

inline constexpr size_t kDalyPayloadLen = 8U;
inline constexpr uint8_t kMaxDalyFrameIndex = 16U;

inline uint16_t get_be16(const uint8_t *data) {
    return static_cast<uint16_t>((static_cast<uint16_t>(data[0]) << 8) |
                                 static_cast<uint16_t>(data[1]));
}

inline int16_t raw_temp_to_deci_c(uint8_t raw_byte) {
    return static_cast<int16_t>((static_cast<int16_t>(raw_byte) - DalyProtocol::kTempOffsetDegC) * 10);
}

} // namespace

bool DalyParser::parse_pack_info(const uint8_t *data, size_t len, DalyProtocol::PackInfo &out) {
    if (!data || len < kDalyPayloadLen) {
        return false;
    }
    out.voltage_dV = get_be16(&data[0]);
    out.current_dA = static_cast<int32_t>(get_be16(&data[4])) - DalyProtocol::kCurrentOffsetDeciA;
    out.soc_dPct = get_be16(&data[6]);
    return true;
}

bool DalyParser::parse_cell_extremes(const uint8_t *data, size_t len, DalyProtocol::CellExtremes &out) {
    if (!data || len < kDalyPayloadLen) {
        return false;
    }
    out.max_cell_mv = get_be16(&data[0]);
    out.max_cell_index = data[2];
    out.min_cell_mv = get_be16(&data[3]);
    out.min_cell_index = data[5];
    return true;
}

bool DalyParser::parse_temp_extremes(const uint8_t *data, size_t len, DalyProtocol::TempExtremes &out) {
    if (!data || len < kDalyPayloadLen) {
        return false;
    }
    out.max_temp_deci_c = raw_temp_to_deci_c(data[0]);
    out.max_sensor_index = data[1];
    out.min_temp_deci_c = raw_temp_to_deci_c(data[2]);
    out.min_sensor_index = data[3];
    return true;
}

bool DalyParser::parse_status_info1(const uint8_t *data, size_t len, DalyProtocol::StatusInfo1 &out) {
    if (!data || len < kDalyPayloadLen) {
        return false;
    }
    out.cell_count = data[0];
    out.temp_sensor_count = data[1];
    return true;
}

bool DalyParser::parse_cell_frame(const uint8_t *data, size_t len, DalyProtocol::CellFrame &out) {
    if (!data || len < kDalyPayloadLen) {
        return false;
    }
    /* Frame index is strictly 1-based; 0x00 or >16 indicates malformed frame */
    if (data[0] == 0U || data[0] > kMaxDalyFrameIndex) {
        return false;
    }
    out.frame_index = data[0];
    out.cell_v_mV[0] = get_be16(&data[1]);
    out.cell_v_mV[1] = get_be16(&data[3]);
    out.cell_v_mV[2] = get_be16(&data[5]);
    return true;
}

bool DalyParser::parse_temp_frame(const uint8_t *data, size_t len, DalyProtocol::TempFrame &out) {
    if (!data || len < kDalyPayloadLen) {
        return false;
    }
    if (data[0] == 0U || data[0] > kMaxDalyFrameIndex) {
        return false;
    }
    out.frame_index = data[0];
    for (uint8_t i = 0U; i < DalyProtocol::kTempsPerFrame; i++) {
        out.temps_deci_c[i] = raw_temp_to_deci_c(data[1U + i]);
    }
    return true;
}

bool DalyParser::parse_balancing_state(const uint8_t *data, size_t len, DalyProtocol::BalancingState &out) {
    if (!data || len < kDalyPayloadLen) {
        return false;
    }
    out.state = static_cast<uint8_t>(get_be16(&data[0]) & 0xFFU);
    return true;
}

bool DalyParser::parse_balancing_cells(const uint8_t *data, size_t len, DalyProtocol::BalancingCells &out) {
    if (!data || len < kDalyPayloadLen) {
        return false;
    }
    const uint16_t reg_4f = get_be16(&data[0]);
    const uint16_t reg_50 = get_be16(&data[2]);
    out.cell_mask = static_cast<uint32_t>(reg_4f) |
                    (static_cast<uint32_t>(reg_50 & 0x000FU) << 16);
    return true;
}

bool DalyParser::parse_alarms(const uint8_t *data, size_t len, DalyProtocol::AlarmInfo &out) {
    if (!data || len < kDalyPayloadLen) {
        return false;
    }

    /* Byte 0: Voltage & Temperature protection flags */
    out.pack_overvoltage  = ((data[0] & ((1U << 0) | (1U << 2))) != 0U);
    out.pack_undervoltage = ((data[0] & ((1U << 1) | (1U << 3))) != 0U);
    out.overtemperature   = ((data[0] & ((1U << 4) | (1U << 6))) != 0U);
    out.undertemperature  = ((data[0] & ((1U << 5) | (1U << 7))) != 0U);

    /* Byte 1: Current & IC/short-circuit protection flags */
    out.charge_overcurrent    = ((data[1] & (1U << 0)) != 0U);
    out.discharge_overcurrent = ((data[1] & (1U << 1)) != 0U);
    out.bms_internal_fault    = ((data[1] & ((1U << 2) | (1U << 3))) != 0U);

    /* Byte 2: Cell voltage difference (imbalance) level 1 / level 2 */
    out.cell_imbalance = ((data[2] & ((1U << 0) | (1U << 1))) != 0U);

    return true;
}
