#include "daly_parser.h"

namespace {

constexpr int16_t kDalyTempOffsetC = 40;

uint16_t get_be16(const uint8_t *data) {
    return static_cast<uint16_t>((static_cast<uint16_t>(data[0]) << 8U) |
                                 static_cast<uint16_t>(data[1]));
}

int16_t decode_daly_temp_dC(uint8_t raw_byte) {
    const int16_t deg_c = static_cast<int16_t>(raw_byte) - kDalyTempOffsetC;
    return static_cast<int16_t>(deg_c * 10);
}

} // namespace

bool DalyParser::parsePackInfo(const uint8_t *data, DalyPackInfo &info) {
    if (!data) {
        return false;
    }
    info.voltage_dV = get_be16(&data[0]);
    info.current_dA = static_cast<int32_t>(get_be16(&data[4])) - 30000;
    info.soc_dPct   = get_be16(&data[6]);
    return true;
}

bool DalyParser::parseMinMaxTemp(const uint8_t *data, DalyMinMaxTemp &info) {
    if (!data) {
        return false;
    }
    /* Reject all-zero uninitialized temperature frames */
    if (data[0] == 0U && data[2] == 0U) {
        return false;
    }
    info.max_temp_dC    = decode_daly_temp_dC(data[0]);
    info.max_sensor_idx = data[1];
    info.min_temp_dC    = decode_daly_temp_dC(data[2]);
    info.min_sensor_idx = data[3];
    return true;
}

bool DalyParser::parseCellInfo(const uint8_t *data, DalyCellInfo &info) {
    if (!data || data[0] == 0U) {
        return false;
    }
    info.frame_index  = data[0];
    info.cell_v_mV[0] = get_be16(&data[1]);
    info.cell_v_mV[1] = get_be16(&data[3]);
    info.cell_v_mV[2] = get_be16(&data[5]);
    return true;
}

bool DalyParser::parseCellTemps(const uint8_t *data, DalyCellTemps &info) {
    if (!data || data[0] == 0U) {
        return false;
    }
    info.frame_index = data[0];
    for (int i = 0; i < 7; i++) {
        const uint8_t raw = data[1 + i];
        if (raw == 0U || raw == 0xFFU) {
            info.valid[i]   = false;
            info.temp_dC[i] = 0;
        } else {
            info.valid[i]   = true;
            info.temp_dC[i] = decode_daly_temp_dC(raw);
        }
    }
    return true;
}

bool DalyParser::parseBalancingState(const uint8_t *data, DalyBalancingState &info) {
    if (!data) {
        return false;
    }
    const uint16_t state = get_be16(&data[0]);
    info.state = static_cast<uint8_t>(state);
    return true;
}

bool DalyParser::parseBalancingCells(const uint8_t *data, DalyBalancingCells &info) {
    if (!data) {
        return false;
    }
    const uint16_t reg_4f = get_be16(&data[0]);
    const uint16_t reg_50 = get_be16(&data[2]);
    /* 20S cell mask: bits 0..15 in reg_4f, bits 16..19 in low nibble of reg_50 */
    info.cell_mask = static_cast<uint32_t>(reg_4f) |
                     (static_cast<uint32_t>(reg_50 & 0x000FU) << 16U);
    return true;
}

bool DalyParser::parseAlarms(const uint8_t *data, DalyAlarmInfo &info) {
    if (!data) {
        return false;
    }
    /* Byte 0 */
    info.pack_overvoltage  = ((data[0] & (1U << 0)) != 0U) || ((data[0] & (1U << 2)) != 0U);
    info.pack_undervoltage = ((data[0] & (1U << 1)) != 0U) || ((data[0] & (1U << 3)) != 0U);
    info.overtemperature   = ((data[0] & (1U << 4)) != 0U) || ((data[0] & (1U << 6)) != 0U);
    info.undertemperature  = ((data[0] & (1U << 5)) != 0U) || ((data[0] & (1U << 7)) != 0U);

    /* Byte 1 */
    info.charge_overcurrent    = ((data[1] & (1U << 0)) != 0U);
    info.discharge_overcurrent = ((data[1] & (1U << 1)) != 0U);
    info.bms_internal_fault    = ((data[1] & (1U << 2)) != 0U) || ((data[1] & (1U << 3)) != 0U);
    return true;
}
