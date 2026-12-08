#pragma once

#include <stdint.h>

/**
 * @file DalyProtocol.hpp
 * @brief Daly Smart BMS Classic CAN (29-bit Extended ID) sabitleri ve cozulmus veri yapilari.
 */
namespace DalyProtocol {

inline constexpr uint32_t kCanIdPrefix      = 0x18000000U;
inline constexpr uint8_t  kCmdPackStatus    = 0x90U;
inline constexpr uint8_t  kCmdCellExtremes  = 0x91U;
inline constexpr uint8_t  kCmdTempExtremes  = 0x92U;
inline constexpr uint8_t  kCmdStatusInfo1   = 0x94U;
inline constexpr uint8_t  kCmdCellVoltages  = 0x95U;
inline constexpr uint8_t  kCmdTemperatures  = 0x96U;
inline constexpr uint8_t  kCmdAlarms        = 0x98U;
inline constexpr uint8_t  kCmdBalancingMode = 0x4DU;
inline constexpr uint8_t  kCmdBalancingMask = 0x4FU;

inline constexpr int16_t kTempOffsetDegC    = 40;
inline constexpr int32_t kCurrentOffsetDeciA = 30000;
inline constexpr uint8_t kCellsPerFrame     = 3U;
inline constexpr uint8_t kTempsPerFrame     = 7U;

struct PackInfo {
    uint16_t voltage_dV = 0U;   /* 0.1 V */
    int32_t  current_dA = 0;    /* 0.1 A */
    uint16_t soc_dPct = 0U;     /* 0.1 % */
};

struct CellExtremes {
    uint16_t max_cell_mv = 0U;
    uint8_t  max_cell_index = 0U;
    uint16_t min_cell_mv = 0U;
    uint8_t  min_cell_index = 0U;
};

struct TempExtremes {
    int16_t max_temp_deci_c = 0; /* 0.1 degC */
    uint8_t max_sensor_index = 0U;
    int16_t min_temp_deci_c = 0; /* 0.1 degC */
    uint8_t min_sensor_index = 0U;
};

struct StatusInfo1 {
    uint8_t cell_count = 0U;
    uint8_t temp_sensor_count = 0U;
};

struct CellFrame {
    uint8_t  frame_index = 0U; /* 1-based */
    uint16_t cell_v_mV[kCellsPerFrame] = {0U, 0U, 0U};
};

struct TempFrame {
    uint8_t frame_index = 0U; /* 1-based */
    int16_t temps_deci_c[kTempsPerFrame] = {0};
};

struct BalancingState {
    uint8_t state = 0U; /* 0=OFF, 1=PASSIVE, 2=ACTIVE */
};

struct BalancingCells {
    uint32_t cell_mask = 0U; /* Bit 0 = Cell 1 ... */
};

struct AlarmInfo {
    bool pack_overvoltage = false;
    bool pack_undervoltage = false;
    bool charge_overcurrent = false;
    bool discharge_overcurrent = false;
    bool overtemperature = false;
    bool undertemperature = false;
    bool cell_imbalance = false;
    bool bms_internal_fault = false;
};

inline constexpr uint32_t build_request_can_id(uint8_t data_id, uint8_t board_id, uint8_t host_id) {
    return kCanIdPrefix |
           (static_cast<uint32_t>(data_id) << 16) |
           (static_cast<uint32_t>(board_id) << 8) |
           static_cast<uint32_t>(host_id);
}

inline constexpr uint8_t extract_data_id(uint32_t can_id) {
    return static_cast<uint8_t>((can_id >> 16) & 0xFFU);
}

inline constexpr uint8_t extract_target_id(uint32_t can_id) {
    return static_cast<uint8_t>((can_id >> 8) & 0xFFU);
}

inline constexpr uint8_t extract_source_id(uint32_t can_id) {
    return static_cast<uint8_t>(can_id & 0xFFU);
}

} // namespace DalyProtocol
