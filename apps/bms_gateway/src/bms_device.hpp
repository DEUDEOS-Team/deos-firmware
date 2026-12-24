#pragma once

#include "config.h"
#include "daly_parser.h"
#include <deos/deos_types.h>
#include <stdint.h>
#include <zephyr/kernel.h>

struct DeosBmsStatus {
    struct deos_bms_status_payload pack_info;
    uint16_t cell_voltages_mV[BMS_MAX_CELLS];
    int16_t  temperatures_dC[BMS_MAX_TEMP_SENSORS];
    bool     temp_valid[BMS_MAX_TEMP_SENSORS];
    uint8_t  balancing_mode;
    uint32_t balancing_mask;
};

/**
 * @brief Thread-safe logical DEOS BMS node backed by one physical Daly BMS.
 *
 * Encapsulates cached telemetry, boot-grace comm supervision, cell imbalance
 * & measurement sanity diagnostics, and edge-triggered alarm DTC management
 * under a mutex while ensuring all DEOS network/DTC emissions occur outside the lock.
 */
class BmsDevice {
public:
    BmsDevice(deos_node_id_t node_id, uint8_t board_id, uint8_t cell_count,
              uint16_t nominal_pack_voltage_cV);
    BmsDevice(const BmsDevice &) = delete;
    BmsDevice &operator=(const BmsDevice &) = delete;

    deos_node_id_t getNodeId() const { return deos_node_id_; }
    uint8_t getBoardId() const { return daly_board_number_; }

    bool isOnline(int64_t now_ms) const;
    bool isCacheFresh(int64_t now_ms) const;
    bool hasActiveCriticalAlarm() const;
    int validateStateTransition(deos_state_t current_state, deos_state_t requested_state) const;
    DeosBmsStatus getStatusSnapshot() const;

    /**
     * @brief Evaluate Daly link health after boot grace window; raises/clears
     *        gateway & logical-node comm DTCs outside the device lock.
     */
    void checkCommStatus(int64_t now_ms, int64_t start_time_ms);

    void updatePackStatus(const DalyPackInfo &info);
    void updateMinMaxTemp(const DalyMinMaxTemp &info);
    void updateCellStatus(const DalyCellInfo &info);
    void updateCellTemps(const DalyCellTemps &info);
    void updateBalancingState(const DalyBalancingState &info);
    void updateBalancingCells(const DalyBalancingCells &info);
    void updateAlarms(const DalyAlarmInfo &info);

private:
    static constexpr uint8_t kInvalidBitPack       = (1U << 0);
    static constexpr uint8_t kInvalidBitMinMaxTemp = (1U << 1);
    static constexpr uint8_t kInvalidBitCells      = (1U << 2);
    static constexpr uint8_t kInvalidBitCellTemps  = (1U << 3);

    bool markRxLocked(int64_t now_ms);
    void promoteToStandbyIfInit();
    void updateInvalidMeasDtc(uint8_t source_bit, bool invalid);

    const deos_node_id_t deos_node_id_;
    const uint8_t daly_board_number_;

    mutable struct k_mutex lock_{};
    bool ever_seen_ = false;
    int64_t last_rx_ms_ = 0;
    bool comm_fault_raised_ = false;
    bool imbalance_active_ = false;
    uint8_t invalid_meas_mask_ = 0U;
    uint8_t active_alarms_mask_ = 0U;
    DeosBmsStatus status_{};
};
