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
 * Encapsulates cached telemetry, pending requester tracking, boot-grace comm
 * supervision, and edge-triggered alarm fault management under a mutex while
 * ensuring all DEOS network/fault emissions occur outside the lock.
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

    void setPendingStatusRequester(deos_node_id_t requester);
    void setPendingCellsRequester(deos_node_id_t requester);
    void setPendingTempsRequester(deos_node_id_t requester);
    void setPendingBalancingRequester(deos_node_id_t requester);

    /**
     * @brief Evaluate Daly link health after boot grace window; raises/clears
     *        gateway & logical-node comm faults outside the device lock.
     */
    void checkCommStatus(int64_t now_ms, int64_t start_time_ms);

    /**
     * @brief Update cached state from parsed Daly frames.
     * @return Pending requester node ID to notify immediately, or DEOS_NODE_INVALID.
     */
    deos_node_id_t updatePackStatus(const DalyPackInfo &info);
    deos_node_id_t updateMinMaxTemp(const DalyMinMaxTemp &info);
    deos_node_id_t updateCellStatus(const DalyCellInfo &info);
    deos_node_id_t updateCellTemps(const DalyCellTemps &info);
    void updateBalancingState(const DalyBalancingState &info);
    deos_node_id_t updateBalancingCells(const DalyBalancingCells &info);
    void updateAlarms(const DalyAlarmInfo &info);

private:
    bool markRxLocked(int64_t now_ms);
    void promoteToStandbyIfInit();

    const deos_node_id_t deos_node_id_;
    const uint8_t daly_board_number_;

    mutable struct k_mutex lock_{};
    bool ever_seen_ = false;
    int64_t last_rx_ms_ = 0;
    bool comm_fault_raised_ = false;
    uint8_t active_alarms_mask_ = 0U;
    DeosBmsStatus status_{};

    deos_node_id_t pending_status_requester_    = DEOS_NODE_INVALID;
    deos_node_id_t pending_cells_requester_     = DEOS_NODE_INVALID;
    deos_node_id_t pending_temps_requester_     = DEOS_NODE_INVALID;
    deos_node_id_t pending_balancing_requester_ = DEOS_NODE_INVALID;
};
