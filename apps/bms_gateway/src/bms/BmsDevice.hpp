#pragma once

#include "../AppConfig.hpp"
#include "../daly/DalyProtocol.hpp"

#include <deos/deos_icd.h>
#include <deos/deos_types.h>
#include <stdint.h>
#include <zephyr/kernel.h>

/**
 * @brief Thread-safe logical BMS device (BMS_MAIN or BMS_AUX) behind the gateway.
 *
 * Encapsulates cached telemetry, min/max recomputation, measurement sanity &
 * imbalance fault tracking, communication watchdog, and pending DEOS requests.
 */
class BmsDevice {
public:
    struct StatusSnapshot {
        struct deos_bms_status_payload pack_info{};
        bool online = false;
        bool cache_fresh = false;
    };

    struct CellListSnapshot {
        uint8_t count = 0U;
        uint16_t voltages_mV[AppConfig::kMaxCells]{};
    };

    struct TempListSnapshot {
        uint8_t count = 0U;
        int16_t temps_deci_c[AppConfig::kMaxTempSensors]{};
    };

    struct BalancingListSnapshot {
        uint8_t count = 0U;
        uint32_t balancing_mask = 0U;
    };

    struct RxSideEffects {
        bool announce_standby = false;
        deos_node_id_t status_requester = DEOS_NODE_INVALID;
        struct deos_bms_status_payload status_payload{};

        deos_node_id_t cells_requester = DEOS_NODE_INVALID;
        CellListSnapshot cells_snapshot{};

        deos_node_id_t temps_requester = DEOS_NODE_INVALID;
        TempListSnapshot temps_snapshot{};

        deos_node_id_t balancing_requester = DEOS_NODE_INVALID;
        BalancingListSnapshot balancing_snapshot{};
    };

    explicit BmsDevice(const AppConfig::BmsProfile &profile);

    BmsDevice(const BmsDevice &) = delete;
    BmsDevice &operator=(const BmsDevice &) = delete;

    void init();

    deos_node_id_t node_id() const { return profile_.node_id; }
    uint8_t daly_board_id() const { return profile_.daly_board_id; }
    const AppConfig::BmsProfile &profile() const { return profile_; }

    bool is_online() const;
    bool is_cache_fresh() const;

    StatusSnapshot copy_status_snapshot() const;
    CellListSnapshot copy_cells_snapshot() const;
    TempListSnapshot copy_temps_snapshot() const;
    BalancingListSnapshot copy_balancing_snapshot() const;

    void set_pending_status_requester(deos_node_id_t requester);
    void set_pending_cells_requester(deos_node_id_t requester);
    void set_pending_temps_requester(deos_node_id_t requester);
    void set_pending_balancing_requester(deos_node_id_t requester);

    RxSideEffects on_pack_info(const DalyProtocol::PackInfo &info);
    RxSideEffects on_cell_extremes(const DalyProtocol::CellExtremes &info);
    RxSideEffects on_temp_extremes(const DalyProtocol::TempExtremes &info);
    RxSideEffects on_status_info1(const DalyProtocol::StatusInfo1 &info);
    RxSideEffects on_cell_frame(const DalyProtocol::CellFrame &info);
    RxSideEffects on_temp_frame(const DalyProtocol::TempFrame &info);
    RxSideEffects on_balancing_state(const DalyProtocol::BalancingState &info);
    RxSideEffects on_balancing_cells(const DalyProtocol::BalancingCells &info);
    RxSideEffects on_alarms(const DalyProtocol::AlarmInfo &info);

    /**
     * @brief Evaluate physical Daly communication timeout and raise/clear faults.
     */
    void check_comm_status(int64_t boot_uptime_ms);

    /**
     * @brief Clear cached runtime telemetry and pending requesters (e.g. RESET_NODE).
     */
    void reset_runtime_cache();

    /**
     * @brief Explicitly serialize deos_bms_status_payload into 16-byte little-endian ICD buffer.
     */
    static void serialize_status_payload(const struct deos_bms_status_payload &src,
                                         uint8_t out[sizeof(struct deos_bms_status_payload)]);

private:
    void mark_rx_locked(int64_t now_ms, RxSideEffects &effects);
    void recompute_cell_extremes_locked();
    void recompute_bms_temp_locked();
    void sync_derived_faults(bool invalid_meas, bool imbalance);

    const AppConfig::BmsProfile profile_;
    mutable struct k_mutex lock_{};

    bool ever_online_ = false;
    bool is_online_ = false;
    bool boot_standby_announced_ = false;
    bool comm_fault_raised_ = false;
    bool runtime_timeout_critical_raised_ = false;
    int64_t last_rx_timestamp_ms_ = 0;

    bool has_cell_array_data_ = false;
    bool has_temp_array_data_ = false;

    struct deos_bms_status_payload pack_info_{};
    uint16_t cell_voltages_mV_[AppConfig::kMaxCells]{};
    int16_t temperatures_deci_c_[AppConfig::kMaxTempSensors]{};
    uint8_t balancing_mode_ = 0U;
    uint32_t balancing_mask_ = 0U;

    bool pack_invalid_meas_ = false;
    bool cell_invalid_meas_ = false;
    bool temp_invalid_meas_ = false;
    bool voltage_imbalance_ = false;
    bool alarm_imbalance_ = false;

    bool last_invalid_meas_fault_ = false;
    bool last_imbalance_fault_ = false;

    deos_node_id_t pending_status_requester_ = DEOS_NODE_INVALID;
    deos_node_id_t pending_cells_requester_ = DEOS_NODE_INVALID;
    deos_node_id_t pending_temps_requester_ = DEOS_NODE_INVALID;
    deos_node_id_t pending_balancing_requester_ = DEOS_NODE_INVALID;
};
