#include "BmsDevice.hpp"

#include <deos/deos_codec.h>
#include <deos/deos_fault.h>
#include <deos/deos_frame.h>
#include <limits.h>
#include <string.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(bms_gateway_app);

BmsDevice::BmsDevice(const AppConfig::BmsProfile &profile) : profile_(profile) {
    memset(&pack_info_, 0, sizeof(pack_info_));
    pack_info_.nominal_pack_voltage = profile_.nominal_pack_voltage_cv;
    pack_info_.cell_count = profile_.default_cell_count;
    pack_info_.temperature_sensor_count = profile_.default_temp_sensor_count;
}

void BmsDevice::init() {
    k_mutex_init(&lock_);
}

bool BmsDevice::is_online() const {
    const int64_t now = k_uptime_get();
    k_mutex_lock(&lock_, K_FOREVER);
    const bool online = is_online_ && ((now - last_rx_timestamp_ms_) < AppConfig::kBmsCommTimeoutMs);
    k_mutex_unlock(&lock_);
    return online;
}

bool BmsDevice::is_cache_fresh() const {
    const int64_t now = k_uptime_get();
    k_mutex_lock(&lock_, K_FOREVER);
    const bool fresh = is_online_ && ((now - last_rx_timestamp_ms_) < AppConfig::kBmsCacheFreshnessMs);
    k_mutex_unlock(&lock_);
    return fresh;
}

BmsDevice::StatusSnapshot BmsDevice::copy_status_snapshot() const {
    const int64_t now = k_uptime_get();
    StatusSnapshot snap{};
    k_mutex_lock(&lock_, K_FOREVER);
    snap.pack_info = pack_info_;
    snap.online = is_online_ && ((now - last_rx_timestamp_ms_) < AppConfig::kBmsCommTimeoutMs);
    snap.cache_fresh = is_online_ && ((now - last_rx_timestamp_ms_) < AppConfig::kBmsCacheFreshnessMs);
    k_mutex_unlock(&lock_);
    return snap;
}

BmsDevice::CellListSnapshot BmsDevice::copy_cells_snapshot() const {
    CellListSnapshot snap{};
    k_mutex_lock(&lock_, K_FOREVER);
    snap.count = pack_info_.cell_count;
    if (snap.count > AppConfig::kMaxCells) {
        snap.count = AppConfig::kMaxCells;
    }
    memcpy(snap.voltages_mV, cell_voltages_mV_, snap.count * sizeof(uint16_t));
    k_mutex_unlock(&lock_);
    return snap;
}

BmsDevice::TempListSnapshot BmsDevice::copy_temps_snapshot() const {
    TempListSnapshot snap{};
    k_mutex_lock(&lock_, K_FOREVER);
    snap.count = pack_info_.temperature_sensor_count;
    if (snap.count > AppConfig::kMaxTempSensors) {
        snap.count = AppConfig::kMaxTempSensors;
    }
    memcpy(snap.temps_deci_c, temperatures_deci_c_, snap.count * sizeof(int16_t));
    k_mutex_unlock(&lock_);
    return snap;
}

BmsDevice::BalancingListSnapshot BmsDevice::copy_balancing_snapshot() const {
    BalancingListSnapshot snap{};
    k_mutex_lock(&lock_, K_FOREVER);
    snap.count = pack_info_.cell_count;
    if (snap.count > AppConfig::kMaxCells) {
        snap.count = AppConfig::kMaxCells;
    }
    snap.balancing_mask = balancing_mask_;
    k_mutex_unlock(&lock_);
    return snap;
}

void BmsDevice::set_pending_status_requester(deos_node_id_t requester) {
    k_mutex_lock(&lock_, K_FOREVER);
    pending_status_requester_ = requester;
    k_mutex_unlock(&lock_);
}

void BmsDevice::set_pending_cells_requester(deos_node_id_t requester) {
    k_mutex_lock(&lock_, K_FOREVER);
    pending_cells_requester_ = requester;
    k_mutex_unlock(&lock_);
}

void BmsDevice::set_pending_temps_requester(deos_node_id_t requester) {
    k_mutex_lock(&lock_, K_FOREVER);
    pending_temps_requester_ = requester;
    k_mutex_unlock(&lock_);
}

void BmsDevice::set_pending_balancing_requester(deos_node_id_t requester) {
    k_mutex_lock(&lock_, K_FOREVER);
    pending_balancing_requester_ = requester;
    k_mutex_unlock(&lock_);
}

void BmsDevice::mark_rx_locked(int64_t now_ms, RxSideEffects &effects) {
    is_online_ = true;
    ever_online_ = true;
    last_rx_timestamp_ms_ = now_ms;
    if (!boot_standby_announced_) {
        boot_standby_announced_ = true;
        effects.announce_standby = true;
    }
}

void BmsDevice::recompute_cell_extremes_locked() {
    uint16_t min_v = UINT16_MAX;
    uint16_t max_v = 0U;
    bool any_valid = false;
    bool any_invalid = false;

    const uint8_t count = (pack_info_.cell_count <= AppConfig::kMaxCells)
                              ? pack_info_.cell_count
                              : AppConfig::kMaxCells;

    for (uint8_t i = 0U; i < count; i++) {
        const uint16_t v = cell_voltages_mV_[i];
        if (v == 0U) {
            continue;
        }
        any_valid = true;
        if (v < AppConfig::kMinSaneCellVoltageMv || v > AppConfig::kMaxSaneCellVoltageMv) {
            any_invalid = true;
        }
        if (v < min_v) {
            min_v = v;
        }
        if (v > max_v) {
            max_v = v;
        }
    }

    if (any_valid) {
        pack_info_.minimum_cell_voltage = min_v;
        pack_info_.maximum_cell_voltage = max_v;
        voltage_imbalance_ = ((max_v - min_v) >= AppConfig::kCellImbalanceThresholdMv);
    } else {
        pack_info_.minimum_cell_voltage = 0U;
        pack_info_.maximum_cell_voltage = 0U;
        voltage_imbalance_ = false;
    }

    cell_invalid_meas_ = any_invalid;
}

void BmsDevice::recompute_bms_temp_locked() {
    int16_t max_temp = INT16_MIN;
    bool any_valid = false;
    bool any_invalid = false;

    const uint8_t count = (pack_info_.temperature_sensor_count <= AppConfig::kMaxTempSensors)
                              ? pack_info_.temperature_sensor_count
                              : AppConfig::kMaxTempSensors;

    for (uint8_t i = 0U; i < count; i++) {
        const int16_t t = temperatures_deci_c_[i];
        if (t < AppConfig::kMinSaneTempDeciC || t > AppConfig::kMaxSaneTempDeciC) {
            any_invalid = true;
            continue;
        }
        any_valid = true;
        if (t > max_temp) {
            max_temp = t;
        }
    }

    if (any_valid) {
        pack_info_.bms_temperature = max_temp;
    }
    temp_invalid_meas_ = any_invalid;
}

void BmsDevice::sync_derived_faults(bool invalid_meas, bool imbalance) {
    if (invalid_meas && !last_invalid_meas_fault_) {
        last_invalid_meas_fault_ = true;
        deos_fault_raise_for_node(profile_.node_id,
                                  DEOS_FAULT_BMS_INVALID_MEASUREMENT,
                                  DEOS_FAULT_SEVERITY_WARNING);
    } else if (!invalid_meas && last_invalid_meas_fault_) {
        last_invalid_meas_fault_ = false;
        deos_fault_set_inactive_for_node(profile_.node_id,
                                         DEOS_FAULT_BMS_INVALID_MEASUREMENT);
    }

    if (imbalance && !last_imbalance_fault_) {
        last_imbalance_fault_ = true;
        deos_fault_raise_for_node(profile_.node_id,
                                  DEOS_FAULT_BMS_CELL_IMBALANCE,
                                  DEOS_FAULT_SEVERITY_ERROR);
    } else if (!imbalance && last_imbalance_fault_) {
        last_imbalance_fault_ = false;
        deos_fault_set_inactive_for_node(profile_.node_id,
                                         DEOS_FAULT_BMS_CELL_IMBALANCE);
    }
}

BmsDevice::RxSideEffects BmsDevice::on_pack_info(const DalyProtocol::PackInfo &info) {
    const int64_t now = k_uptime_get();
    RxSideEffects effects{};

    const uint32_t voltage_cv = static_cast<uint32_t>(info.voltage_dV) * 10U;
    const uint32_t soc_cp = static_cast<uint32_t>(info.soc_dPct) * 10U;

    int32_t cur = info.current_dA;
    if (cur < INT16_MIN) {
        cur = INT16_MIN;
    } else if (cur > INT16_MAX) {
        cur = INT16_MAX;
    }

    bool invalid_meas = false;
    bool imbalance = false;

    k_mutex_lock(&lock_, K_FOREVER);
    pack_info_.pack_voltage = (voltage_cv > UINT16_MAX)
                                  ? UINT16_MAX
                                  : static_cast<uint16_t>(voltage_cv);
    pack_info_.pack_current = static_cast<int16_t>(cur);
    pack_info_.state_of_charge = (soc_cp > UINT16_MAX)
                                     ? UINT16_MAX
                                     : static_cast<uint16_t>(soc_cp);

    pack_invalid_meas_ = (voltage_cv > AppConfig::kMaxSanePackVoltageCv) ||
                         (soc_cp > AppConfig::kMaxSaneSocCp);
    mark_rx_locked(now, effects);

    if (pending_status_requester_ != DEOS_NODE_INVALID) {
        effects.status_requester = pending_status_requester_;
        effects.status_payload = pack_info_;
        pending_status_requester_ = DEOS_NODE_INVALID;
    }

    invalid_meas = pack_invalid_meas_ || cell_invalid_meas_ || temp_invalid_meas_;
    imbalance = voltage_imbalance_ || alarm_imbalance_;
    k_mutex_unlock(&lock_);

    sync_derived_faults(invalid_meas, imbalance);
    return effects;
}

BmsDevice::RxSideEffects BmsDevice::on_cell_extremes(const DalyProtocol::CellExtremes &info) {
    const int64_t now = k_uptime_get();
    RxSideEffects effects{};
    bool invalid_meas = false;
    bool imbalance = false;

    k_mutex_lock(&lock_, K_FOREVER);
    if (!has_cell_array_data_) {
        pack_info_.minimum_cell_voltage = info.min_cell_mv;
        pack_info_.maximum_cell_voltage = info.max_cell_mv;
        if (info.max_cell_mv >= info.min_cell_mv && info.min_cell_mv > 0U) {
            voltage_imbalance_ = ((info.max_cell_mv - info.min_cell_mv) >=
                                  AppConfig::kCellImbalanceThresholdMv);
        }
    }
    mark_rx_locked(now, effects);
    invalid_meas = pack_invalid_meas_ || cell_invalid_meas_ || temp_invalid_meas_;
    imbalance = voltage_imbalance_ || alarm_imbalance_;
    k_mutex_unlock(&lock_);

    sync_derived_faults(invalid_meas, imbalance);
    return effects;
}

BmsDevice::RxSideEffects BmsDevice::on_temp_extremes(const DalyProtocol::TempExtremes &info) {
    const int64_t now = k_uptime_get();
    RxSideEffects effects{};
    bool invalid_meas = false;
    bool imbalance = false;

    k_mutex_lock(&lock_, K_FOREVER);
    if (!has_temp_array_data_) {
        const bool valid_t = (info.max_temp_deci_c >= AppConfig::kMinSaneTempDeciC) &&
                             (info.max_temp_deci_c <= AppConfig::kMaxSaneTempDeciC);
        if (valid_t) {
            pack_info_.bms_temperature = info.max_temp_deci_c;
            temperatures_deci_c_[0] = info.max_temp_deci_c;
        }
        temp_invalid_meas_ = !valid_t;
    }
    mark_rx_locked(now, effects);
    invalid_meas = pack_invalid_meas_ || cell_invalid_meas_ || temp_invalid_meas_;
    imbalance = voltage_imbalance_ || alarm_imbalance_;
    k_mutex_unlock(&lock_);

    sync_derived_faults(invalid_meas, imbalance);
    return effects;
}

BmsDevice::RxSideEffects BmsDevice::on_status_info1(const DalyProtocol::StatusInfo1 &info) {
    const int64_t now = k_uptime_get();
    RxSideEffects effects{};

    k_mutex_lock(&lock_, K_FOREVER);
    if (info.cell_count >= 1U && info.cell_count <= AppConfig::kMaxCells) {
        pack_info_.cell_count = info.cell_count;
    }
    if (info.temp_sensor_count >= 1U && info.temp_sensor_count <= AppConfig::kMaxTempSensors) {
        pack_info_.temperature_sensor_count = info.temp_sensor_count;
    }
    mark_rx_locked(now, effects);
    k_mutex_unlock(&lock_);

    return effects;
}

BmsDevice::RxSideEffects BmsDevice::on_cell_frame(const DalyProtocol::CellFrame &info) {
    const int64_t now = k_uptime_get();
    RxSideEffects effects{};
    bool invalid_meas = false;
    bool imbalance = false;

    const uint16_t base_idx = static_cast<uint16_t>(info.frame_index - 1U) *
                              DalyProtocol::kCellsPerFrame;

    k_mutex_lock(&lock_, K_FOREVER);
    for (uint8_t i = 0U; i < DalyProtocol::kCellsPerFrame; i++) {
        const uint16_t cell_idx = base_idx + i;
        if (cell_idx < AppConfig::kMaxCells) {
            cell_voltages_mV_[cell_idx] = info.cell_v_mV[i];
        }
    }
    has_cell_array_data_ = true;
    recompute_cell_extremes_locked();
    mark_rx_locked(now, effects);

    const uint8_t expected_last_frame =
        static_cast<uint8_t>((pack_info_.cell_count + DalyProtocol::kCellsPerFrame - 1U) /
                             DalyProtocol::kCellsPerFrame);
    if (info.frame_index >= expected_last_frame &&
        pending_cells_requester_ != DEOS_NODE_INVALID) {
        effects.cells_requester = pending_cells_requester_;
        effects.cells_snapshot.count = pack_info_.cell_count;
        memcpy(effects.cells_snapshot.voltages_mV, cell_voltages_mV_,
               effects.cells_snapshot.count * sizeof(uint16_t));
        pending_cells_requester_ = DEOS_NODE_INVALID;
    }

    invalid_meas = pack_invalid_meas_ || cell_invalid_meas_ || temp_invalid_meas_;
    imbalance = voltage_imbalance_ || alarm_imbalance_;
    k_mutex_unlock(&lock_);

    sync_derived_faults(invalid_meas, imbalance);
    return effects;
}

BmsDevice::RxSideEffects BmsDevice::on_temp_frame(const DalyProtocol::TempFrame &info) {
    const int64_t now = k_uptime_get();
    RxSideEffects effects{};
    bool invalid_meas = false;
    bool imbalance = false;

    const uint16_t base_idx = static_cast<uint16_t>(info.frame_index - 1U) *
                              DalyProtocol::kTempsPerFrame;

    k_mutex_lock(&lock_, K_FOREVER);
    for (uint8_t i = 0U; i < DalyProtocol::kTempsPerFrame; i++) {
        const uint16_t sensor_idx = base_idx + i;
        if (sensor_idx < AppConfig::kMaxTempSensors) {
            temperatures_deci_c_[sensor_idx] = info.temps_deci_c[i];
        }
    }
    has_temp_array_data_ = true;
    recompute_bms_temp_locked();
    mark_rx_locked(now, effects);

    const uint8_t expected_last_frame =
        static_cast<uint8_t>((pack_info_.temperature_sensor_count + DalyProtocol::kTempsPerFrame - 1U) /
                             DalyProtocol::kTempsPerFrame);
    if (info.frame_index >= expected_last_frame &&
        pending_temps_requester_ != DEOS_NODE_INVALID) {
        effects.temps_requester = pending_temps_requester_;
        effects.temps_snapshot.count = pack_info_.temperature_sensor_count;
        memcpy(effects.temps_snapshot.temps_deci_c, temperatures_deci_c_,
               effects.temps_snapshot.count * sizeof(int16_t));
        pending_temps_requester_ = DEOS_NODE_INVALID;
    }

    invalid_meas = pack_invalid_meas_ || cell_invalid_meas_ || temp_invalid_meas_;
    imbalance = voltage_imbalance_ || alarm_imbalance_;
    k_mutex_unlock(&lock_);

    sync_derived_faults(invalid_meas, imbalance);
    return effects;
}

BmsDevice::RxSideEffects BmsDevice::on_balancing_state(const DalyProtocol::BalancingState &info) {
    const int64_t now = k_uptime_get();
    RxSideEffects effects{};

    k_mutex_lock(&lock_, K_FOREVER);
    balancing_mode_ = info.state;
    mark_rx_locked(now, effects);
    k_mutex_unlock(&lock_);

    return effects;
}

BmsDevice::RxSideEffects BmsDevice::on_balancing_cells(const DalyProtocol::BalancingCells &info) {
    const int64_t now = k_uptime_get();
    RxSideEffects effects{};

    k_mutex_lock(&lock_, K_FOREVER);
    balancing_mask_ = info.cell_mask;
    mark_rx_locked(now, effects);

    if (pending_balancing_requester_ != DEOS_NODE_INVALID) {
        effects.balancing_requester = pending_balancing_requester_;
        effects.balancing_snapshot.count = pack_info_.cell_count;
        effects.balancing_snapshot.balancing_mask = balancing_mask_;
        pending_balancing_requester_ = DEOS_NODE_INVALID;
    }
    k_mutex_unlock(&lock_);

    return effects;
}

BmsDevice::RxSideEffects BmsDevice::on_alarms(const DalyProtocol::AlarmInfo &info) {
    const int64_t now = k_uptime_get();
    RxSideEffects effects{};
    bool invalid_meas = false;
    bool imbalance = false;

    k_mutex_lock(&lock_, K_FOREVER);
    alarm_imbalance_ = info.cell_imbalance;
    mark_rx_locked(now, effects);
    invalid_meas = pack_invalid_meas_ || cell_invalid_meas_ || temp_invalid_meas_;
    imbalance = voltage_imbalance_ || alarm_imbalance_;
    k_mutex_unlock(&lock_);

    auto update_fault = [&](bool active, uint16_t fault_id, deos_fault_severity_t severity) {
        if (active) {
            deos_fault_raise_for_node(profile_.node_id, fault_id, severity);
        } else {
            deos_fault_set_inactive_for_node(profile_.node_id, fault_id);
        }
    };

    update_fault(info.pack_overvoltage, DEOS_FAULT_BMS_PACK_OVERVOLTAGE, DEOS_FAULT_SEVERITY_CRITICAL);
    update_fault(info.pack_undervoltage, DEOS_FAULT_BMS_PACK_UNDERVOLTAGE, DEOS_FAULT_SEVERITY_CRITICAL);
    update_fault(info.charge_overcurrent, DEOS_FAULT_BMS_CHARGE_OVERCURRENT, DEOS_FAULT_SEVERITY_CRITICAL);
    update_fault(info.discharge_overcurrent, DEOS_FAULT_BMS_DISCHARGE_OVERCURRENT, DEOS_FAULT_SEVERITY_CRITICAL);
    update_fault(info.overtemperature, DEOS_FAULT_BMS_OVERTEMPERATURE, DEOS_FAULT_SEVERITY_CRITICAL);
    update_fault(info.undertemperature, DEOS_FAULT_BMS_UNDERTEMPERATURE, DEOS_FAULT_SEVERITY_CRITICAL);
    update_fault(info.bms_internal_fault, DEOS_FAULT_BMS_INTERNAL_ERROR, DEOS_FAULT_SEVERITY_ERROR);

    sync_derived_faults(invalid_meas, imbalance);
    return effects;
}

void BmsDevice::check_comm_status(int64_t boot_uptime_ms) {
    const int64_t now = k_uptime_get();

    bool raise_gw_comm_lost = false;
    bool raise_runtime_critical = false;
    bool clear_comm_faults = false;

    k_mutex_lock(&lock_, K_FOREVER);
    const bool online_now = is_online_ && ((now - last_rx_timestamp_ms_) < AppConfig::kBmsCommTimeoutMs);
    if (!online_now) {
        const bool past_grace = ever_online_ || ((now - boot_uptime_ms) >= AppConfig::kBmsCommTimeoutMs);
        if (past_grace && !comm_fault_raised_) {
            comm_fault_raised_ = true;
            raise_gw_comm_lost = true;
        }
        /* Escalate to CRITICAL FAULT when an active BMS drops offline mid-operation */
        if (ever_online_ && !runtime_timeout_critical_raised_) {
            runtime_timeout_critical_raised_ = true;
            raise_runtime_critical = true;
        }
    } else if (comm_fault_raised_ || runtime_timeout_critical_raised_) {
        comm_fault_raised_ = false;
        runtime_timeout_critical_raised_ = false;
        clear_comm_faults = true;
    }
    k_mutex_unlock(&lock_);

    if (raise_gw_comm_lost) {
        LOG_ERR("[%s] Daly Board 0x%02X comm lost! Raising 0x%04X on BMS_GATEWAY",
                deos_node_name(profile_.node_id), profile_.daly_board_id,
                profile_.comm_lost_fault_id);
        deos_fault_raise_for_node(DEOS_NODE_BMS_GATEWAY,
                                  profile_.comm_lost_fault_id,
                                  DEOS_FAULT_SEVERITY_ERROR);
    }

    if (raise_runtime_critical) {
        LOG_ERR("[%s] Active Daly pack dropped offline -> CRITICAL COMMUNICATION_TIMEOUT",
                deos_node_name(profile_.node_id));
        deos_fault_raise_for_node(profile_.node_id,
                                  DEOS_FAULT_COMMUNICATION_TIMEOUT,
                                  DEOS_FAULT_SEVERITY_CRITICAL);
    }

    if (clear_comm_faults) {
        LOG_INF("[%s] Daly Board 0x%02X comm restored. Clearing comm faults.",
                deos_node_name(profile_.node_id), profile_.daly_board_id);
        deos_fault_set_inactive_for_node(DEOS_NODE_BMS_GATEWAY, profile_.comm_lost_fault_id);
        deos_fault_set_inactive_for_node(profile_.node_id, DEOS_FAULT_COMMUNICATION_TIMEOUT);
    }
}

void BmsDevice::reset_runtime_cache() {
    k_mutex_lock(&lock_, K_FOREVER);
    is_online_ = false;
    last_rx_timestamp_ms_ = 0;
    has_cell_array_data_ = false;
    has_temp_array_data_ = false;
    memset(&pack_info_, 0, sizeof(pack_info_));
    pack_info_.nominal_pack_voltage = profile_.nominal_pack_voltage_cv;
    pack_info_.cell_count = profile_.default_cell_count;
    pack_info_.temperature_sensor_count = profile_.default_temp_sensor_count;
    memset(cell_voltages_mV_, 0, sizeof(cell_voltages_mV_));
    memset(temperatures_deci_c_, 0, sizeof(temperatures_deci_c_));
    balancing_mode_ = 0U;
    balancing_mask_ = 0U;
    pending_status_requester_ = DEOS_NODE_INVALID;
    pending_cells_requester_ = DEOS_NODE_INVALID;
    pending_temps_requester_ = DEOS_NODE_INVALID;
    pending_balancing_requester_ = DEOS_NODE_INVALID;
    pack_invalid_meas_ = false;
    cell_invalid_meas_ = false;
    temp_invalid_meas_ = false;
    voltage_imbalance_ = false;
    alarm_imbalance_ = false;
    k_mutex_unlock(&lock_);

    sync_derived_faults(false, false);
}

void BmsDevice::serialize_status_payload(const struct deos_bms_status_payload &src,
                                         uint8_t out[sizeof(struct deos_bms_status_payload)]) {
    static_assert(sizeof(struct deos_bms_status_payload) == 16U,
                  "ICD_BMS STATUS payload must be exactly 16 bytes");
    deos_put_u16_le(&out[0], src.pack_voltage);
    deos_put_u16_le(&out[2], static_cast<uint16_t>(src.pack_current));
    deos_put_u16_le(&out[4], src.state_of_charge);
    deos_put_u16_le(&out[6], static_cast<uint16_t>(src.bms_temperature));
    deos_put_u16_le(&out[8], src.minimum_cell_voltage);
    deos_put_u16_le(&out[10], src.maximum_cell_voltage);
    deos_put_u16_le(&out[12], src.nominal_pack_voltage);
    out[14] = src.cell_count;
    out[15] = src.temperature_sensor_count;
}
