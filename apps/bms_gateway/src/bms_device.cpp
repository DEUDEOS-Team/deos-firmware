#include "bms_device.hpp"

#include <deos/deos.h>
#include <deos/deos_dtc.h>
#include <deos/deos_state.h>
#include <errno.h>
#include <limits.h>
#include <string.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(bms_gateway);

namespace {

struct AlarmMapping {
    uint8_t bit;
    uint16_t dtc_id;
    deos_dtc_severity_t severity;
};

constexpr uint8_t kCriticalAlarmMask = 0x3FU; /* Bits 0..5: all CRITICAL Daly 0x98 alarms */

constexpr AlarmMapping kAlarmMappings[] = {
    {0U, DEOS_DTC_BMS_PACK_OVERVOLTAGE,      DEOS_DTC_SEVERITY_CRITICAL},
    {1U, DEOS_DTC_BMS_PACK_UNDERVOLTAGE,     DEOS_DTC_SEVERITY_CRITICAL},
    {2U, DEOS_DTC_BMS_CHARGE_OVERCURRENT,    DEOS_DTC_SEVERITY_CRITICAL},
    {3U, DEOS_DTC_BMS_DISCHARGE_OVERCURRENT, DEOS_DTC_SEVERITY_CRITICAL},
    {4U, DEOS_DTC_BMS_OVERTEMPERATURE,       DEOS_DTC_SEVERITY_CRITICAL},
    {5U, DEOS_DTC_BMS_UNDERTEMPERATURE,      DEOS_DTC_SEVERITY_CRITICAL},
    {6U, DEOS_DTC_BMS_INTERNAL_ERROR,        DEOS_DTC_SEVERITY_ERROR},
};

uint8_t pack_alarm_mask(const DalyAlarmInfo &info) {
    uint8_t mask = 0U;
    if (info.pack_overvoltage)      mask |= (1U << 0);
    if (info.pack_undervoltage)     mask |= (1U << 1);
    if (info.charge_overcurrent)    mask |= (1U << 2);
    if (info.discharge_overcurrent) mask |= (1U << 3);
    if (info.overtemperature)       mask |= (1U << 4);
    if (info.undertemperature)      mask |= (1U << 5);
    if (info.bms_internal_fault)    mask |= (1U << 6);
    return mask;
}

uint16_t clamp_u16(uint32_t value, uint16_t max_val) {
    return (value > max_val) ? max_val : static_cast<uint16_t>(value);
}

int16_t clamp_i16(int32_t value) {
    if (value < INT16_MIN) {
        return INT16_MIN;
    }
    if (value > INT16_MAX) {
        return INT16_MAX;
    }
    return static_cast<int16_t>(value);
}

} // namespace

BmsDevice::BmsDevice(deos_node_id_t node_id, uint8_t board_id, uint8_t cell_count,
                     uint16_t nominal_pack_voltage_cV)
    : deos_node_id_(node_id), daly_board_number_(board_id) {
    k_mutex_init(&lock_);
    memset(&status_, 0, sizeof(status_));
    status_.pack_info.cell_count = (cell_count <= BMS_MAX_CELLS) ? cell_count : BMS_MAX_CELLS;
    status_.pack_info.nominal_pack_voltage = nominal_pack_voltage_cV;
    status_.pack_info.temperature_sensor_count = 0U;
}

bool BmsDevice::isOnline(int64_t now_ms) const {
    k_mutex_lock(&lock_, K_FOREVER);
    const bool online = ever_seen_ && ((now_ms - last_rx_ms_) < BMS_TIMEOUT_MS);
    k_mutex_unlock(&lock_);
    return online;
}

bool BmsDevice::isCacheFresh(int64_t now_ms) const {
    k_mutex_lock(&lock_, K_FOREVER);
    const bool fresh = ever_seen_ && ((now_ms - last_rx_ms_) < BMS_CACHE_FRESHNESS_MS);
    k_mutex_unlock(&lock_);
    return fresh;
}

bool BmsDevice::hasActiveCriticalAlarm() const {
    k_mutex_lock(&lock_, K_FOREVER);
    const bool critical = (active_alarms_mask_ & kCriticalAlarmMask) != 0U;
    k_mutex_unlock(&lock_);
    return critical;
}

int BmsDevice::validateStateTransition(deos_state_t current_state,
                                       deos_state_t requested_state) const {
    ARG_UNUSED(current_state);

    /* Emergency transitions are always permitted */
    if (requested_state == DEOS_STATE_SAFE || requested_state == DEOS_STATE_FAULT) {
        return 0;
    }

    if (requested_state == DEOS_STATE_STANDBY ||
        requested_state == DEOS_STATE_READY ||
        requested_state == DEOS_STATE_ACTIVE) {
        if (!isOnline(k_uptime_get())) {
            LOG_WRN("BMS 0x%02X rejected transition -> %s: Daly BMS is offline",
                    static_cast<unsigned>(deos_node_id_), deos_state_name(requested_state));
            deos_dtc_raise_for_node(deos_node_id_, DEOS_DTC_STATE_TRANSITION_REJECTED,
                                    DEOS_DTC_SEVERITY_INFO);
            return -EACCES;
        }
        if (hasActiveCriticalAlarm()) {
            LOG_WRN("BMS 0x%02X rejected transition -> %s: active critical Daly alarm",
                    static_cast<unsigned>(deos_node_id_), deos_state_name(requested_state));
            deos_dtc_raise_for_node(deos_node_id_, DEOS_DTC_STATE_TRANSITION_REJECTED,
                                    DEOS_DTC_SEVERITY_INFO);
            return -EACCES;
        }
    }

    return 0;
}

DeosBmsStatus BmsDevice::getStatusSnapshot() const {
    k_mutex_lock(&lock_, K_FOREVER);
    const DeosBmsStatus copy = status_;
    k_mutex_unlock(&lock_);
    return copy;
}

bool BmsDevice::markRxLocked(int64_t now_ms) {
    const bool first_rx = !ever_seen_;
    ever_seen_ = true;
    last_rx_ms_ = now_ms;
    return first_rx;
}

void BmsDevice::promoteToStandbyIfInit() {
    if (hasActiveCriticalAlarm()) {
        return;
    }
    if (deos_state_get_for_node(deos_node_id_) == DEOS_STATE_INIT) {
        if (deos_state_set_for_node(deos_node_id_, DEOS_STATE_STANDBY) == 0) {
            deos_send_heartbeat_from_node(deos_node_id_, DEOS_STATE_STANDBY);
            LOG_INF("BMS 0x%02X ready (INIT -> STANDBY)", static_cast<unsigned>(deos_node_id_));
        }
    }
}

void BmsDevice::updateInvalidMeasDtc(uint8_t source_bit, bool invalid) {
    bool prev_any = false;
    bool now_any = false;

    k_mutex_lock(&lock_, K_FOREVER);
    prev_any = (invalid_meas_mask_ != 0U);
    if (invalid) {
        invalid_meas_mask_ |= source_bit;
    } else {
        invalid_meas_mask_ &= static_cast<uint8_t>(~source_bit);
    }
    now_any = (invalid_meas_mask_ != 0U);
    k_mutex_unlock(&lock_);

    if (invalid && (!prev_any || !deos_dtc_is_active_for_node(deos_node_id_, DEOS_DTC_BMS_INVALID_MEASUREMENT))) {
        deos_dtc_raise_for_node(deos_node_id_, DEOS_DTC_BMS_INVALID_MEASUREMENT,
                                DEOS_DTC_SEVERITY_WARNING);
    } else if (prev_any && !now_any) {
        deos_dtc_set_inactive_for_node(deos_node_id_, DEOS_DTC_BMS_INVALID_MEASUREMENT);
    }
}

void BmsDevice::checkCommStatus(int64_t now_ms, int64_t start_time_ms) {
    bool raise_gw_lost = false;
    bool raise_bms_critical = false;
    bool recheck_cleared_fault = false;
    bool was_ever_seen = false;
    bool clear_faults = false;

    k_mutex_lock(&lock_, K_FOREVER);
    const bool in_boot_grace = !ever_seen_ && ((now_ms - start_time_ms) < BMS_BOOT_GRACE_MS);
    if (!in_boot_grace) {
        const bool current_online = ever_seen_ && ((now_ms - last_rx_ms_) < BMS_TIMEOUT_MS);
        was_ever_seen = ever_seen_;
        if (!current_online && !comm_fault_raised_) {
            comm_fault_raised_ = true;
            raise_gw_lost = true;
            /* Only escalate logical BMS node to CRITICAL FAULT if it was previously online;
             * if absent from boot, it stays in INIT and already prevents vehicle arming. */
            raise_bms_critical = ever_seen_;
        } else if (!current_online && comm_fault_raised_) {
            /* Guard against CLEAR_DTCS while Daly link is still physically offline */
            recheck_cleared_fault = true;
        } else if (current_online && comm_fault_raised_) {
            comm_fault_raised_ = false;
            clear_faults = true;
        }
    }
    k_mutex_unlock(&lock_);

    const uint16_t gw_dtc_id = (daly_board_number_ == DALY_BOARD_MAIN)
                                   ? DEOS_DTC_GW_MAIN_COMM_LOST
                                   : DEOS_DTC_GW_AUX_COMM_LOST;

    if (raise_gw_lost) {
        deos_dtc_raise_for_node(DEOS_NODE_BMS_GATEWAY, gw_dtc_id,
                                DEOS_DTC_SEVERITY_ERROR);
        if (raise_bms_critical) {
            deos_dtc_raise_for_node(deos_node_id_, DEOS_DTC_COMMUNICATION_TIMEOUT,
                                    DEOS_DTC_SEVERITY_CRITICAL);
        }
        LOG_ERR("BMS Board %u (0x%02X) Comm Lost! DTC 0x%04X (critical=%d)",
                daly_board_number_, static_cast<unsigned>(deos_node_id_),
                gw_dtc_id, raise_bms_critical ? 1 : 0);
    } else if (recheck_cleared_fault) {
        if (!deos_dtc_is_active_for_node(DEOS_NODE_BMS_GATEWAY, gw_dtc_id)) {
            deos_dtc_raise_for_node(DEOS_NODE_BMS_GATEWAY, gw_dtc_id,
                                    DEOS_DTC_SEVERITY_ERROR);
        }
        if (was_ever_seen &&
            !deos_dtc_is_active_for_node(deos_node_id_, DEOS_DTC_COMMUNICATION_TIMEOUT)) {
            deos_dtc_raise_for_node(deos_node_id_, DEOS_DTC_COMMUNICATION_TIMEOUT,
                                    DEOS_DTC_SEVERITY_CRITICAL);
        }
    } else if (clear_faults) {
        deos_dtc_set_inactive_for_node(DEOS_NODE_BMS_GATEWAY, gw_dtc_id);
        deos_dtc_set_inactive_for_node(deos_node_id_, DEOS_DTC_COMMUNICATION_TIMEOUT);
        LOG_INF("BMS Board %u (0x%02X) Comm Restored (DTC 0x%04X inactive)",
                daly_board_number_, static_cast<unsigned>(deos_node_id_), gw_dtc_id);
    }
}

void BmsDevice::updatePackStatus(const DalyPackInfo &info) {
    const int64_t now_ms = k_uptime_get();
    const bool invalid = (info.soc_dPct > 1000U);

    k_mutex_lock(&lock_, K_FOREVER);
    status_.pack_info.pack_voltage    = clamp_u16(static_cast<uint32_t>(info.voltage_dV) * 10U, UINT16_MAX);
    status_.pack_info.pack_current    = clamp_i16(info.current_dA);
    status_.pack_info.state_of_charge = clamp_u16(static_cast<uint32_t>(info.soc_dPct) * 10U, 10000U);
    (void)markRxLocked(now_ms);
    k_mutex_unlock(&lock_);

    updateInvalidMeasDtc(kInvalidBitPack, invalid);
    promoteToStandbyIfInit();
}

void BmsDevice::updateMinMaxTemp(const DalyMinMaxTemp &info) {
    const int64_t now_ms = k_uptime_get();
    const bool invalid = (info.max_temp_dC < BMS_TEMP_MIN_VALID_DC ||
                          info.max_temp_dC > BMS_TEMP_MAX_VALID_DC ||
                          info.min_temp_dC < BMS_TEMP_MIN_VALID_DC ||
                          info.min_temp_dC > BMS_TEMP_MAX_VALID_DC);

    k_mutex_lock(&lock_, K_FOREVER);
    status_.pack_info.bms_temperature = info.max_temp_dC;
    if (status_.pack_info.temperature_sensor_count == 0U) {
        /* Fallback when 0x96 per-sensor frame has not arrived yet */
        status_.temperatures_dC[0] = info.max_temp_dC;
        status_.temp_valid[0] = true;
        status_.pack_info.temperature_sensor_count = 1U;
    }
    (void)markRxLocked(now_ms);
    k_mutex_unlock(&lock_);

    updateInvalidMeasDtc(kInvalidBitMinMaxTemp, invalid);
    promoteToStandbyIfInit();
}

void BmsDevice::updateCellStatus(const DalyCellInfo &info) {
    if (info.frame_index == 0U) {
        return;
    }

    const int64_t now_ms = k_uptime_get();
    bool invalid_cell = false;
    bool raise_imbalance = false;
    bool clear_imbalance = false;
    deos_dtc_severity_t imbalance_sev = DEOS_DTC_SEVERITY_INFO;

    k_mutex_lock(&lock_, K_FOREVER);
    const uint8_t cell_count = status_.pack_info.cell_count;
    const uint16_t base_idx = static_cast<uint16_t>(info.frame_index - 1U) * 3U;

    for (uint16_t i = 0U; i < 3U; i++) {
        if ((base_idx + i) < cell_count) {
            const uint16_t v_mv = info.cell_v_mV[i];
            status_.cell_voltages_mV[base_idx + i] = v_mv;
            if (v_mv != 0U && (v_mv < BMS_CELL_MIN_VALID_MV || v_mv > BMS_CELL_MAX_VALID_MV)) {
                invalid_cell = true;
            }
        }
    }

    uint16_t min_v = UINT16_MAX;
    uint16_t max_v = 0U;
    uint8_t valid_cells = 0U;
    for (uint8_t i = 0U; i < cell_count; i++) {
        const uint16_t v = status_.cell_voltages_mV[i];
        if (v == 0U) {
            continue;
        }
        valid_cells++;
        if (v < min_v) min_v = v;
        if (v > max_v) max_v = v;
    }
    status_.pack_info.minimum_cell_voltage = (min_v == UINT16_MAX) ? 0U : min_v;
    status_.pack_info.maximum_cell_voltage = max_v;

    if (valid_cells >= 2U && max_v >= min_v) {
        const uint16_t delta_mv = static_cast<uint16_t>(max_v - min_v);
        if (delta_mv >= BMS_IMBALANCE_ERR_MV) {
            imbalance_sev = DEOS_DTC_SEVERITY_ERROR;
            raise_imbalance = true;
            imbalance_active_ = true;
        } else if (delta_mv >= BMS_IMBALANCE_WARN_MV) {
            imbalance_sev = DEOS_DTC_SEVERITY_WARNING;
            raise_imbalance = true;
            imbalance_active_ = true;
        } else if (delta_mv >= BMS_IMBALANCE_INFO_MV) {
            imbalance_sev = DEOS_DTC_SEVERITY_INFO;
            raise_imbalance = true;
            imbalance_active_ = true;
        } else if (delta_mv < BMS_IMBALANCE_CLEAR_MV && imbalance_active_) {
            imbalance_active_ = false;
            clear_imbalance = true;
        }
    }

    (void)markRxLocked(now_ms);
    k_mutex_unlock(&lock_);

    updateInvalidMeasDtc(kInvalidBitCells, invalid_cell);
    if (raise_imbalance) {
        deos_dtc_raise_for_node(deos_node_id_, DEOS_DTC_BMS_CELL_IMBALANCE, imbalance_sev);
    } else if (clear_imbalance) {
        deos_dtc_set_inactive_for_node(deos_node_id_, DEOS_DTC_BMS_CELL_IMBALANCE);
    }
    promoteToStandbyIfInit();
}

void BmsDevice::updateCellTemps(const DalyCellTemps &info) {
    if (info.frame_index == 0U) {
        return;
    }

    const int64_t now_ms = k_uptime_get();
    bool invalid_temp = false;

    k_mutex_lock(&lock_, K_FOREVER);
    const uint16_t base_idx = static_cast<uint16_t>(info.frame_index - 1U) * 7U;
    for (uint16_t i = 0U; i < 7U; i++) {
        const uint16_t slot = base_idx + i;
        if (slot < BMS_MAX_TEMP_SENSORS) {
            status_.temp_valid[slot] = info.valid[i];
            if (info.valid[i]) {
                status_.temperatures_dC[slot] = info.temp_dC[i];
                if (info.temp_dC[i] < BMS_TEMP_MIN_VALID_DC ||
                    info.temp_dC[i] > BMS_TEMP_MAX_VALID_DC) {
                    invalid_temp = true;
                }
            }
        }
    }

    uint8_t valid_count = 0U;
    int16_t max_temp = INT16_MIN;
    for (uint8_t i = 0U; i < BMS_MAX_TEMP_SENSORS; i++) {
        if (status_.temp_valid[i]) {
            valid_count = static_cast<uint8_t>(i + 1U);
            if (status_.temperatures_dC[i] > max_temp) {
                max_temp = status_.temperatures_dC[i];
            }
        }
    }
    if (valid_count > 0U) {
        status_.pack_info.temperature_sensor_count = valid_count;
        status_.pack_info.bms_temperature = max_temp;
    }

    (void)markRxLocked(now_ms);
    k_mutex_unlock(&lock_);

    updateInvalidMeasDtc(kInvalidBitCellTemps, invalid_temp);
    promoteToStandbyIfInit();
}

void BmsDevice::updateBalancingState(const DalyBalancingState &info) {
    const int64_t now_ms = k_uptime_get();

    k_mutex_lock(&lock_, K_FOREVER);
    status_.balancing_mode = info.state;
    (void)markRxLocked(now_ms);
    k_mutex_unlock(&lock_);

    promoteToStandbyIfInit();
}

void BmsDevice::updateBalancingCells(const DalyBalancingCells &info) {
    const int64_t now_ms = k_uptime_get();

    k_mutex_lock(&lock_, K_FOREVER);
    status_.balancing_mask = info.cell_mask;
    (void)markRxLocked(now_ms);
    k_mutex_unlock(&lock_);

    promoteToStandbyIfInit();
}

void BmsDevice::updateAlarms(const DalyAlarmInfo &info) {
    const int64_t now_ms = k_uptime_get();
    const uint8_t new_mask = pack_alarm_mask(info);

    k_mutex_lock(&lock_, K_FOREVER);
    const uint8_t prev_mask = active_alarms_mask_;
    active_alarms_mask_ = new_mask;
    (void)markRxLocked(now_ms);
    k_mutex_unlock(&lock_);

    /* Edge-triggered DTC transitions + re-assertion if CLEAR_DTCS wiped a still-active alarm */
    const uint8_t changed = static_cast<uint8_t>(prev_mask ^ new_mask);
    if (changed != 0U || new_mask != 0U) {
        for (const auto &entry : kAlarmMappings) {
            const uint8_t bit_mask = static_cast<uint8_t>(1U << entry.bit);
            if ((new_mask & bit_mask) != 0U) {
                if ((changed & bit_mask) != 0U ||
                    !deos_dtc_is_active_for_node(deos_node_id_, entry.dtc_id)) {
                    deos_dtc_raise_for_node(deos_node_id_, entry.dtc_id, entry.severity);
                }
            } else if ((changed & bit_mask) != 0U) {
                deos_dtc_set_inactive_for_node(deos_node_id_, entry.dtc_id);
            }
        }
    }

    if ((new_mask & kCriticalAlarmMask) == 0U) {
        promoteToStandbyIfInit();
    }
}
