#include "SteeringParamStore.hpp"

#include <errno.h>
#include <math.h>
#include <string.h>
#include <deos/deos_cal.h>
#include <deos/deos_codec.h>
#include <deos/deos_fault.h>
#include <deos/deos_state.h>
#include <deos/deos_storage.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(steering_params, LOG_LEVEL_INF);

namespace steering::app {

SteeringParamStore::SteeringParamStore(domain::SteeringPositionEstimator &estimator,
                                       domain::SteeringController &controller)
    : estimator_(estimator), controller_(controller) {
    k_mutex_init(&cfg_lock_);
    nvs_work_ctx_.owner = this;
    k_work_init(&nvs_work_ctx_.work, &SteeringParamStore::nvs_work_handler);
}

bool SteeringParamStore::is_broadcast_msg(const deos_message_t *msg) {
    return (msg == nullptr ||
            msg->destination == DEOS_NODE_GLOBAL_BROADCAST ||
            msg->destination == DEOS_NODE_CAN_BROADCAST);
}

bool SteeringParamStore::is_operator_source(deos_node_id_t source) {
    return (source == DEOS_NODE_GROUND_CONTROL ||
            source == DEOS_NODE_TEXTUAL ||
            source == DEOS_NODE_DIAG_TOOL);
}

bool SteeringParamStore::is_config_write_allowed_in_state(deos_state_t state) {
    return (state == DEOS_STATE_INIT ||
            state == DEOS_STATE_STANDBY ||
            state == DEOS_STATE_SAFE ||
            state == DEOS_STATE_FAULT);
}

bool SteeringParamStore::is_runtime_cfg_valid(const domain::SteeringPersistedConfigV2 &cfg) {
    if (cfg.min_angle_cdeg < domain::kMinAllowedAngleCdeg ||
        cfg.max_angle_cdeg > domain::kMaxAllowedAngleCdeg ||
        cfg.min_angle_cdeg >= cfg.max_angle_cdeg) {
        return false;
    }
    if (cfg.deadband_cdeg > domain::kMaxDeadbandCdeg) {
        return false;
    }
    if (cfg.current_limit_deci_a < domain::kMinCurrentLimDa ||
        cfg.current_limit_deci_a > domain::kMaxCurrentLimDa) {
        return false;
    }
    if (cfg.cmd_timeout_ms < domain::kMinCmdTimeoutMs ||
        cfg.cmd_timeout_ms > domain::kMaxCmdTimeoutMs) {
        return false;
    }
    return true;
}

void SteeringParamStore::put_f32_le(uint8_t *dst, float val) {
    uint32_t bits = 0U;
    memcpy(&bits, &val, sizeof(bits));
    deos_put_u32_le(dst, bits);
}

float SteeringParamStore::get_f32_le(const uint8_t *src) {
    const uint32_t bits = deos_get_u32_le(src);
    float val = 0.0f;
    memcpy(&val, &bits, sizeof(val));
    return val;
}

void SteeringParamStore::apply_runtime_cfg(const domain::SteeringPersistedConfigV2 &cfg) {
    k_mutex_lock(&cfg_lock_, K_FOREVER);
    min_angle_cdeg_       = cfg.min_angle_cdeg;
    max_angle_cdeg_       = cfg.max_angle_cdeg;
    kp_centi_             = cfg.kp_centi;
    ki_centi_             = cfg.ki_centi;
    kd_centi_             = cfg.kd_centi;
    deadband_cdeg_        = cfg.deadband_cdeg;
    current_limit_deci_a_ = cfg.current_limit_deci_a;
    cmd_timeout_ms_       = cfg.cmd_timeout_ms;
    k_mutex_unlock(&cfg_lock_);

    controller_.set_angle_limits(cfg.min_angle_cdeg, cfg.max_angle_cdeg);
    controller_.set_pid(cfg.kp_centi, cfg.ki_centi, cfg.kd_centi, cfg.deadband_cdeg);
    controller_.set_safety_limits(cfg.current_limit_deci_a, cfg.cmd_timeout_ms);
}

void SteeringParamStore::reset_runtime_defaults() {
    k_mutex_lock(&cfg_lock_, K_FOREVER);
    min_angle_cdeg_       = domain::kDefaultMinAngleCdeg;
    max_angle_cdeg_       = domain::kDefaultMaxAngleCdeg;
    kp_centi_             = domain::kDefaultPidKpCenti;
    ki_centi_             = domain::kDefaultPidKiCenti;
    kd_centi_             = domain::kDefaultPidKdCenti;
    deadband_cdeg_        = domain::kDefaultDeadbandCdeg;
    current_limit_deci_a_ = domain::kDefaultCurrentLimDa;
    cmd_timeout_ms_       = domain::kDefaultCmdTimeoutMs;
    k_mutex_unlock(&cfg_lock_);

    controller_.restore_defaults();
}

void SteeringParamStore::sync_config_faults(bool cpr_mismatch) {
    if (cpr_mismatch) {
        deos_fault_raise(STEERING_FAULT_CPR_MISMATCH, DEOS_FAULT_SEVERITY_ERROR);
    } else {
        deos_fault_clear(STEERING_FAULT_CPR_MISMATCH);
    }

    if (estimator_.is_configured()) {
        if (!cpr_mismatch) {
            deos_fault_clear(DEOS_FAULT_INVALID_CONFIGURATION);
        }
    } else {
        deos_fault_raise(DEOS_FAULT_INVALID_CONFIGURATION, DEOS_FAULT_SEVERITY_ERROR);
    }
}

void SteeringParamStore::init() {
    reset_runtime_defaults();

    const int st_rc = deos_storage_init();
    if (st_rc != 0) {
        LOG_WRN("Steering NVS storage init returned %d", st_rc);
    }

    /* Clean up any legacy NVS record left under the routine ID from earlier WIP (#22) */
    (void)deos_storage_delete(DEOS_CAL_ROUTINE_STEERING_ZERO_CENTER);

    /* Load schema v2 full record, falling back seamlessly to schema v1 mechanical record */
    domain::SteeringPersistedConfigV2 stored_v2{};
    int load_rc = deos_storage_load(kHwCfgNvsKey,
                                    kHwCfgSchemaVerV2,
                                    &stored_v2, sizeof(stored_v2));
    if (load_rc == 0) {
        bool cpr_mismatch = false;
        const int apply_rc = estimator_.set_hw_config(stored_v2.hw, &cpr_mismatch);
        if (apply_rc == 0 && !cpr_mismatch && is_runtime_cfg_valid(stored_v2)) {
            apply_runtime_cfg(stored_v2);
            sync_config_faults(false);
            LOG_INF("Loaded GCS steering config (v2) from NVS (CPR=%u)",
                    stored_v2.hw.encoder_cpr);
            return;
        }
        LOG_ERR("NVS v2 steering config invalid or mismatches HW CPR (rc=%d, mismatch=%d)",
                apply_rc, cpr_mismatch ? 1 : 0);
        estimator_.reset_hw_config();
        sync_config_faults(cpr_mismatch);
        return;
    }

    if (load_rc == -EBADMSG) {
        domain::SteeringHwConfig stored_v1{};
        const int v1_rc = deos_storage_load(kHwCfgNvsKey,
                                            kHwCfgSchemaVerV1,
                                            &stored_v1, sizeof(stored_v1));
        if (v1_rc == 0) {
            bool cpr_mismatch = false;
            const int apply_rc = estimator_.set_hw_config(stored_v1, &cpr_mismatch);
            if (apply_rc == 0 && !cpr_mismatch) {
                sync_config_faults(false);
                LOG_INF("Migrated GCS mechanical config (v1) from NVS (CPR=%u)",
                        stored_v1.encoder_cpr);
            } else {
                LOG_ERR("NVS v1 mechanical config invalid or mismatches HW CPR (rc=%d, mismatch=%d)",
                        apply_rc, cpr_mismatch ? 1 : 0);
                estimator_.reset_hw_config();
                sync_config_faults(cpr_mismatch);
            }
            return;
        }
    }

    if (load_rc == -EBADMSG) {
        LOG_ERR("Corrupt steering config in NVS; keeping unconfigured (0/NaN)");
        deos_fault_raise(DEOS_FAULT_CAL_DATA_CORRUPT, DEOS_FAULT_SEVERITY_ERROR);
        deos_fault_raise(DEOS_FAULT_INVALID_CONFIGURATION, DEOS_FAULT_SEVERITY_ERROR);
    } else {
        LOG_WRN("No GCS mechanical config in NVS (0/NaN); holding INVALID_CONFIGURATION");
        deos_fault_raise(DEOS_FAULT_INVALID_CONFIGURATION, DEOS_FAULT_SEVERITY_ERROR);
    }
}

void SteeringParamStore::register_handlers() {
    deos_register_handler(DEOS_CLASS_REQUEST, DEOS_SERVICE_STEERING,
                          DEOS_CMD_GET_PARAMETER, &SteeringParamStore::get_parameter_cb, this);
    deos_register_handler(DEOS_CLASS_CONFIG, DEOS_SERVICE_STEERING,
                          DEOS_CMD_GET_PARAMETER, &SteeringParamStore::get_parameter_cb, this);
    deos_register_handler(DEOS_CLASS_CONFIG, DEOS_SERVICE_STEERING,
                          DEOS_CMD_SET_PARAMETER, &SteeringParamStore::set_parameter_cb, this);
    deos_register_handler(DEOS_CLASS_CONFIG, DEOS_SERVICE_STEERING,
                          DEOS_CMD_SAVE_PARAMETERS, &SteeringParamStore::save_parameters_cb, this);
    deos_register_handler(DEOS_CLASS_CONFIG, DEOS_SERVICE_STEERING,
                          DEOS_CMD_RESTORE_DEFAULTS, &SteeringParamStore::restore_defaults_cb, this);
}

void SteeringParamStore::get_angle_limits(int16_t &out_min_cdeg, int16_t &out_max_cdeg) const {
    k_mutex_lock(&cfg_lock_, K_FOREVER);
    out_min_cdeg = min_angle_cdeg_;
    out_max_cdeg = max_angle_cdeg_;
    k_mutex_unlock(&cfg_lock_);
}

int SteeringParamStore::get_parameter_cb(const deos_message_t *msg, void *user_data) {
    return static_cast<SteeringParamStore *>(user_data)->handle_get_parameter(msg);
}

int SteeringParamStore::set_parameter_cb(const deos_message_t *msg, void *user_data) {
    return static_cast<SteeringParamStore *>(user_data)->handle_set_parameter(msg);
}

int SteeringParamStore::save_parameters_cb(const deos_message_t *msg, void *user_data) {
    return static_cast<SteeringParamStore *>(user_data)->handle_save_parameters(msg);
}

int SteeringParamStore::restore_defaults_cb(const deos_message_t *msg, void *user_data) {
    return static_cast<SteeringParamStore *>(user_data)->handle_restore_defaults(msg);
}

void SteeringParamStore::nvs_work_handler(struct k_work *work) {
    if (work == nullptr) {
        return;
    }
    auto *ctx = CONTAINER_OF(work, NvsWorkContext, work);
    if (ctx->owner != nullptr) {
        ctx->owner->execute_nvs_work();
    }
}

void SteeringParamStore::execute_nvs_work() {
    k_mutex_lock(&cfg_lock_, K_FOREVER);
    const NvsOp op = pending_nvs_op_;
    const deos_message_t req = pending_nvs_req_;
    const domain::SteeringPersistedConfigV2 cfg = pending_nvs_cfg_;
    k_mutex_unlock(&cfg_lock_);

    if (op == NvsOp::SAVE) {
        const int rc = deos_storage_save(kHwCfgNvsKey, kHwCfgSchemaVerV2, &cfg, sizeof(cfg));
        if (rc != 0) {
            LOG_ERR("Failed to save steering parameters to NVS: %d", rc);
            deos_fault_raise(DEOS_FAULT_LOCAL_STORAGE_ERROR, DEOS_FAULT_SEVERITY_ERROR);
            deos_send_response(&req, DEOS_RESULT_INTERNAL_ERROR, nullptr, 0);
        } else {
            deos_fault_clear(DEOS_FAULT_LOCAL_STORAGE_ERROR);
            deos_fault_clear(DEOS_FAULT_INVALID_CONFIGURATION);
            deos_fault_clear(DEOS_FAULT_CAL_DATA_CORRUPT);
            LOG_INF("Saved GCS steering parameters (v2) to NVS (CPR=%u)", cfg.hw.encoder_cpr);
            deos_send_response(&req, DEOS_RESULT_SUCCESS, nullptr, 0);
        }
    } else if (op == NvsOp::RESTORE_DELETE) {
        const int rc = deos_storage_delete(kHwCfgNvsKey);
        if (rc != 0 && rc != -ENOENT) {
            LOG_ERR("Failed to delete steering parameters from NVS: %d", rc);
            deos_fault_raise(DEOS_FAULT_LOCAL_STORAGE_ERROR, DEOS_FAULT_SEVERITY_ERROR);
            deos_send_response(&req, DEOS_RESULT_INTERNAL_ERROR, nullptr, 0);
        } else {
            LOG_INF("Cleared NVS parameters & restored defaults; mechanical config now 0/NaN");
            deos_send_response(&req, DEOS_RESULT_SUCCESS, nullptr, 0);
        }
    }

    k_mutex_lock(&cfg_lock_, K_FOREVER);
    pending_nvs_op_ = NvsOp::NONE;
    nvs_busy_       = false;
    k_mutex_unlock(&cfg_lock_);
}

int SteeringParamStore::handle_get_parameter(const deos_message_t *msg) {
    if (is_broadcast_msg(msg)) {
        return 0;
    }

    if (msg->payload_len != 2U) {
        deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0);
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    const uint16_t param_id = deos_get_u16_le(&msg->payload[0]);
    uint8_t resp[6] = {};
    deos_put_u16_le(&resp[0], param_id);
    uint8_t resp_len = 0U;

    const domain::SteeringHwConfig hw = estimator_.get_hw_config();

    k_mutex_lock(&cfg_lock_, K_FOREVER);
    const int16_t min_a  = min_angle_cdeg_;
    const int16_t max_a  = max_angle_cdeg_;
    const uint16_t kp    = kp_centi_;
    const uint16_t ki    = ki_centi_;
    const uint16_t kd    = kd_centi_;
    const uint16_t db    = deadband_cdeg_;
    const uint16_t clim  = current_limit_deci_a_;
    const uint16_t tout  = cmd_timeout_ms_;
    k_mutex_unlock(&cfg_lock_);

    switch (param_id) {
    case DEOS_PARAM_STEERING_ENCODER_CPR:
        deos_put_u32_le(&resp[2], hw.encoder_cpr); /* 0 when unconfigured */
        resp_len = 6U;
        break;
    case DEOS_PARAM_STEERING_GEARBOX_RATIO:
        put_f32_le(&resp[2], hw.gearbox_ratio);    /* IEEE-754 NaN when unconfigured */
        resp_len = 6U;
        break;
    case DEOS_PARAM_STEERING_RATIO_WEIGHT:
        put_f32_le(&resp[2], hw.ratio_weight);     /* IEEE-754 NaN when unconfigured */
        resp_len = 6U;
        break;
    case DEOS_PARAM_STEERING_PID_KP:
        deos_put_u16_le(&resp[2], kp);
        resp_len = 4U;
        break;
    case DEOS_PARAM_STEERING_PID_KI:
        deos_put_u16_le(&resp[2], ki);
        resp_len = 4U;
        break;
    case DEOS_PARAM_STEERING_PID_KD:
        deos_put_u16_le(&resp[2], kd);
        resp_len = 4U;
        break;
    case DEOS_PARAM_STEERING_DEADBAND:
        deos_put_u16_le(&resp[2], db);
        resp_len = 4U;
        break;
    case DEOS_PARAM_STEERING_MIN_ANGLE:
        deos_put_i16_le(&resp[2], min_a);
        resp_len = 4U;
        break;
    case DEOS_PARAM_STEERING_MAX_ANGLE:
        deos_put_i16_le(&resp[2], max_a);
        resp_len = 4U;
        break;
    case DEOS_PARAM_STEERING_CURRENT_LIMIT:
        deos_put_u16_le(&resp[2], clim);
        resp_len = 4U;
        break;
    case DEOS_PARAM_STEERING_TRACK_TIMEOUT_MS:
        deos_put_u16_le(&resp[2], tout);
        resp_len = 4U;
        break;
    default:
        deos_send_response(msg, DEOS_RESULT_UNSUPPORTED, nullptr, 0);
        return DEOS_RESULT_UNSUPPORTED;
    }

    deos_send_response(msg, DEOS_RESULT_SUCCESS, resp, resp_len);
    return 0;
}

int SteeringParamStore::handle_set_parameter(const deos_message_t *msg) {
    if (is_broadcast_msg(msg)) {
        return 0;
    }

    if (!is_operator_source(msg->source)) {
        LOG_WRN("SET_PARAMETER rejected from non-operator source 0x%02X", msg->source);
        deos_send_response(msg, DEOS_RESULT_NOT_ALLOWED, nullptr, 0);
        return DEOS_RESULT_NOT_ALLOWED;
    }

    const deos_state_t cur_state = deos_state_get();
    if (!is_config_write_allowed_in_state(cur_state)) {
        deos_send_response(msg, DEOS_RESULT_NOT_ALLOWED, nullptr, 0);
        return DEOS_RESULT_NOT_ALLOWED;
    }

    if (msg->payload_len < 4U) {
        deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0);
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    const uint16_t param_id = deos_get_u16_le(&msg->payload[0]);
    const uint8_t *val_bytes = &msg->payload[2];
    const uint8_t val_len = static_cast<uint8_t>(msg->payload_len - 2U);

    domain::SteeringHwConfig hw = estimator_.get_hw_config();
    bool hw_modified = false;

    switch (param_id) {
    case DEOS_PARAM_STEERING_ENCODER_CPR: {
        if (val_len != 4U) {
            deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0);
            return DEOS_RESULT_INVALID_PARAMETER;
        }
        const uint32_t cpr = deos_get_u32_le(val_bytes);
        if (cpr == 0U) {
            deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, nullptr, 0);
            return DEOS_RESULT_OUT_OF_RANGE;
        }
        hw.encoder_cpr = cpr;
        hw_modified = true;
        break;
    }
    case DEOS_PARAM_STEERING_GEARBOX_RATIO: {
        if (val_len != 4U) {
            deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0);
            return DEOS_RESULT_INVALID_PARAMETER;
        }
        const float gr = get_f32_le(val_bytes);
        if (!isfinite(gr) ||
            gr < domain::kMinGearboxRatio || gr > domain::kMaxGearboxRatio) {
            deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, nullptr, 0);
            return DEOS_RESULT_OUT_OF_RANGE;
        }
        hw.gearbox_ratio = gr;
        hw_modified = true;
        break;
    }
    case DEOS_PARAM_STEERING_RATIO_WEIGHT: {
        if (val_len != 4U) {
            deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0);
            return DEOS_RESULT_INVALID_PARAMETER;
        }
        const float w = get_f32_le(val_bytes);
        if (!isfinite(w) ||
            w < domain::kMinRatioWeight || w > domain::kMaxRatioWeight) {
            deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, nullptr, 0);
            return DEOS_RESULT_OUT_OF_RANGE;
        }
        hw.ratio_weight = w;
        hw_modified = true;
        break;
    }
    case DEOS_PARAM_STEERING_PID_KP:
    case DEOS_PARAM_STEERING_PID_KI:
    case DEOS_PARAM_STEERING_PID_KD:
    case DEOS_PARAM_STEERING_DEADBAND: {
        if (val_len != 2U) {
            deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0);
            return DEOS_RESULT_INVALID_PARAMETER;
        }
        const uint16_t v = deos_get_u16_le(val_bytes);
        if (param_id == DEOS_PARAM_STEERING_DEADBAND && v > domain::kMaxDeadbandCdeg) {
            deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, nullptr, 0);
            return DEOS_RESULT_OUT_OF_RANGE;
        }
        k_mutex_lock(&cfg_lock_, K_FOREVER);
        if (param_id == DEOS_PARAM_STEERING_PID_KP) {
            kp_centi_ = v;
        } else if (param_id == DEOS_PARAM_STEERING_PID_KI) {
            ki_centi_ = v;
        } else if (param_id == DEOS_PARAM_STEERING_PID_KD) {
            kd_centi_ = v;
        } else {
            deadband_cdeg_ = v;
        }
        const uint16_t kp = kp_centi_;
        const uint16_t ki = ki_centi_;
        const uint16_t kd = kd_centi_;
        const uint16_t db = deadband_cdeg_;
        k_mutex_unlock(&cfg_lock_);
        controller_.set_pid(kp, ki, kd, db);
        break;
    }
    case DEOS_PARAM_STEERING_MIN_ANGLE: {
        if (val_len != 2U) {
            deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0);
            return DEOS_RESULT_INVALID_PARAMETER;
        }
        const int16_t v = deos_get_i16_le(val_bytes);
        k_mutex_lock(&cfg_lock_, K_FOREVER);
        if (v < domain::kMinAllowedAngleCdeg || v >= max_angle_cdeg_) {
            k_mutex_unlock(&cfg_lock_);
            deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, nullptr, 0);
            return DEOS_RESULT_OUT_OF_RANGE;
        }
        min_angle_cdeg_ = v;
        const int16_t min_a = min_angle_cdeg_;
        const int16_t max_a = max_angle_cdeg_;
        k_mutex_unlock(&cfg_lock_);
        controller_.set_angle_limits(min_a, max_a);
        break;
    }
    case DEOS_PARAM_STEERING_MAX_ANGLE: {
        if (val_len != 2U) {
            deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0);
            return DEOS_RESULT_INVALID_PARAMETER;
        }
        const int16_t v = deos_get_i16_le(val_bytes);
        k_mutex_lock(&cfg_lock_, K_FOREVER);
        if (v > domain::kMaxAllowedAngleCdeg || v <= min_angle_cdeg_) {
            k_mutex_unlock(&cfg_lock_);
            deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, nullptr, 0);
            return DEOS_RESULT_OUT_OF_RANGE;
        }
        max_angle_cdeg_ = v;
        const int16_t min_a = min_angle_cdeg_;
        const int16_t max_a = max_angle_cdeg_;
        k_mutex_unlock(&cfg_lock_);
        controller_.set_angle_limits(min_a, max_a);
        break;
    }
    case DEOS_PARAM_STEERING_CURRENT_LIMIT: {
        if (val_len != 2U) {
            deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0);
            return DEOS_RESULT_INVALID_PARAMETER;
        }
        const uint16_t v = deos_get_u16_le(val_bytes);
        if (v < domain::kMinCurrentLimDa || v > domain::kMaxCurrentLimDa) {
            deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, nullptr, 0);
            return DEOS_RESULT_OUT_OF_RANGE;
        }
        k_mutex_lock(&cfg_lock_, K_FOREVER);
        current_limit_deci_a_ = v;
        const uint16_t clim = current_limit_deci_a_;
        const uint16_t tout = cmd_timeout_ms_;
        k_mutex_unlock(&cfg_lock_);
        controller_.set_safety_limits(clim, tout);
        break;
    }
    case DEOS_PARAM_STEERING_TRACK_TIMEOUT_MS: {
        if (val_len != 2U) {
            deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0);
            return DEOS_RESULT_INVALID_PARAMETER;
        }
        const uint16_t v = deos_get_u16_le(val_bytes);
        if (v < domain::kMinCmdTimeoutMs || v > domain::kMaxCmdTimeoutMs) {
            deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, nullptr, 0);
            return DEOS_RESULT_OUT_OF_RANGE;
        }
        k_mutex_lock(&cfg_lock_, K_FOREVER);
        cmd_timeout_ms_ = v;
        const uint16_t clim = current_limit_deci_a_;
        const uint16_t tout = cmd_timeout_ms_;
        k_mutex_unlock(&cfg_lock_);
        controller_.set_safety_limits(clim, tout);
        break;
    }
    default:
        deos_send_response(msg, DEOS_RESULT_UNSUPPORTED, nullptr, 0);
        return DEOS_RESULT_UNSUPPORTED;
    }

    if (hw_modified) {
        bool cpr_mismatch = false;
        const int rc = estimator_.set_hw_config(hw, &cpr_mismatch);
        sync_config_faults(cpr_mismatch);
        if (cpr_mismatch) {
            deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0);
            return DEOS_RESULT_INVALID_PARAMETER;
        }
        if (rc == -EINVAL) {
            deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, nullptr, 0);
            return DEOS_RESULT_OUT_OF_RANGE;
        }
    }

    deos_send_response(msg, DEOS_RESULT_SUCCESS, nullptr, 0);
    return 0;
}

int SteeringParamStore::handle_save_parameters(const deos_message_t *msg) {
    if (is_broadcast_msg(msg)) {
        return 0;
    }

    if (!is_operator_source(msg->source)) {
        LOG_WRN("SAVE_PARAMETERS rejected from non-operator source 0x%02X", msg->source);
        deos_send_response(msg, DEOS_RESULT_NOT_ALLOWED, nullptr, 0);
        return DEOS_RESULT_NOT_ALLOWED;
    }

    const deos_state_t cur_state = deos_state_get();
    if (!is_config_write_allowed_in_state(cur_state)) {
        LOG_WRN("SAVE_PARAMETERS rejected in state %s", deos_state_name(cur_state));
        deos_send_response(msg, DEOS_RESULT_NOT_ALLOWED, nullptr, 0);
        return DEOS_RESULT_NOT_ALLOWED;
    }

    if (msg->payload_len != 0U) {
        deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0);
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    /* #21: Persist configuration to Flash ONLY on explicit GCS command when complete */
    if (!estimator_.is_configured()) {
        LOG_WRN("SAVE_PARAMETERS rejected: mechanical constants still incomplete (0/NaN)");
        deos_send_response(msg, DEOS_RESULT_NOT_READY, nullptr, 0);
        return DEOS_RESULT_NOT_READY;
    }

    const domain::SteeringHwConfig hw = estimator_.get_hw_config();
    const uint32_t hw_cpr = estimator_.hw_encoder_cpr();
    if (hw_cpr > 0U && hw.encoder_cpr != hw_cpr) {
        LOG_ERR("SAVE_PARAMETERS rejected: encoder_cpr (%u) != HW encoder CPR (%u)",
                hw.encoder_cpr, hw_cpr);
        sync_config_faults(true);
        deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0);
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    k_mutex_lock(&cfg_lock_, K_FOREVER);
    if (nvs_busy_) {
        k_mutex_unlock(&cfg_lock_);
        deos_send_response(msg, DEOS_RESULT_BUSY, nullptr, 0);
        return DEOS_RESULT_BUSY;
    }

    pending_nvs_cfg_.hw                   = hw;
    pending_nvs_cfg_.min_angle_cdeg       = min_angle_cdeg_;
    pending_nvs_cfg_.max_angle_cdeg       = max_angle_cdeg_;
    pending_nvs_cfg_.kp_centi             = kp_centi_;
    pending_nvs_cfg_.ki_centi             = ki_centi_;
    pending_nvs_cfg_.kd_centi             = kd_centi_;
    pending_nvs_cfg_.deadband_cdeg        = deadband_cdeg_;
    pending_nvs_cfg_.current_limit_deci_a = current_limit_deci_a_;
    pending_nvs_cfg_.cmd_timeout_ms       = cmd_timeout_ms_;
    pending_nvs_req_                      = *msg;
    pending_nvs_op_                       = NvsOp::SAVE;
    nvs_busy_                             = true;
    k_mutex_unlock(&cfg_lock_);

    k_work_submit(&nvs_work_ctx_.work);
    return 0;
}

int SteeringParamStore::handle_restore_defaults(const deos_message_t *msg) {
    if (is_broadcast_msg(msg)) {
        return 0;
    }

    if (!is_operator_source(msg->source)) {
        LOG_WRN("RESTORE_DEFAULTS rejected from non-operator source 0x%02X", msg->source);
        deos_send_response(msg, DEOS_RESULT_NOT_ALLOWED, nullptr, 0);
        return DEOS_RESULT_NOT_ALLOWED;
    }

    const deos_state_t cur_state = deos_state_get();
    if (!is_config_write_allowed_in_state(cur_state)) {
        deos_send_response(msg, DEOS_RESULT_NOT_ALLOWED, nullptr, 0);
        return DEOS_RESULT_NOT_ALLOWED;
    }

    if (msg->payload_len != 0U) {
        deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0);
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    k_mutex_lock(&cfg_lock_, K_FOREVER);
    if (nvs_busy_) {
        k_mutex_unlock(&cfg_lock_);
        deos_send_response(msg, DEOS_RESULT_BUSY, nullptr, 0);
        return DEOS_RESULT_BUSY;
    }
    pending_nvs_req_ = *msg;
    pending_nvs_op_  = NvsOp::RESTORE_DELETE;
    nvs_busy_        = true;
    k_mutex_unlock(&cfg_lock_);

    controller_.stop();
    reset_runtime_defaults();
    estimator_.reset_hw_config();
    sync_config_faults(false);

    k_work_submit(&nvs_work_ctx_.work);
    return 0;
}

} // namespace steering::app
