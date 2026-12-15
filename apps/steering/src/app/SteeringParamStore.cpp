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

LOG_MODULE_REGISTER(steering_params, LOG_LEVEL_INF);

namespace steering::app {

SteeringParamStore::SteeringParamStore(domain::SteeringPositionEstimator &estimator,
                                       domain::SteeringController &controller)
    : estimator_(estimator), controller_(controller) {
    k_mutex_init(&cfg_lock_);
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

void SteeringParamStore::init() {
    const int st_rc = deos_storage_init();
    if (st_rc != 0) {
        LOG_WRN("Steering NVS storage init returned %d", st_rc);
    }

    /* Clean up any legacy NVS record left under the routine ID from earlier WIP (#22) */
    (void)deos_storage_delete(DEOS_CAL_ROUTINE_STEERING_ZERO_CENTER);

    /* #21: Load GCS-configured mechanical constants from NVS if present; otherwise stay 0/NaN */
    domain::SteeringHwConfig stored_hw{};
    const int load_rc = deos_storage_load(kHwCfgNvsKey,
                                          kHwCfgSchemaVer,
                                          &stored_hw, sizeof(stored_hw));
    if (load_rc == 0) {
        bool cpr_mismatch = false;
        const int apply_rc = estimator_.set_hw_config(stored_hw, &cpr_mismatch);
        if (apply_rc == 0 && !cpr_mismatch) {
            LOG_INF("Loaded GCS mechanical config from NVS (CPR=%u)", stored_hw.encoder_cpr);
        } else {
            LOG_ERR("NVS mechanical config invalid or mismatches HW encoder CPR (rc=%d, mismatch=%d)",
                    apply_rc, cpr_mismatch ? 1 : 0);
            update_config_fault_state(cpr_mismatch);
        }
    } else if (load_rc == -EBADMSG) {
        LOG_ERR("Corrupt mechanical config in NVS; keeping 0/NaN");
        deos_fault_raise(DEOS_FAULT_CAL_DATA_CORRUPT, DEOS_FAULT_SEVERITY_ERROR);
        deos_fault_raise(DEOS_FAULT_INVALID_CONFIGURATION, DEOS_FAULT_SEVERITY_ERROR);
    } else {
        LOG_WRN("No GCS mechanical config in NVS (0/NaN); raising INVALID_CONFIGURATION");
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

void SteeringParamStore::update_config_fault_state(bool cpr_mismatch) {
    if (cpr_mismatch) {
        deos_fault_raise(STEERING_FAULT_CPR_MISMATCH, DEOS_FAULT_SEVERITY_ERROR);
        return;
    }

    if (estimator_.is_configured()) {
        deos_fault_clear(DEOS_FAULT_INVALID_CONFIGURATION);
    } else {
        deos_fault_raise(DEOS_FAULT_INVALID_CONFIGURATION, DEOS_FAULT_SEVERITY_ERROR);
    }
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

int SteeringParamStore::handle_get_parameter(const deos_message_t *msg) {
    if (msg->payload_len < 2U) {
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
    const deos_state_t cur_state = deos_state_get();
    if (cur_state == DEOS_STATE_ACTIVE || cur_state == DEOS_STATE_READY) {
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
        if (val_len < 4U) {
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
        if (val_len < 4U) {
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
        if (val_len < 4U) {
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
        const uint16_t v = deos_get_u16_le(val_bytes);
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
        const int16_t v = deos_get_i16_le(val_bytes);
        k_mutex_lock(&cfg_lock_, K_FOREVER);
        if (v >= max_angle_cdeg_) {
            k_mutex_unlock(&cfg_lock_);
            deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, nullptr, 0);
            return DEOS_RESULT_OUT_OF_RANGE;
        }
        min_angle_cdeg_ = v;
        k_mutex_unlock(&cfg_lock_);
        break;
    }
    case DEOS_PARAM_STEERING_MAX_ANGLE: {
        const int16_t v = deos_get_i16_le(val_bytes);
        k_mutex_lock(&cfg_lock_, K_FOREVER);
        if (v <= min_angle_cdeg_) {
            k_mutex_unlock(&cfg_lock_);
            deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, nullptr, 0);
            return DEOS_RESULT_OUT_OF_RANGE;
        }
        max_angle_cdeg_ = v;
        k_mutex_unlock(&cfg_lock_);
        break;
    }
    case DEOS_PARAM_STEERING_CURRENT_LIMIT:
    case DEOS_PARAM_STEERING_TRACK_TIMEOUT_MS: {
        const uint16_t v = deos_get_u16_le(val_bytes);
        k_mutex_lock(&cfg_lock_, K_FOREVER);
        if (param_id == DEOS_PARAM_STEERING_CURRENT_LIMIT) {
            current_limit_deci_a_ = v;
        } else {
            cmd_timeout_ms_ = v;
        }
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
        if (rc == -EINVAL) {
            deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, nullptr, 0);
            return DEOS_RESULT_OUT_OF_RANGE;
        }
        update_config_fault_state(cpr_mismatch);
    }

    deos_send_response(msg, DEOS_RESULT_SUCCESS, nullptr, 0);
    return 0;
}

int SteeringParamStore::handle_save_parameters(const deos_message_t *msg) {
    /* #21: Persist mechanical constants to Flash ONLY on explicit GCS command when complete */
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
        deos_fault_raise(STEERING_FAULT_CPR_MISMATCH, DEOS_FAULT_SEVERITY_ERROR);
        deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0);
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    const int rc = deos_storage_save(kHwCfgNvsKey, kHwCfgSchemaVer, &hw, sizeof(hw));
    if (rc != 0) {
        LOG_ERR("Failed to save mechanical parameters to NVS: %d", rc);
        deos_fault_raise(DEOS_FAULT_LOCAL_STORAGE_ERROR, DEOS_FAULT_SEVERITY_ERROR);
        deos_send_response(msg, DEOS_RESULT_INTERNAL_ERROR, nullptr, 0);
        return DEOS_RESULT_INTERNAL_ERROR;
    }

    deos_fault_clear(DEOS_FAULT_INVALID_CONFIGURATION);
    deos_fault_clear(DEOS_FAULT_CAL_DATA_CORRUPT);
    LOG_INF("Saved GCS mechanical parameters to NVS (CPR=%u)", hw.encoder_cpr);
    deos_send_response(msg, DEOS_RESULT_SUCCESS, nullptr, 0);
    return 0;
}

int SteeringParamStore::handle_restore_defaults(const deos_message_t *msg) {
    const deos_state_t cur_state = deos_state_get();
    if (cur_state == DEOS_STATE_ACTIVE || cur_state == DEOS_STATE_READY) {
        deos_send_response(msg, DEOS_RESULT_NOT_ALLOWED, nullptr, 0);
        return DEOS_RESULT_NOT_ALLOWED;
    }

    controller_.stop();
    (void)deos_storage_delete(kHwCfgNvsKey);
    estimator_.reset_hw_config();
    deos_fault_raise(DEOS_FAULT_INVALID_CONFIGURATION, DEOS_FAULT_SEVERITY_ERROR);

    LOG_INF("Cleared NVS mechanical parameters; node returned to unconfigured (0/NaN)");
    deos_send_response(msg, DEOS_RESULT_SUCCESS, nullptr, 0);
    return 0;
}

} // namespace steering::app
