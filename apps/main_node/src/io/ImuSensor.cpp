#include "ImuSensor.hpp"

#include <deos/deos.h>
#include <deos/deos_cal.h>
#include <deos/deos_fault.h>
#include <deos/deos_state.h>
#include <deos/deos_storage.h>
#include <errno.h>
#include <limits.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(imu_sensor, LOG_LEVEL_INF);

namespace {

constexpr uint16_t kImuCalSchemaVersion = 1U;
constexpr uint16_t kImuCalValidBit      = (1U << 0);
constexpr int16_t  kGravityZ_001ms2     = 981; /* 9.81 m/s^2 in 0.01 m/s^2 */
constexpr int32_t  kMaxGyroSpread       = 250; /* 2.50 deg/s static motion guard */

constexpr int16_t clamp_i16(int32_t val) {
    if (val > INT16_MAX) {
        return INT16_MAX;
    }
    if (val < INT16_MIN) {
        return INT16_MIN;
    }
    return static_cast<int16_t>(val);
}

constexpr int16_t rounded_mean_i16(int32_t sum, int32_t count) {
    const int32_t half = count / 2;
    const int32_t mean = (sum >= 0) ? (sum + half) / count : (sum - half) / count;
    return clamp_i16(mean);
}

deos_state_t imu_state_provider(void *ctx) {
    ARG_UNUSED(ctx);
    return deos_state_get();
}

} // namespace

ImuSensor::ImuSensor(IImuDriver &driver) : driver_(driver) {
    k_mutex_init(&cal_lock_);
}

int ImuSensor::read_compensated_sample(struct deos_imu_all_payload &out) {
    const int rc = driver_.read_sample(out);
    if (rc != 0) {
        const uint16_t fault_id = driver_.last_fault_id();
        const atomic_val_t prev = atomic_set(&active_hw_fault_id_, static_cast<atomic_val_t>(fault_id));
        if (prev != static_cast<atomic_val_t>(fault_id)) {
            if (prev != 0) {
                deos_fault_set_inactive_for_node(DEOS_NODE_IMU, static_cast<uint16_t>(prev));
            }
            LOG_ERR("IMU hardware read failed (%d); raising 0x%04X", rc, fault_id);
            deos_fault_raise_for_node(DEOS_NODE_IMU, fault_id, DEOS_FAULT_SEVERITY_ERROR);
        }
        return rc;
    }

    const atomic_val_t prev = atomic_set(&active_hw_fault_id_, 0);
    if (prev != 0) {
        LOG_INF("IMU hardware communication recovered");
        deos_fault_set_inactive_for_node(DEOS_NODE_IMU, static_cast<uint16_t>(prev));
        if (!driver_.has_magnetometer()) {
            deos_fault_raise_for_node(DEOS_NODE_IMU, DEOS_FAULT_IMU_MAG_NOT_FOUND,
                                      DEOS_FAULT_SEVERITY_WARNING);
        } else {
            deos_fault_set_inactive_for_node(DEOS_NODE_IMU, DEOS_FAULT_IMU_MAG_NOT_FOUND);
        }
        if (deos_state_get_for_node(DEOS_NODE_IMU) == DEOS_STATE_INIT) {
            (void)deos_state_set_for_node(DEOS_NODE_IMU, DEOS_STATE_STANDBY);
        }
    }

    k_mutex_lock(&cal_lock_, K_FOREVER);
    const CalData cal = active_cal_;
    k_mutex_unlock(&cal_lock_);

    out.accel_x = clamp_i16(static_cast<int32_t>(out.accel_x) - cal.accel_bias_x);
    out.accel_y = clamp_i16(static_cast<int32_t>(out.accel_y) - cal.accel_bias_y);
    out.accel_z = clamp_i16(static_cast<int32_t>(out.accel_z) - cal.accel_bias_z);
    out.gyro_x  = clamp_i16(static_cast<int32_t>(out.gyro_x)  - cal.gyro_bias_x);
    out.gyro_y  = clamp_i16(static_cast<int32_t>(out.gyro_y)  - cal.gyro_bias_y);
    out.gyro_z  = clamp_i16(static_cast<int32_t>(out.gyro_z)  - cal.gyro_bias_z);
    return 0;
}

deos_result_t ImuSensor::imu_all_data_cb(const deos_message_t *req, uint8_t *out_buf,
                                         uint8_t *out_len, void *user_data) {
    auto *self = static_cast<ImuSensor *>(user_data);
    if (!self || !req || req->destination != DEOS_NODE_IMU || req->payload_len != 0U) {
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    struct deos_imu_all_payload sample = {};
    if (self->read_compensated_sample(sample) != 0) {
        return DEOS_RESULT_INTERNAL_ERROR;
    }

    memcpy(out_buf, &sample, sizeof(sample));
    *out_len = static_cast<uint8_t>(sizeof(sample));
    return DEOS_RESULT_SUCCESS;
}

deos_result_t ImuSensor::imu_accel_cb(const deos_message_t *req, uint8_t *out_buf,
                                      uint8_t *out_len, void *user_data) {
    auto *self = static_cast<ImuSensor *>(user_data);
    if (!self || !req || req->destination != DEOS_NODE_IMU || req->payload_len != 0U) {
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    struct deos_imu_all_payload sample = {};
    if (self->read_compensated_sample(sample) != 0) {
        return DEOS_RESULT_INTERNAL_ERROR;
    }

    struct deos_imu_vec3_payload accel = {
        .x = sample.accel_x,
        .y = sample.accel_y,
        .z = sample.accel_z,
    };
    memcpy(out_buf, &accel, sizeof(accel));
    *out_len = static_cast<uint8_t>(sizeof(accel));
    return DEOS_RESULT_SUCCESS;
}

deos_result_t ImuSensor::imu_gyro_cb(const deos_message_t *req, uint8_t *out_buf,
                                     uint8_t *out_len, void *user_data) {
    auto *self = static_cast<ImuSensor *>(user_data);
    if (!self || !req || req->destination != DEOS_NODE_IMU || req->payload_len != 0U) {
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    struct deos_imu_all_payload sample = {};
    if (self->read_compensated_sample(sample) != 0) {
        return DEOS_RESULT_INTERNAL_ERROR;
    }

    struct deos_imu_vec3_payload gyro = {
        .x = sample.gyro_x,
        .y = sample.gyro_y,
        .z = sample.gyro_z,
    };
    memcpy(out_buf, &gyro, sizeof(gyro));
    *out_len = static_cast<uint8_t>(sizeof(gyro));
    return DEOS_RESULT_SUCCESS;
}

deos_result_t ImuSensor::imu_mag_cb(const deos_message_t *req, uint8_t *out_buf,
                                    uint8_t *out_len, void *user_data) {
    auto *self = static_cast<ImuSensor *>(user_data);
    if (!self || !req || req->destination != DEOS_NODE_IMU || req->payload_len != 0U) {
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    struct deos_imu_all_payload sample = {};
    if (self->read_compensated_sample(sample) != 0) {
        return DEOS_RESULT_INTERNAL_ERROR;
    }

    struct deos_imu_vec3_payload mag = {
        .x = sample.mag_x,
        .y = sample.mag_y,
        .z = sample.mag_z,
    };
    memcpy(out_buf, &mag, sizeof(mag));
    *out_len = static_cast<uint8_t>(sizeof(mag));
    return DEOS_RESULT_SUCCESS;
}

int ImuSensor::cal_start_cb(const struct deos_calibration_start_payload *req,
                            uint16_t *out_fault_id, void *ctx) {
    auto *self = static_cast<ImuSensor *>(ctx);

    if (!self->driver_.is_ready() && self->driver_.init() != 0) {
        LOG_ERR("IMU_STATIC_BIAS rejected: GY-85 hardware is not ready");
        *out_fault_id = DEOS_FAULT_CAL_PRECONDITION_FAILED;
        return DEOS_CAL_STEP_FAILED;
    }

    self->target_samples_ = (req->arg0 >= 10 && req->arg0 <= 500)
                                ? static_cast<uint16_t>(req->arg0)
                                : 50U;
    self->sample_count_ = 0;
    self->sum_ax_ = self->sum_ay_ = self->sum_az_ = 0;
    self->sum_gx_ = self->sum_gy_ = self->sum_gz_ = 0;
    self->min_gx_ = self->min_gy_ = self->min_gz_ = INT16_MAX;
    self->max_gx_ = self->max_gy_ = self->max_gz_ = INT16_MIN;

    LOG_INF("IMU_STATIC_BIAS started (%u samples)", self->target_samples_);
    return DEOS_CAL_STEP_RUNNING;
}

int ImuSensor::cal_step_cb(uint8_t *progress_pct, uint8_t *step_id,
                           uint16_t *out_fault_id, void *ctx) {
    auto *self = static_cast<ImuSensor *>(ctx);

    struct deos_imu_all_payload raw = {};
    const int rc = self->driver_.read_sample(raw);
    if (rc != 0) {
        LOG_ERR("IMU_STATIC_BIAS aborted: sensor read failed (%d)", rc);
        *out_fault_id = self->driver_.last_fault_id();
        return DEOS_CAL_STEP_FAILED;
    }

    self->sum_ax_ += raw.accel_x;
    self->sum_ay_ += raw.accel_y;
    self->sum_az_ += (raw.accel_z - kGravityZ_001ms2);
    self->sum_gx_ += raw.gyro_x;
    self->sum_gy_ += raw.gyro_y;
    self->sum_gz_ += raw.gyro_z;

    if (raw.gyro_x < self->min_gx_) self->min_gx_ = raw.gyro_x;
    if (raw.gyro_x > self->max_gx_) self->max_gx_ = raw.gyro_x;
    if (raw.gyro_y < self->min_gy_) self->min_gy_ = raw.gyro_y;
    if (raw.gyro_y > self->max_gy_) self->max_gy_ = raw.gyro_y;
    if (raw.gyro_z < self->min_gz_) self->min_gz_ = raw.gyro_z;
    if (raw.gyro_z > self->max_gz_) self->max_gz_ = raw.gyro_z;

    self->sample_count_++;
    *step_id = 0;
    *progress_pct = static_cast<uint8_t>((self->sample_count_ * 100U) / self->target_samples_);

    if (self->sample_count_ < self->target_samples_) {
        return DEOS_CAL_STEP_RUNNING;
    }

    const int32_t spread_x = static_cast<int32_t>(self->max_gx_) - static_cast<int32_t>(self->min_gx_);
    const int32_t spread_y = static_cast<int32_t>(self->max_gy_) - static_cast<int32_t>(self->min_gy_);
    const int32_t spread_z = static_cast<int32_t>(self->max_gz_) - static_cast<int32_t>(self->min_gz_);
    if (spread_x > kMaxGyroSpread || spread_y > kMaxGyroSpread || spread_z > kMaxGyroSpread) {
        LOG_WRN("IMU_STATIC_BIAS rejected: excessive motion (gyro spread=(%d,%d,%d))",
                spread_x, spread_y, spread_z);
        *out_fault_id = DEOS_FAULT_CAL_SENSOR_NOISE;
        return DEOS_CAL_STEP_FAILED;
    }

    const int32_t n = static_cast<int32_t>(self->target_samples_);
    self->pending_cal_.accel_bias_x = rounded_mean_i16(self->sum_ax_, n);
    self->pending_cal_.accel_bias_y = rounded_mean_i16(self->sum_ay_, n);
    self->pending_cal_.accel_bias_z = rounded_mean_i16(self->sum_az_, n);
    self->pending_cal_.gyro_bias_x  = rounded_mean_i16(self->sum_gx_, n);
    self->pending_cal_.gyro_bias_y  = rounded_mean_i16(self->sum_gy_, n);
    self->pending_cal_.gyro_bias_z  = rounded_mean_i16(self->sum_gz_, n);

    LOG_INF("IMU_STATIC_BIAS computed: accel_bias=(%d,%d,%d) gyro_bias=(%d,%d,%d)",
            self->pending_cal_.accel_bias_x, self->pending_cal_.accel_bias_y,
            self->pending_cal_.accel_bias_z, self->pending_cal_.gyro_bias_x,
            self->pending_cal_.gyro_bias_y, self->pending_cal_.gyro_bias_z);
    return DEOS_CAL_STEP_DONE;
}

void ImuSensor::cal_abort_cb(void *ctx) {
    auto *self = static_cast<ImuSensor *>(ctx);
    self->sample_count_ = 0;
}

int ImuSensor::cal_save_cb(void *ctx) {
    auto *self = static_cast<ImuSensor *>(ctx);
    const int rc = deos_storage_save(DEOS_CAL_ROUTINE_IMU_STATIC_BIAS,
                                     kImuCalSchemaVersion,
                                     &self->pending_cal_, sizeof(self->pending_cal_));
    if (rc != 0) {
        return rc;
    }

    k_mutex_lock(&self->cal_lock_, K_FOREVER);
    self->active_cal_ = self->pending_cal_;
    k_mutex_unlock(&self->cal_lock_);

    deos_fault_clear_for_node(DEOS_NODE_IMU, DEOS_FAULT_CAL_UNCALIBRATED);
    deos_fault_clear_for_node(DEOS_NODE_IMU, DEOS_FAULT_CAL_DATA_CORRUPT);
    return 0;
}

int ImuSensor::cal_clear_cb(void *ctx) {
    auto *self = static_cast<ImuSensor *>(ctx);
    const int rc = deos_storage_delete(DEOS_CAL_ROUTINE_IMU_STATIC_BIAS);
    if (rc != 0 && rc != -ENOENT) {
        return rc;
    }

    k_mutex_lock(&self->cal_lock_, K_FOREVER);
    memset(&self->active_cal_, 0, sizeof(self->active_cal_));
    k_mutex_unlock(&self->cal_lock_);

    memset(&self->pending_cal_, 0, sizeof(self->pending_cal_));
    deos_fault_raise_for_node(DEOS_NODE_IMU, DEOS_FAULT_CAL_UNCALIBRATED,
                              DEOS_FAULT_SEVERITY_WARNING);
    return 0;
}

void ImuSensor::init() {
    const int node_result = deos_register_local_node(DEOS_NODE_IMU);
    if (node_result != 0) {
        LOG_ERR("Failed to register IMU node: %d", node_result);
        return;
    }

    const uint32_t imu_services = (1U << DEOS_SERVICE_SYSTEM) |
                                  (1U << DEOS_SERVICE_DIAGNOSTIC) |
                                  (1U << DEOS_SERVICE_CALIBRATION) |
                                  (1U << DEOS_SERVICE_IMU);
    deos_set_node_info_for_node(DEOS_NODE_IMU, DEOS_HW_TYPE_STM32H5, 1, 0, 0, 0, imu_services);

    int rc = deos_register_telemetry_handler_for_node(
        DEOS_NODE_IMU, DEOS_SERVICE_IMU, DEOS_CMD_IMU_ALL_DATA,
        ImuSensor::imu_all_data_cb, this);
    if (rc != 0) {
        LOG_ERR("Failed to register IMU ALL_DATA handler: %d", rc);
    }
    rc = deos_register_telemetry_handler_for_node(
        DEOS_NODE_IMU, DEOS_SERVICE_IMU, DEOS_CMD_IMU_ACCEL,
        ImuSensor::imu_accel_cb, this);
    if (rc != 0) {
        LOG_ERR("Failed to register IMU ACCEL handler: %d", rc);
    }
    rc = deos_register_telemetry_handler_for_node(
        DEOS_NODE_IMU, DEOS_SERVICE_IMU, DEOS_CMD_IMU_GYRO,
        ImuSensor::imu_gyro_cb, this);
    if (rc != 0) {
        LOG_ERR("Failed to register IMU GYRO handler: %d", rc);
    }
    rc = deos_register_telemetry_handler_for_node(
        DEOS_NODE_IMU, DEOS_SERVICE_IMU, DEOS_CMD_IMU_MAG,
        ImuSensor::imu_mag_cb, this);
    if (rc != 0) {
        LOG_ERR("Failed to register IMU MAG handler: %d", rc);
    }

    deos_cal_set_state_provider_for_node(DEOS_NODE_IMU, imu_state_provider, nullptr);

    deos_cal_routine_ops_t ops = {};
    ops.routine_id        = DEOS_CAL_ROUTINE_IMU_STATIC_BIAS;
    ops.default_timeout_s = 10;
    ops.valid_bit         = kImuCalValidBit;
    ops.start             = ImuSensor::cal_start_cb;
    ops.step              = ImuSensor::cal_step_cb;
    ops.abort             = ImuSensor::cal_abort_cb;
    ops.save              = ImuSensor::cal_save_cb;
    ops.clear             = ImuSensor::cal_clear_cb;
    deos_cal_register_routine_for_node(DEOS_NODE_IMU, &ops, this);

    /* Load persisted IMU calibration from STM32 NVS */
    CalData loaded = {};
    const int load_rc = deos_storage_load(DEOS_CAL_ROUTINE_IMU_STATIC_BIAS,
                                          kImuCalSchemaVersion,
                                          &loaded, sizeof(loaded));
    if (load_rc == 0) {
        k_mutex_lock(&cal_lock_, K_FOREVER);
        active_cal_ = loaded;
        k_mutex_unlock(&cal_lock_);
        deos_cal_set_valid_mask_for_node(DEOS_NODE_IMU, kImuCalValidBit);
        LOG_INF("Loaded IMU static bias from NVS");
    } else if (load_rc == -EBADMSG) {
        deos_fault_raise_for_node(DEOS_NODE_IMU, DEOS_FAULT_CAL_DATA_CORRUPT,
                                  DEOS_FAULT_SEVERITY_ERROR);
    } else {
        deos_fault_raise_for_node(DEOS_NODE_IMU, DEOS_FAULT_CAL_UNCALIBRATED,
                                  DEOS_FAULT_SEVERITY_WARNING);
    }

    /* Probe and configure physical GY-85 IMU hardware over I2C */
    const int hw_rc = driver_.init();
    if (hw_rc == 0) {
        atomic_set(&active_hw_fault_id_, 0);
        if (!driver_.has_magnetometer()) {
            deos_fault_raise_for_node(DEOS_NODE_IMU, DEOS_FAULT_IMU_MAG_NOT_FOUND,
                                      DEOS_FAULT_SEVERITY_WARNING);
        }
        /* IMU owns its own boot lifecycle: INIT -> STANDBY once hardware & NVS init succeed */
        (void)deos_state_set_for_node(DEOS_NODE_IMU, DEOS_STATE_STANDBY);
    } else {
        const uint16_t fault_id = driver_.last_fault_id();
        atomic_set(&active_hw_fault_id_, static_cast<atomic_val_t>(fault_id));
        LOG_ERR("IMU hardware init failed (%d, fault=0x%04X); DEOS_NODE_IMU remains in INIT until sensor recovers",
                hw_rc, fault_id);
        deos_fault_raise_for_node(DEOS_NODE_IMU, fault_id, DEOS_FAULT_SEVERITY_ERROR);
    }
}
