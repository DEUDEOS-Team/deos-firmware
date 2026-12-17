#pragma once

#include "IImuDriver.hpp"

#include <deos/deos_cal.h>
#include <stdint.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

class ImuSensor {
public:
    explicit ImuSensor(IImuDriver &driver);
    ImuSensor(const ImuSensor &) = delete;
    ImuSensor &operator=(const ImuSensor &) = delete;

    void init();

    struct CalData {
        int16_t accel_bias_x;
        int16_t accel_bias_y;
        int16_t accel_bias_z;
        int16_t gyro_bias_x;
        int16_t gyro_bias_y;
        int16_t gyro_bias_z;
    } __attribute__((packed));

    int read_compensated_sample(struct deos_sensor_imu_payload &out);

private:
    static int imu_data_request_cb(const deos_message_t *request, void *user_data);
    static int cal_start_cb(const struct deos_calibration_start_payload *req,
                            uint16_t *out_fault_id, void *ctx);
    static int cal_step_cb(uint8_t *progress_pct, uint8_t *step_id,
                           uint16_t *out_fault_id, void *ctx);
    static void cal_abort_cb(void *ctx);
    static int cal_save_cb(void *ctx);
    static int cal_clear_cb(void *ctx);

    IImuDriver &driver_;
    mutable struct k_mutex cal_lock_{};
    atomic_t active_hw_fault_id_ = ATOMIC_INIT(0);
    CalData active_cal_ = {};
    CalData pending_cal_ = {};

    uint16_t target_samples_ = 50;
    uint16_t sample_count_ = 0;
    int32_t sum_ax_ = 0, sum_ay_ = 0, sum_az_ = 0;
    int32_t sum_gx_ = 0, sum_gy_ = 0, sum_gz_ = 0;
    int16_t min_gx_ = 0, max_gx_ = 0;
    int16_t min_gy_ = 0, max_gy_ = 0;
    int16_t min_gz_ = 0, max_gz_ = 0;
};
