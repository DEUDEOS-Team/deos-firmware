#pragma once

#include "IImuDriver.hpp"

#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

/**
 * @brief Zephyr I2C hardware driver for the GY-85 9-DOF IMU module.
 *
 * Supported on-board sensors over the `imu-i2c` devicetree alias:
 *   - ADXL345  (0x53): 3-axis accelerometer (FULL_RES ±16g, 100 Hz, 3.9 mg/LSB)
 *   - ITG3205  (0x68): 3-axis gyroscope (±2000 deg/s, 42 Hz LPF, 100 Hz, 14.375 LSB/(deg/s))
 *   - HMC5883L (0x1E): 3-axis magnetometer (±1.3 Ga, 75 Hz, 1090 LSB/Ga)
 *     with automatic fallback to QMC5883L (0x0D) found on newer GY-85 PCBs.
 *
 * Thread-safe across concurrent DEOS subscription, request, and calibration callers.
 */
class Gy85Driver final : public IImuDriver {
public:
    Gy85Driver();
    Gy85Driver(const Gy85Driver &) = delete;
    Gy85Driver &operator=(const Gy85Driver &) = delete;

    int init() override;
    bool is_ready() const override;
    bool has_magnetometer() const override;
    uint16_t last_fault_id() const override;
    int read_sample(struct deos_sensor_imu_payload &out) override;

private:
    enum class MagType : uint8_t {
        NONE = 0,
        HMC5883L,
        QMC5883L,
    };

    int init_locked(bool allow_bus_recovery);
    int init_adxl345();
    int init_itg3205();
    int init_magnetometer();
    int init_hmc5883l();
    int init_qmc5883l();

    int read_adxl345(int16_t &ax, int16_t &ay, int16_t &az);
    int read_itg3205(int16_t &gx, int16_t &gy, int16_t &gz);
    int read_magnetometer(int16_t &mx, int16_t &my, int16_t &mz);

    void try_recover_bus_locked(int64_t now_ms);

    const struct device *i2c_dev_ = nullptr;
    mutable struct k_mutex io_lock_{};
    atomic_t ready_ = ATOMIC_INIT(0);
    atomic_t mag_present_ = ATOMIC_INIT(0);
    atomic_t last_fault_id_ = ATOMIC_INIT(DEOS_FAULT_ID_END_OF_LIST);
    MagType mag_type_ = MagType::NONE;
    uint32_t consecutive_errors_ = 0U;
    uint32_t mag_consecutive_errors_ = 0U;
    int64_t last_recovery_ms_ = 0;
};
