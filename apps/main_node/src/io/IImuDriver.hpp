#pragma once

#include <deos/deos_types.h>

/**
 * @brief Abstract hardware driver interface for 9-DOF IMU sensors.
 *
 * Decouples the DEOS IMU application node (ImuSensor) from concrete I2C/SPI
 * chip registers so drivers can be swapped or tested independently.
 */
class IImuDriver {
public:
    virtual ~IImuDriver() = default;

    /**
     * @brief Probe and configure the underlying IMU hardware.
     * @return 0 on success, negative errno on bus or device failure.
     */
    virtual int init() = 0;

    /**
     * @brief Lock-free check indicating whether core IMU hardware is initialized.
     */
    virtual bool is_ready() const = 0;

    /**
     * @brief True if an on-board magnetometer was detected during initialization.
     */
    virtual bool has_magnetometer() const { return true; }

    /**
     * @brief Most recent root-cause DEOS_FAULT_IMU_* identifier (or END_OF_LIST if healthy).
     */
    virtual uint16_t last_fault_id() const { return DEOS_FAULT_IMU_READ_FAILED; }

    /**
     * @brief Read one uncompensated physical sample scaled into DEOS v2.0 ICD units.
     *
     * Output units (deos_imu_all_payload):
     *   - accel_x/y/z: 0.01 m/s^2
     *   - gyro_x/y/z:  0.01 deg/s
     *   - mag_x/y/z:   0.1 uT
     *
     * @return 0 on success, negative errno on hardware/bus error.
     */
    virtual int read_sample(struct deos_imu_all_payload &out) = 0;
};
