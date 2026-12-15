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
     * @brief Read one uncompensated physical sample scaled into DEOS ICD units.
     *
     * Output units (deos_sensor_imu_payload):
     *   - accel_x/y/z: 0.01 m/s^2
     *   - gyro_x/y/z:  0.01 deg/s
     *   - mag_x/y/z:   1 uT
     *
     * @return 0 on success, negative errno on hardware/bus error.
     */
    virtual int read_sample(struct deos_sensor_imu_payload &out) = 0;
};
