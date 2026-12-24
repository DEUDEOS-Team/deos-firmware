#include "Gy85Driver.hpp"

#include <errno.h>
#include <limits.h>
#include <string.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(gy85_driver, LOG_LEVEL_INF);

namespace {

/* --- ADXL345 Accelerometer (I2C 7-bit address 0x53, SDO/ALT ADDRESS = GND) --- */
constexpr uint16_t kAdxl345Addr         = 0x53U;
constexpr uint8_t  kAdxl345RegDevid     = 0x00U;
constexpr uint8_t  kAdxl345RegBwRate    = 0x2CU;
constexpr uint8_t  kAdxl345RegPowerCtl  = 0x2DU;
constexpr uint8_t  kAdxl345RegDataFmt   = 0x31U;
constexpr uint8_t  kAdxl345RegDataX0    = 0x32U;
constexpr uint8_t  kAdxl345RegFifoCtl   = 0x38U;

constexpr uint8_t  kAdxl345DevidVal     = 0xE5U;
constexpr uint8_t  kAdxl345Rate100Hz    = 0x0AU; /* 100 Hz ODR, 50 Hz BW */
constexpr uint8_t  kAdxl345PowerStandby = 0x00U;
constexpr uint8_t  kAdxl345PowerMeasure = 0x08U;
constexpr uint8_t  kAdxl345FmtFullRes16g = 0x0BU; /* FULL_RES=1 (256 LSB/g), ±16g */
constexpr uint8_t  kAdxl345FifoBypass   = 0x00U;

/* --- ITG3205 / ITG3200 Gyroscope (I2C 7-bit address 0x68, AD0 = GND) --- */
constexpr uint16_t kItg3205Addr         = 0x68U;
constexpr uint8_t  kItg3205RegWhoAmI    = 0x00U;
constexpr uint8_t  kItg3205RegSmplrtDiv = 0x15U;
constexpr uint8_t  kItg3205RegDlpfFs    = 0x16U;
constexpr uint8_t  kItg3205RegIntCfg    = 0x17U;
constexpr uint8_t  kItg3205RegGyroXoutH = 0x1DU;
constexpr uint8_t  kItg3205RegPwrMgm    = 0x3EU;

constexpr uint8_t  kItg3205WhoAmIMask   = 0x7EU; /* Bits [6:1] hold I2C address */
constexpr uint8_t  kItg3205WhoAmIVal    = 0x68U;
constexpr uint8_t  kItg3205PwrReset     = 0x80U;
constexpr uint8_t  kItg3205PwrPllX      = 0x01U; /* PLL with X-gyro reference */
constexpr uint8_t  kItg3205Dlpf42HzFs2k = 0x1BU; /* FS_SEL=3 (±2000 deg/s) | DLPF=3 (42 Hz, 1 kHz) */
constexpr uint8_t  kItg3205Smplrt100Hz  = 0x09U; /* 1000 Hz / (9 + 1) = 100 Hz */

/* --- HMC5883L Magnetometer (I2C 7-bit address 0x1E) --- */
constexpr uint16_t kHmc5883lAddr        = 0x1EU;
constexpr uint8_t  kHmc5883lRegCra      = 0x00U;
constexpr uint8_t  kHmc5883lRegCrb      = 0x01U;
constexpr uint8_t  kHmc5883lRegMode     = 0x02U;
constexpr uint8_t  kHmc5883lRegDataXMsb = 0x03U;
constexpr uint8_t  kHmc5883lRegIdA      = 0x0AU;

constexpr uint8_t  kHmc5883lCra8Avg75Hz = 0x78U; /* 8-sample avg, 75 Hz ODR, normal bias */
constexpr uint8_t  kHmc5883lCrbGain13Ga = 0x20U; /* ±1.3 Ga, 1090 LSB/Ga */
constexpr uint8_t  kHmc5883lModeCont    = 0x00U; /* Continuous measurement */
constexpr int16_t  kHmc5883lOverflowVal = -4096;

/* --- QMC5883L Magnetometer Fallback (I2C 7-bit address 0x0D on newer GY-85 PCBs) --- */
constexpr uint16_t kQmc5883lAddr        = 0x0DU;
constexpr uint8_t  kQmc5883lRegDataXLsb = 0x00U;
constexpr uint8_t  kQmc5883lRegCtrl1    = 0x09U;
constexpr uint8_t  kQmc5883lRegSetReset = 0x0BU;
constexpr uint8_t  kQmc5883lRegChipId   = 0x0DU;

constexpr uint8_t  kQmc5883lChipIdVal   = 0xFFU;
constexpr uint8_t  kQmc5883lCtrl1Cont100Hz2G = 0x09U; /* Continuous | 100 Hz | ±2G | OSR 512 */

/* --- Bus Health & Recovery Policy --- */
constexpr uint32_t kBusRecoveryErrorThreshold = 5U;
constexpr int64_t  kRecoveryCooldownMs        = 2000;

/*
 * Board / Chassis Axis Sign Mapping (default: raw sensor axes).
 * Adjust here if the GY-85 PCB is physically rotated on the vehicle chassis.
 */
constexpr int16_t clamp_i16(int32_t val) {
    if (val > INT16_MAX) {
        return INT16_MAX;
    }
    if (val < INT16_MIN) {
        return INT16_MIN;
    }
    return static_cast<int16_t>(val);
}

constexpr int16_t decode_le16(uint8_t lo, uint8_t hi) {
    return static_cast<int16_t>(static_cast<uint16_t>(lo) |
                                (static_cast<uint16_t>(hi) << 8U));
}

constexpr int16_t decode_be16(uint8_t hi, uint8_t lo) {
    return static_cast<int16_t>((static_cast<uint16_t>(hi) << 8U) |
                                static_cast<uint16_t>(lo));
}

/* ADXL345 FULL_RES: 256 LSB/g -> (9.80665 * 100 / 256) = 3.83072 (0.01 m/s^2 per LSB) */
constexpr int16_t scale_adxl345_001ms2(int16_t raw) {
    const int32_t num = static_cast<int32_t>(raw) * 3831;
    const int32_t rounded = (num >= 0) ? (num + 500) / 1000 : (num - 500) / 1000;
    return clamp_i16(rounded);
}

/* ITG3205: 14.375 LSB/(deg/s) = 115/8 -> 100 / 14.375 = 160 / 23 (0.01 deg/s per LSB) */
constexpr int16_t scale_itg3205_001degs(int16_t raw) {
    const int32_t num = static_cast<int32_t>(raw) * 160;
    const int32_t rounded = (num >= 0) ? (num + 11) / 23 : (num - 11) / 23;
    return clamp_i16(rounded);
}

/* HMC5883L ±1.3 Ga: 1090 LSB/Ga = 1.09 LSB/(0.1 uT) -> 100 / 109 (0.1 uT per LSB) */
constexpr int16_t scale_hmc5883l_01ut(int16_t raw) {
    if (raw == kHmc5883lOverflowVal) {
        return 0;
    }
    const int32_t num = static_cast<int32_t>(raw) * 100;
    const int32_t rounded = (num >= 0) ? (num + 54) / 109 : (num - 54) / 109;
    return clamp_i16(rounded);
}

/* QMC5883L ±2 G: 12000 LSB/G = 12 LSB/(0.1 uT) -> 1 / 12 (0.1 uT per LSB) */
constexpr int16_t scale_qmc5883l_01ut(int16_t raw) {
    const int32_t v = static_cast<int32_t>(raw);
    const int32_t rounded = (v >= 0) ? (v + 6) / 12 : (v - 6) / 12;
    return clamp_i16(rounded);
}

} // namespace

Gy85Driver::Gy85Driver() {
    k_mutex_init(&io_lock_);
#if DT_NODE_HAS_STATUS(DT_ALIAS(imu_i2c), okay)
    i2c_dev_ = DEVICE_DT_GET(DT_ALIAS(imu_i2c));
#endif
}

bool Gy85Driver::is_ready() const {
    return atomic_get(&ready_) != 0;
}

bool Gy85Driver::has_magnetometer() const {
    return atomic_get(&mag_present_) != 0;
}

uint16_t Gy85Driver::last_fault_id() const {
    const atomic_val_t id = atomic_get(&last_fault_id_);
    return (id != 0) ? static_cast<uint16_t>(id) : static_cast<uint16_t>(DEOS_FAULT_IMU_READ_FAILED);
}

int Gy85Driver::init_adxl345() {
    uint8_t devid = 0U;
    const int64_t t0 = k_uptime_get();
    int rc = i2c_reg_read_byte(i2c_dev_, kAdxl345Addr, kAdxl345RegDevid, &devid);
    if (rc != 0) {
        const int64_t dt_ms = k_uptime_get() - t0;
        if (dt_ms >= 35) {
            LOG_ERR("ADXL345 (0x%02X) I2C TIMEOUT (%lld ms, rc=%d) - SCL/SDA stuck LOW (check power/GND/wiring)",
                    kAdxl345Addr, dt_ms, rc);
            atomic_set(&last_fault_id_, DEOS_FAULT_IMU_I2C_BUS_ERROR);
        } else {
            LOG_ERR("ADXL345 (0x%02X) I2C NACK (%lld ms, rc=%d)", kAdxl345Addr, dt_ms, rc);
            atomic_set(&last_fault_id_, DEOS_FAULT_IMU_ACCEL_NOT_FOUND);
        }
        return rc;
    }
    if (devid != kAdxl345DevidVal) {
        LOG_ERR("ADXL345 DEVID mismatch: got 0x%02X, expected 0x%02X", devid, kAdxl345DevidVal);
        atomic_set(&last_fault_id_, DEOS_FAULT_IMU_ACCEL_NOT_FOUND);
        return -ENODEV;
    }

    rc = i2c_reg_write_byte(i2c_dev_, kAdxl345Addr, kAdxl345RegPowerCtl, kAdxl345PowerStandby);
    if (rc != 0) return rc;

    rc = i2c_reg_write_byte(i2c_dev_, kAdxl345Addr, kAdxl345RegBwRate, kAdxl345Rate100Hz);
    if (rc != 0) return rc;

    rc = i2c_reg_write_byte(i2c_dev_, kAdxl345Addr, kAdxl345RegDataFmt, kAdxl345FmtFullRes16g);
    if (rc != 0) return rc;

    rc = i2c_reg_write_byte(i2c_dev_, kAdxl345Addr, kAdxl345RegFifoCtl, kAdxl345FifoBypass);
    if (rc != 0) return rc;

    rc = i2c_reg_write_byte(i2c_dev_, kAdxl345Addr, kAdxl345RegPowerCtl, kAdxl345PowerMeasure);
    return rc;
}

int Gy85Driver::init_itg3205() {
    uint8_t who_am_i = 0U;
    int rc = i2c_reg_read_byte(i2c_dev_, kItg3205Addr, kItg3205RegWhoAmI, &who_am_i);
    if (rc != 0) {
        LOG_ERR("ITG3205 (0x%02X) I2C read WHO_AM_I failed: %d", kItg3205Addr, rc);
        atomic_set(&last_fault_id_, DEOS_FAULT_IMU_GYRO_NOT_FOUND);
        return rc;
    }
    if ((who_am_i & kItg3205WhoAmIMask) != kItg3205WhoAmIVal) {
        LOG_ERR("ITG3205 WHO_AM_I mismatch: got 0x%02X, expected 0x%02X (masked)",
                who_am_i, kItg3205WhoAmIVal);
        atomic_set(&last_fault_id_, DEOS_FAULT_IMU_GYRO_NOT_FOUND);
        return -ENODEV;
    }

    rc = i2c_reg_write_byte(i2c_dev_, kItg3205Addr, kItg3205RegPwrMgm, kItg3205PwrReset);
    if (rc != 0) return rc;

    k_msleep(10);

    rc = i2c_reg_write_byte(i2c_dev_, kItg3205Addr, kItg3205RegDlpfFs, kItg3205Dlpf42HzFs2k);
    if (rc != 0) return rc;

    rc = i2c_reg_write_byte(i2c_dev_, kItg3205Addr, kItg3205RegSmplrtDiv, kItg3205Smplrt100Hz);
    if (rc != 0) return rc;

    rc = i2c_reg_write_byte(i2c_dev_, kItg3205Addr, kItg3205RegIntCfg, 0x00U);
    if (rc != 0) return rc;

    rc = i2c_reg_write_byte(i2c_dev_, kItg3205Addr, kItg3205RegPwrMgm, kItg3205PwrPllX);
    if (rc != 0) return rc;

    /* Allow PLL clock reference and gyro MEMS oscillator to settle */
    k_msleep(20);
    return 0;
}

int Gy85Driver::init_hmc5883l() {
    uint8_t id[3] = {};
    int rc = i2c_burst_read(i2c_dev_, kHmc5883lAddr, kHmc5883lRegIdA, id, sizeof(id));
    if (rc != 0) {
        return rc;
    }
    if (id[0] != 'H' || id[1] != '4' || id[2] != '3') {
        return -ENODEV;
    }

    rc = i2c_reg_write_byte(i2c_dev_, kHmc5883lAddr, kHmc5883lRegCra, kHmc5883lCra8Avg75Hz);
    if (rc != 0) return rc;

    rc = i2c_reg_write_byte(i2c_dev_, kHmc5883lAddr, kHmc5883lRegCrb, kHmc5883lCrbGain13Ga);
    if (rc != 0) return rc;

    rc = i2c_reg_write_byte(i2c_dev_, kHmc5883lAddr, kHmc5883lRegMode, kHmc5883lModeCont);
    return rc;
}

int Gy85Driver::init_qmc5883l() {
    uint8_t chip_id = 0U;
    int rc = i2c_reg_read_byte(i2c_dev_, kQmc5883lAddr, kQmc5883lRegChipId, &chip_id);
    if (rc != 0) {
        return rc;
    }
    if (chip_id != kQmc5883lChipIdVal) {
        return -ENODEV;
    }

    rc = i2c_reg_write_byte(i2c_dev_, kQmc5883lAddr, kQmc5883lRegSetReset, 0x01U);
    if (rc != 0) return rc;

    rc = i2c_reg_write_byte(i2c_dev_, kQmc5883lAddr, kQmc5883lRegCtrl1, kQmc5883lCtrl1Cont100Hz2G);
    return rc;
}

int Gy85Driver::init_magnetometer() {
    if (init_hmc5883l() == 0) {
        mag_type_ = MagType::HMC5883L;
        return 0;
    }
    if (init_qmc5883l() == 0) {
        mag_type_ = MagType::QMC5883L;
        return 0;
    }
    mag_type_ = MagType::NONE;
    return -ENODEV;
}

int Gy85Driver::init_locked(bool allow_bus_recovery) {
    if (!i2c_dev_ || !device_is_ready(i2c_dev_)) {
        LOG_ERR("GY-85 I2C bus (imu-i2c alias) is not available or not ready");
        atomic_set(&ready_, 0);
        atomic_set(&mag_present_, 0);
        atomic_set(&last_fault_id_, DEOS_FAULT_IMU_I2C_BUS_ERROR);
        return -ENODEV;
    }

    int rc_accel = init_adxl345();
    int rc_gyro  = (rc_accel == 0) ? init_itg3205() : rc_accel;

    /*
     * Re-configure STM32 I2C peripheral on initial failure (avoid Zephyr 4.4
     * i2c_stm32_recover_bus() which self-deadlocks on data->bus_mutex).
     */
    if (allow_bus_recovery && (rc_accel != 0 || rc_gyro != 0)) {
        LOG_WRN("GY-85 initial probe failed (accel=%d, gyro=%d); re-initializing I2C peripheral",
                rc_accel, rc_gyro);
        (void)i2c_configure(i2c_dev_, I2C_SPEED_SET(I2C_SPEED_STANDARD) | I2C_MODE_CONTROLLER);
        k_msleep(5);

        rc_accel = init_adxl345();
        rc_gyro  = (rc_accel == 0) ? init_itg3205() : rc_accel;
    }

    if (rc_accel != 0 || rc_gyro != 0) {
        atomic_set(&ready_, 0);
        return (rc_accel != 0) ? rc_accel : rc_gyro;
    }

    const int rc_mag = init_magnetometer();
    if (rc_mag != 0) {
        LOG_WRN("GY-85 magnetometer (HMC5883L/QMC5883L) not detected; running in 6-axis mode");
    }
    atomic_set(&mag_present_, (rc_mag == 0) ? 1 : 0);

    consecutive_errors_ = 0U;
    mag_consecutive_errors_ = 0U;
    atomic_set(&last_fault_id_, DEOS_FAULT_ID_END_OF_LIST);
    atomic_set(&ready_, 1);

    const char *mag_name = (mag_type_ == MagType::HMC5883L) ? "HMC5883L (0x1E)"
                         : (mag_type_ == MagType::QMC5883L) ? "QMC5883L (0x0D)"
                                                            : "NONE";
    LOG_INF("GY-85 ready on %s: ADXL345 (0x53) + ITG3205 (0x68) + %s",
            i2c_dev_->name, mag_name);
    return 0;
}

int Gy85Driver::init() {
    k_mutex_lock(&io_lock_, K_FOREVER);
    const int rc = init_locked(true);
    if (rc != 0) {
        last_recovery_ms_ = k_uptime_get();
    }
    k_mutex_unlock(&io_lock_);
    return rc;
}

int Gy85Driver::read_adxl345(int16_t &ax, int16_t &ay, int16_t &az) {
    uint8_t buf[6] = {};
    const int rc = i2c_burst_read(i2c_dev_, kAdxl345Addr, kAdxl345RegDataX0, buf, sizeof(buf));
    if (rc != 0) {
        return rc;
    }

    ax = scale_adxl345_001ms2(decode_le16(buf[0], buf[1]));
    ay = scale_adxl345_001ms2(decode_le16(buf[2], buf[3]));
    az = scale_adxl345_001ms2(decode_le16(buf[4], buf[5]));
    return 0;
}

int Gy85Driver::read_itg3205(int16_t &gx, int16_t &gy, int16_t &gz) {
    uint8_t buf[6] = {};
    const int rc = i2c_burst_read(i2c_dev_, kItg3205Addr, kItg3205RegGyroXoutH, buf, sizeof(buf));
    if (rc != 0) {
        return rc;
    }

    gx = scale_itg3205_001degs(decode_be16(buf[0], buf[1]));
    gy = scale_itg3205_001degs(decode_be16(buf[2], buf[3]));
    gz = scale_itg3205_001degs(decode_be16(buf[4], buf[5]));
    return 0;
}

int Gy85Driver::read_magnetometer(int16_t &mx, int16_t &my, int16_t &mz) {
    if (mag_type_ == MagType::HMC5883L) {
        uint8_t buf[6] = {};
        const int rc = i2c_burst_read(i2c_dev_, kHmc5883lAddr, kHmc5883lRegDataXMsb, buf, sizeof(buf));
        if (rc != 0) {
            return rc;
        }
        /* HMC5883L register layout is strictly X, Z, Y (big-endian) */
        mx = scale_hmc5883l_01ut(decode_be16(buf[0], buf[1]));
        mz = scale_hmc5883l_01ut(decode_be16(buf[2], buf[3]));
        my = scale_hmc5883l_01ut(decode_be16(buf[4], buf[5]));
        return 0;
    }

    if (mag_type_ == MagType::QMC5883L) {
        uint8_t buf[6] = {};
        const int rc = i2c_burst_read(i2c_dev_, kQmc5883lAddr, kQmc5883lRegDataXLsb, buf, sizeof(buf));
        if (rc != 0) {
            return rc;
        }
        /* QMC5883L register layout is X, Y, Z (little-endian) */
        mx = scale_qmc5883l_01ut(decode_le16(buf[0], buf[1]));
        my = scale_qmc5883l_01ut(decode_le16(buf[2], buf[3]));
        mz = scale_qmc5883l_01ut(decode_le16(buf[4], buf[5]));
        return 0;
    }

    mx = my = mz = 0;
    return 0;
}

void Gy85Driver::try_recover_bus_locked(int64_t now_ms) {
    if (last_recovery_ms_ != 0 && (now_ms - last_recovery_ms_) < kRecoveryCooldownMs) {
        return;
    }
    last_recovery_ms_ = now_ms;

    LOG_WRN("GY-85 attempting I2C peripheral re-init");
    if (i2c_dev_ && device_is_ready(i2c_dev_)) {
        (void)i2c_configure(i2c_dev_, I2C_SPEED_SET(I2C_SPEED_STANDARD) | I2C_MODE_CONTROLLER);
        k_msleep(5);
    }
    (void)init_locked(false);
}

int Gy85Driver::read_sample(struct deos_imu_all_payload &out) {
    memset(&out, 0, sizeof(out));

    k_mutex_lock(&io_lock_, K_FOREVER);

    if (atomic_get(&ready_) == 0) {
        const int64_t now_ms = k_uptime_get();
        try_recover_bus_locked(now_ms);
        if (atomic_get(&ready_) == 0) {
            k_mutex_unlock(&io_lock_);
            return -ENODEV;
        }
    }

    struct deos_imu_all_payload sample = {};
    int16_t ax = 0, ay = 0, az = 0;
    int16_t gx = 0, gy = 0, gz = 0;
    int rc = read_adxl345(ax, ay, az);
    if (rc == 0) {
        rc = read_itg3205(gx, gy, gz);
    }

    if (rc != 0) {
        atomic_set(&last_fault_id_, DEOS_FAULT_IMU_READ_FAILED);
        consecutive_errors_++;
        if (consecutive_errors_ >= kBusRecoveryErrorThreshold) {
            try_recover_bus_locked(k_uptime_get());
        }
        k_mutex_unlock(&io_lock_);
        return rc;
    }

    consecutive_errors_ = 0U;
    sample.accel_x = ax;
    sample.accel_y = ay;
    sample.accel_z = az;
    sample.gyro_x  = gx;
    sample.gyro_y  = gy;
    sample.gyro_z  = gz;

    /* Magnetometer read is non-fatal for 6-axis accel+gyro telemetry */
    if (mag_type_ != MagType::NONE) {
        int16_t mx = 0, my = 0, mz = 0;
        const int mag_rc = read_magnetometer(mx, my, mz);
        if (mag_rc != 0) {
            mag_consecutive_errors_++;
            sample.mag_x = sample.mag_y = sample.mag_z = 0;
            if (mag_consecutive_errors_ == kBusRecoveryErrorThreshold) {
                LOG_WRN("GY-85 magnetometer read failed (%d); re-probing magnetometer", mag_rc);
                (void)init_magnetometer();
                mag_consecutive_errors_ = 0U;
            }
        } else {
            mag_consecutive_errors_ = 0U;
            sample.mag_x = mx;
            sample.mag_y = my;
            sample.mag_z = mz;
        }
    }

    out = sample;
    k_mutex_unlock(&io_lock_);
    return 0;
}
