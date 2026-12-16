#pragma once

#include <math.h>
#include <stdint.h>
#include <deos/deos_icd.h>

/*
 * Steering Mechanical Parameter IDs (requested for global deos_icd.h in Issue #31).
 * Guarded with #ifndef so they adopt global ICD definitions automatically once merged.
 */
#ifndef DEOS_PARAM_STEERING_ENCODER_CPR
#define DEOS_PARAM_STEERING_ENCODER_CPR   0x0020U /* uint32_t: motor encoder quadrature CPR */
#endif
#ifndef DEOS_PARAM_STEERING_GEARBOX_RATIO
#define DEOS_PARAM_STEERING_GEARBOX_RATIO 0x0021U /* float32 : motor shaft -> steering shaft ratio */
#endif
#ifndef DEOS_PARAM_STEERING_RATIO_WEIGHT
#define DEOS_PARAM_STEERING_RATIO_WEIGHT  0x0022U /* float32 : tyre_deg = w * steering_wheel_deg */
#endif

/*
 * Steering Domain Fault IDs (0x0200-0x02FF requested in Issue #31; fallback to
 * existing global system/config/cal fault codes until lib/deos_protocol is updated).
 */
#ifdef DEOS_FAULT_STEERING_ENCODER_NOT_READY
#define STEERING_FAULT_ENCODER_NOT_READY DEOS_FAULT_STEERING_ENCODER_NOT_READY
#else
#define STEERING_FAULT_ENCODER_NOT_READY DEOS_FAULT_INTERNAL_SOFTWARE_ERROR
#endif

#ifdef DEOS_FAULT_STEERING_HALL_NOT_READY
#define STEERING_FAULT_HALL_NOT_READY DEOS_FAULT_STEERING_HALL_NOT_READY
#else
#define STEERING_FAULT_HALL_NOT_READY DEOS_FAULT_INTERNAL_SOFTWARE_ERROR
#endif

#ifdef DEOS_FAULT_STEERING_MOTOR_NOT_READY
#define STEERING_FAULT_MOTOR_NOT_READY DEOS_FAULT_STEERING_MOTOR_NOT_READY
#else
#define STEERING_FAULT_MOTOR_NOT_READY DEOS_FAULT_INTERNAL_SOFTWARE_ERROR
#endif

#ifdef DEOS_FAULT_STEERING_CPR_MISMATCH
#define STEERING_FAULT_CPR_MISMATCH DEOS_FAULT_STEERING_CPR_MISMATCH
#else
#define STEERING_FAULT_CPR_MISMATCH DEOS_FAULT_INVALID_CONFIGURATION
#endif

#ifdef DEOS_FAULT_STEERING_CMD_TIMEOUT
#define STEERING_FAULT_CMD_TIMEOUT DEOS_FAULT_STEERING_CMD_TIMEOUT
#else
#define STEERING_FAULT_CMD_TIMEOUT DEOS_FAULT_COMMUNICATION_TIMEOUT
#endif

#ifdef DEOS_FAULT_STEERING_OVERCURRENT
#define STEERING_FAULT_OVERCURRENT DEOS_FAULT_STEERING_OVERCURRENT
#else
#define STEERING_FAULT_OVERCURRENT DEOS_FAULT_CAL_OVERCURRENT
#endif

namespace steering::domain {

/* Validation bounds for Ground Control mechanical & control parameters (#21) */
inline constexpr float    kMinRatioWeight        = 0.001f;
inline constexpr float    kMaxRatioWeight        = 2.0f;
inline constexpr float    kMinGearboxRatio       = 0.1f;
inline constexpr float    kMaxGearboxRatio       = 1000.0f;

/*
 * Hall zero-recalibration window: +-10.00 degrees of tyre angle (in 0.01 deg units).
 * Because the steering shaft is not 1:1 with the tyres, the Hall sensor triggers once
 * per shaft revolution; once homed, only passes where the encoder-derived tyre angle
 * is within [-10.00 deg, +10.00 deg] are accepted as true center (0 deg).
 */
inline constexpr int16_t  kZeroToleranceCdeg     = 1000;   /* +-10.00 deg */
inline constexpr int16_t  kDefaultMinAngleCdeg   = -3500;  /* -35.00 deg software endstop */
inline constexpr int16_t  kDefaultMaxAngleCdeg   = 3500;   /* +35.00 deg software endstop */
inline constexpr int16_t  kMinAllowedAngleCdeg   = -9000;  /* -90.00 deg physical sanity bound */
inline constexpr int16_t  kMaxAllowedAngleCdeg   = 9000;   /* +90.00 deg physical sanity bound */

/* Default closed-loop control & safety thresholds + safe operating bounds */
inline constexpr uint16_t kDefaultPidKpCenti     = 100U;   /* 1.00 */
inline constexpr uint16_t kDefaultPidKiCenti     = 0U;
inline constexpr uint16_t kDefaultPidKdCenti     = 0U;
inline constexpr uint16_t kDefaultDeadbandCdeg   = 25U;    /* 0.25 deg */
inline constexpr uint16_t kMaxDeadbandCdeg       = 1000U;  /* 10.00 deg max deadband */
inline constexpr uint16_t kDefaultCurrentLimDa   = 150U;   /* 15.0 A */
inline constexpr uint16_t kMinCurrentLimDa       = 5U;     /* 0.5 A min current limit */
inline constexpr uint16_t kMaxCurrentLimDa       = 500U;   /* 50.0 A max current limit */
inline constexpr uint16_t kDefaultCmdTimeoutMs   = 500U;   /* 500 ms ACTIVE command watchdog */
inline constexpr uint16_t kMinCmdTimeoutMs       = 50U;    /* Never allow 0 (watchdog disable) */
inline constexpr uint16_t kMaxCmdTimeoutMs       = 5000U;  /* 5.0 s upper watchdog cap */

/* Supported steering control modes for DEOS_CMD_STEERING_SET_MODE */
inline constexpr uint8_t  kMaxSteeringMode       = 2U;     /* 0: POSITION, 1: ASSIST, 2: STANDBY */

/*
 * Mechanical / encoder configuration written ONLY from Ground Control.
 * Starts unconfigured (0 / NAN) when NVS is empty.
 * Packed 12-byte layout preserved verbatim for NVS schema v1 migration compatibility.
 */
struct __attribute__((packed)) SteeringHwConfig {
    uint32_t encoder_cpr{0U};       /* 0   = unconfigured */
    float    gearbox_ratio{NAN};    /* NAN = unconfigured */
    float    ratio_weight{NAN};     /* NAN = unconfigured */
};

static_assert(sizeof(SteeringHwConfig) == 12U,
              "SteeringHwConfig must remain 12 bytes for NVS schema v1 compatibility");

/*
 * Full NVS schema v2 record: persists both GCS mechanical constants and tunable
 * closed-loop PID / endstop / current / watchdog parameters (never zero_offset_counts).
 */
struct __attribute__((packed)) SteeringPersistedConfigV2 {
    SteeringHwConfig hw{};
    int16_t  min_angle_cdeg{kDefaultMinAngleCdeg};
    int16_t  max_angle_cdeg{kDefaultMaxAngleCdeg};
    uint16_t kp_centi{kDefaultPidKpCenti};
    uint16_t ki_centi{kDefaultPidKiCenti};
    uint16_t kd_centi{kDefaultPidKdCenti};
    uint16_t deadband_cdeg{kDefaultDeadbandCdeg};
    uint16_t current_limit_deci_a{kDefaultCurrentLimDa};
    uint16_t cmd_timeout_ms{kDefaultCmdTimeoutMs};
};

static_assert(sizeof(SteeringPersistedConfigV2) == 28U,
              "SteeringPersistedConfigV2 must remain 28 bytes for NVS schema v2");

struct EstimatorUpdateResult {
    bool recalibrated{false};
    bool encoder_fault{false};
    bool hall_fault{false};
};

enum class ControlTickResult : uint8_t {
    OK = 0,
    CMD_TIMEOUT,
    OVERCURRENT,
};

struct SteeringSensorSnapshot {
    int64_t  raw_counts{0};                 /* Multi-turn accumulated encoder counts (RAM-only) */
    int64_t  zero_offset_counts{0};         /* Session-local 0.00 deg reference (NEVER saved to NVS) */
    int32_t  steering_wheel_angle_cdeg{0};  /* Multi-turn steering wheel angle in 0.01 deg */
    int16_t  wheel_angle_cdeg{0};           /* Road-tyre angle in 0.01 deg (= weight * sw_angle) */
    uint32_t encoder_cpr{0U};               /* Active encoder CPR (0 if unconfigured) */
    float    gearbox_ratio{NAN};            /* Active gearbox ratio (NAN if unconfigured) */
    float    ratio_weight{NAN};             /* Active linear weight (NAN if unconfigured) */
    bool     hw_configured{false};          /* True iff CPR, gearbox_ratio, and ratio_weight are valid */
    bool     homed{false};                  /* True once Hall center-zero reference captured this boot */
    bool     hall_active{false};            /* Current Hall sensor state (true when hall == 1) */
    bool     encoder_ready{false};          /* Hardware encoder ready flag */
    bool     hall_ready{false};             /* Hardware Hall sensor ready flag */
    uint32_t recal_count{0U};               /* Accepted Hall zero recalibrations */
    uint32_t ignored_hall_count{0U};        /* Ignored Hall passes outside +-10 deg window */
};

struct SteeringActuatorTelemetry {
    int16_t  target_angle_cdeg{0};          /* Commanded target tyre angle (0.01 deg) */
    int16_t  ramped_target_cdeg{0};         /* Velocity-limited instantaneous setpoint (0.01 deg) */
    uint16_t target_ang_vel_cdeg_s{0U};     /* Commanded angular velocity cap (0.01 deg/s) */
    int16_t  commanded_duty_permille{0};    /* Closed-loop output duty (-1000..+1000) */
    uint16_t motor_current_deci_a{0U};      /* Measured motor current (0.1 A) */
    int16_t  motor_temp_deci_c{300};        /* Measured motor temperature (0.1 degC) */
    bool     is_tracking_target{false};     /* True when actively tracking a setpoint */
    bool     cmd_timed_out{false};          /* Latched true on ACTIVE command watchdog expiry */
    bool     overcurrent_tripped{false};    /* Latched true on motor overcurrent cutoff */
};

} // namespace steering::domain
