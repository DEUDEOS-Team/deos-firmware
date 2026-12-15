#ifndef STEERING_SENSOR_H
#define STEERING_SENSOR_H

#include <stdbool.h>
#include <stdint.h>
#include <deos/deos_icd.h>

#ifdef __cplusplus
extern "C" {
#endif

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
 * existing global system/config fault codes until lib/deos_protocol is updated).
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

#ifdef DEOS_FAULT_STEERING_CPR_MISMATCH
#define STEERING_FAULT_CPR_MISMATCH DEOS_FAULT_STEERING_CPR_MISMATCH
#else
#define STEERING_FAULT_CPR_MISMATCH DEOS_FAULT_INVALID_CONFIGURATION
#endif

/* Validation bounds for Ground Control mechanical parameters (no hardcoded defaults) */
#define STEERING_MIN_RATIO_WEIGHT     0.001f
#define STEERING_MAX_RATIO_WEIGHT     2.0f
#define STEERING_MIN_GEARBOX_RATIO    0.1f
#define STEERING_MAX_GEARBOX_RATIO    1000.0f

/*
 * Hall zero-recalibration window: +-10.00 degrees of tyre angle (in 0.01 deg units).
 * Because the steering shaft is not 1:1 with the tyres, the Hall sensor triggers once
 * per shaft revolution; only passes where the encoder-derived tyre angle is within
 * [-10.00 deg, +10.00 deg] are accepted as true center (0 deg).
 */
#define STEERING_ZERO_TOLERANCE_CDEG  1000    /* +-10.00 deg */
#define STEERING_DEFAULT_MIN_ANGLE    (-3500) /* -35.00 deg software endstop */
#define STEERING_DEFAULT_MAX_ANGLE    (3500)  /* +35.00 deg software endstop */

/*
 * Mechanical / encoder configuration written ONLY from Ground Control and persisted
 * to NVS on explicit SAVE_PARAMETERS. Starts unconfigured (0 / NAN) when NVS is empty.
 */
struct steering_hw_config {
    uint32_t encoder_cpr;   /* 0 = unconfigured */
    float    gearbox_ratio; /* NAN = unconfigured */
    float    ratio_weight;  /* NAN = unconfigured */
} __attribute__((packed));

struct steering_sensor_state {
    int64_t  raw_counts;                /* Multi-turn accumulated ZYT52 encoder counts (RAM-only) */
    int64_t  zero_offset_counts;        /* Session-local 0.00 deg encoder reference (NEVER saved to NVS) */
    int32_t  steering_wheel_angle_cdeg; /* Multi-turn steering wheel angle in 0.01 deg */
    int16_t  wheel_angle_cdeg;          /* Road-tyre angle in 0.01 deg (= weight * sw_angle) */
    uint32_t encoder_cpr;               /* Active encoder CPR (0 if unconfigured) */
    float    gearbox_ratio;             /* Active gearbox ratio (NAN if unconfigured) */
    float    ratio_weight;              /* Active linear weight (NAN if unconfigured) */
    bool     hw_configured;             /* True iff CPR, gearbox_ratio, and ratio_weight are all valid */
    bool     homed;                     /* True once Hall center-zero reference captured this boot */
    bool     hall_active;               /* Current Hall sensor state (true when hall == 1) */
    bool     encoder_ready;             /* Hardware QDEC device ready flag */
    bool     hall_ready;                /* Hardware Hall GPIO ready flag */
    uint32_t recal_count;               /* Accepted Hall zero recalibrations */
    uint32_t ignored_hall_count;        /* Ignored Hall passes outside +-10 deg window */
};

/**
 * @brief Initialize the ZYT52 quadrature encoder (TIM1 QDEC) and Hall zero GPIO.
 *        Starts with unconfigured mechanical constants (0 / NAN) and RAM-only zero_offset = 0.
 *
 * @param out_hall_ready    Optional output: true if Hall GPIO initialized cleanly.
 * @param out_encoder_ready Optional output: true if QDEC device initialized cleanly.
 * @return 0 if BOTH sensors are ready, negative errno (-ENODEV / -EIO) otherwise.
 */
int steering_sensor_init(bool *out_hall_ready, bool *out_encoder_ready);

/**
 * @brief Return the compile-time Devicetree `st,counts-per-revolution` configured on TIM1 QDEC.
 */
uint32_t steering_sensor_get_dt_qdec_cpr(void);

/**
 * @brief Validate and apply a complete or partial mechanical hardware configuration in RAM.
 *        Thread-safe (k_mutex). Does not touch NVS.
 *
 * @param cfg              Candidate hardware configuration (0 / NAN fields remain unconfigured).
 * @param out_cpr_mismatch Set true if cfg->encoder_cpr > 0 and disagrees with Devicetree QDEC CPR.
 * @return 0 if all three fields are valid and active, -EINVAL if out of range, -EAGAIN if incomplete.
 */
int steering_sensor_set_hw_config(const struct steering_hw_config *cfg, bool *out_cpr_mismatch);

/**
 * @brief Thread-safe snapshot of the current mechanical hardware configuration (0 / NAN if unset).
 */
void steering_sensor_get_hw_config(struct steering_hw_config *out_cfg);

/**
 * @brief Reset mechanical hardware configuration in RAM back to unconfigured (0 / NAN).
 */
void steering_sensor_reset_hw_config(void);

/**
 * @brief Returns true if all three mechanical parameters (CPR, gearbox_ratio, ratio_weight) are valid.
 */
bool steering_sensor_is_configured(void);

/**
 * @brief Poll the ZYT52 encoder and Hall sensor, compute angles (only when hw_configured),
 *        and run the +-10.00 deg tolerance-gated Hall zero-recalibration check. Thread-safe.
 */
bool steering_sensor_update(bool allow_recal);

/**
 * @brief Capture current RAM encoder count as the session zero reference (homed = true).
 *        Never persisted to Flash/NVS.
 */
void steering_sensor_set_zero_here(void);

/**
 * @brief Thread-safe copy of the latest steering sensor state snapshot.
 */
void steering_sensor_get_state(struct steering_sensor_state *out);

#ifdef __cplusplus
}
#endif

#endif /* STEERING_SENSOR_H */
