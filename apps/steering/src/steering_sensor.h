#ifndef STEERING_SENSOR_H
#define STEERING_SENSOR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================= */
/*                 ZYT52 MOTOR & STEERING RATIO CONFIGURATION                */
/* ========================================================================= */
/*
 * ZYT52 encoder counts per 1 full revolution (360 deg) of the steering wheel:
 *   - ZYT52_ENCODER_CPR:       Quadrature counts per motor revolution (PPR * 4).
 *                              Must match `st,counts-per-revolution` in board overlay.
 *   - ZYT52_GEARBOX_RATIO:     Motor shaft revolutions per 1 steering-wheel revolution.
 */
#define ZYT52_ENCODER_CPR             400LL
#define ZYT52_GEARBOX_RATIO           10LL
#define STEERING_COUNTS_PER_SW_REV    (ZYT52_ENCODER_CPR * ZYT52_GEARBOX_RATIO)

/*
 * Linear relationship between steering-wheel turn and road-tyre turn (zero offset):
 *   tyre_angle = ratio_weight * steering_wheel_angle
 *
 * Example: a 16:1 steering ratio means 16 deg of steering wheel = 1 deg of tyre,
 * so ratio_weight = 1 / 16 = 0.0625. Settable at runtime by the user.
 */
#define STEERING_DEFAULT_RATIO_WEIGHT (1.0f / 16.0f)
#define STEERING_MIN_RATIO_WEIGHT     0.001f
#define STEERING_MAX_RATIO_WEIGHT     2.0f

/*
 * Hall zero-recalibration window: +-10.00 degrees of tyre angle (in 0.01 deg units).
 * Because the steering shaft is not 1:1 with the tyres, the Hall sensor triggers once
 * per shaft revolution; only passes where the encoder-derived tyre angle is within
 * [-10.00 deg, +10.00 deg] are accepted as true center (0 deg).
 */
#define STEERING_ZERO_TOLERANCE_CDEG  1000    /* +-10.00 deg */
#define STEERING_MIN_ANGLE_CDEG       (-3500) /* -35.00 deg */
#define STEERING_MAX_ANGLE_CDEG       (3500)  /* +35.00 deg */

struct steering_sensor_state {
    int64_t  raw_counts;                /* Multi-turn accumulated ZYT52 encoder counts */
    int64_t  zero_offset_counts;        /* Encoder count corresponding to 0.00 deg center */
    int32_t  steering_wheel_angle_cdeg; /* Multi-turn steering wheel angle in 0.01 deg */
    int16_t  wheel_angle_cdeg;          /* Road-tyre angle in 0.01 deg (= weight * sw_angle) */
    float    ratio_weight;              /* Linear weight: tyre deg per steering-wheel deg */
    bool     hall_active;               /* Current Hall sensor state (true when hall == 1) */
    bool     encoder_ready;             /* Hardware QDEC device ready flag */
    bool     hall_ready;                /* Hardware Hall GPIO ready flag */
    uint32_t recal_count;               /* Accepted Hall zero recalibrations */
    uint32_t ignored_hall_count;        /* Ignored Hall passes outside +-10 deg window */
};

/**
 * @brief Initialize the ZYT52 quadrature encoder (TIM1 QDEC) and Hall zero GPIO.
 */
int steering_sensor_init(void);

/**
 * @brief Poll the ZYT52 encoder and Hall sensor, compute steering-wheel & tyre angles
 *        via tyre_angle = ratio_weight * steering_wheel_angle, and run Hall recalibration:
 *
 *        if (hall == 1) {
 *            if (tyre_angle in [-10 deg, +10 deg]) -> recalibrate zero
 *            else -> move on
 *        } else {
 *            move on
 *        }
 *
 * @param allow_recal Set false to disable automatic runtime re-zeroing.
 * @return true if a Hall zero recalibration occurred on this tick.
 */
bool steering_sensor_update(bool allow_recal);

/**
 * @brief Set the user-configured linear weight w in tyre_angle = w * steering_wheel_angle.
 * @return 0 on success, -EINVAL if weight is NaN/Inf or out of [MIN, MAX].
 */
int steering_sensor_set_ratio_weight(float weight);

/**
 * @brief Get the active linear tyre-to-steering-wheel weight.
 */
float steering_sensor_get_ratio_weight(void);

/**
 * @brief Force the current encoder position to be treated as 0.00 deg.
 */
void steering_sensor_set_zero_here(void);

/**
 * @brief Apply a persisted zero offset loaded from NVS at boot.
 */
void steering_sensor_set_zero_offset(int64_t zero_offset_counts);

/**
 * @brief Copy the latest steering sensor snapshot.
 */
void steering_sensor_get_state(struct steering_sensor_state *out);

#ifdef __cplusplus
}
#endif

#endif /* STEERING_SENSOR_H */
