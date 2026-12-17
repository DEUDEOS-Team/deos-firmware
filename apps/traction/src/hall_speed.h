#ifndef HALL_SPEED_H
#define HALL_SPEED_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef struct {
    uint8_t is_inverted;        /* 1: 6N137 optocoupler inverting active, 0: direct bench test */
    uint8_t pole_pairs;         /* Motor pole pairs (P) */
    uint8_t edges_per_elec_rev; /* 1: single-phase rising, 6: 3-phase rising+falling */
    float gear_ratio;           /* Reduction ratio (i) */
    float wheel_radius_m;       /* Wheel radius in meters (r) */
    uint32_t timeout_ms;        /* Zero-speed timeout threshold (e.g. 200 ms) */
    uint32_t update_period_ms;  /* HallSpeed_Update call period (e.g. 10 ms) */
    float filter_alpha;         /* EMA filter [0.05..1.0], 1.0 = no filtering */
} HallSpeed_Config_t;

typedef struct {
    HallSpeed_Config_t cfg;

    volatile uint32_t last_tick;
    volatile uint32_t delta_tick;
    volatile uint32_t timeout_counter_ms;
    volatile uint8_t has_first_edge;
    volatile uint8_t last_hall_state;
    volatile int8_t direction;      /* +1: forward, -1: reverse, 0: stopped */

    float motor_rpm;
    float vehicle_speed_ms;
    float vehicle_speed_kmh;
} HallSpeed_t;

void HallSpeed_Init(HallSpeed_t *h, const HallSpeed_Config_t *cfg);
void HallSpeed_EdgeCallback(HallSpeed_t *h, uint32_t current_tick, uint8_t raw_abc_state);
void HallSpeed_Update(HallSpeed_t *h);

#ifdef __cplusplus
}
#endif

#endif /* HALL_SPEED_H */
