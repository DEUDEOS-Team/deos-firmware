#include "hall_speed.h"
#include <stddef.h>

#define PI_F 3.14159265358979f

/*
 * Maps 3-bit (A<<2 | B<<1 | C) Hall state to 6-step index 0..5.
 * Sequence: 5(101)->0, 4(100)->1, 6(110)->2, 2(010)->3, 3(011)->4, 1(001)->5
 * Invalid states (0b000, 0b111) map to -1.
 */
static const int8_t HALL_TO_STEP[8] = {
    -1, /* 0: 000 (invalid) */
     5, /* 1: 001 */
     3, /* 2: 010 */
     4, /* 3: 011 */
     1, /* 4: 100 */
     0, /* 5: 101 */
     2, /* 6: 110 */
    -1  /* 7: 111 (invalid) */
};

void HallSpeed_Init(HallSpeed_t *h, const HallSpeed_Config_t *cfg)
{
    if (h == NULL || cfg == NULL) {
        return;
    }

    h->cfg = *cfg;
    if (h->cfg.pole_pairs == 0U) {
        h->cfg.pole_pairs = 1U;
    }
    if (h->cfg.edges_per_elec_rev == 0U) {
        h->cfg.edges_per_elec_rev = 6U;
    }
    if (h->cfg.gear_ratio <= 0.0f) {
        h->cfg.gear_ratio = 1.0f;
    }
    if (h->cfg.update_period_ms == 0U) {
        h->cfg.update_period_ms = 10U;
    }
    if (h->cfg.timeout_ms == 0U) {
        h->cfg.timeout_ms = 200U;
    }
    if (h->cfg.filter_alpha <= 0.0f || h->cfg.filter_alpha > 1.0f) {
        h->cfg.filter_alpha = 0.3f;
    }

    h->last_tick = 0U;
    h->delta_tick = 0U;
    h->timeout_counter_ms = 0U;
    h->has_first_edge = 0U;
    h->last_hall_state = 0U;
    h->direction = 0;
    h->motor_rpm = 0.0f;
    h->vehicle_speed_ms = 0.0f;
    h->vehicle_speed_kmh = 0.0f;
}

void HallSpeed_EdgeCallback(HallSpeed_t *h, uint32_t current_tick, uint8_t raw_abc_state)
{
    if (h == NULL) {
        return;
    }

    uint8_t state = (h->cfg.is_inverted != 0U)
                        ? (uint8_t)((~raw_abc_state) & 0x07U)
                        : (uint8_t)(raw_abc_state & 0x07U);

    if (!h->has_first_edge) {
        h->last_tick = current_tick;
        h->last_hall_state = state;
        h->has_first_edge = 1U;
        h->timeout_counter_ms = 0U;
        return;
    }

    uint32_t dt = current_tick - h->last_tick; /* Unsigned 32-bit handles overflow */
    if (dt == 0U) {
        return;
    }

    h->delta_tick = dt;
    h->last_tick = current_tick;
    h->timeout_counter_ms = 0U;

    /* Direction detection from 3-bit Hall state transition */
    int8_t prev_step = HALL_TO_STEP[h->last_hall_state];
    int8_t curr_step = HALL_TO_STEP[state];
    if (prev_step >= 0 && curr_step >= 0 && prev_step != curr_step) {
        int8_t diff = (int8_t)((curr_step - prev_step + 6) % 6);
        if (diff == 1) {
            h->direction = 1;
        } else if (diff == 5) {
            h->direction = -1;
        }
    }
    h->last_hall_state = state;
}

void HallSpeed_Update(HallSpeed_t *h)
{
    if (h == NULL) {
        return;
    }

    h->timeout_counter_ms += h->cfg.update_period_ms;

    if (h->timeout_counter_ms >= h->cfg.timeout_ms || !h->has_first_edge || h->delta_tick == 0U) {
        h->motor_rpm = 0.0f;
        h->vehicle_speed_ms = 0.0f;
        h->vehicle_speed_kmh = 0.0f;
        h->direction = 0;
        h->has_first_edge = 0U;
        h->delta_tick = 0U;
        return;
    }

    uint32_t dt = h->delta_tick;

    /*
     * f_e = 10^6 / (edges_per_elec_rev * delta_tick)
     * RPM_motor = (f_e * 60) / P
     */
    float f_elec = 1000000.0f / ((float)h->cfg.edges_per_elec_rev * (float)dt);
    float raw_rpm = (f_elec * 60.0f) / (float)h->cfg.pole_pairs;

    /* Exponential moving average filter */
    float alpha = h->cfg.filter_alpha;
    if (h->motor_rpm == 0.0f) {
        h->motor_rpm = raw_rpm;
    } else {
        h->motor_rpm = (alpha * raw_rpm) + ((1.0f - alpha) * h->motor_rpm);
    }

    /*
     * RPM_wheel = RPM_motor / i
     * v_m_s = (RPM_wheel / 60) * (2 * pi * r)
     * v_km_h = v_m_s * 3.6
     */
    float wheel_rpm = h->motor_rpm / h->cfg.gear_ratio;
    float v_ms = (wheel_rpm / 60.0f) * (2.0f * PI_F * h->cfg.wheel_radius_m);
    h->vehicle_speed_ms = v_ms;
    h->vehicle_speed_kmh = v_ms * 3.6f;
}
