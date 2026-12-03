#include "steering_sensor.h"

#include <math.h>
#include <stdlib.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(steering_sensor, LOG_LEVEL_INF);

static const struct gpio_dt_spec hall_zero_gpio =
    GPIO_DT_SPEC_GET_OR(DT_ALIAS(hall_zero), gpios, {0});

#if DT_NODE_EXISTS(DT_ALIAS(steering_encoder))
static const struct device *const qdec_dev = DEVICE_DT_GET(DT_ALIAS(steering_encoder));
#define QDEC_CPR DT_PROP(DT_ALIAS(steering_encoder), st_counts_per_revolution)
#else
static const struct device *const qdec_dev = NULL;
#define QDEC_CPR ZYT52_ENCODER_CPR
#endif

/*
 * STM32 TIM1 is a 16-bit counter whose ARR is configured by qdec_stm32.c to:
 *   max_counter_value = UINT16_MAX - (UINT16_MAX % counts_per_revolution) - 1
 * So the counter wraps modulo (max_counter_value + 1).
 */
#define QDEC_MODULUS ((int64_t)(UINT16_MAX - (UINT16_MAX % QDEC_CPR)))

static struct steering_sensor_state g_state;
static uint32_t g_prev_hw_count = 0;
static bool g_hw_count_seeded = false;
static bool g_prev_hall = false;

static void recompute_angles(void)
{
    int64_t rel_counts = g_state.raw_counts - g_state.zero_offset_counts;
    int64_t sw_cdeg = (rel_counts * 36000LL) / STEERING_COUNTS_PER_SW_REV;

    if (sw_cdeg > INT32_MAX) {
        sw_cdeg = INT32_MAX;
    } else if (sw_cdeg < INT32_MIN) {
        sw_cdeg = INT32_MIN;
    }
    g_state.steering_wheel_angle_cdeg = (int32_t)sw_cdeg;

    /* Linear mapping with zero offset: tyre_angle = ratio_weight * steering_wheel_angle */
    float tyre_f = (float)sw_cdeg * g_state.ratio_weight;
    int32_t tyre_cdeg = (int32_t)((tyre_f >= 0.0f) ? (tyre_f + 0.5f) : (tyre_f - 0.5f));

    if (tyre_cdeg > INT16_MAX) {
        tyre_cdeg = INT16_MAX;
    } else if (tyre_cdeg < INT16_MIN) {
        tyre_cdeg = INT16_MIN;
    }
    g_state.wheel_angle_cdeg = (int16_t)tyre_cdeg;
}

int steering_sensor_init(void)
{
    g_state = (struct steering_sensor_state){
        .ratio_weight = STEERING_DEFAULT_RATIO_WEIGHT,
    };
    g_prev_hw_count = 0;
    g_hw_count_seeded = false;
    g_prev_hall = false;

    if (hall_zero_gpio.port && gpio_is_ready_dt(&hall_zero_gpio)) {
        int rc = gpio_pin_configure_dt(&hall_zero_gpio, GPIO_INPUT);
        if (rc == 0) {
            g_state.hall_ready = true;
            g_prev_hall = (gpio_pin_get_dt(&hall_zero_gpio) > 0);
            g_state.hall_active = g_prev_hall;
            LOG_INF("Hall zero sensor ready on %s pin %u (initial=%d)",
                    hall_zero_gpio.port->name, hall_zero_gpio.pin, g_state.hall_active ? 1 : 0);
        } else {
            LOG_ERR("Failed to configure Hall zero GPIO: %d", rc);
        }
    } else {
        LOG_WRN("Hall zero GPIO device not ready");
    }

    if (qdec_dev && device_is_ready(qdec_dev)) {
        g_state.encoder_ready = true;
        if (sensor_sample_fetch_chan(qdec_dev, SENSOR_CHAN_ENCODER_COUNT) == 0) {
            struct sensor_value val;
            if (sensor_channel_get(qdec_dev, SENSOR_CHAN_ENCODER_COUNT, &val) == 0) {
                g_prev_hw_count = (uint32_t)val.val1;
                g_hw_count_seeded = true;
            }
        }
        LOG_INF("ZYT52 QDEC encoder ready on %s (CPR=%lld, counts/sw_rev=%lld, default w=%.5f)",
                qdec_dev->name, (long long)QDEC_CPR,
                (long long)STEERING_COUNTS_PER_SW_REV, (double)g_state.ratio_weight);
    } else {
        LOG_WRN("ZYT52 QDEC encoder device not ready");
    }

    return 0;
}

static void poll_encoder(void)
{
    if (!g_state.encoder_ready) {
        return;
    }

    if (sensor_sample_fetch_chan(qdec_dev, SENSOR_CHAN_ENCODER_COUNT) != 0) {
        return;
    }

    struct sensor_value val;
    if (sensor_channel_get(qdec_dev, SENSOR_CHAN_ENCODER_COUNT, &val) != 0) {
        return;
    }

    uint32_t cur_hw = (uint32_t)val.val1;
    if (!g_hw_count_seeded) {
        g_prev_hw_count = cur_hw;
        g_hw_count_seeded = true;
        return;
    }

    int64_t delta = (int64_t)cur_hw - (int64_t)g_prev_hw_count;
    if (delta > (QDEC_MODULUS / 2)) {
        delta -= QDEC_MODULUS;
    } else if (delta < -(QDEC_MODULUS / 2)) {
        delta += QDEC_MODULUS;
    }

    g_prev_hw_count = cur_hw;
    g_state.raw_counts += delta;
    recompute_angles();
}

bool steering_sensor_update(bool allow_recal)
{
    poll_encoder();

    bool hall_now = false;
    if (g_state.hall_ready) {
        hall_now = (gpio_pin_get_dt(&hall_zero_gpio) > 0);
    }
    g_state.hall_active = hall_now;

    bool recalibrated = false;

    /*
     * Core Hall + ZYT52 encoder zero-recalibration gate:
     * Trigger once on each rising pass across the Hall sensor (hall == 1).
     */
    if (hall_now && !g_prev_hall) {
        int16_t tyre_angle = g_state.wheel_angle_cdeg;

        if (allow_recal &&
            tyre_angle >= -STEERING_ZERO_TOLERANCE_CDEG &&
            tyre_angle <= STEERING_ZERO_TOLERANCE_CDEG) {
            /* Tyre angle within [-10.00 deg, +10.00 deg] -> true center pass: recalibrate */
            g_state.zero_offset_counts = g_state.raw_counts;
            recompute_angles();
            g_state.recal_count++;
            recalibrated = true;

            LOG_INF("[HALL ZERO] Recalibrated center (drift=%d.%02d deg, count=%u)",
                    tyre_angle / 100, abs(tyre_angle) % 100, g_state.recal_count);
        } else {
            /* Off-center Hall pass (steering shaft != 1:1 with tyres) -> move on */
            g_state.ignored_hall_count++;
            LOG_DBG("[HALL ZERO] Ignored pass at tyre=%d.%02d deg (outside +-10.00 deg tolerance)",
                    tyre_angle / 100, abs(tyre_angle) % 100);
        }
    }

    g_prev_hall = hall_now;
    return recalibrated;
}

int steering_sensor_set_ratio_weight(float weight)
{
    if (!isfinite(weight) ||
        weight < STEERING_MIN_RATIO_WEIGHT ||
        weight > STEERING_MAX_RATIO_WEIGHT) {
        return -EINVAL;
    }

    g_state.ratio_weight = weight;
    recompute_angles();
    return 0;
}

float steering_sensor_get_ratio_weight(void)
{
    return g_state.ratio_weight;
}

void steering_sensor_set_zero_here(void)
{
    poll_encoder();
    g_state.zero_offset_counts = g_state.raw_counts;
    recompute_angles();
}

void steering_sensor_set_zero_offset(int64_t zero_offset_counts)
{
    g_state.zero_offset_counts = zero_offset_counts;
    recompute_angles();
}

void steering_sensor_get_state(struct steering_sensor_state *out)
{
    if (out) {
        *out = g_state;
    }
}
