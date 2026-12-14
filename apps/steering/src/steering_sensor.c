#include "steering_sensor.h"

#include <errno.h>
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
#define DT_QDEC_CPR DT_PROP(DT_ALIAS(steering_encoder), st_counts_per_revolution)
#else
static const struct device *const qdec_dev = NULL;
#define DT_QDEC_CPR 0
#endif

/*
 * STM32 TIM1 is a 16-bit counter whose hardware ARR is configured by qdec_stm32.c to:
 *   max_counter_value = UINT16_MAX - (UINT16_MAX % st_counts_per_revolution) - 1
 * Therefore the hardware timer wraps strictly modulo (max_counter_value + 1).
 */
#if (DT_QDEC_CPR > 0)
#define QDEC_HW_MODULUS ((int64_t)(UINT16_MAX - (UINT16_MAX % (uint32_t)DT_QDEC_CPR)))
#else
#define QDEC_HW_MODULUS 65536LL
#endif

/* Protects g_state, g_hw_cfg, g_prev_hw_count, g_hw_count_seeded, and g_prev_hall */
static K_MUTEX_DEFINE(g_sensor_lock);

static struct steering_sensor_state g_state;
static struct steering_hw_config g_hw_cfg;
static uint32_t g_prev_hw_count = 0;
static bool g_hw_count_seeded = false;
static bool g_prev_hall = false;

static bool is_cfg_complete_locked(const struct steering_hw_config *cfg)
{
    if (cfg->encoder_cpr == 0U) {
        return false;
    }
    if (!isfinite(cfg->gearbox_ratio) ||
        cfg->gearbox_ratio < STEERING_MIN_GEARBOX_RATIO ||
        cfg->gearbox_ratio > STEERING_MAX_GEARBOX_RATIO) {
        return false;
    }
    if (!isfinite(cfg->ratio_weight) ||
        cfg->ratio_weight < STEERING_MIN_RATIO_WEIGHT ||
        cfg->ratio_weight > STEERING_MAX_RATIO_WEIGHT) {
        return false;
    }
    return true;
}

/* Must be called with g_sensor_lock held */
static void recompute_angles_locked(void)
{
    g_state.encoder_cpr = g_hw_cfg.encoder_cpr;
    g_state.gearbox_ratio = g_hw_cfg.gearbox_ratio;
    g_state.ratio_weight = g_hw_cfg.ratio_weight;
    g_state.hw_configured = is_cfg_complete_locked(&g_hw_cfg);

    /* Refuse unsafe angle calculations until Ground Control configures mechanical constants */
    if (!g_state.hw_configured) {
        g_state.steering_wheel_angle_cdeg = 0;
        g_state.wheel_angle_cdeg = 0;
        return;
    }

    /* Single Source of Truth (SSOT): counts_per_sw_rev derived dynamically from runtime config */
    double counts_per_sw_rev = (double)g_hw_cfg.encoder_cpr * (double)g_hw_cfg.gearbox_ratio;
    if (counts_per_sw_rev <= 0.0) {
        g_state.steering_wheel_angle_cdeg = 0;
        g_state.wheel_angle_cdeg = 0;
        return;
    }

    int64_t rel_counts = g_state.raw_counts - g_state.zero_offset_counts;
    double sw_cdeg_d = ((double)rel_counts * 36000.0) / counts_per_sw_rev;

    if (sw_cdeg_d > (double)INT32_MAX) {
        sw_cdeg_d = (double)INT32_MAX;
    } else if (sw_cdeg_d < (double)INT32_MIN) {
        sw_cdeg_d = (double)INT32_MIN;
    }
    int32_t sw_cdeg = (int32_t)((sw_cdeg_d >= 0.0) ? (sw_cdeg_d + 0.5) : (sw_cdeg_d - 0.5));
    g_state.steering_wheel_angle_cdeg = sw_cdeg;

    /* Linear mapping (zero offset): tyre_angle = ratio_weight * steering_wheel_angle */
    float tyre_f = (float)sw_cdeg * g_hw_cfg.ratio_weight;
    int32_t tyre_cdeg = (int32_t)((tyre_f >= 0.0f) ? (tyre_f + 0.5f) : (tyre_f - 0.5f));

    if (tyre_cdeg > INT16_MAX) {
        tyre_cdeg = INT16_MAX;
    } else if (tyre_cdeg < INT16_MIN) {
        tyre_cdeg = INT16_MIN;
    }
    g_state.wheel_angle_cdeg = (int16_t)tyre_cdeg;
}

/* Must be called with g_sensor_lock held */
static void poll_encoder_locked(void)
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
    if (delta > (QDEC_HW_MODULUS / 2)) {
        delta -= QDEC_HW_MODULUS;
    } else if (delta < -(QDEC_HW_MODULUS / 2)) {
        delta += QDEC_HW_MODULUS;
    }

    g_prev_hw_count = cur_hw;
    g_state.raw_counts += delta;
    recompute_angles_locked();
}

int steering_sensor_init(bool *out_hall_ready, bool *out_encoder_ready)
{
    bool hall_ok = false;
    bool enc_ok = false;
    bool init_hall_val = false;
    uint32_t seed_cnt = 0;
    bool seeded = false;
    int ret = 0;

    if (hall_zero_gpio.port && gpio_is_ready_dt(&hall_zero_gpio)) {
        int rc = gpio_pin_configure_dt(&hall_zero_gpio, GPIO_INPUT);
        if (rc == 0) {
            int pin_val = gpio_pin_get_dt(&hall_zero_gpio);
            if (pin_val >= 0) {
                hall_ok = true;
                init_hall_val = (pin_val > 0);
            } else {
                LOG_ERR("Hall zero GPIO initial read failed: %d", pin_val);
                ret = pin_val;
            }
        } else {
            LOG_ERR("Failed to configure Hall zero GPIO: %d", rc);
            ret = rc;
        }
    } else {
        LOG_ERR("Hall zero GPIO device is not ready");
        ret = -ENODEV;
    }

    if (qdec_dev && device_is_ready(qdec_dev)) {
        if (sensor_sample_fetch_chan(qdec_dev, SENSOR_CHAN_ENCODER_COUNT) == 0) {
            struct sensor_value val;
            if (sensor_channel_get(qdec_dev, SENSOR_CHAN_ENCODER_COUNT, &val) == 0) {
                enc_ok = true;
                seed_cnt = (uint32_t)val.val1;
                seeded = true;
            }
        }
        if (!enc_ok) {
            LOG_ERR("ZYT52 QDEC encoder initial sample fetch failed");
            if (ret == 0) {
                ret = -EIO;
            }
        }
    } else {
        LOG_ERR("ZYT52 QDEC encoder device is not ready");
        if (ret == 0) {
            ret = -ENODEV;
        }
    }

    k_mutex_lock(&g_sensor_lock, K_FOREVER);
    /* Start unconfigured (0 / NAN) and with RAM-only zero_offset_counts = 0 */
    g_hw_cfg.encoder_cpr = 0U;
    g_hw_cfg.gearbox_ratio = NAN;
    g_hw_cfg.ratio_weight = NAN;

    g_state = (struct steering_sensor_state){
        .raw_counts         = 0,
        .zero_offset_counts = 0,
        .encoder_cpr        = 0U,
        .gearbox_ratio      = NAN,
        .ratio_weight       = NAN,
        .hw_configured      = false,
        .homed              = false,
        .hall_active        = init_hall_val,
        .encoder_ready      = enc_ok,
        .hall_ready         = hall_ok,
    };
    g_prev_hw_count = seed_cnt;
    g_hw_count_seeded = seeded;
    g_prev_hall = init_hall_val;
    k_mutex_unlock(&g_sensor_lock);

    if (out_hall_ready) {
        *out_hall_ready = hall_ok;
    }
    if (out_encoder_ready) {
        *out_encoder_ready = enc_ok;
    }

    if (hall_ok && enc_ok) {
        LOG_INF("Steering sensors ready (DT QDEC CPR=%u, awaiting NVS/GCS mechanical config)",
                DT_QDEC_CPR);
    }
    return ret;
}

uint32_t steering_sensor_get_dt_qdec_cpr(void)
{
    return DT_QDEC_CPR;
}

int steering_sensor_set_hw_config(const struct steering_hw_config *cfg, bool *out_cpr_mismatch)
{
    if (!cfg) {
        return -EINVAL;
    }

    if (out_cpr_mismatch) {
        *out_cpr_mismatch = false;
    }

    /* Validate any non-unset fields before mutating state */
    if (isfinite(cfg->gearbox_ratio) &&
        (cfg->gearbox_ratio < STEERING_MIN_GEARBOX_RATIO ||
         cfg->gearbox_ratio > STEERING_MAX_GEARBOX_RATIO)) {
        return -EINVAL;
    }
    if (isfinite(cfg->ratio_weight) &&
        (cfg->ratio_weight < STEERING_MIN_RATIO_WEIGHT ||
         cfg->ratio_weight > STEERING_MAX_RATIO_WEIGHT)) {
        return -EINVAL;
    }

    bool mismatch = (DT_QDEC_CPR > 0U && cfg->encoder_cpr > 0U && cfg->encoder_cpr != DT_QDEC_CPR);
    if (out_cpr_mismatch) {
        *out_cpr_mismatch = mismatch;
    }

    k_mutex_lock(&g_sensor_lock, K_FOREVER);
    g_hw_cfg = *cfg;
    recompute_angles_locked();
    bool complete = g_state.hw_configured;
    k_mutex_unlock(&g_sensor_lock);

    if (mismatch) {
        LOG_WRN("Runtime encoder_cpr (%u) differs from Devicetree st,counts-per-revolution (%u)!",
                cfg->encoder_cpr, DT_QDEC_CPR);
    }

    return complete ? 0 : -EAGAIN;
}

void steering_sensor_get_hw_config(struct steering_hw_config *out_cfg)
{
    if (!out_cfg) {
        return;
    }
    k_mutex_lock(&g_sensor_lock, K_FOREVER);
    *out_cfg = g_hw_cfg;
    k_mutex_unlock(&g_sensor_lock);
}

void steering_sensor_reset_hw_config(void)
{
    k_mutex_lock(&g_sensor_lock, K_FOREVER);
    g_hw_cfg.encoder_cpr = 0U;
    g_hw_cfg.gearbox_ratio = NAN;
    g_hw_cfg.ratio_weight = NAN;
    recompute_angles_locked();
    k_mutex_unlock(&g_sensor_lock);
}

bool steering_sensor_is_configured(void)
{
    k_mutex_lock(&g_sensor_lock, K_FOREVER);
    bool ok = g_state.hw_configured;
    k_mutex_unlock(&g_sensor_lock);
    return ok;
}

bool steering_sensor_update(bool allow_recal)
{
    bool hall_now = false;
    bool hall_read_ok = false;

    if (hall_zero_gpio.port) {
        int pin_val = gpio_pin_get_dt(&hall_zero_gpio);
        if (pin_val >= 0) {
            hall_now = (pin_val > 0);
            hall_read_ok = true;
        }
    }

    bool recalibrated = false;
    bool log_recal = false;
    bool log_ignored = false;
    int16_t logged_angle = 0;
    uint32_t logged_count = 0;

    k_mutex_lock(&g_sensor_lock, K_FOREVER);
    poll_encoder_locked();

    if (g_state.hall_ready && hall_read_ok) {
        g_state.hall_active = hall_now;
    } else {
        hall_now = false;
        g_state.hall_active = false;
    }

    /*
     * Core Hall + ZYT52 encoder zero-recalibration gate:
     * Trigger once on each rising pass across the Hall sensor (hall == 1),
     * and only when mechanical parameters are configured.
     */
    if (g_state.hw_configured && hall_now && !g_prev_hall) {
        int16_t tyre_angle = g_state.wheel_angle_cdeg;
        logged_angle = tyre_angle;

        if (allow_recal &&
            tyre_angle >= -STEERING_ZERO_TOLERANCE_CDEG &&
            tyre_angle <= STEERING_ZERO_TOLERANCE_CDEG) {
            g_state.zero_offset_counts = g_state.raw_counts;
            g_state.homed = true;
            recompute_angles_locked();
            g_state.recal_count++;
            logged_count = g_state.recal_count;
            recalibrated = true;
            log_recal = true;
        } else {
            g_state.ignored_hall_count++;
            log_ignored = true;
        }
    }

    g_prev_hall = hall_now;
    k_mutex_unlock(&g_sensor_lock);

    /* Logging strictly outside mutex critical section */
    if (log_recal) {
        LOG_INF("[HALL ZERO] Recalibrated center (drift=%d.%02d deg, count=%u)",
                logged_angle / 100, abs(logged_angle) % 100, logged_count);
    } else if (log_ignored) {
        LOG_DBG("[HALL ZERO] Ignored pass at tyre=%d.%02d deg (outside +-10.00 deg tolerance)",
                logged_angle / 100, abs(logged_angle) % 100);
    }

    return recalibrated;
}

void steering_sensor_set_zero_here(void)
{
    k_mutex_lock(&g_sensor_lock, K_FOREVER);
    poll_encoder_locked();
    g_state.zero_offset_counts = g_state.raw_counts;
    g_state.homed = true;
    recompute_angles_locked();
    k_mutex_unlock(&g_sensor_lock);
}

void steering_sensor_get_state(struct steering_sensor_state *out)
{
    if (!out) {
        return;
    }
    k_mutex_lock(&g_sensor_lock, K_FOREVER);
    *out = g_state;
    k_mutex_unlock(&g_sensor_lock);
}
