#include "hall_sensor_zephyr.h"
#include "hall_speed.h"

#include <errno.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(traction_hall, LOG_LEVEL_INF);

static const struct gpio_dt_spec s_hall_gpios[3] = {
    GPIO_DT_SPEC_GET_OR(DT_ALIAS(hall_a), gpios, {0}),
    GPIO_DT_SPEC_GET_OR(DT_ALIAS(hall_b), gpios, {0}),
    GPIO_DT_SPEC_GET_OR(DT_ALIAS(hall_c), gpios, {0}),
};

static struct k_spinlock s_lock;
static HallSpeed_t s_hall;
static bool s_ready;
static struct gpio_callback s_cb[3];
static uint32_t s_last_cyc;
static uint32_t s_accum_us;

static inline uint32_t hall_now_us_locked(void)
{
    uint32_t now_cyc = k_cycle_get_32();
    uint32_t dt_cyc = now_cyc - s_last_cyc;
    uint32_t dt_us = k_cyc_to_us_floor32(dt_cyc);

    if (dt_us > 0U) {
        s_accum_us += dt_us;
        s_last_cyc += k_us_to_cyc_floor32(dt_us);
    }

    return s_accum_us;
}

static uint8_t hall_read_raw_state(void)
{
    int a_val = gpio_pin_get_dt(&s_hall_gpios[0]);
    int b_val = gpio_pin_get_dt(&s_hall_gpios[1]);
    int c_val = gpio_pin_get_dt(&s_hall_gpios[2]);

    uint8_t a = (a_val > 0) ? 1U : 0U;
    uint8_t b = (b_val > 0) ? 1U : 0U;
    uint8_t c = (c_val > 0) ? 1U : 0U;

    return (uint8_t)((a << 2) | (b << 1) | c);
}

static void hall_edge_isr(const struct device *port,
                          struct gpio_callback *cb,
                          uint32_t pins)
{
    ARG_UNUSED(port);
    ARG_UNUSED(cb);
    ARG_UNUSED(pins);

    k_spinlock_key_t key = k_spin_lock(&s_lock);
    if (s_ready) {
        uint32_t now_us = hall_now_us_locked();
        uint8_t state = hall_read_raw_state();
        HallSpeed_EdgeCallback(&s_hall, now_us, state);
    }
    k_spin_unlock(&s_lock, key);
}

static void hall_cleanup_gpios(size_t count)
{
    for (size_t i = 0; i < count; i++) {
        (void)gpio_pin_interrupt_configure_dt(&s_hall_gpios[i], GPIO_INT_DISABLE);
        (void)gpio_remove_callback(s_hall_gpios[i].port, &s_cb[i]);
    }
}

int hall_sensor_init(uint32_t update_period_ms)
{
    k_spinlock_key_t key = k_spin_lock(&s_lock);
    s_ready = false;
    k_spin_unlock(&s_lock, key);

    for (size_t i = 0; i < ARRAY_SIZE(s_hall_gpios); i++) {
        if (s_hall_gpios[i].port == NULL || !gpio_is_ready_dt(&s_hall_gpios[i])) {
            LOG_ERR("Hall GPIO %zu device is not ready", i);
            hall_cleanup_gpios(i);
            return -ENODEV;
        }

        int rc = gpio_pin_configure_dt(&s_hall_gpios[i], GPIO_INPUT);
        if (rc != 0) {
            LOG_ERR("Failed to configure Hall GPIO %zu: %d", i, rc);
            hall_cleanup_gpios(i);
            return rc;
        }

        gpio_init_callback(&s_cb[i], hall_edge_isr, BIT(s_hall_gpios[i].pin));
        rc = gpio_add_callback(s_hall_gpios[i].port, &s_cb[i]);
        if (rc != 0) {
            LOG_ERR("Failed to register callback for Hall GPIO %zu: %d", i, rc);
            hall_cleanup_gpios(i);
            return rc;
        }

        rc = gpio_pin_interrupt_configure_dt(&s_hall_gpios[i], GPIO_INT_EDGE_BOTH);
        if (rc != 0) {
            LOG_ERR("Failed to enable EXTI on Hall GPIO %zu: %d", i, rc);
            (void)gpio_remove_callback(s_hall_gpios[i].port, &s_cb[i]);
            hall_cleanup_gpios(i);
            return rc;
        }
    }

    HallSpeed_Config_t cfg = {
        .is_inverted = IS_ENABLED(CONFIG_TRACTION_HALL_INVERTED) ? 1U : 0U,
        .pole_pairs = (uint8_t)CONFIG_TRACTION_HALL_POLE_PAIRS,
        .edges_per_elec_rev = (uint8_t)CONFIG_TRACTION_HALL_EDGES_PER_ELEC_REV,
        .gear_ratio = (float)CONFIG_TRACTION_HALL_GEAR_RATIO_X100 / 100.0f,
        .wheel_radius_m = (float)CONFIG_TRACTION_HALL_WHEEL_RADIUS_MM / 1000.0f,
        .timeout_ms = (uint32_t)CONFIG_TRACTION_HALL_TIMEOUT_MS,
        .update_period_ms = update_period_ms,
        .filter_alpha = (float)CONFIG_TRACTION_HALL_FILTER_ALPHA_PCT / 100.0f,
    };

    key = k_spin_lock(&s_lock);
    s_last_cyc = k_cycle_get_32();
    s_accum_us = 0U;
    HallSpeed_Init(&s_hall, &cfg);
    s_ready = true;
    k_spin_unlock(&s_lock, key);

    LOG_INF("3-phase Hall speed sensor ready (P=%u, edges=%u, ratio=%u.%02u, r=%u mm, timeout=%u ms, inv=%u)",
            cfg.pole_pairs,
            cfg.edges_per_elec_rev,
            CONFIG_TRACTION_HALL_GEAR_RATIO_X100 / 100,
            CONFIG_TRACTION_HALL_GEAR_RATIO_X100 % 100,
            CONFIG_TRACTION_HALL_WHEEL_RADIUS_MM,
            cfg.timeout_ms,
            cfg.is_inverted);

    return 0;
}

void hall_sensor_update(void)
{
    k_spinlock_key_t key = k_spin_lock(&s_lock);
    if (s_ready) {
        (void)hall_now_us_locked();
        HallSpeed_Update(&s_hall);
    }
    k_spin_unlock(&s_lock, key);
}

void hall_sensor_get_snapshot(struct hall_sensor_snapshot *out)
{
    if (out == NULL) {
        return;
    }

    k_spinlock_key_t key = k_spin_lock(&s_lock);
    out->ready = s_ready;
    out->motor_rpm = s_hall.motor_rpm;
    out->vehicle_speed_ms = s_hall.vehicle_speed_ms;
    out->vehicle_speed_kmh = s_hall.vehicle_speed_kmh;
    out->direction = s_hall.direction;
    k_spin_unlock(&s_lock, key);

    float cms_f = (out->vehicle_speed_ms * 100.0f) + 0.5f;
    if (!out->ready || cms_f <= 0.0f) {
        out->speed_cms = 0U;
    } else if (cms_f >= (float)UINT16_MAX) {
        out->speed_cms = UINT16_MAX;
    } else {
        out->speed_cms = (uint16_t)cms_f;
    }
}
