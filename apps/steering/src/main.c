/*
 * DEOS Firmware - Steering ECU Application
 *
 * Target Node:     DEOS_NODE_STEERING (0x11)
 * Primary Service: DEOS_SERVICE_STEERING (0x02)
 * Motor / Sensor:  ZYT52 DC motor with quadrature encoder (TIM1 QDEC) + Hall center-zero sensor
 * Hardware:        STM32H5 (NUCLEO-H563ZI)
 */

#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <deos/deos.h>
#include <deos/deos_cal.h>
#include <deos/deos_can.h>
#include <deos/deos_codec.h>
#include <deos/deos_fault.h>
#include <deos/deos_state.h>
#include <deos/deos_storage.h>
#include <vehicle/safety_config.h>

#include "steering_actuator.h"
#include "steering_sensor.h"

LOG_MODULE_REGISTER(steering_app, LOG_LEVEL_INF);

/* Onboard User LEDs (NUCLEO-H563ZI) */
static const struct gpio_dt_spec led_green  = GPIO_DT_SPEC_GET_OR(DT_ALIAS(led0), gpios, {0});
static const struct gpio_dt_spec led_yellow = GPIO_DT_SPEC_GET_OR(DT_ALIAS(led1), gpios, {0});
static const struct gpio_dt_spec led_red    = GPIO_DT_SPEC_GET_OR(DT_ALIAS(led2), gpios, {0});

/* Software endstops & mode (protected by g_cfg_lock) */
static K_MUTEX_DEFINE(g_cfg_lock);
static int16_t  g_min_angle_cdeg       = STEERING_DEFAULT_MIN_ANGLE;
static int16_t  g_max_angle_cdeg       = STEERING_DEFAULT_MAX_ANGLE;
static uint16_t g_kp_centi             = 100U;
static uint16_t g_ki_centi             = 0U;
static uint16_t g_kd_centi             = 0U;
static uint16_t g_deadband_cdeg        = STEERING_ACTUATOR_DEFAULT_DEADBAND_CDEG;
static uint16_t g_current_limit_deci_a = STEERING_ACTUATOR_DEFAULT_CURRENT_LIM_DA;
static uint16_t g_cmd_timeout_ms       = STEERING_ACTUATOR_DEFAULT_CMD_TIMEOUT_MS;
static uint8_t  g_steering_mode        = 0U;
static int16_t  g_chassis_yaw_rate     = 0;

/* Boot hardware readiness latch (#26): blocks STANDBY/READY/ACTIVE if sensors failed init */
static bool g_sensors_healthy = false;

/* NVS storage key for GCS-configured mechanical parameters ONLY (never zero_offset_counts, #21/#22) */
#define STEERING_HW_CFG_NVS_KEY    0x0220U
#define STEERING_HW_CFG_SCHEMA_VER 1U
#define STEERING_CAL_VALID_BIT     (1U << 0)

#ifdef DEOS_FAULT_STEERING_CMD_TIMEOUT
#define STEERING_FAULT_CMD_TIMEOUT DEOS_FAULT_STEERING_CMD_TIMEOUT
#else
#define STEERING_FAULT_CMD_TIMEOUT DEOS_FAULT_COMMUNICATION_TIMEOUT
#endif

static void put_f32_le(uint8_t *dst, float val)
{
    uint32_t bits = 0U;
    memcpy(&bits, &val, sizeof(bits));
    deos_put_u32_le(dst, bits);
}

static float get_f32_le(const uint8_t *src)
{
    uint32_t bits = deos_get_u32_le(src);
    float val = 0.0f;
    memcpy(&val, &bits, sizeof(val));
    return val;
}

static void leds_init(void)
{
    if (led_green.port && gpio_is_ready_dt(&led_green)) {
        gpio_pin_configure_dt(&led_green, GPIO_OUTPUT_INACTIVE);
    }
    if (led_yellow.port && gpio_is_ready_dt(&led_yellow)) {
        gpio_pin_configure_dt(&led_yellow, GPIO_OUTPUT_INACTIVE);
    }
    if (led_red.port && gpio_is_ready_dt(&led_red)) {
        gpio_pin_configure_dt(&led_red, GPIO_OUTPUT_INACTIVE);
    }
}

static void leds_update(deos_state_t current_state, bool hall_active, uint32_t ms_counter)
{
    bool g = false;
    bool y = false;
    bool r = false;

    switch (current_state) {
    case DEOS_STATE_INIT:
        g = (ms_counter % 600 < 200);
        y = (ms_counter % 600 >= 200 && ms_counter % 600 < 400);
        r = (ms_counter % 600 >= 400);
        break;
    case DEOS_STATE_STANDBY:
        g = y = (ms_counter % 1000 < 500);
        break;
    case DEOS_STATE_READY:
    case DEOS_STATE_ACTIVE:
        g = true;
        y = hall_active;
        break;
    case DEOS_STATE_CALIBRATING:
        y = (ms_counter % 300 < 150);
        g = hall_active;
        break;
    case DEOS_STATE_SAFE:
        r = true;
        g = y = (ms_counter % 250 < 125);
        break;
    case DEOS_STATE_FAULT:
        g = (ms_counter % 200 < 100);
        y = !g;
        r = g;
        break;
    default:
        break;
    }

    if (led_green.port && gpio_is_ready_dt(&led_green)) {
        gpio_pin_set_dt(&led_green, g);
    }
    if (led_yellow.port && gpio_is_ready_dt(&led_yellow)) {
        gpio_pin_set_dt(&led_yellow, y);
    }
    if (led_red.port && gpio_is_ready_dt(&led_red)) {
        gpio_pin_set_dt(&led_red, r);
    }
}

static struct can_state_change_callback g_can_state_cb;
static atomic_t g_can_bus_off_flag = ATOMIC_INIT(0);

/* ISR context: signal atomic flag only (no logging or mutexes in ISR) */
static void can_state_change_isr(const struct device *dev,
                                 struct can_state_change_callback *callback,
                                 enum can_state state,
                                 struct can_bus_err_cnt err_cnt)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(callback);
    ARG_UNUSED(err_cnt);

    if (state == CAN_STATE_BUS_OFF) {
        atomic_set(&g_can_bus_off_flag, 1);
    }
}

/* ========================================================================= */
/*                       STATE MACHINE GUARD & CALLBACKS                     */
/* ========================================================================= */

static int steering_state_validate_cb(deos_state_t current_state,
                                      deos_state_t requested_state,
                                      deos_node_id_t requester,
                                      void *ctx)
{
    ARG_UNUSED(current_state);
    ARG_UNUSED(requester);
    ARG_UNUSED(ctx);

    /* Always permit emergency transitions to SAFE or FAULT */
    if (requested_state == DEOS_STATE_SAFE || requested_state == DEOS_STATE_FAULT) {
        return 0;
    }

    /* #26: Block STANDBY / READY / ACTIVE / CALIBRATING if Encoder or Hall failed init */
    if (!g_sensors_healthy) {
        LOG_WRN("State transition to %s blocked: steering sensors not ready",
                deos_state_name(requested_state));
        return -ENODEV;
    }

    /* #21: Block arming (READY / ACTIVE) until GCS configures mechanical constants */
    if ((requested_state == DEOS_STATE_READY || requested_state == DEOS_STATE_ACTIVE) &&
        !steering_sensor_is_configured()) {
        LOG_WRN("State transition to %s blocked: mechanical constants unconfigured",
                deos_state_name(requested_state));
        return -EINVAL;
    }

    return 0;
}

static void steering_state_change_cb(deos_state_t old_state,
                                     deos_state_t new_state,
                                     deos_node_id_t requester,
                                     bool from_global_broadcast,
                                     void *ctx)
{
    ARG_UNUSED(from_global_broadcast);
    ARG_UNUSED(ctx);

    /* Cut motor output immediately before logging on any non-driving state (#20) */
    if (new_state == DEOS_STATE_SAFE ||
        new_state == DEOS_STATE_FAULT ||
        new_state == DEOS_STATE_CALIBRATING ||
        new_state == DEOS_STATE_STANDBY ||
        new_state == DEOS_STATE_INIT) {
        steering_actuator_stop();
    }

    LOG_INF("[STATE CHANGE] by Node 0x%02X: %s -> %s",
            requester, deos_state_name(old_state), deos_state_name(new_state));
}

/* ========================================================================= */
/*                          STEERING SERVICE HANDLERS                        */
/* ========================================================================= */

static int handle_set_target_angle(const deos_message_t *msg, void *user_data)
{
    ARG_UNUSED(user_data);

    deos_state_t cur_state = deos_state_get();
    if (cur_state != DEOS_STATE_ACTIVE && cur_state != DEOS_STATE_READY) {
        steering_actuator_stop();
        deos_send_response(msg, DEOS_RESULT_NOT_ALLOWED, NULL, 0);
        return DEOS_RESULT_NOT_ALLOWED;
    }

    if (!g_sensors_healthy || !steering_sensor_is_configured()) {
        steering_actuator_stop();
        deos_send_response(msg, DEOS_RESULT_NOT_READY, NULL, 0);
        return DEOS_RESULT_NOT_READY;
    }

    if (msg->payload_len < sizeof(struct deos_steering_target_payload)) {
        deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, NULL, 0);
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    int16_t target_angle = deos_get_i16_le(&msg->payload[0]);
    uint16_t target_vel = deos_get_u16_le(&msg->payload[2]);

    k_mutex_lock(&g_cfg_lock, K_FOREVER);
    int16_t min_a = g_min_angle_cdeg;
    int16_t max_a = g_max_angle_cdeg;
    k_mutex_unlock(&g_cfg_lock);

    if (target_angle < min_a || target_angle > max_a) {
        LOG_WRN("SET_TARGET_ANGLE out of range: %d.%02d deg",
                target_angle / 100, abs(target_angle) % 100);
        deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, NULL, 0);
        return DEOS_RESULT_OUT_OF_RANGE;
    }

    steering_actuator_set_target(target_angle, target_vel);

    LOG_DBG("[SET_TARGET_ANGLE] target=%d.%02d deg, vel=%u.%02u deg/s",
            target_angle / 100, abs(target_angle) % 100,
            target_vel / 100, target_vel % 100);

    deos_send_response(msg, DEOS_RESULT_SUCCESS, NULL, 0);
    return 0;
}

static int handle_set_mode(const deos_message_t *msg, void *user_data)
{
    ARG_UNUSED(user_data);

    if (msg->payload_len < sizeof(struct deos_steering_mode_payload)) {
        deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, NULL, 0);
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    k_mutex_lock(&g_cfg_lock, K_FOREVER);
    g_steering_mode = msg->payload[0];
    uint8_t mode = g_steering_mode;
    int16_t yaw = g_chassis_yaw_rate;
    ARG_UNUSED(yaw);
    k_mutex_unlock(&g_cfg_lock);

    LOG_INF("[SET_MODE] steering_mode=%u", mode);
    deos_send_response(msg, DEOS_RESULT_SUCCESS, NULL, 0);
    return 0;
}

static int handle_get_status(const deos_message_t *msg, void *user_data)
{
    ARG_UNUSED(user_data);

    struct steering_sensor_state s;
    struct steering_actuator_telemetry act;
    steering_sensor_get_state(&s);
    steering_actuator_get_telemetry(&act);

    k_mutex_lock(&g_cfg_lock, K_FOREVER);
    int16_t yaw = g_chassis_yaw_rate;
    k_mutex_unlock(&g_cfg_lock);

    struct deos_steering_status_payload status = {
        .current_angle      = s.wheel_angle_cdeg,
        .motor_current      = act.motor_current_deci_a,
        .motor_temp         = act.motor_temp_deci_c,
        .chassis_yaw_rate   = yaw,
        .is_tracking_target = act.is_tracking_target ? 1U : 0U,
    };

    deos_send_response(msg, DEOS_RESULT_SUCCESS, &status, sizeof(status));
    return 0;
}

/* ========================================================================= */
/*          GROUND CONTROL PARAMETER HANDLERS (0xE0..0xE3, #21/#25/#27)      */
/* ========================================================================= */

static void update_config_fault_state(bool cpr_mismatch)
{
    if (cpr_mismatch) {
        deos_fault_raise(STEERING_FAULT_CPR_MISMATCH, DEOS_FAULT_SEVERITY_ERROR);
        return;
    }

    if (steering_sensor_is_configured()) {
        deos_fault_clear(DEOS_FAULT_INVALID_CONFIGURATION);
    } else {
        deos_fault_raise(DEOS_FAULT_INVALID_CONFIGURATION, DEOS_FAULT_SEVERITY_ERROR);
    }
}

static int handle_get_parameter(const deos_message_t *msg, void *user_data)
{
    ARG_UNUSED(user_data);

    if (msg->payload_len < 2U) {
        deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, NULL, 0);
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    uint16_t param_id = deos_get_u16_le(&msg->payload[0]);
    uint8_t resp[6];
    deos_put_u16_le(&resp[0], param_id);
    uint8_t resp_len = 0U;

    struct steering_hw_config hw;
    steering_sensor_get_hw_config(&hw);

    k_mutex_lock(&g_cfg_lock, K_FOREVER);
    int16_t min_a = g_min_angle_cdeg;
    int16_t max_a = g_max_angle_cdeg;
    uint16_t kp = g_kp_centi;
    uint16_t ki = g_ki_centi;
    uint16_t kd = g_kd_centi;
    uint16_t db = g_deadband_cdeg;
    uint16_t clim = g_current_limit_deci_a;
    uint16_t tout = g_cmd_timeout_ms;
    k_mutex_unlock(&g_cfg_lock);

    switch (param_id) {
    case DEOS_PARAM_STEERING_ENCODER_CPR:
        deos_put_u32_le(&resp[2], hw.encoder_cpr); /* 0 when unconfigured */
        resp_len = 6U;
        break;
    case DEOS_PARAM_STEERING_GEARBOX_RATIO:
        put_f32_le(&resp[2], hw.gearbox_ratio);    /* IEEE-754 NaN when unconfigured */
        resp_len = 6U;
        break;
    case DEOS_PARAM_STEERING_RATIO_WEIGHT:
        put_f32_le(&resp[2], hw.ratio_weight);     /* IEEE-754 NaN when unconfigured */
        resp_len = 6U;
        break;
    case DEOS_PARAM_STEERING_PID_KP:
        deos_put_u16_le(&resp[2], kp);
        resp_len = 4U;
        break;
    case DEOS_PARAM_STEERING_PID_KI:
        deos_put_u16_le(&resp[2], ki);
        resp_len = 4U;
        break;
    case DEOS_PARAM_STEERING_PID_KD:
        deos_put_u16_le(&resp[2], kd);
        resp_len = 4U;
        break;
    case DEOS_PARAM_STEERING_DEADBAND:
        deos_put_u16_le(&resp[2], db);
        resp_len = 4U;
        break;
    case DEOS_PARAM_STEERING_MIN_ANGLE:
        deos_put_i16_le(&resp[2], min_a);
        resp_len = 4U;
        break;
    case DEOS_PARAM_STEERING_MAX_ANGLE:
        deos_put_i16_le(&resp[2], max_a);
        resp_len = 4U;
        break;
    case DEOS_PARAM_STEERING_CURRENT_LIMIT:
        deos_put_u16_le(&resp[2], clim);
        resp_len = 4U;
        break;
    case DEOS_PARAM_STEERING_TRACK_TIMEOUT_MS:
        deos_put_u16_le(&resp[2], tout);
        resp_len = 4U;
        break;
    default:
        deos_send_response(msg, DEOS_RESULT_UNSUPPORTED, NULL, 0);
        return DEOS_RESULT_UNSUPPORTED;
    }

    deos_send_response(msg, DEOS_RESULT_SUCCESS, resp, resp_len);
    return 0;
}

static int handle_set_parameter(const deos_message_t *msg, void *user_data)
{
    ARG_UNUSED(user_data);

    deos_state_t cur_state = deos_state_get();
    if (cur_state == DEOS_STATE_ACTIVE || cur_state == DEOS_STATE_READY) {
        deos_send_response(msg, DEOS_RESULT_NOT_ALLOWED, NULL, 0);
        return DEOS_RESULT_NOT_ALLOWED;
    }

    if (msg->payload_len < 4U) {
        deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, NULL, 0);
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    uint16_t param_id = deos_get_u16_le(&msg->payload[0]);
    const uint8_t *val_bytes = &msg->payload[2];
    uint8_t val_len = (uint8_t)(msg->payload_len - 2U);

    struct steering_hw_config hw;
    steering_sensor_get_hw_config(&hw);
    bool hw_modified = false;

    switch (param_id) {
    case DEOS_PARAM_STEERING_ENCODER_CPR: {
        if (val_len < 4U) {
            deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, NULL, 0);
            return DEOS_RESULT_INVALID_PARAMETER;
        }
        uint32_t cpr = deos_get_u32_le(val_bytes);
        if (cpr == 0U) {
            deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, NULL, 0);
            return DEOS_RESULT_OUT_OF_RANGE;
        }
        hw.encoder_cpr = cpr;
        hw_modified = true;
        break;
    }
    case DEOS_PARAM_STEERING_GEARBOX_RATIO: {
        if (val_len < 4U) {
            deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, NULL, 0);
            return DEOS_RESULT_INVALID_PARAMETER;
        }
        float gr = get_f32_le(val_bytes);
        if (!isfinite(gr) || gr < STEERING_MIN_GEARBOX_RATIO || gr > STEERING_MAX_GEARBOX_RATIO) {
            deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, NULL, 0);
            return DEOS_RESULT_OUT_OF_RANGE;
        }
        hw.gearbox_ratio = gr;
        hw_modified = true;
        break;
    }
    case DEOS_PARAM_STEERING_RATIO_WEIGHT: {
        if (val_len < 4U) {
            deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, NULL, 0);
            return DEOS_RESULT_INVALID_PARAMETER;
        }
        float w = get_f32_le(val_bytes);
        if (!isfinite(w) || w < STEERING_MIN_RATIO_WEIGHT || w > STEERING_MAX_RATIO_WEIGHT) {
            deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, NULL, 0);
            return DEOS_RESULT_OUT_OF_RANGE;
        }
        hw.ratio_weight = w;
        hw_modified = true;
        break;
    }
    case DEOS_PARAM_STEERING_PID_KP:
    case DEOS_PARAM_STEERING_PID_KI:
    case DEOS_PARAM_STEERING_PID_KD:
    case DEOS_PARAM_STEERING_DEADBAND: {
        uint16_t v = deos_get_u16_le(val_bytes);
        uint16_t kp, ki, kd, db;
        k_mutex_lock(&g_cfg_lock, K_FOREVER);
        if (param_id == DEOS_PARAM_STEERING_PID_KP) g_kp_centi = v;
        else if (param_id == DEOS_PARAM_STEERING_PID_KI) g_ki_centi = v;
        else if (param_id == DEOS_PARAM_STEERING_PID_KD) g_kd_centi = v;
        else g_deadband_cdeg = v;
        kp = g_kp_centi;
        ki = g_ki_centi;
        kd = g_kd_centi;
        db = g_deadband_cdeg;
        k_mutex_unlock(&g_cfg_lock);
        steering_actuator_set_pid(kp, ki, kd, db);
        break;
    }
    case DEOS_PARAM_STEERING_MIN_ANGLE: {
        int16_t v = deos_get_i16_le(val_bytes);
        k_mutex_lock(&g_cfg_lock, K_FOREVER);
        if (v >= g_max_angle_cdeg) {
            k_mutex_unlock(&g_cfg_lock);
            deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, NULL, 0);
            return DEOS_RESULT_OUT_OF_RANGE;
        }
        g_min_angle_cdeg = v;
        k_mutex_unlock(&g_cfg_lock);
        break;
    }
    case DEOS_PARAM_STEERING_MAX_ANGLE: {
        int16_t v = deos_get_i16_le(val_bytes);
        k_mutex_lock(&g_cfg_lock, K_FOREVER);
        if (v <= g_min_angle_cdeg) {
            k_mutex_unlock(&g_cfg_lock);
            deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, NULL, 0);
            return DEOS_RESULT_OUT_OF_RANGE;
        }
        g_max_angle_cdeg = v;
        k_mutex_unlock(&g_cfg_lock);
        break;
    }
    case DEOS_PARAM_STEERING_CURRENT_LIMIT:
    case DEOS_PARAM_STEERING_TRACK_TIMEOUT_MS: {
        uint16_t v = deos_get_u16_le(val_bytes);
        uint16_t clim, tout;
        k_mutex_lock(&g_cfg_lock, K_FOREVER);
        if (param_id == DEOS_PARAM_STEERING_CURRENT_LIMIT) g_current_limit_deci_a = v;
        else g_cmd_timeout_ms = v;
        clim = g_current_limit_deci_a;
        tout = g_cmd_timeout_ms;
        k_mutex_unlock(&g_cfg_lock);
        steering_actuator_set_safety_limits(clim, tout);
        break;
    }
    default:
        deos_send_response(msg, DEOS_RESULT_UNSUPPORTED, NULL, 0);
        return DEOS_RESULT_UNSUPPORTED;
    }

    if (hw_modified) {
        bool cpr_mismatch = false;
        int rc = steering_sensor_set_hw_config(&hw, &cpr_mismatch);
        if (rc == -EINVAL) {
            deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, NULL, 0);
            return DEOS_RESULT_OUT_OF_RANGE;
        }
        update_config_fault_state(cpr_mismatch);
    }

    deos_send_response(msg, DEOS_RESULT_SUCCESS, NULL, 0);
    return 0;
}

static int handle_save_parameters(const deos_message_t *msg, void *user_data)
{
    ARG_UNUSED(user_data);

    /* #21: Persist mechanical constants to Flash ONLY on explicit GCS command when complete */
    if (!steering_sensor_is_configured()) {
        LOG_WRN("SAVE_PARAMETERS rejected: mechanical constants still incomplete (0/NaN)");
        deos_send_response(msg, DEOS_RESULT_NOT_READY, NULL, 0);
        return DEOS_RESULT_NOT_READY;
    }

    struct steering_hw_config hw;
    steering_sensor_get_hw_config(&hw);

    uint32_t dt_cpr = steering_sensor_get_dt_qdec_cpr();
    if (dt_cpr > 0U && hw.encoder_cpr != dt_cpr) {
        LOG_ERR("SAVE_PARAMETERS rejected: encoder_cpr (%u) != DT QDEC CPR (%u)",
                hw.encoder_cpr, dt_cpr);
        deos_fault_raise(STEERING_FAULT_CPR_MISMATCH, DEOS_FAULT_SEVERITY_ERROR);
        deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, NULL, 0);
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    int rc = deos_storage_save(STEERING_HW_CFG_NVS_KEY,
                               STEERING_HW_CFG_SCHEMA_VER,
                               &hw, sizeof(hw));
    if (rc != 0) {
        LOG_ERR("Failed to save mechanical parameters to NVS: %d", rc);
        deos_fault_raise(DEOS_FAULT_LOCAL_STORAGE_ERROR, DEOS_FAULT_SEVERITY_ERROR);
        deos_send_response(msg, DEOS_RESULT_INTERNAL_ERROR, NULL, 0);
        return DEOS_RESULT_INTERNAL_ERROR;
    }

    deos_fault_clear(DEOS_FAULT_INVALID_CONFIGURATION);
    deos_fault_clear(DEOS_FAULT_CAL_DATA_CORRUPT);
    LOG_INF("Saved GCS mechanical parameters to NVS (CPR=%u)", hw.encoder_cpr);
    deos_send_response(msg, DEOS_RESULT_SUCCESS, NULL, 0);
    return 0;
}

static int handle_restore_defaults(const deos_message_t *msg, void *user_data)
{
    ARG_UNUSED(user_data);

    deos_state_t cur_state = deos_state_get();
    if (cur_state == DEOS_STATE_ACTIVE || cur_state == DEOS_STATE_READY) {
        deos_send_response(msg, DEOS_RESULT_NOT_ALLOWED, NULL, 0);
        return DEOS_RESULT_NOT_ALLOWED;
    }

    steering_actuator_stop();
    (void)deos_storage_delete(STEERING_HW_CFG_NVS_KEY);
    steering_sensor_reset_hw_config();
    deos_fault_raise(DEOS_FAULT_INVALID_CONFIGURATION, DEOS_FAULT_SEVERITY_ERROR);

    LOG_INF("Cleared NVS mechanical parameters; node returned to unconfigured (0/NaN)");
    deos_send_response(msg, DEOS_RESULT_SUCCESS, NULL, 0);
    return 0;
}

/* ========================================================================= */
/*          CALIBRATION ROUTINE: STEERING_ZERO_CENTER (RAM-ONLY, #22)        */
/* ========================================================================= */

static int cal_zero_center_start(const struct deos_calibration_start_payload *req,
                                 uint16_t *out_fault_id, void *ctx)
{
    ARG_UNUSED(req);
    ARG_UNUSED(ctx);

    steering_actuator_stop();

    if (!g_sensors_healthy || !steering_sensor_is_configured()) {
        *out_fault_id = DEOS_FAULT_CAL_PRECONDITION_FAILED;
        return DEOS_CAL_STEP_FAILED;
    }

    LOG_INF("STEERING_ZERO_CENTER started — waiting for Hall == 1 center pass");
    return DEOS_CAL_STEP_RUNNING;
}

static int cal_zero_center_step(uint8_t *progress_pct, uint8_t *step_id,
                                uint16_t *out_fault_id, void *ctx)
{
    ARG_UNUSED(out_fault_id);
    ARG_UNUSED(ctx);

    struct steering_sensor_state s;
    steering_sensor_get_state(&s);

    *step_id = 0;

    if (s.hall_active) {
        /* Capture session-local zero reference in RAM only (never written to Flash, #22) */
        steering_sensor_set_zero_here();
        *progress_pct = 100;
        LOG_INF("STEERING_ZERO_CENTER homed in RAM (zero_offset_counts is session-local)");
        return DEOS_CAL_STEP_DONE;
    }

    *progress_pct = 25;
    return DEOS_CAL_STEP_RUNNING;
}

static void cal_zero_center_abort(void *ctx)
{
    ARG_UNUSED(ctx);
    steering_actuator_stop();
    LOG_WRN("STEERING_ZERO_CENTER aborted");
}

static int cal_zero_center_save(void *ctx)
{
    ARG_UNUSED(ctx);
    /*
     * #22: Incremental encoder zero_offset_counts MUST NOT be persisted to Flash/NVS
     * because the hardware counter resets to 0 on every boot. Mark session valid in RAM.
     */
    deos_fault_clear(DEOS_FAULT_CAL_UNCALIBRATED);
    return 0;
}

static int cal_zero_center_clear(void *ctx)
{
    ARG_UNUSED(ctx);
    deos_fault_raise(DEOS_FAULT_CAL_UNCALIBRATED, DEOS_FAULT_SEVERITY_WARNING);
    return 0;
}

static void steering_config_and_cal_init(void)
{
    int st_rc = deos_storage_init();
    if (st_rc != 0) {
        LOG_WRN("Steering NVS storage init returned %d", st_rc);
    }

    /* Clean up any legacy NVS record left under the routine ID from earlier WIP (#22) */
    (void)deos_storage_delete(DEOS_CAL_ROUTINE_STEERING_ZERO_CENTER);

    deos_cal_routine_ops_t ops = {
        .routine_id        = DEOS_CAL_ROUTINE_STEERING_ZERO_CENTER,
        .default_timeout_s = 30,
        .valid_bit         = STEERING_CAL_VALID_BIT,
        .start             = cal_zero_center_start,
        .step              = cal_zero_center_step,
        .abort             = cal_zero_center_abort,
        .save              = cal_zero_center_save,
        .clear             = cal_zero_center_clear,
    };
    deos_cal_register_routine(&ops, NULL);

    /* Incremental homing is required on every power cycle */
    deos_fault_raise(DEOS_FAULT_CAL_UNCALIBRATED, DEOS_FAULT_SEVERITY_WARNING);

    /* #21: Load GCS-configured mechanical constants from NVS if present; otherwise stay 0/NaN */
    struct steering_hw_config stored_hw;
    int load_rc = deos_storage_load(STEERING_HW_CFG_NVS_KEY,
                                    STEERING_HW_CFG_SCHEMA_VER,
                                    &stored_hw, sizeof(stored_hw));
    if (load_rc == 0) {
        bool cpr_mismatch = false;
        int apply_rc = steering_sensor_set_hw_config(&stored_hw, &cpr_mismatch);
        if (apply_rc == 0 && !cpr_mismatch) {
            LOG_INF("Loaded GCS mechanical config from NVS (CPR=%u)", stored_hw.encoder_cpr);
        } else {
            LOG_ERR("NVS mechanical config invalid or mismatches DT QDEC CPR (rc=%d, mismatch=%d)",
                    apply_rc, cpr_mismatch ? 1 : 0);
            update_config_fault_state(cpr_mismatch);
        }
    } else if (load_rc == -EBADMSG) {
        LOG_ERR("Corrupt mechanical config in NVS; keeping 0/NaN");
        deos_fault_raise(DEOS_FAULT_CAL_DATA_CORRUPT, DEOS_FAULT_SEVERITY_ERROR);
        deos_fault_raise(DEOS_FAULT_INVALID_CONFIGURATION, DEOS_FAULT_SEVERITY_ERROR);
    } else {
        LOG_WRN("No GCS mechanical config in NVS (0/NaN); raising INVALID_CONFIGURATION");
        deos_fault_raise(DEOS_FAULT_INVALID_CONFIGURATION, DEOS_FAULT_SEVERITY_ERROR);
    }
}

/* ========================================================================= */
/*                               MAIN ENTRY POINT                            */
/* ========================================================================= */

int main(void)
{
    LOG_INF("DEOS Steering ECU starting (Node 0x%02X, ZYT52 QDEC + Hall zero)",
            DEOS_NODE_STEERING);

    leds_init();
    steering_actuator_init();

    bool hall_ok = false;
    bool encoder_ok = false;
    int sensor_rc = steering_sensor_init(&hall_ok, &encoder_ok);
    g_sensors_healthy = (sensor_rc == 0 && hall_ok && encoder_ok);

    struct deos_config d_cfg = {
        .node_id = DEOS_NODE_STEERING,
        .router_enabled = false,
        .hosted_nodes_enabled = false,
    };

    int ret = deos_init(&d_cfg);
    if (ret != 0) {
        LOG_ERR("DEOS core init failed: %d", ret);
        return ret;
    }

    uint32_t supported_services = (1U << DEOS_SERVICE_SYSTEM) |
                                  (1U << DEOS_SERVICE_STEERING) |
                                  (1U << DEOS_SERVICE_CALIBRATION) |
                                  (1U << DEOS_SERVICE_DIAGNOSTIC);
    deos_set_node_info(DEOS_HW_TYPE_STM32H5, 1, 1, 0, 0x53544552U /* 'STER' */, supported_services);

    /* Configure SET_STATE + remote physical E-STOP SAFE sources from vehicle SSOT */
    deos_vehicle_configure_endpoint_state_sources(DEOS_NODE_STEERING);
    deos_state_set_callbacks(steering_state_validate_cb, steering_state_change_cb, NULL);

    /* #26: Escalate ERROR faults if encoder or Hall sensor failed initialization */
    if (!encoder_ok) {
        LOG_ERR("Raising ERROR fault: ZYT52 QDEC encoder not ready");
        deos_fault_raise(STEERING_FAULT_ENCODER_NOT_READY, DEOS_FAULT_SEVERITY_ERROR);
    }
    if (!hall_ok) {
        LOG_ERR("Raising ERROR fault: Hall center-zero GPIO not ready");
        deos_fault_raise(STEERING_FAULT_HALL_NOT_READY, DEOS_FAULT_SEVERITY_ERROR);
    }

    steering_config_and_cal_init();

    /* Functional Steering Handlers */
    deos_register_handler(DEOS_CLASS_COMMAND, DEOS_SERVICE_STEERING,
                          DEOS_CMD_STEERING_SET_TARGET_ANGLE, handle_set_target_angle, NULL);
    deos_register_handler(DEOS_CLASS_COMMAND, DEOS_SERVICE_STEERING,
                          DEOS_CMD_STEERING_SET_MODE, handle_set_mode, NULL);
    deos_register_handler(DEOS_CLASS_REQUEST, DEOS_SERVICE_STEERING,
                          DEOS_CMD_STEERING_GET_STATUS, handle_get_status, NULL);

    /* Ground Control Parameter Handlers (CONFIG & REQUEST classes) */
    deos_register_handler(DEOS_CLASS_REQUEST, DEOS_SERVICE_STEERING,
                          DEOS_CMD_GET_PARAMETER, handle_get_parameter, NULL);
    deos_register_handler(DEOS_CLASS_CONFIG, DEOS_SERVICE_STEERING,
                          DEOS_CMD_GET_PARAMETER, handle_get_parameter, NULL);
    deos_register_handler(DEOS_CLASS_CONFIG, DEOS_SERVICE_STEERING,
                          DEOS_CMD_SET_PARAMETER, handle_set_parameter, NULL);
    deos_register_handler(DEOS_CLASS_CONFIG, DEOS_SERVICE_STEERING,
                          DEOS_CMD_SAVE_PARAMETERS, handle_save_parameters, NULL);
    deos_register_handler(DEOS_CLASS_CONFIG, DEOS_SERVICE_STEERING,
                          DEOS_CMD_RESTORE_DEFAULTS, handle_restore_defaults, NULL);

    const struct device *can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_can_primary));
    if (!device_is_ready(can_dev)) {
        LOG_ERR("CAN-FD device is not ready");
        return -ENODEV;
    }

    ret = deos_can_transport_init(can_dev);
    if (ret != 0) {
        LOG_ERR("DEOS CAN-FD transport init failed: %d", ret);
        return ret;
    }
    can_init_state_change_callback(&g_can_state_cb, can_state_change_isr);
    (void)can_add_state_change_callback(can_dev, &g_can_state_cb);

    ret = deos_start();
    if (ret != 0) {
        LOG_ERR("deos_start failed: %d", ret);
        return ret;
    }

    ret = deos_can_transport_start();
    if (ret != 0) {
        LOG_ERR("deos_can_transport_start failed: %d", ret);
        return ret;
    }

    /* Transition INIT -> STANDBY only when hardware sensors passed boot self-test (#26) */
    if (g_sensors_healthy) {
        deos_state_set(DEOS_STATE_STANDBY);
        (void)deos_send_heartbeat(DEOS_STATE_STANDBY);
        LOG_INF("DEOS Steering ECU in STANDBY (configured=%d)",
                steering_sensor_is_configured() ? 1 : 0);
    } else {
        LOG_ERR("DEOS Steering ECU held in INIT due to sensor readiness failure");
    }

    uint32_t ms_counter = 0;
    struct steering_sensor_state s;

    while (1) {
        k_sleep(K_MSEC(10));
        ms_counter += 10;

        if (atomic_cas(&g_can_bus_off_flag, 1, 0)) {
            steering_actuator_stop();
            LOG_ERR("CAN-FD entered BUS_OFF; actuator output stopped");
            deos_fault_raise(DEOS_FAULT_CAN_BUS_OFF, DEOS_FAULT_SEVERITY_ERROR);
        }

        deos_state_t cur_state = deos_state_get();

        bool allow_runtime_recal = (g_sensors_healthy &&
                                    cur_state != DEOS_STATE_FAULT &&
                                    cur_state != DEOS_STATE_SAFE &&
                                    cur_state != DEOS_STATE_CALIBRATING);
        if (steering_sensor_update(allow_runtime_recal)) {
            deos_fault_clear(DEOS_FAULT_CAL_UNCALIBRATED);
        }
        steering_sensor_get_state(&s);

        bool allow_drive = (g_sensors_healthy &&
                            s.hw_configured &&
                            (cur_state == DEOS_STATE_ACTIVE || cur_state == DEOS_STATE_READY));
        if (steering_actuator_control_tick(s.wheel_angle_cdeg, allow_drive)) {
            LOG_WRN("Steering command timeout in ACTIVE/READY; motor output stopped");
            deos_fault_raise(STEERING_FAULT_CMD_TIMEOUT, DEOS_FAULT_SEVERITY_ERROR);
        }

        deos_cal_tick();
        leds_update(cur_state, s.hall_active, ms_counter);
    }

    return 0;
}
