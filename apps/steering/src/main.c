/*
 * DEOS Firmware - Steering ECU Application
 *
 * Target Node:     DEOS_NODE_STEERING (0x11)
 * Primary Service: DEOS_SERVICE_STEERING (0x02)
 * Motor / Sensor:  ZYT52 DC motor with quadrature encoder (TIM1 QDEC) + Hall center-zero sensor
 * Hardware:        STM32H5 (NUCLEO-H563ZI)
 */

#include <errno.h>
#include <stdlib.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/shell/shell.h>
#include <deos/deos.h>
#include <deos/deos_cal.h>
#include <deos/deos_can.h>
#include <deos/deos_fault.h>
#include <deos/deos_state.h>
#include <deos/deos_storage.h>

#include "steering_sensor.h"

LOG_MODULE_REGISTER(steering_app, LOG_LEVEL_INF);

/* Onboard User LEDs (NUCLEO-H563ZI) */
static const struct gpio_dt_spec led_green  = GPIO_DT_SPEC_GET_OR(DT_ALIAS(led0), gpios, {0});
static const struct gpio_dt_spec led_yellow = GPIO_DT_SPEC_GET_OR(DT_ALIAS(led1), gpios, {0});
static const struct gpio_dt_spec led_red    = GPIO_DT_SPEC_GET_OR(DT_ALIAS(led2), gpios, {0});

/* Internal Steering Control State */
static int16_t  g_target_angle_cdeg = 0;     /* 0.01 deg */
static uint16_t g_target_ang_vel    = 0;     /* 0.01 deg/s */
static uint8_t  g_steering_mode     = 0;
static uint16_t g_motor_current     = 0;     /* 0.1 A */
static int16_t  g_motor_temp        = 300;   /* 30.0 degC */
static int16_t  g_chassis_yaw_rate  = 0;     /* 0.01 deg/s */
static uint8_t  g_is_tracking       = 0;

/* Calibration & Ratio Weight Data (Persisted in STM32 NVS) */
#define STEERING_CAL_SCHEMA_VER   1U
#define STEERING_CAL_VALID_BIT    (1U << 0)
#define STEERING_RATIO_NVS_KEY    0x0201U
#define STEERING_RATIO_SCHEMA_VER 1U

struct steering_cal_data {
    int64_t zero_offset_counts;
} __attribute__((packed));

struct steering_ratio_nvs_data {
    float ratio_weight; /* Linear weight w: tyre_deg = w * steering_wheel_deg */
} __attribute__((packed));

static struct steering_cal_data g_cal_active  = { .zero_offset_counts = 0 };
static struct steering_cal_data g_cal_pending = { .zero_offset_counts = 0 };
static bool g_cal_captured = false;

static const char *state_to_str(deos_state_t s)
{
    switch (s) {
    case DEOS_STATE_INIT:        return "INIT";
    case DEOS_STATE_STANDBY:     return "STANDBY";
    case DEOS_STATE_READY:       return "READY";
    case DEOS_STATE_ACTIVE:      return "ACTIVE";
    case DEOS_STATE_CALIBRATING: return "CALIBRATING";
    case DEOS_STATE_SAFE:        return "SAFE";
    case DEOS_STATE_FAULT:       return "FAULT";
    default:                     return "UNKNOWN";
    }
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
        y = hall_active; /* Yellow LED mirrors Hall center sensor pass */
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

/* ========================================================================= */
/*                          DEOS MESSAGE HANDLERS                            */
/* ========================================================================= */

static void steering_state_change_cb(deos_state_t old_state,
                                     deos_state_t new_state,
                                     deos_node_id_t requester,
                                     bool from_global_broadcast,
                                     void *ctx)
{
    ARG_UNUSED(from_global_broadcast);
    ARG_UNUSED(ctx);

    LOG_INF("[STATE CHANGE] by Node 0x%02X: %s -> %s",
            requester, state_to_str(old_state), state_to_str(new_state));

    if (new_state == DEOS_STATE_SAFE ||
        new_state == DEOS_STATE_FAULT ||
        new_state == DEOS_STATE_CALIBRATING ||
        new_state == DEOS_STATE_STANDBY) {
        g_is_tracking = 0;
        g_motor_current = 0;
    }
}

static int handle_set_target_angle(const deos_message_t *msg, void *user_data)
{
    ARG_UNUSED(user_data);

    deos_state_t cur_state = deos_state_get();
    if (cur_state != DEOS_STATE_ACTIVE && cur_state != DEOS_STATE_READY) {
        LOG_WRN("SET_TARGET_ANGLE rejected in state %s", state_to_str(cur_state));
        deos_send_response(msg, DEOS_RESULT_NOT_ALLOWED, NULL, 0);
        return DEOS_RESULT_NOT_ALLOWED;
    }

    if (msg->payload_len < sizeof(struct deos_steering_target_payload)) {
        deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, NULL, 0);
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    const struct deos_steering_target_payload *cmd =
        (const struct deos_steering_target_payload *)msg->payload;

    if (cmd->target_angle < STEERING_MIN_ANGLE_CDEG ||
        cmd->target_angle > STEERING_MAX_ANGLE_CDEG) {
        LOG_WRN("SET_TARGET_ANGLE out of range: %d.%02d deg",
                cmd->target_angle / 100, abs(cmd->target_angle) % 100);
        deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, NULL, 0);
        return DEOS_RESULT_OUT_OF_RANGE;
    }

    g_target_angle_cdeg = cmd->target_angle;
    g_target_ang_vel = cmd->target_angular_velocity;
    g_is_tracking = 1;

    LOG_INF("[SET_TARGET_ANGLE] target=%d.%02d deg, vel=%u.%02u deg/s",
            g_target_angle_cdeg / 100, abs(g_target_angle_cdeg) % 100,
            g_target_ang_vel / 100, g_target_ang_vel % 100);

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

    const struct deos_steering_mode_payload *cmd =
        (const struct deos_steering_mode_payload *)msg->payload;

    g_steering_mode = cmd->mode;
    LOG_INF("[SET_MODE] steering_mode=%u", g_steering_mode);

    deos_send_response(msg, DEOS_RESULT_SUCCESS, NULL, 0);
    return 0;
}

static int handle_get_status(const deos_message_t *msg, void *user_data)
{
    ARG_UNUSED(user_data);

    struct steering_sensor_state s;
    steering_sensor_get_state(&s);

    struct deos_steering_status_payload status = {
        .current_angle      = s.wheel_angle_cdeg,
        .motor_current      = g_motor_current,
        .motor_temp         = g_motor_temp,
        .chassis_yaw_rate   = g_chassis_yaw_rate,
        .is_tracking_target = g_is_tracking,
    };

    deos_send_response(msg, DEOS_RESULT_SUCCESS, &status, sizeof(status));
    return 0;
}

/* ========================================================================= */
/*              CALIBRATION ROUTINE: STEERING_ZERO_CENTER (NVS)              */
/* ========================================================================= */

static int cal_zero_center_start(const struct deos_calibration_start_payload *req,
                                 uint16_t *out_fault_id, void *ctx)
{
    ARG_UNUSED(ctx);

    /* Optional: if caller passes arg0 > 0, apply it as ratio_weight * 10000 (e.g. 625 -> 0.0625) */
    if (req && req->arg0 > 0) {
        float w = (float)req->arg0 / 10000.0f;
        if (steering_sensor_set_ratio_weight(w) != 0) {
            *out_fault_id = DEOS_FAULT_CAL_PRECONDITION_FAILED;
            return DEOS_CAL_STEP_FAILED;
        }
        struct steering_ratio_nvs_data ratio_rec = { .ratio_weight = w };
        (void)deos_storage_save(STEERING_RATIO_NVS_KEY, STEERING_RATIO_SCHEMA_VER,
                                &ratio_rec, sizeof(ratio_rec));
        LOG_INF("Updated linear steering weight from CAL arg0: w=%.5f", (double)w);
    }

    g_is_tracking = 0;
    g_cal_captured = false;
    LOG_INF("STEERING_ZERO_CENTER started — waiting for Hall == 1 within +-10.00 deg");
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

    if (s.hall_active &&
        s.wheel_angle_cdeg >= -STEERING_ZERO_TOLERANCE_CDEG &&
        s.wheel_angle_cdeg <= STEERING_ZERO_TOLERANCE_CDEG) {
        steering_sensor_set_zero_here();
        steering_sensor_get_state(&s);
        g_cal_pending.zero_offset_counts = s.zero_offset_counts;
        g_cal_captured = true;
        *progress_pct = 100;
        LOG_INF("STEERING_ZERO_CENTER captured zero_offset=%lld",
                (long long)g_cal_pending.zero_offset_counts);
        return DEOS_CAL_STEP_DONE;
    }

    *progress_pct = s.hall_active ? 50 : 10;
    return DEOS_CAL_STEP_RUNNING;
}

static void cal_zero_center_abort(void *ctx)
{
    ARG_UNUSED(ctx);
    g_cal_captured = false;
    LOG_WRN("STEERING_ZERO_CENTER aborted");
}

static int cal_zero_center_save(void *ctx)
{
    ARG_UNUSED(ctx);
    int rc = deos_storage_save(DEOS_CAL_ROUTINE_STEERING_ZERO_CENTER,
                               STEERING_CAL_SCHEMA_VER,
                               &g_cal_pending, sizeof(g_cal_pending));
    if (rc != 0) {
        return rc;
    }
    g_cal_active = g_cal_pending;
    steering_sensor_set_zero_offset(g_cal_active.zero_offset_counts);
    deos_fault_clear(DEOS_FAULT_CAL_UNCALIBRATED);
    deos_fault_clear(DEOS_FAULT_CAL_DATA_CORRUPT);
    return 0;
}

static int cal_zero_center_clear(void *ctx)
{
    ARG_UNUSED(ctx);
    int rc = deos_storage_delete(DEOS_CAL_ROUTINE_STEERING_ZERO_CENTER);
    if (rc != 0 && rc != -ENOENT) {
        return rc;
    }
    g_cal_active.zero_offset_counts = 0;
    g_cal_pending.zero_offset_counts = 0;
    steering_sensor_set_zero_offset(0);
    deos_fault_raise(DEOS_FAULT_CAL_UNCALIBRATED, DEOS_FAULT_SEVERITY_WARNING);
    return 0;
}

static void steering_calibration_init(void)
{
    int st_rc = deos_storage_init();
    if (st_rc != 0) {
        LOG_WRN("Steering NVS storage init returned %d", st_rc);
    }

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

    int load_rc = deos_storage_load(DEOS_CAL_ROUTINE_STEERING_ZERO_CENTER,
                                    STEERING_CAL_SCHEMA_VER,
                                    &g_cal_active, sizeof(g_cal_active));
    if (load_rc == 0) {
        steering_sensor_set_zero_offset(g_cal_active.zero_offset_counts);
        deos_cal_set_valid_mask(STEERING_CAL_VALID_BIT);
        LOG_INF("Loaded STEERING_ZERO_CENTER from NVS: offset=%lld",
                (long long)g_cal_active.zero_offset_counts);
    } else if (load_rc == -EBADMSG) {
        deos_fault_raise(DEOS_FAULT_CAL_DATA_CORRUPT, DEOS_FAULT_SEVERITY_ERROR);
    } else {
        deos_fault_raise(DEOS_FAULT_CAL_UNCALIBRATED, DEOS_FAULT_SEVERITY_WARNING);
    }

    /* Load persisted user linear weight (tyre_deg = w * steering_wheel_deg) */
    struct steering_ratio_nvs_data ratio_rec;
    int ratio_rc = deos_storage_load(STEERING_RATIO_NVS_KEY,
                                     STEERING_RATIO_SCHEMA_VER,
                                     &ratio_rec, sizeof(ratio_rec));
    if (ratio_rc == 0 && steering_sensor_set_ratio_weight(ratio_rec.ratio_weight) == 0) {
        LOG_INF("Loaded steering linear weight from NVS: w=%.5f", (double)ratio_rec.ratio_weight);
    } else {
        LOG_INF("Using default steering linear weight: w=%.5f (set via 'steering weight set <val>')",
                (double)steering_sensor_get_ratio_weight());
    }
}

/* ========================================================================= */
/*          INTERACTIVE SHELL: LINEAR TYRE/STEERING WEIGHT CONFIG            */
/* ========================================================================= */

static int cmd_steering_weight_get(const struct shell *sh, size_t argc, char **argv)
{
    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    struct steering_sensor_state s;
    steering_sensor_get_state(&s);

    shell_print(sh, "Linear model: tyre_deg = w * steering_wheel_deg (zero offset)");
    shell_print(sh, "  weight (w)         : %.5f (%.2f:1)",
                (double)s.ratio_weight, (double)(1.0f / s.ratio_weight));
    shell_print(sh, "  steering_wheel_deg : %d.%02d deg",
                s.steering_wheel_angle_cdeg / 100, abs(s.steering_wheel_angle_cdeg) % 100);
    shell_print(sh, "  tyre_deg           : %d.%02d deg",
                s.wheel_angle_cdeg / 100, abs(s.wheel_angle_cdeg) % 100);
    shell_print(sh, "  hall               : %d (recal=%u, ignored=%u)",
                s.hall_active ? 1 : 0, s.recal_count, s.ignored_hall_count);
    return 0;
}

static int cmd_steering_weight_set(const struct shell *sh, size_t argc, char **argv)
{
    if (argc < 2) {
        shell_error(sh, "Usage: steering weight set <weight>  (e.g. 0.0625 for 16:1 ratio)");
        return -EINVAL;
    }

    char *endptr = NULL;
    float w = strtof(argv[1], &endptr);
    if (endptr == argv[1] || (endptr && *endptr != '\0')) {
        shell_error(sh, "Invalid number: '%s'", argv[1]);
        return -EINVAL;
    }

    int rc = steering_sensor_set_ratio_weight(w);
    if (rc != 0) {
        shell_error(sh, "Weight out of range [%.4f .. %.2f]: %.5f",
                    (double)STEERING_MIN_RATIO_WEIGHT,
                    (double)STEERING_MAX_RATIO_WEIGHT,
                    (double)w);
        return rc;
    }

    struct steering_ratio_nvs_data ratio_rec = { .ratio_weight = w };
    int save_rc = deos_storage_save(STEERING_RATIO_NVS_KEY, STEERING_RATIO_SCHEMA_VER,
                                    &ratio_rec, sizeof(ratio_rec));
    if (save_rc == 0) {
        shell_print(sh, "Set linear weight w=%.5f (%.2f:1) and saved to NVS.",
                    (double)w, (double)(1.0f / w));
    } else {
        shell_warn(sh, "Set linear weight w=%.5f in RAM (NVS save returned %d).",
                   (double)w, save_rc);
    }
    return 0;
}

static int cmd_steering_weight_reset(const struct shell *sh, size_t argc, char **argv)
{
    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    (void)steering_sensor_set_ratio_weight(STEERING_DEFAULT_RATIO_WEIGHT);
    (void)deos_storage_delete(STEERING_RATIO_NVS_KEY);
    shell_print(sh, "Reset linear weight to default w=%.5f (%.2f:1).",
                (double)STEERING_DEFAULT_RATIO_WEIGHT,
                (double)(1.0f / STEERING_DEFAULT_RATIO_WEIGHT));
    return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_steering_weight,
    SHELL_CMD(get,   NULL, "Show current linear weight and live angles", cmd_steering_weight_get),
    SHELL_CMD(set,   NULL, "Set linear weight <w> (tyre_deg = w * steering_wheel_deg)", cmd_steering_weight_set),
    SHELL_CMD(reset, NULL, "Reset linear weight to default", cmd_steering_weight_reset),
    SHELL_SUBCMD_SET_END
);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_steering,
    SHELL_CMD(weight, &sub_steering_weight, "Configure tyre-to-steering-wheel linear weight", NULL),
    SHELL_SUBCMD_SET_END
);

SHELL_CMD_REGISTER(steering, &sub_steering, "DEOS Steering ECU commands", NULL);

/* ========================================================================= */
/*                               MAIN ENTRY POINT                            */
/* ========================================================================= */

int main(void)
{
    LOG_INF("DEOS Steering ECU starting (Node 0x%02X, ZYT52 QDEC + Hall zero)",
            DEOS_NODE_STEERING);

    leds_init();
    steering_sensor_init();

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
    deos_set_node_info(DEOS_HW_TYPE_STM32H5, 1, 0, 0, 0x53544552 /* 'STER' */, supported_services);

    steering_calibration_init();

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

    deos_state_allow_source(DEOS_NODE_MAIN_STM32);
    deos_state_allow_source(DEOS_NODE_DIAG_TOOL);
    deos_state_set_callbacks(NULL, steering_state_change_cb, NULL);

    deos_register_handler(DEOS_CLASS_COMMAND, DEOS_SERVICE_STEERING,
                          DEOS_CMD_STEERING_SET_TARGET_ANGLE, handle_set_target_angle, NULL);
    deos_register_handler(DEOS_CLASS_COMMAND, DEOS_SERVICE_STEERING,
                          DEOS_CMD_STEERING_SET_MODE, handle_set_mode, NULL);
    deos_register_handler(DEOS_CLASS_REQUEST, DEOS_SERVICE_STEERING,
                          DEOS_CMD_STEERING_GET_STATUS, handle_get_status, NULL);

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

    deos_state_set(DEOS_STATE_STANDBY);
    LOG_INF("DEOS Steering ECU running (Hall zero tolerance: +-10.00 deg)");

    uint32_t ms_counter = 0;
    struct steering_sensor_state s;

    while (1) {
        k_sleep(K_MSEC(10));
        ms_counter += 10;

        deos_state_t cur_state = deos_state_get();

        /*
         * Poll ZYT52 encoder + Hall sensor every 10 ms.
         * Runtime Hall zero-recalibration is active outside FAULT/SAFE/CALIBRATING.
         */
        bool allow_runtime_recal = (cur_state != DEOS_STATE_FAULT &&
                                    cur_state != DEOS_STATE_SAFE &&
                                    cur_state != DEOS_STATE_CALIBRATING);
        steering_sensor_update(allow_runtime_recal);
        steering_sensor_get_state(&s);

        deos_cal_tick();
        leds_update(cur_state, s.hall_active, ms_counter);
    }

    return 0;
}
