/*
 * DEOS Firmware - Traction ECU Application
 * 
 * Target Node: DEOS_NODE_TRACTION (0x10)
 * Primary Service: DEOS_SERVICE_TRACTION (0x01)
 * Hardware Platform: STM32H5 (NUCLEO-H563ZI)
 *
 * Implements full CAN-FD bidirectional test capabilities with the Main Router (0x03)
 * compliant with DOC-ICD-NODE-TRAC-008 and DOC-ICD-TRP-CANFD-005.
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/device.h>
#include <deos/deos.h>
#include <deos/deos_can.h>
#include <deos/deos_cal.h>
#include <deos/deos_fault.h>
#include <deos/deos_state.h>
#include <deos/deos_storage.h>
#include <vehicle/safety_config.h>
#include <stdlib.h>
#include <errno.h>

#if IS_ENABLED(CONFIG_TRACTION_HALL_SPEED)
#include "hall_sensor_zephyr.h"
#endif

LOG_MODULE_REGISTER(traction_app, LOG_LEVEL_INF);

/* Onboard User LEDs (NUCLEO-H563ZI) */
static const struct gpio_dt_spec led_green  = GPIO_DT_SPEC_GET_OR(DT_ALIAS(led0), gpios, {0}); // LD1 (Green)
static const struct gpio_dt_spec led_yellow = GPIO_DT_SPEC_GET_OR(DT_ALIAS(led1), gpios, {0}); // LD2 (Yellow)
static const struct gpio_dt_spec led_red    = GPIO_DT_SPEC_GET_OR(DT_ALIAS(led2), gpios, {0}); // LD3 (Red)

/* Internal Traction State (state machine owned by deos_state) */
static uint16_t     g_target_speed = 0;       /* 0.01 m/s */
static int16_t      g_target_accel = 0;       /* 0.01 m/s^2 */
static uint8_t      g_current_gear = DEOS_GEAR_NEUTRAL;
static uint16_t     g_torque_limit = 10000;   /* 100.00% */
#if !IS_ENABLED(CONFIG_TRACTION_HALL_SPEED)
static uint16_t     g_simulated_speed = 0;    /* 0.01 m/s */
#endif
static uint16_t     g_motor_current = 0;      /* 0.1 A */
static int16_t      g_inverter_temp = 320;    /* 32.0 degC */
static int16_t      g_motor_temp = 350;       /* 35.0 degC */
static uint8_t      g_wheel_slip = 0;         /* 0: Normal */

static uint32_t     g_rx_count = 0;
static uint32_t     g_tx_count = 0;

/* Calibration Data (Persisted in STM32 NVS) */
#define TRACTION_CAL_SCHEMA_VER 1U
#define TRACTION_CAL_VALID_BIT  (1U << 0)

struct traction_cal_data {
    uint16_t throttle_zero_mv; /* Analog throttle 0% PWM offset in mV */
} __attribute__((packed));

static struct traction_cal_data g_cal_active  = { .throttle_zero_mv = 0 };
static struct traction_cal_data g_cal_pending = { .throttle_zero_mv = 0 };
static uint16_t g_cal_sample_cnt = 0;
static uint32_t g_cal_mv_sum = 0;

static uint16_t traction_get_current_speed_cms(void)
{
#if IS_ENABLED(CONFIG_TRACTION_HALL_SPEED)
    struct hall_sensor_snapshot snap;
    hall_sensor_get_snapshot(&snap);
    return snap.speed_cms;
#else
    return g_simulated_speed;
#endif
}

static const char *state_to_str(deos_state_t s)
{
    switch (s) {
        case DEOS_STATE_INIT:        return "INIT (0x00)";
        case DEOS_STATE_STANDBY:     return "STANDBY (0x01)";
        case DEOS_STATE_READY:       return "READY (0x02)";
        case DEOS_STATE_ACTIVE:      return "ACTIVE (0x03)";
        case DEOS_STATE_CALIBRATING: return "CALIBRATING (0x04)";
        case DEOS_STATE_SAFE:        return "SAFE (0x05)";
        case DEOS_STATE_FAULT:       return "FAULT (0x06)";
        default:                     return "UNKNOWN";
    }
}

static const char *gear_to_str(uint8_t g)
{
    switch (g) {
        case DEOS_GEAR_NEUTRAL: return "NEUTRAL (0:N)";
        case DEOS_GEAR_DRIVE:   return "DRIVE (1:D)";
        case DEOS_GEAR_REVERSE: return "REVERSE (2:R)";
        case DEOS_GEAR_PARK:    return "PARK (3:P)";
        default:                return "INVALID";
    }
}

static int leds_init(void)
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
    return 0;
}

/**
 * @brief Updates board LEDs matching main_node LedController state machine.
 */
static void leds_update(deos_state_t current_state, uint32_t ms_counter)
{
    bool g = false; // Green (LD1)
    bool y = false; // Yellow (LD2)
    bool r = false; // Red (LD3)

    switch (current_state) {
    case DEOS_STATE_INIT:
        // Chaser effect during boot
        g = (ms_counter % 600 < 200);
        y = (ms_counter % 600 >= 200 && ms_counter % 600 < 400);
        r = (ms_counter % 600 >= 400);
        break;

    case DEOS_STATE_STANDBY:
        // Parked / Standby: Both signals blink slowly (dörtlüler gibi 1 Hz), Brake OFF
        g = y = (ms_counter % 1000 < 500);
        r = false;
        break;

    case DEOS_STATE_READY:
    case DEOS_STATE_ACTIVE:
        // Normal operating mode: Solid green when active, Yellow if target speed set, Red if stopped
        g = true;
        y = (g_target_speed > 0) ? (ms_counter % 1000 < 500) : false;
        r = (g_current_gear == DEOS_GEAR_PARK || g_target_speed == 0);
        break;

    case DEOS_STATE_SAFE:
        // E-STOP pressed: Hard Brake ON (Red ON), Hazards flashing rapidly (4 Hz)
        r = true;
        g = y = (ms_counter % 250 < 125);
        break;

    case DEOS_STATE_FAULT:
        // Critical Error: Alternating left/right signals (police lights 5 Hz), fast blinking brake
        g = (ms_counter % 200 < 100);
        y = !g;
        r = (ms_counter % 200 < 100);
        break;

    default:
        g = y = r = false;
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

/**
 * @brief Handles PONG responses received from other nodes (e.g. Main Router).
 */
static int handle_pong(const deos_message_t *msg, void *user_data)
{
    ARG_UNUSED(user_data);
    g_rx_count++;

    uint32_t ping_id = 0;
    if (msg->payload_len >= sizeof(uint32_t)) {
        ping_id = deos_get_u32_le(msg->payload);
    }

    LOG_INF("================================================================");
    LOG_INF(">>> [RX PONG] Verified CAN-FD round-trip with Node 0x%02X! <<<", msg->source);
    LOG_INF("    Ping ID: %u | Wire Seq: %u", ping_id, msg->sequence);
    LOG_INF("================================================================");
    return 0;
}

/**
 * @brief Handles Heartbeat messages received from the network.
 */
static int handle_heartbeat(const deos_message_t *msg, void *user_data)
{
    ARG_UNUSED(user_data);
    g_rx_count++;

    deos_state_t remote_state = DEOS_STATE_UNKNOWN;
    if (msg->payload_len == sizeof(struct deos_heartbeat_payload)) {
        const struct deos_heartbeat_payload *hb = (const struct deos_heartbeat_payload *)msg->payload;
        remote_state = (deos_state_t)hb->current_state;
    }

    LOG_INF(">>> [RX HEARTBEAT] from Node 0x%02X (%s) | Remote State: %s",
            msg->source, deos_node_name(msg->source), state_to_str(remote_state));
    return 0;
}

/**
 * @brief State change side-effect callback invoked by deos_state.
 */
static void traction_state_change_cb(deos_state_t old_state,
                                     deos_state_t new_state,
                                     deos_node_id_t requester,
                                     bool from_global_broadcast,
                                     void *ctx)
{
    ARG_UNUSED(from_global_broadcast);
    ARG_UNUSED(ctx);
    g_rx_count++;

    LOG_INF("================================================================");
    LOG_INF(">>> [STATE CHANGE] by Node 0x%02X: %s -> %s",
            requester, state_to_str(old_state), state_to_str(new_state));
    LOG_INF("================================================================");

    if (new_state == DEOS_STATE_SAFE ||
        new_state == DEOS_STATE_FAULT ||
        new_state == DEOS_STATE_CALIBRATING ||
        new_state == DEOS_STATE_STANDBY) {
        g_target_speed = 0;
#if !IS_ENABLED(CONFIG_TRACTION_HALL_SPEED)
        g_simulated_speed = 0;
#endif
        g_motor_current = 0;
        LOG_WRN("Traction in %s: Output power cut off!", state_to_str(new_state));
    }
}

/**
 * @brief Handles SET_TARGET_SPEED command (DOC-ICD-NODE-TRAC-008 Section 1.1).
 */
static int handle_set_target_speed(const deos_message_t *msg, void *user_data)
{
    ARG_UNUSED(user_data);
    g_rx_count++;

    deos_state_t cur_state = deos_state_get();
    if (cur_state != DEOS_STATE_ACTIVE && cur_state != DEOS_STATE_READY) {
        LOG_WRN("SET_TARGET_SPEED rejected: Traction is in %s", state_to_str(cur_state));
        deos_send_response(msg, DEOS_RESULT_NOT_ALLOWED, NULL, 0);
        return DEOS_RESULT_NOT_ALLOWED;
    }

    if (msg->payload_len < sizeof(struct deos_traction_target_payload)) {
        LOG_WRN("Invalid SET_TARGET_SPEED payload length: %d", msg->payload_len);
        deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, NULL, 0);
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    const struct deos_traction_target_payload *cmd =
        (const struct deos_traction_target_payload *)msg->payload;

    g_target_speed = cmd->target_speed;
    g_target_accel = cmd->target_accel;

    LOG_INF(">>> [RX SET_TARGET_SPEED] from Node 0x%02X: Target Spd = %u.%02u m/s, Accel = %d.%02u m/s^2",
            msg->source,
            g_target_speed / 100, g_target_speed % 100,
            g_target_accel / 100, abs(g_target_accel) % 100);

    /* Commands don't strictly require a response unless requested, but we ack for test verification */
    deos_send_response(msg, DEOS_RESULT_SUCCESS, NULL, 0);
    g_tx_count++;
    return 0;
}

/**
 * @brief Handles SET_GEAR command (DOC-ICD-NODE-TRAC-008 Section 1.1).
 */
static int handle_set_gear(const deos_message_t *msg, void *user_data)
{
    ARG_UNUSED(user_data);
    g_rx_count++;

    if (msg->payload_len < sizeof(struct deos_traction_gear_payload)) {
        LOG_WRN("Invalid SET_GEAR payload length: %d", msg->payload_len);
        deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, NULL, 0);
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    const struct deos_traction_gear_payload *cmd =
        (const struct deos_traction_gear_payload *)msg->payload;

    if (cmd->gear > DEOS_GEAR_PARK) {
        LOG_WRN("Invalid gear value: %u", cmd->gear);
        deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, NULL, 0);
        return DEOS_RESULT_OUT_OF_RANGE;
    }

    LOG_INF(">>> [RX SET_GEAR] from Node 0x%02X: %s -> %s",
            msg->source, gear_to_str(g_current_gear), gear_to_str(cmd->gear));

    g_current_gear = cmd->gear;
    deos_send_response(msg, DEOS_RESULT_SUCCESS, NULL, 0);
    g_tx_count++;
    return 0;
}

/**
 * @brief Handles SET_TORQUE_LIMIT command (DOC-ICD-NODE-TRAC-008 Section 1.1).
 */
static int handle_set_torque_limit(const deos_message_t *msg, void *user_data)
{
    ARG_UNUSED(user_data);
    g_rx_count++;

    if (msg->payload_len < sizeof(struct deos_traction_torque_limit_payload)) {
        LOG_WRN("Invalid SET_TORQUE_LIMIT payload length: %d", msg->payload_len);
        deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, NULL, 0);
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    const struct deos_traction_torque_limit_payload *cmd =
        (const struct deos_traction_torque_limit_payload *)msg->payload;

    g_torque_limit = cmd->torque_limit;
    LOG_INF(">>> [RX SET_TORQUE_LIMIT] from Node 0x%02X: Limit = %u.%02u %%",
            msg->source, g_torque_limit / 100, g_torque_limit % 100);

    deos_send_response(msg, DEOS_RESULT_SUCCESS, NULL, 0);
    g_tx_count++;
    return 0;
}

/**
 * @brief Handles GET_STATUS telemetry request (DOC-ICD-NODE-TRAC-008 Section 1.2).
 */
static int handle_get_status(const deos_message_t *msg, void *user_data)
{
    ARG_UNUSED(user_data);
    g_rx_count++;

    struct deos_traction_status_payload status;
    status.current_speed = traction_get_current_speed_cms();
    status.motor_current = g_motor_current;
    status.inverter_temp = g_inverter_temp;
    status.motor_temp = g_motor_temp;
    status.current_gear = g_current_gear;
    status.wheel_slip_state = g_wheel_slip;

    LOG_INF(">>> [RX GET_STATUS] from Node 0x%02X -> Responding with telemetry (Speed: %u.%02u m/s, Curr: %u.%01u A)",
            msg->source, status.current_speed / 100, status.current_speed % 100,
            status.motor_current / 10, status.motor_current % 10);

    deos_send_response(msg, DEOS_RESULT_SUCCESS, &status, sizeof(status));
    g_tx_count++;
    return 0;
}

/**
 * @brief Handles broadcast Lighting Status from Main Controller.
 */
static int handle_lighting_status(const deos_message_t *msg, void *user_data)
{
    ARG_UNUSED(user_data);
    g_rx_count++;

    LOG_INF(">>> [RX LIGHTING BROADCAST] from Node 0x%02X (Len: %d) - Verified Broadcast CAN-FD reception!",
            msg->source, msg->payload_len);
    return 0;
}

static void can_state_change_cb(const struct device *dev, enum can_state state,
                                struct can_bus_err_cnt err_cnt, void *user_data)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(user_data);
    const char *st_names[] = {"ERROR_ACTIVE", "ERROR_WARNING", "ERROR_PASSIVE", "BUS_OFF", "STOPPED"};
    const char *st_str = (state <= CAN_STATE_STOPPED) ? st_names[state] : "UNKNOWN";
    LOG_WRN("CAN Bus State Transition: %s | TEC: %u | REC: %u",
            st_str, err_cnt.tx_err_cnt, err_cnt.rx_err_cnt);
}

/**
 * @brief Raw CAN RX debug callback to inspect any frame physically appearing on the wire.
 */
static void raw_can_callback(const struct device *dev, struct can_frame *frame, void *user_data)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(user_data);

    LOG_INF("================================================================");
    LOG_INF(">>> [RAW CAN RX ON WIRE] <<<");
    LOG_INF("    ID: 0x%08X | IDE(Ext): %d | FDF(FD): %d | BRS: %d | DLC: %d",
            frame->id,
            (frame->flags & CAN_FRAME_IDE) ? 1 : 0,
            (frame->flags & CAN_FRAME_FDF) ? 1 : 0,
            (frame->flags & CAN_FRAME_BRS) ? 1 : 0,
            frame->dlc);
    LOG_INF("    Data[0..7]: %02X %02X %02X %02X %02X %02X %02X %02X",
            frame->data[0], frame->data[1], frame->data[2], frame->data[3],
            frame->data[4], frame->data[5], frame->data[6], frame->data[7]);
    LOG_INF("================================================================");
}

/* ========================================================================= */
/*                    CALIBRATION ROUTINE TEMPLATE (NVS)                     */
/* ========================================================================= */

static int cal_throttle_zero_start(const struct deos_calibration_start_payload *req,
                                   uint16_t *out_fault_id, void *ctx)
{
    ARG_UNUSED(req);
    ARG_UNUSED(ctx);

    if (traction_get_current_speed_cms() != 0) {
        *out_fault_id = DEOS_FAULT_CAL_PRECONDITION_FAILED;
        return DEOS_CAL_STEP_FAILED;
    }

    /* Hold throttle PWM at 0% and sample analog buffer output */
    g_target_speed = 0;
    g_motor_current = 0;
    g_cal_sample_cnt = 0;
    g_cal_mv_sum = 0;

    LOG_INF("TRACTION_THROTTLE_ZERO calibration started (PWM=0%%)");
    return DEOS_CAL_STEP_RUNNING;
}

static int cal_throttle_zero_step(uint8_t *progress_pct, uint8_t *step_id,
                                  uint16_t *out_fault_id, void *ctx)
{
    ARG_UNUSED(out_fault_id);
    ARG_UNUSED(ctx);
    const uint16_t kTargetSamples = 25U; /* 25 * 20 ms = 500 ms */

    /* Placeholder ADC reading (replace with Zephyr ADC read on RC+MCP6002 output) */
    uint16_t sample_mv = 45U;
    g_cal_mv_sum += sample_mv;
    g_cal_sample_cnt++;

    *step_id = 0;
    *progress_pct = (uint8_t)((g_cal_sample_cnt * 100U) / kTargetSamples);

    if (g_cal_sample_cnt < kTargetSamples) {
        return DEOS_CAL_STEP_RUNNING;
    }

    g_cal_pending.throttle_zero_mv = (uint16_t)(g_cal_mv_sum / kTargetSamples);
    LOG_INF("TRACTION_THROTTLE_ZERO measured offset: %u mV", g_cal_pending.throttle_zero_mv);
    return DEOS_CAL_STEP_DONE;
}

static void cal_throttle_zero_abort(void *ctx)
{
    ARG_UNUSED(ctx);
    g_cal_sample_cnt = 0;
    g_cal_mv_sum = 0;
}

static int cal_throttle_zero_save(void *ctx)
{
    ARG_UNUSED(ctx);
    int rc = deos_storage_save(DEOS_CAL_ROUTINE_TRACTION_THROTTLE_ZERO,
                               TRACTION_CAL_SCHEMA_VER,
                               &g_cal_pending, sizeof(g_cal_pending));
    if (rc != 0) {
        return rc;
    }
    g_cal_active = g_cal_pending;
    deos_fault_clear(DEOS_FAULT_CAL_UNCALIBRATED);
    deos_fault_clear(DEOS_FAULT_CAL_DATA_CORRUPT);
    return 0;
}

static int cal_throttle_zero_clear(void *ctx)
{
    ARG_UNUSED(ctx);
    int rc = deos_storage_delete(DEOS_CAL_ROUTINE_TRACTION_THROTTLE_ZERO);
    if (rc != 0 && rc != -ENOENT) {
        return rc;
    }
    g_cal_active.throttle_zero_mv = 0;
    g_cal_pending.throttle_zero_mv = 0;
    deos_fault_raise(DEOS_FAULT_CAL_UNCALIBRATED, DEOS_FAULT_SEVERITY_WARNING);
    return 0;
}

static void traction_calibration_init(void)
{
    int st_rc = deos_storage_init();
    if (st_rc != 0) {
        LOG_WRN("Traction NVS storage init returned %d", st_rc);
    }

    deos_cal_routine_ops_t ops = {
        .routine_id        = DEOS_CAL_ROUTINE_TRACTION_THROTTLE_ZERO,
        .default_timeout_s = 10,
        .valid_bit         = TRACTION_CAL_VALID_BIT,
        .start             = cal_throttle_zero_start,
        .step              = cal_throttle_zero_step,
        .abort             = cal_throttle_zero_abort,
        .save              = cal_throttle_zero_save,
        .clear             = cal_throttle_zero_clear,
    };
    deos_cal_register_routine(&ops, NULL);

    int load_rc = deos_storage_load(DEOS_CAL_ROUTINE_TRACTION_THROTTLE_ZERO,
                                    TRACTION_CAL_SCHEMA_VER,
                                    &g_cal_active, sizeof(g_cal_active));
    if (load_rc == 0) {
        deos_cal_set_valid_mask(TRACTION_CAL_VALID_BIT);
        LOG_INF("Loaded TRACTION_THROTTLE_ZERO from NVS: %u mV", g_cal_active.throttle_zero_mv);
    } else if (load_rc == -EBADMSG) {
        deos_fault_raise(DEOS_FAULT_CAL_DATA_CORRUPT, DEOS_FAULT_SEVERITY_ERROR);
    } else {
        deos_fault_raise(DEOS_FAULT_CAL_UNCALIBRATED, DEOS_FAULT_SEVERITY_WARNING);
    }
}

/* ========================================================================= */
/*                               MAIN ENTRY POINT                            */
/* ========================================================================= */

int main(void)
{
    LOG_INF("=================================================================");
    LOG_INF("   DEOS Traction Node (STM32H5 / NUCLEO-H563ZI) Starting...     ");
    LOG_INF("   Node ID: 0x%02X (TRACTION) | Proto Version: 0x%02X           ",
            DEOS_NODE_TRACTION, DEOS_PROTOCOL_VERSION);
    LOG_INF("=================================================================");

    /* 1. Setup User Indicator LEDs */
    leds_init();
    LOG_INF("Indicator LEDs configured (Green: LD1, Yellow: LD2, Red: LD3).");

    /* 2. Initialize DEOS Core */
    struct deos_config d_cfg = {
        .node_id = DEOS_NODE_TRACTION,
        .router_enabled = false,
        .hosted_nodes_enabled = false
    };

    int ret = deos_init(&d_cfg);
    if (ret != 0) {
        LOG_ERR("DEOS Core initialization failed: %d", ret);
        return ret;
    }

    /* Register Node Metadata & Capabilities */
    uint32_t supported_services = (1U << DEOS_SERVICE_SYSTEM) |
                                  (1U << DEOS_SERVICE_TRACTION) |
                                  (1U << DEOS_SERVICE_CALIBRATION) |
                                  (1U << DEOS_SERVICE_DIAGNOSTIC);
    deos_set_node_info(DEOS_HW_TYPE_STM32H5, 1, 1, 0, 0x54524143 /* 'TRAC' */, supported_services);

    traction_calibration_init();

    /* 3. Initialize CAN-FD Transport */
    const struct device *can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_can_primary));
    if (!device_is_ready(can_dev)) {
        LOG_ERR("CAN-FD device (%s) is not ready!", can_dev ? can_dev->name : "NULL");
        return -ENODEV;
    }

    ret = deos_can_transport_init(can_dev);
    if (ret != 0) {
        LOG_ERR("DEOS CAN-FD transport init failed: %d", ret);
        return ret;
    }
    LOG_INF("CAN-FD Transport initialized on %s (500k nominal, 2M data).", can_dev->name);

    can_set_state_change_callback(can_dev, can_state_change_cb, NULL);

    /* Register raw debug filters to intercept and log ALL CAN traffic on the wire */
    struct can_filter raw_ext = {
        .flags = CAN_FILTER_IDE,
        .id = 0,
        .mask = 0
    };
    int r_ext = can_add_rx_filter(can_dev, raw_can_callback, NULL, &raw_ext);

    struct can_filter raw_std = {
        .flags = 0,
        .id = 0,
        .mask = 0
    };
    int r_std = can_add_rx_filter(can_dev, raw_can_callback, NULL, &raw_std);
    LOG_INF("Promiscuous CAN filters attached: ext_id=%d, std_id=%d", r_ext, r_std);

    /* 4. Register Message Handlers */
    /* System Handlers (GET_STATE / SET_STATE handled automatically by deos_state) */
    deos_vehicle_configure_endpoint_state_sources(DEOS_NODE_TRACTION);
    deos_state_set_callbacks(NULL, traction_state_change_cb, NULL);

    deos_register_handler(DEOS_CLASS_NETWORK, DEOS_SERVICE_SYSTEM,
                          DEOS_CMD_SYSTEM_PONG, handle_pong, NULL);
    deos_register_handler(DEOS_CLASS_NETWORK, DEOS_SERVICE_SYSTEM,
                          DEOS_CMD_SYSTEM_HEARTBEAT, handle_heartbeat, NULL);

    /* Traction Functional Handlers */
    deos_register_handler(DEOS_CLASS_COMMAND, DEOS_SERVICE_TRACTION,
                          DEOS_CMD_TRACTION_SET_TARGET_SPEED, handle_set_target_speed, NULL);
    deos_register_handler(DEOS_CLASS_COMMAND, DEOS_SERVICE_TRACTION,
                          DEOS_CMD_TRACTION_SET_GEAR, handle_set_gear, NULL);
    deos_register_handler(DEOS_CLASS_COMMAND, DEOS_SERVICE_TRACTION,
                          DEOS_CMD_TRACTION_SET_TORQUE_LIMIT, handle_set_torque_limit, NULL);
    deos_register_handler(DEOS_CLASS_REQUEST, DEOS_SERVICE_TRACTION,
                          DEOS_CMD_TRACTION_GET_STATUS, handle_get_status, NULL);

    /* Cross-Node Broadcast Listeners (e.g. from Main Router) */
    deos_register_handler(DEOS_CLASS_STATUS, DEOS_SERVICE_LIGHTING,
                          DEOS_CMD_LIGHTING_STATUS, handle_lighting_status, NULL);

    LOG_INF("All DEOS protocol handlers registered successfully.");

#if IS_ENABLED(CONFIG_TRACTION_HALL_SPEED)
    ret = hall_sensor_init(20U);
    if (ret < 0) {
        LOG_ERR("Hall speed sensor init failed: %d", ret);
        deos_fault_raise(DEOS_FAULT_INVALID_CONFIGURATION, DEOS_FAULT_SEVERITY_ERROR);
    }
#endif

    /* 5. Start DEOS Stack & CAN Threads */
    ret = deos_start();
    if (ret != 0) {
        LOG_ERR("Failed to start DEOS core: %d", ret);
        return ret;
    }

    ret = deos_can_transport_start();
    if (ret != 0) {
        LOG_ERR("Failed to start CAN transport: %d", ret);
        return ret;
    }

    LOG_INF("DEOS Traction node is fully RUNNING on CAN-FD bus.");

    /* Transition INIT -> STANDBY once boot & NVS loading complete, then announce STANDBY on CAN */
    deos_state_set(DEOS_STATE_STANDBY);
    deos_send_heartbeat(DEOS_STATE_STANDBY);

    /* 6. Main Loop (Runs at 20 ms for smooth LED state transitions) */
    uint32_t ms_counter = 0;

    while (1) {
        k_sleep(K_MSEC(20));
        ms_counter += 20;

#if IS_ENABLED(CONFIG_TRACTION_HALL_SPEED)
        hall_sensor_update();
#endif

        /* Advance active calibration routine if any (O(1) no-op when idle) */
        deos_cal_tick();

        /* Update LEDs based on current system state (identical to main_node LedController) */
        deos_state_t cur_state = deos_state_get();
        leds_update(cur_state, ms_counter);

        /* 100 ms tasks: telemetry / simulation dynamics */
        if (ms_counter % 100 == 0) {
            if ((cur_state == DEOS_STATE_ACTIVE || cur_state == DEOS_STATE_READY) &&
                (g_current_gear == DEOS_GEAR_DRIVE || g_current_gear == DEOS_GEAR_REVERSE)) {
#if !IS_ENABLED(CONFIG_TRACTION_HALL_SPEED)
                if (g_simulated_speed < g_target_speed) {
                    g_simulated_speed += 20; /* +0.2 m/s ramp */
                    if (g_simulated_speed > g_target_speed) g_simulated_speed = g_target_speed;
                } else if (g_simulated_speed > g_target_speed) {
                    if (g_simulated_speed >= 20) g_simulated_speed -= 20;
                    else g_simulated_speed = 0;
                }
#endif
                g_motor_current = (traction_get_current_speed_cms() > 0) ? 150 : 10; /* 15.0 A or 1.0 A idle */
            } else {
#if !IS_ENABLED(CONFIG_TRACTION_HALL_SPEED)
                g_simulated_speed = 0;
#endif
                g_motor_current = 0;
            }
        }

#if IS_ENABLED(CONFIG_TRACTION_HALL_SPEED)
        if (ms_counter % 1000 == 0) {
            struct hall_sensor_snapshot snap;
            hall_sensor_get_snapshot(&snap);
            uint32_t rpm_x10 = (uint32_t)(snap.motor_rpm * 10.0f + 0.5f);
            uint32_t kmh_x100 = (uint32_t)(snap.vehicle_speed_kmh * 100.0f + 0.5f);
            LOG_DBG("Hall telemetry: %u.%u RPM | %u.%02u m/s (%u.%02u km/h) | dir=%d",
                    rpm_x10 / 10U, rpm_x10 % 10U,
                    snap.speed_cms / 100U, snap.speed_cms % 100U,
                    kmh_x100 / 100U, kmh_x100 % 100U,
                    (int)snap.direction);
        }
#endif
    }

    return 0;
}

