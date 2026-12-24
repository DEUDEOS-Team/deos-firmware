#include "LightingController.hpp"

#include <errno.h>
#include <string.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(main_node_app);

#define LIGHT_RIGHT_SIGNAL_NODE DT_ALIAS(led0)
#define LIGHT_LEFT_SIGNAL_NODE  DT_ALIAS(led1)
#define LIGHT_BRAKE_NODE        DT_ALIAS(led2)

LightingController::LightingController()
    : right_signal_out_(GPIO_DT_SPEC_GET(LIGHT_RIGHT_SIGNAL_NODE, gpios)),
      left_signal_out_(GPIO_DT_SPEC_GET(LIGHT_LEFT_SIGNAL_NODE, gpios)),
      brake_light_out_(GPIO_DT_SPEC_GET(LIGHT_BRAKE_NODE, gpios)) {
    k_mutex_init(&state_lock_);
}

int LightingController::init() {
    if (!gpio_is_ready_dt(&right_signal_out_)) {
        LOG_ERR("Right signal lighting GPIO is not ready");
        return -ENODEV;
    }
    if (!gpio_is_ready_dt(&left_signal_out_)) {
        LOG_ERR("Left signal lighting GPIO is not ready");
        return -ENODEV;
    }
    if (!gpio_is_ready_dt(&brake_light_out_)) {
        LOG_ERR("Brake light GPIO is not ready");
        return -ENODEV;
    }

    gpio_pin_configure_dt(&right_signal_out_, GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&left_signal_out_, GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&brake_light_out_, GPIO_OUTPUT_INACTIVE);

    return 0;
}

void LightingController::register_handlers() {
    deos_register_telemetry_handler(DEOS_SERVICE_LIGHTING, DEOS_CMD_LIGHTING_STATUS,
                                    status_cb, this);
    deos_register_command_handler(DEOS_SERVICE_LIGHTING, DEOS_CMD_LIGHTING_SET_LIGHT,
                                  set_light_cb, this);
}

deos_result_t LightingController::set_light_cb(const deos_message_t *cmd,
                                               uint8_t *out_resp_buf,
                                               uint8_t *out_resp_len,
                                               void *user_data) {
    auto *self = static_cast<LightingController *>(user_data);
    return (self && cmd) ? self->on_set_light(cmd, out_resp_buf, out_resp_len)
                         : DEOS_RESULT_INTERNAL_ERROR;
}

deos_result_t LightingController::status_cb(const deos_message_t *req,
                                            uint8_t *out_buf,
                                            uint8_t *out_len,
                                            void *user_data) {
    ARG_UNUSED(req);
    const auto *self = static_cast<const LightingController *>(user_data);
    return self ? self->on_status(out_buf, out_len) : DEOS_RESULT_INTERNAL_ERROR;
}

deos_result_t LightingController::on_set_light(const deos_message_t *cmd,
                                               uint8_t *out_resp_buf,
                                               uint8_t *out_resp_len) {
    if (cmd->payload_len != sizeof(struct deos_lighting_set_payload)) {
        LOG_WRN("Invalid LIGHTING SET_LIGHT payload length: %u", cmd->payload_len);
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    const auto *pl = reinterpret_cast<const struct deos_lighting_set_payload *>(cmd->payload);
    if (pl->state > 1U) {
        LOG_WRN("Invalid LIGHTING state value: %u", pl->state);
        return DEOS_RESULT_OUT_OF_RANGE;
    }

    const bool turn_on = (pl->state != 0U);
    LOG_INF("Lighting SET_LIGHT RX from %s (0x%02X): Light ID 0x%02X -> %s",
            deos_node_name(cmd->source), cmd->source, pl->light_id, turn_on ? "ON" : "OFF");

    if (set_light(pl->light_id, turn_on) != 0) {
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    struct deos_lighting_status_payload status = get_status();
    memcpy(out_resp_buf, &status, sizeof(status));
    *out_resp_len = static_cast<uint8_t>(sizeof(status));
    return DEOS_RESULT_SUCCESS;
}

deos_result_t LightingController::on_status(uint8_t *out_buf, uint8_t *out_len) const {
    struct deos_lighting_status_payload status = get_status();
    memcpy(out_buf, &status, sizeof(status));
    *out_len = static_cast<uint8_t>(sizeof(status));
    return DEOS_RESULT_SUCCESS;
}

void LightingController::update(deos_state_t current_state, uint32_t ms_counter) {
    bool right_on = false;
    bool left_on = false;
    bool brake_on = false;

    k_mutex_lock(&state_lock_, K_FOREVER);
    last_system_state_ = current_state;

    switch (current_state) {
    case DEOS_STATE_INIT:
        /* Boot chaser pattern */
        right_on = (ms_counter % 600U < 200U);
        left_on  = (ms_counter % 600U >= 200U && ms_counter % 600U < 400U);
        brake_on = (ms_counter % 600U >= 400U);
        break;

    case DEOS_STATE_STANDBY:
        /* Parked / Standby: slow hazard blink (1 Hz), brake light off */
        right_on = left_on = (ms_counter % 1000U < 500U);
        brake_on = false;
        break;

    case DEOS_STATE_CALIBRATING:
        /* Calibration active: distinct fast alternating turn signals (~3.3 Hz), brake light on */
        left_on  = (ms_counter % 300U < 150U);
        right_on = !left_on;
        brake_on = true;
        break;

    case DEOS_STATE_READY:
    case DEOS_STATE_ACTIVE:
        if (req_hazard_) {
            right_on = left_on = (ms_counter % 1000U < 500U);
        } else {
            right_on = req_turn_right_ ? (ms_counter % 1000U < 500U) : false;
            left_on  = req_turn_left_ ? (ms_counter % 1000U < 500U) : false;
        }
        brake_on = req_brake_;
        break;

    case DEOS_STATE_SAFE:
        /* E-STOP latched SAFE: solid brake light + rapid hazards (4 Hz) */
        brake_on = true;
        right_on = left_on = (ms_counter % 250U < 125U);
        break;

    case DEOS_STATE_FAULT:
        /* Critical FAULT: alternating warning signals + fast blinking brake (5 Hz) */
        right_on = (ms_counter % 200U < 100U);
        left_on  = !right_on;
        brake_on = right_on;
        break;

    default:
        break;
    }

    if (!outputs_synced_ || right_on != last_right_on_) {
        gpio_pin_set_dt(&right_signal_out_, right_on ? 1 : 0);
        last_right_on_ = right_on;
    }
    if (!outputs_synced_ || left_on != last_left_on_) {
        gpio_pin_set_dt(&left_signal_out_, left_on ? 1 : 0);
        last_left_on_ = left_on;
    }
    if (!outputs_synced_ || brake_on != last_brake_on_) {
        gpio_pin_set_dt(&brake_light_out_, brake_on ? 1 : 0);
        last_brake_on_ = brake_on;
    }
    outputs_synced_ = true;
    k_mutex_unlock(&state_lock_);
}

int LightingController::set_light(uint8_t light_id, bool turn_on) {
    int ret = 0;

    k_mutex_lock(&state_lock_, K_FOREVER);
    switch (light_id) {
    case DEOS_LIGHT_HEADLIGHT:
        req_headlight_ = turn_on;
        break;
    case DEOS_LIGHT_BRAKE:
        req_brake_ = turn_on;
        break;
    case DEOS_LIGHT_TURN_LEFT:
        req_turn_left_ = turn_on;
        break;
    case DEOS_LIGHT_TURN_RIGHT:
        req_turn_right_ = turn_on;
        break;
    case DEOS_LIGHT_HAZARD:
        req_hazard_ = turn_on;
        break;
    case DEOS_LIGHT_ALL:
        req_headlight_ = turn_on;
        req_brake_ = turn_on;
        req_turn_left_ = turn_on;
        req_turn_right_ = turn_on;
        req_hazard_ = turn_on;
        break;
    default:
        ret = -EINVAL;
        break;
    }
    k_mutex_unlock(&state_lock_);

    if (ret != 0) {
        LOG_WRN("Unknown Light ID: 0x%02X", light_id);
    }
    return ret;
}

struct deos_lighting_status_payload LightingController::get_status() const {
    struct deos_lighting_status_payload status = {};

    k_mutex_lock(&state_lock_, K_FOREVER);
    const deos_state_t system_state = last_system_state_;

    status.headlight_state = req_headlight_ ? DEOS_LIGHT_STATE_ON : DEOS_LIGHT_STATE_OFF;

    if (system_state == DEOS_STATE_SAFE || system_state == DEOS_STATE_CALIBRATING || req_brake_) {
        status.brake_light_state = DEOS_LIGHT_STATE_ON;
    } else if (system_state == DEOS_STATE_FAULT) {
        status.brake_light_state = DEOS_LIGHT_STATE_BLINKING;
    } else {
        status.brake_light_state = DEOS_LIGHT_STATE_OFF;
    }

    const bool hazard_active =
        (system_state == DEOS_STATE_STANDBY || system_state == DEOS_STATE_SAFE ||
         system_state == DEOS_STATE_CALIBRATING || req_hazard_);

    status.turn_left_state  = (hazard_active || req_turn_left_)
                                  ? DEOS_LIGHT_STATE_BLINKING : DEOS_LIGHT_STATE_OFF;
    status.turn_right_state = (hazard_active || req_turn_right_)
                                  ? DEOS_LIGHT_STATE_BLINKING : DEOS_LIGHT_STATE_OFF;
    status.hazard_state     = hazard_active ? DEOS_LIGHT_STATE_BLINKING : DEOS_LIGHT_STATE_OFF;
    status.fault_flags      = 0x00U;
    k_mutex_unlock(&state_lock_);

    return status;
}
