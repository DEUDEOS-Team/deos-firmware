#include "SteeringApp.hpp"

#include <errno.h>
#include <stdlib.h>
#include <deos/deos_codec.h>
#include <deos/deos_fault.h>
#include <deos/deos_state.h>
#include <vehicle/safety_config.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(steering_app, LOG_LEVEL_INF);

namespace steering::app {

SteeringApp::SteeringApp(domain::SteeringPositionEstimator &estimator,
                         domain::SteeringController &controller,
                         SteeringParamStore &param_store,
                         hal::IStatusIndicator &status_indicator,
                         hal::ICanTransport &can_transport)
    : estimator_(estimator),
      controller_(controller),
      param_store_(param_store),
      status_indicator_(status_indicator),
      can_transport_(can_transport) {
    k_mutex_init(&app_lock_);
}

/* ========================================================================= */
/*                       STATE MACHINE GUARD & CALLBACKS                     */
/* ========================================================================= */

int SteeringApp::state_validate_cb(deos_state_t current_state,
                                   deos_state_t requested_state,
                                   deos_node_id_t requester,
                                   void *ctx) {
    return static_cast<const SteeringApp *>(ctx)->validate_state_transition(
        current_state, requested_state, requester);
}

void SteeringApp::state_change_cb(deos_state_t old_state,
                                  deos_state_t new_state,
                                  deos_node_id_t requester,
                                  bool from_global_broadcast,
                                  void *ctx) {
    static_cast<SteeringApp *>(ctx)->on_state_changed(
        old_state, new_state, requester, from_global_broadcast);
}

int SteeringApp::validate_state_transition(deos_state_t current_state,
                                           deos_state_t requested_state,
                                           deos_node_id_t requester) const {
    ARG_UNUSED(current_state);
    ARG_UNUSED(requester);

    /* Always permit emergency transitions to SAFE or FAULT */
    if (requested_state == DEOS_STATE_SAFE || requested_state == DEOS_STATE_FAULT) {
        return 0;
    }

    /* #26: Block STANDBY / READY / ACTIVE / CALIBRATING if encoder or Hall failed init */
    if (!sensors_healthy_) {
        LOG_WRN("State transition to %s blocked: steering sensors not ready",
                deos_state_name(requested_state));
        return -ENODEV;
    }

    /* #21: Block arming (READY / ACTIVE) until GCS configures mechanical constants */
    if ((requested_state == DEOS_STATE_READY || requested_state == DEOS_STATE_ACTIVE) &&
        !estimator_.is_configured()) {
        LOG_WRN("State transition to %s blocked: mechanical constants unconfigured",
                deos_state_name(requested_state));
        return -EINVAL;
    }

    return 0;
}

void SteeringApp::on_state_changed(deos_state_t old_state,
                                   deos_state_t new_state,
                                   deos_node_id_t requester,
                                   bool from_global_broadcast) {
    ARG_UNUSED(from_global_broadcast);

    /* Cut motor output immediately before logging on any non-driving state (#20) */
    if (new_state == DEOS_STATE_SAFE ||
        new_state == DEOS_STATE_FAULT ||
        new_state == DEOS_STATE_CALIBRATING ||
        new_state == DEOS_STATE_STANDBY ||
        new_state == DEOS_STATE_INIT) {
        controller_.stop();
    }

    LOG_INF("[STATE CHANGE] by Node 0x%02X: %s -> %s",
            requester, deos_state_name(old_state), deos_state_name(new_state));
}

/* ========================================================================= */
/*                          STEERING SERVICE HANDLERS                        */
/* ========================================================================= */

int SteeringApp::set_target_angle_cb(const deos_message_t *msg, void *user_data) {
    return static_cast<SteeringApp *>(user_data)->handle_set_target_angle(msg);
}

int SteeringApp::set_mode_cb(const deos_message_t *msg, void *user_data) {
    return static_cast<SteeringApp *>(user_data)->handle_set_mode(msg);
}

int SteeringApp::get_status_cb(const deos_message_t *msg, void *user_data) {
    return static_cast<SteeringApp *>(user_data)->handle_get_status(msg);
}

int SteeringApp::handle_set_target_angle(const deos_message_t *msg) {
    const deos_state_t cur_state = deos_state_get();
    if (cur_state != DEOS_STATE_ACTIVE && cur_state != DEOS_STATE_READY) {
        controller_.stop();
        deos_send_response(msg, DEOS_RESULT_NOT_ALLOWED, nullptr, 0);
        return DEOS_RESULT_NOT_ALLOWED;
    }

    if (!sensors_healthy_ || !estimator_.is_configured()) {
        controller_.stop();
        deos_send_response(msg, DEOS_RESULT_NOT_READY, nullptr, 0);
        return DEOS_RESULT_NOT_READY;
    }

    if (msg->payload_len < sizeof(struct deos_steering_target_payload)) {
        deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0);
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    const int16_t target_angle = deos_get_i16_le(&msg->payload[0]);
    const uint16_t target_vel = deos_get_u16_le(&msg->payload[2]);

    int16_t min_a = 0;
    int16_t max_a = 0;
    param_store_.get_angle_limits(min_a, max_a);

    if (target_angle < min_a || target_angle > max_a) {
        LOG_WRN("SET_TARGET_ANGLE out of range: %d.%02d deg",
                target_angle / 100, abs(target_angle) % 100);
        deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, nullptr, 0);
        return DEOS_RESULT_OUT_OF_RANGE;
    }

    controller_.set_target(target_angle, target_vel);

    LOG_DBG("[SET_TARGET_ANGLE] target=%d.%02d deg, vel=%u.%02u deg/s",
            target_angle / 100, abs(target_angle) % 100,
            target_vel / 100, target_vel % 100);

    deos_send_response(msg, DEOS_RESULT_SUCCESS, nullptr, 0);
    return 0;
}

int SteeringApp::handle_set_mode(const deos_message_t *msg) {
    if (msg->payload_len < sizeof(struct deos_steering_mode_payload)) {
        deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0);
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    k_mutex_lock(&app_lock_, K_FOREVER);
    steering_mode_ = msg->payload[0];
    const uint8_t mode = steering_mode_;
    k_mutex_unlock(&app_lock_);

    LOG_INF("[SET_MODE] steering_mode=%u", mode);
    deos_send_response(msg, DEOS_RESULT_SUCCESS, nullptr, 0);
    return 0;
}

int SteeringApp::handle_get_status(const deos_message_t *msg) {
    const domain::SteeringSensorSnapshot s = estimator_.get_snapshot();
    const domain::SteeringActuatorTelemetry act = controller_.get_telemetry();

    k_mutex_lock(&app_lock_, K_FOREVER);
    const int16_t yaw = chassis_yaw_rate_;
    k_mutex_unlock(&app_lock_);

    struct deos_steering_status_payload status = {};
    status.current_angle      = s.wheel_angle_cdeg;
    status.motor_current      = act.motor_current_deci_a;
    status.motor_temp         = act.motor_temp_deci_c;
    status.chassis_yaw_rate   = yaw;
    status.is_tracking_target = act.is_tracking_target ? 1U : 0U;

    deos_send_response(msg, DEOS_RESULT_SUCCESS, &status, sizeof(status));
    return 0;
}

/* ========================================================================= */
/*          CALIBRATION ROUTINE: STEERING_ZERO_CENTER (RAM-ONLY, #22)        */
/* ========================================================================= */

int SteeringApp::cal_start_cb(const struct deos_calibration_start_payload *req,
                              uint16_t *out_fault_id, void *ctx) {
    ARG_UNUSED(req);
    auto *self = static_cast<SteeringApp *>(ctx);

    self->controller_.stop();

    if (!self->sensors_healthy_ || !self->estimator_.is_configured()) {
        *out_fault_id = DEOS_FAULT_CAL_PRECONDITION_FAILED;
        return DEOS_CAL_STEP_FAILED;
    }

    LOG_INF("STEERING_ZERO_CENTER started — waiting for Hall == 1 center pass");
    return DEOS_CAL_STEP_RUNNING;
}

int SteeringApp::cal_step_cb(uint8_t *progress_pct, uint8_t *step_id,
                             uint16_t *out_fault_id, void *ctx) {
    ARG_UNUSED(out_fault_id);
    auto *self = static_cast<SteeringApp *>(ctx);

    const domain::SteeringSensorSnapshot s = self->estimator_.get_snapshot();
    *step_id = 0U;

    if (s.hall_active) {
        /* Capture session-local zero reference in RAM only (never written to Flash, #22) */
        self->estimator_.set_zero_here();
        *progress_pct = 100U;
        LOG_INF("STEERING_ZERO_CENTER homed in RAM (zero_offset_counts is session-local)");
        return DEOS_CAL_STEP_DONE;
    }

    *progress_pct = 25U;
    return DEOS_CAL_STEP_RUNNING;
}

void SteeringApp::cal_abort_cb(void *ctx) {
    auto *self = static_cast<SteeringApp *>(ctx);
    self->controller_.stop();
    LOG_WRN("STEERING_ZERO_CENTER aborted");
}

int SteeringApp::cal_save_cb(void *ctx) {
    ARG_UNUSED(ctx);
    /*
     * #22: Incremental encoder zero_offset_counts MUST NOT be persisted to Flash/NVS
     * because the hardware counter resets to 0 on every boot. Mark session valid in RAM.
     */
    deos_fault_clear(DEOS_FAULT_CAL_UNCALIBRATED);
    return 0;
}

int SteeringApp::cal_clear_cb(void *ctx) {
    ARG_UNUSED(ctx);
    deos_fault_raise(DEOS_FAULT_CAL_UNCALIBRATED, DEOS_FAULT_SEVERITY_WARNING);
    return 0;
}

/* ========================================================================= */
/*                           LIFECYCLE & MAIN LOOP                           */
/* ========================================================================= */

int SteeringApp::init() {
    LOG_INF("DEOS Steering ECU starting (Node 0x%02X, C++17 SOLID HAL)",
            DEOS_NODE_STEERING);

    status_indicator_.init();
    (void)controller_.init();

    bool hall_ok = false;
    bool encoder_ok = false;
    const int sensor_rc = estimator_.init(&hall_ok, &encoder_ok);
    sensors_healthy_ = (sensor_rc == 0 && hall_ok && encoder_ok);

    struct deos_config d_cfg = {};
    d_cfg.node_id              = DEOS_NODE_STEERING;
    d_cfg.router_enabled       = false;
    d_cfg.hosted_nodes_enabled = false;

    int ret = deos_init(&d_cfg);
    if (ret != 0) {
        LOG_ERR("DEOS core init failed: %d", ret);
        return ret;
    }

    const uint32_t supported_services = (1U << DEOS_SERVICE_SYSTEM) |
                                        (1U << DEOS_SERVICE_STEERING) |
                                        (1U << DEOS_SERVICE_CALIBRATION) |
                                        (1U << DEOS_SERVICE_DIAGNOSTIC);
    deos_set_node_info(DEOS_HW_TYPE_STM32H5, 1, 2, 0, 0x53544552U /* 'STER' */, supported_services);

    /* Configure SET_STATE + remote physical E-STOP SAFE sources from vehicle SSOT */
    deos_vehicle_configure_endpoint_state_sources(DEOS_NODE_STEERING);
    deos_state_set_callbacks(&SteeringApp::state_validate_cb,
                             &SteeringApp::state_change_cb,
                             this);

    /* #26: Escalate ERROR faults if encoder or Hall sensor failed initialization */
    if (!encoder_ok) {
        LOG_ERR("Raising ERROR fault: steering encoder not ready");
        deos_fault_raise(STEERING_FAULT_ENCODER_NOT_READY, DEOS_FAULT_SEVERITY_ERROR);
    }
    if (!hall_ok) {
        LOG_ERR("Raising ERROR fault: Hall center-zero sensor not ready");
        deos_fault_raise(STEERING_FAULT_HALL_NOT_READY, DEOS_FAULT_SEVERITY_ERROR);
    }

    /* Load persisted GCS mechanical config (NVS key 0x0220) & register calibration routine */
    param_store_.init();

    deos_cal_routine_ops_t ops = {};
    ops.routine_id        = DEOS_CAL_ROUTINE_STEERING_ZERO_CENTER;
    ops.default_timeout_s = 30;
    ops.valid_bit         = kCalValidBit;
    ops.start             = &SteeringApp::cal_start_cb;
    ops.step              = &SteeringApp::cal_step_cb;
    ops.abort             = &SteeringApp::cal_abort_cb;
    ops.save              = &SteeringApp::cal_save_cb;
    ops.clear             = &SteeringApp::cal_clear_cb;
    deos_cal_register_routine(&ops, this);

    /* Incremental homing is required on every power cycle (#22) */
    deos_fault_raise(DEOS_FAULT_CAL_UNCALIBRATED, DEOS_FAULT_SEVERITY_WARNING);

    /* Functional Steering & Ground Control Parameter Handlers */
    deos_register_handler(DEOS_CLASS_COMMAND, DEOS_SERVICE_STEERING,
                          DEOS_CMD_STEERING_SET_TARGET_ANGLE,
                          &SteeringApp::set_target_angle_cb, this);
    deos_register_handler(DEOS_CLASS_COMMAND, DEOS_SERVICE_STEERING,
                          DEOS_CMD_STEERING_SET_MODE,
                          &SteeringApp::set_mode_cb, this);
    deos_register_handler(DEOS_CLASS_REQUEST, DEOS_SERVICE_STEERING,
                          DEOS_CMD_STEERING_GET_STATUS,
                          &SteeringApp::get_status_cb, this);
    param_store_.register_handlers();

    ret = can_transport_.init();
    if (ret != 0) {
        return ret;
    }

    ret = deos_start();
    if (ret != 0) {
        LOG_ERR("deos_start failed: %d", ret);
        return ret;
    }

    ret = can_transport_.start();
    if (ret != 0) {
        return ret;
    }

    /* Transition INIT -> STANDBY only when hardware sensors passed boot self-test (#26) */
    if (sensors_healthy_) {
        deos_state_set(DEOS_STATE_STANDBY);
        (void)deos_send_heartbeat(DEOS_STATE_STANDBY);
        LOG_INF("DEOS Steering ECU in STANDBY (configured=%d)",
                estimator_.is_configured() ? 1 : 0);
    } else {
        LOG_ERR("DEOS Steering ECU held in INIT due to sensor readiness failure");
    }

    return 0;
}

void SteeringApp::run() {
    uint32_t ms_counter = 0U;

    while (true) {
        k_sleep(K_MSEC(10));
        ms_counter += 10U;

        if (can_transport_.consume_bus_off_event()) {
            controller_.stop();
            LOG_ERR("CAN-FD entered BUS_OFF; actuator output stopped");
            deos_fault_raise(DEOS_FAULT_CAN_BUS_OFF, DEOS_FAULT_SEVERITY_ERROR);
        }

        const deos_state_t cur_state = deos_state_get();

        const bool allow_runtime_recal = (sensors_healthy_ &&
                                          cur_state != DEOS_STATE_FAULT &&
                                          cur_state != DEOS_STATE_SAFE &&
                                          cur_state != DEOS_STATE_CALIBRATING);
        if (estimator_.update(allow_runtime_recal)) {
            deos_fault_clear(DEOS_FAULT_CAL_UNCALIBRATED);
        }

        const domain::SteeringSensorSnapshot s = estimator_.get_snapshot();

        const bool allow_drive = (sensors_healthy_ &&
                                  s.hw_configured &&
                                  (cur_state == DEOS_STATE_ACTIVE ||
                                   cur_state == DEOS_STATE_READY));
        if (controller_.control_tick(s.wheel_angle_cdeg, allow_drive)) {
            LOG_WRN("Steering command timeout in ACTIVE/READY; motor output stopped");
            deos_fault_raise(STEERING_FAULT_CMD_TIMEOUT, DEOS_FAULT_SEVERITY_ERROR);
        }

        deos_cal_tick();
        status_indicator_.update(cur_state, s.hall_active, ms_counter);
    }
}

} // namespace steering::app
