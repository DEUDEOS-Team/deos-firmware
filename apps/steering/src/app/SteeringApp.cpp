#include "SteeringApp.hpp"

#include <errno.h>
#include <stdlib.h>
#include <deos/deos_codec.h>
#include <deos/deos_fault.h>
#include <deos/deos_state.h>
#include <vehicle/safety_config.h>
#include <vehicle/topology.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(steering_app, LOG_LEVEL_INF);

namespace steering::app {

SteeringApp::SteeringApp(domain::SteeringPositionEstimator &estimator,
                         domain::SteeringController &controller,
                         SteeringParamStore &param_store,
                         hal::IStatusIndicator &status_indicator,
                         hal::ICanTransport &can_transport,
                         hal::IWatchdog &watchdog)
    : estimator_(estimator),
      controller_(controller),
      param_store_(param_store),
      status_indicator_(status_indicator),
      can_transport_(can_transport),
      watchdog_(watchdog) {
    k_mutex_init(&app_lock_);
}

bool SteeringApp::is_broadcast_msg(const deos_message_t *msg) {
    return (msg == nullptr ||
            msg->destination == DEOS_NODE_GLOBAL_BROADCAST ||
            msg->destination == DEOS_NODE_CAN_BROADCAST);
}

bool SteeringApp::is_hardware_healthy() const {
    return (atomic_get(&sensors_healthy_) != 0) &&
           (atomic_get(&actuators_healthy_) != 0);
}

/* ========================================================================= */
/*                       STATE MACHINE GUARD & CALLBACKS                     */
/* ========================================================================= */

int SteeringApp::state_validate_cb(deos_state_t current_state,
                                   deos_state_t requested_state,
                                   deos_node_id_t requester,
                                   void *ctx) {
    return static_cast<SteeringApp *>(ctx)->validate_state_transition(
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
                                           deos_node_id_t requester) {
    ARG_UNUSED(requester);

    /* Always permit emergency transitions to SAFE or FAULT */
    if (requested_state == DEOS_STATE_SAFE || requested_state == DEOS_STATE_FAULT) {
        return 0;
    }

    /* #26: Block STANDBY / READY / ACTIVE / CALIBRATING if sensors, motor, or IWDG failed */
    if (!is_hardware_healthy() || !watchdog_.is_active()) {
        LOG_WRN("State transition to %s blocked: hardware/IWDG not healthy",
                deos_state_name(requested_state));
        return -ENODEV;
    }

    /*
     * #21: Hold node in INIT until GCS configures valid mechanical constants so
     * main_node's NodeSupervisor cleanly blocks vehicle arming without state desync.
     * If mechanical config was wiped while already in STANDBY (RESTORE_DEFAULTS) and
     * an arming transition (READY/ACTIVE) arrives, reject and defer CRITICAL FAULT
     * escalation to run() so the vehicle cannot drive with steering stuck in STANDBY.
     */
    if (!estimator_.is_configured()) {
        if (current_state == DEOS_STATE_INIT ||
            requested_state == DEOS_STATE_READY ||
            requested_state == DEOS_STATE_ACTIVE) {
            LOG_WRN("State transition %s -> %s blocked: mechanical constants unconfigured",
                    deos_state_name(current_state), deos_state_name(requested_state));
            if (current_state != DEOS_STATE_INIT &&
                (requested_state == DEOS_STATE_READY || requested_state == DEOS_STATE_ACTIVE)) {
                atomic_set(&unconfigured_arm_attempt_, 1);
            }
            return -EINVAL;
        }
    }

    return 0;
}

void SteeringApp::on_state_changed(deos_state_t old_state,
                                   deos_state_t new_state,
                                   deos_node_id_t requester,
                                   bool from_global_broadcast) {
    ARG_UNUSED(from_global_broadcast);

    /* Cut motor output immediately before logging on any non-ACTIVE state (#20) */
    if (new_state != DEOS_STATE_ACTIVE) {
        controller_.stop();
    }

    LOG_INF("[STATE CHANGE] by Node 0x%02X: %s -> %s",
            requester, deos_state_name(old_state), deos_state_name(new_state));
}

/* ========================================================================= */
/*                          STEERING SERVICE HANDLERS                        */
/* ========================================================================= */

int SteeringApp::motion_cmd_vel_cb(const deos_message_t *msg, void *user_data) {
    return static_cast<SteeringApp *>(user_data)->handle_motion_cmd_vel(msg);
}

int SteeringApp::motion_set_angular_vel_cb(const deos_message_t *msg, void *user_data) {
    return static_cast<SteeringApp *>(user_data)->handle_motion_set_angular_vel(msg);
}

int SteeringApp::set_target_angle_cb(const deos_message_t *msg, void *user_data) {
    return static_cast<SteeringApp *>(user_data)->handle_set_target_angle(msg);
}

int SteeringApp::set_mode_cb(const deos_message_t *msg, void *user_data) {
    return static_cast<SteeringApp *>(user_data)->handle_set_mode(msg);
}

int SteeringApp::get_status_cb(const deos_message_t *msg, void *user_data) {
    return static_cast<SteeringApp *>(user_data)->handle_get_status(msg);
}

int SteeringApp::handle_motion_cmd_vel(const deos_message_t *msg) {
    const bool bcast = is_broadcast_msg(msg);
    const deos_state_t cur_state = deos_state_get();
    if (cur_state != DEOS_STATE_ACTIVE) {
        controller_.stop();
        if (!bcast) {
            deos_send_response(msg, DEOS_RESULT_NOT_ALLOWED, nullptr, 0);
        }
        return DEOS_RESULT_NOT_ALLOWED;
    }

    k_mutex_lock(&app_lock_, K_FOREVER);
    const uint8_t cur_mode = steering_mode_;
    k_mutex_unlock(&app_lock_);

    const domain::SteeringSensorSnapshot s = estimator_.get_snapshot();
    if (!is_hardware_healthy() || !watchdog_.is_active() ||
        !s.hw_configured || !s.homed || cur_mode == 2U) {
        controller_.stop();
        if (!bcast) {
            deos_send_response(msg, DEOS_RESULT_NOT_READY, nullptr, 0);
        }
        return DEOS_RESULT_NOT_READY;
    }

    if (msg->payload_len != sizeof(struct deos_motion_cmd_vel_payload)) {
        if (!bcast) {
            deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0);
        }
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    const int16_t linear_x_mm_s    = deos_get_i16_le(&msg->payload[0]);
    const int16_t angular_z_mrad_s = deos_get_i16_le(&msg->payload[2]);

    k_mutex_lock(&app_lock_, K_FOREVER);
    last_cmd_linear_x_mm_s_    = linear_x_mm_s;
    last_cmd_angular_z_mrad_s_ = angular_z_mrad_s;
    k_mutex_unlock(&app_lock_);

    LOG_DBG("[MOTION CMD_VEL] linear_x=%s%d.%03d m/s, angular_z=%s%d.%03d rad/s",
            (linear_x_mm_s < 0) ? "-" : "",
            abs(static_cast<int>(linear_x_mm_s)) / 1000, abs(static_cast<int>(linear_x_mm_s)) % 1000,
            (angular_z_mrad_s < 0) ? "-" : "",
            abs(static_cast<int>(angular_z_mrad_s)) / 1000, abs(static_cast<int>(angular_z_mrad_s)) % 1000);

    if (!bcast) {
        deos_send_response(msg, DEOS_RESULT_SUCCESS, nullptr, 0);
    }
    return 0;
}

int SteeringApp::handle_motion_set_angular_vel(const deos_message_t *msg) {
    const bool bcast = is_broadcast_msg(msg);
    const deos_state_t cur_state = deos_state_get();
    if (cur_state != DEOS_STATE_ACTIVE) {
        controller_.stop();
        if (!bcast) {
            deos_send_response(msg, DEOS_RESULT_NOT_ALLOWED, nullptr, 0);
        }
        return DEOS_RESULT_NOT_ALLOWED;
    }

    k_mutex_lock(&app_lock_, K_FOREVER);
    const uint8_t cur_mode = steering_mode_;
    k_mutex_unlock(&app_lock_);

    const domain::SteeringSensorSnapshot s = estimator_.get_snapshot();
    if (!is_hardware_healthy() || !watchdog_.is_active() ||
        !s.hw_configured || !s.homed || cur_mode == 2U) {
        controller_.stop();
        if (!bcast) {
            deos_send_response(msg, DEOS_RESULT_NOT_READY, nullptr, 0);
        }
        return DEOS_RESULT_NOT_READY;
    }

    if (msg->payload_len != sizeof(struct deos_motion_angular_vel_payload)) {
        if (!bcast) {
            deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0);
        }
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    const int16_t angular_z_mrad_s = deos_get_i16_le(&msg->payload[0]);

    k_mutex_lock(&app_lock_, K_FOREVER);
    last_cmd_angular_z_mrad_s_ = angular_z_mrad_s;
    k_mutex_unlock(&app_lock_);

    LOG_DBG("[MOTION SET_ANGULAR_VEL] angular_z=%s%d.%03d rad/s",
            (angular_z_mrad_s < 0) ? "-" : "",
            abs(static_cast<int>(angular_z_mrad_s)) / 1000, abs(static_cast<int>(angular_z_mrad_s)) % 1000);

    if (!bcast) {
        deos_send_response(msg, DEOS_RESULT_SUCCESS, nullptr, 0);
    }
    return 0;
}

int SteeringApp::handle_set_target_angle(const deos_message_t *msg) {
    if (is_broadcast_msg(msg)) {
        return 0;
    }

    const deos_state_t cur_state = deos_state_get();
    if (cur_state != DEOS_STATE_ACTIVE) {
        controller_.stop();
        deos_send_response(msg, DEOS_RESULT_NOT_ALLOWED, nullptr, 0);
        return DEOS_RESULT_NOT_ALLOWED;
    }

    k_mutex_lock(&app_lock_, K_FOREVER);
    const uint8_t cur_mode = steering_mode_;
    k_mutex_unlock(&app_lock_);

    const domain::SteeringSensorSnapshot s = estimator_.get_snapshot();
    if (!is_hardware_healthy() || !watchdog_.is_active() ||
        !s.hw_configured || !s.homed || cur_mode == 2U) {
        controller_.stop();
        deos_send_response(msg, DEOS_RESULT_NOT_READY, nullptr, 0);
        return DEOS_RESULT_NOT_READY;
    }

    if (msg->payload_len != sizeof(struct deos_motion_steering_angle_payload)) {
        deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0);
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    const int16_t target_angle = deos_get_i16_le(&msg->payload[0]);
    const uint16_t target_vel  = deos_get_u16_le(&msg->payload[2]);

    int16_t min_a = 0;
    int16_t max_a = 0;
    param_store_.get_angle_limits(min_a, max_a);

    if (target_angle < min_a || target_angle > max_a) {
        LOG_WRN("SET_TARGET_ANGLE out of range: %d.%02d deg (limits=[%d.%02d, %d.%02d])",
                target_angle / 100, abs(target_angle) % 100,
                min_a / 100, abs(min_a) % 100,
                max_a / 100, abs(max_a) % 100);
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
    if (is_broadcast_msg(msg)) {
        return 0;
    }

    const deos_state_t cur_state = deos_state_get();
    if (cur_state == DEOS_STATE_ACTIVE ||
        cur_state == DEOS_STATE_READY ||
        cur_state == DEOS_STATE_CALIBRATING) {
        deos_send_response(msg, DEOS_RESULT_NOT_ALLOWED, nullptr, 0);
        return DEOS_RESULT_NOT_ALLOWED;
    }

    if (msg->payload_len != sizeof(struct deos_steering_mode_payload)) {
        deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0);
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    const uint8_t req_mode = msg->payload[0];
    if (req_mode > domain::kMaxSteeringMode) {
        deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, nullptr, 0);
        return DEOS_RESULT_OUT_OF_RANGE;
    }

    k_mutex_lock(&app_lock_, K_FOREVER);
    steering_mode_ = req_mode;
    k_mutex_unlock(&app_lock_);

    if (req_mode == 2U) {
        controller_.stop();
    }

    LOG_INF("[SET_MODE] steering_mode=%u", req_mode);
    deos_send_response(msg, DEOS_RESULT_SUCCESS, nullptr, 0);
    return 0;
}

int SteeringApp::handle_get_status(const deos_message_t *msg) {
    if (is_broadcast_msg(msg)) {
        return 0;
    }

    if (msg->payload_len != 0U) {
        deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0);
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    const domain::SteeringSensorSnapshot s = estimator_.get_snapshot();
    const domain::SteeringActuatorTelemetry act = controller_.get_telemetry();

    k_mutex_lock(&app_lock_, K_FOREVER);
    const int16_t yaw = chassis_yaw_rate_;
    k_mutex_unlock(&app_lock_);

    static_assert(sizeof(struct deos_steering_status_payload) == 9U,
                  "deos_steering_status_payload wire size must be 9 bytes");
    uint8_t wire_status[sizeof(struct deos_steering_status_payload)] = {};
    deos_put_i16_le(&wire_status[0], s.wheel_angle_cdeg);
    deos_put_u16_le(&wire_status[2], act.motor_current_deci_a);
    deos_put_i16_le(&wire_status[4], act.motor_temp_deci_c);
    deos_put_i16_le(&wire_status[6], yaw);
    wire_status[8] = act.is_tracking_target ? 1U : 0U;

    deos_send_response(msg, DEOS_RESULT_SUCCESS, wire_status, sizeof(wire_status));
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

    if (!self->is_hardware_healthy() || !self->estimator_.is_configured()) {
        *out_fault_id = DEOS_FAULT_CAL_PRECONDITION_FAILED;
        return DEOS_CAL_STEP_FAILED;
    }

    k_mutex_lock(&self->app_lock_, K_FOREVER);
    self->cal_pending_zero_counts_ = 0;
    self->cal_prev_counts_         = 0;
    self->cal_prev_counts_seeded_  = false;
    self->cal_pending_valid_       = false;
    self->cal_stable_ticks_        = 0U;
    k_mutex_unlock(&self->app_lock_);

    LOG_INF("STEERING_ZERO_CENTER started — center wheels on Hall == 1 index");
    return DEOS_CAL_STEP_WAITING;
}

int SteeringApp::cal_step_cb(uint8_t *progress_pct, uint8_t *step_id,
                             uint16_t *out_fault_id, void *ctx) {
    auto *self = static_cast<SteeringApp *>(ctx);

    if (!self->is_hardware_healthy() || !self->estimator_.is_configured()) {
        *out_fault_id = DEOS_FAULT_CAL_PRECONDITION_FAILED;
        return DEOS_CAL_STEP_FAILED;
    }

    const domain::SteeringSensorSnapshot s = self->estimator_.get_snapshot();
    if (!s.encoder_ready || !s.hall_ready) {
        *out_fault_id = DEOS_FAULT_CAL_PRECONDITION_FAILED;
        return DEOS_CAL_STEP_FAILED;
    }

    int64_t cur_counts = 0;
    if (self->estimator_.capture_raw_counts(cur_counts) != 0) {
        *out_fault_id = DEOS_FAULT_CAL_PRECONDITION_FAILED;
        return DEOS_CAL_STEP_FAILED;
    }

    k_mutex_lock(&self->app_lock_, K_FOREVER);
    const bool stationary = !self->cal_prev_counts_seeded_ ||
                            (llabs(cur_counts - self->cal_prev_counts_) <= kCalMaxStepCounts);
    self->cal_prev_counts_        = cur_counts;
    self->cal_prev_counts_seeded_ = true;

    if (s.hall_active && stationary) {
        if (self->cal_stable_ticks_ < kCalDebounceTicks) {
            self->cal_stable_ticks_++;
        }
        if (self->cal_stable_ticks_ >= kCalDebounceTicks) {
            self->cal_pending_zero_counts_ = cur_counts;
            self->cal_pending_valid_       = true;
            k_mutex_unlock(&self->app_lock_);

            *step_id      = 1U;
            *progress_pct = 100U;
            LOG_INF("STEERING_ZERO_CENTER captured stable Hall center index (counts=%lld)",
                    static_cast<long long>(cur_counts));
            return DEOS_CAL_STEP_DONE;
        }
        const uint8_t ticks = self->cal_stable_ticks_;
        k_mutex_unlock(&self->app_lock_);

        *step_id      = 1U;
        *progress_pct = static_cast<uint8_t>((ticks * 100U) / kCalDebounceTicks);
        return DEOS_CAL_STEP_RUNNING;
    }

    self->cal_stable_ticks_ = 0U;
    k_mutex_unlock(&self->app_lock_);

    *step_id      = 0U;
    *progress_pct = 25U;
    return DEOS_CAL_STEP_WAITING;
}

void SteeringApp::cal_abort_cb(void *ctx) {
    auto *self = static_cast<SteeringApp *>(ctx);
    self->controller_.stop();

    k_mutex_lock(&self->app_lock_, K_FOREVER);
    self->cal_pending_valid_ = false;
    self->cal_stable_ticks_  = 0U;
    k_mutex_unlock(&self->app_lock_);

    LOG_WRN("STEERING_ZERO_CENTER aborted");
}

int SteeringApp::cal_save_cb(void *ctx) {
    auto *self = static_cast<SteeringApp *>(ctx);

    k_mutex_lock(&self->app_lock_, K_FOREVER);
    const bool valid    = self->cal_pending_valid_;
    const int64_t zero  = self->cal_pending_zero_counts_;
    k_mutex_unlock(&self->app_lock_);

    if (!valid) {
        return -EINVAL;
    }

    /*
     * #22: Incremental encoder zero_offset_counts MUST NOT be persisted to Flash/NVS
     * because the hardware counter resets to 0 on every boot. Commit session-local
     * zero reference in RAM only (skipped automatically by deos_cal on DRY_RUN).
     */
    self->estimator_.apply_zero_offset(zero);
    deos_fault_clear(DEOS_FAULT_CAL_UNCALIBRATED);
    LOG_INF("STEERING_ZERO_CENTER homed in RAM (zero_offset_counts=%lld)",
            static_cast<long long>(zero));
    return 0;
}

int SteeringApp::cal_clear_cb(void *ctx) {
    auto *self = static_cast<SteeringApp *>(ctx);
    self->controller_.stop();

    k_mutex_lock(&self->app_lock_, K_FOREVER);
    self->cal_pending_valid_ = false;
    self->cal_stable_ticks_  = 0U;
    k_mutex_unlock(&self->app_lock_);

    self->estimator_.clear_homing();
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

    const int wdt_init_rc = watchdog_.init();
    const int motor_rc    = controller_.init();

    bool hall_ok = false;
    bool encoder_ok = false;
    const int sensor_rc = estimator_.init(&hall_ok, &encoder_ok);

    atomic_set(&actuators_healthy_, (motor_rc == 0) ? 1 : 0);
    atomic_set(&sensors_healthy_, (sensor_rc == 0 && hall_ok && encoder_ok) ? 1 : 0);

    struct deos_config d_cfg = {};
    d_cfg.node_id              = DEOS_NODE_STEERING;
    d_cfg.router_enabled       = false;
    d_cfg.hosted_nodes_enabled = false;

    int ret = deos_init(&d_cfg);
    if (ret != 0) {
        LOG_ERR("DEOS core init failed: %d", ret);
        return ret;
    }

    if (watchdog_.was_reset_by_watchdog()) {
        LOG_ERR("!!! STEERING MCU RECOVERED FROM HARDWARE WATCHDOG RESET !!!");
        deos_fault_raise(DEOS_FAULT_WATCHDOG_RESET, DEOS_FAULT_SEVERITY_ERROR);
    }
    if (wdt_init_rc != 0) {
        LOG_ERR("Hardware IWDG init failed (%d); node held in INIT", wdt_init_rc);
        deos_fault_raise(DEOS_FAULT_WATCHDOG_INIT_FAILED, DEOS_FAULT_SEVERITY_ERROR);
    }

    const uint32_t supported_services = (1U << DEOS_SERVICE_SYSTEM) |
                                        (1U << DEOS_SERVICE_STEERING) |
                                        (1U << DEOS_SERVICE_CALIBRATION) |
                                        (1U << DEOS_SERVICE_DIAGNOSTIC) |
                                        (1U << DEOS_SERVICE_MOTION);
    deos_set_node_info(DEOS_HW_TYPE_STM32H5, 1, 3, 0, 0x53544552U /* 'STER' */, supported_services);

    /* Configure SET_STATE / SAFE sources & fault-event topology from vehicle SSOT */
    deos_vehicle_configure_endpoint_state_sources(DEOS_NODE_STEERING);
    deos_vehicle_configure_topology();
    deos_state_set_callbacks(&SteeringApp::state_validate_cb,
                             &SteeringApp::state_change_cb,
                             this);

    /* #26: Escalate ERROR faults if encoder, Hall sensor, or motor driver failed init */
    if (!encoder_ok) {
        LOG_ERR("Raising ERROR fault: steering encoder not ready");
        deos_fault_raise(STEERING_FAULT_ENCODER_NOT_READY, DEOS_FAULT_SEVERITY_ERROR);
        enc_runtime_fault_latched_ = true;
    }
    if (!hall_ok) {
        LOG_ERR("Raising ERROR fault: Hall center-zero sensor not ready");
        deos_fault_raise(STEERING_FAULT_HALL_NOT_READY, DEOS_FAULT_SEVERITY_ERROR);
        hall_runtime_fault_latched_ = true;
    }
    if (motor_rc != 0) {
        LOG_ERR("Raising ERROR fault: steering motor driver not ready (%d)", motor_rc);
        deos_fault_raise(STEERING_FAULT_MOTOR_NOT_READY, DEOS_FAULT_SEVERITY_ERROR);
    }

    /* Load persisted GCS config (NVS key 0x0220, schema v2 / v1) & register calibration */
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

    /* Unified Motion, Functional Steering & Ground Control Parameter Handlers */
    deos_register_handler(DEOS_CLASS_COMMAND, DEOS_SERVICE_MOTION,
                          DEOS_CMD_MOTION_CMD_VEL,
                          &SteeringApp::motion_cmd_vel_cb, this);
    deos_register_handler(DEOS_CLASS_COMMAND, DEOS_SERVICE_MOTION,
                          DEOS_CMD_MOTION_SET_ANGULAR_VEL,
                          &SteeringApp::motion_set_angular_vel_cb, this);
    deos_register_handler(DEOS_CLASS_COMMAND, DEOS_SERVICE_MOTION,
                          DEOS_CMD_MOTION_SET_STEERING_ANGLE,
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

    if (wdt_init_rc == 0) {
        const int wdt_start_rc = watchdog_.start();
        if (wdt_start_rc != 0) {
            LOG_ERR("Hardware IWDG failed to start (%d); holding in INIT", wdt_start_rc);
            deos_fault_raise(DEOS_FAULT_WATCHDOG_INIT_FAILED, DEOS_FAULT_SEVERITY_ERROR);
        }
    }

    /*
     * Transition INIT -> STANDBY only when hardware, IWDG, and mechanical configuration
     * are all valid. Holding INIT when unconfigured prevents main_node from arming
     * READY/ACTIVE without steering; run() auto-promotes to STANDBY once GCS configures.
     */
    if (is_hardware_healthy() && watchdog_.is_active() && estimator_.is_configured()) {
        if (deos_state_set(DEOS_STATE_STANDBY) == 0) {
            (void)deos_send_heartbeat(DEOS_STATE_STANDBY);
            LOG_INF("DEOS Steering ECU in STANDBY (configured=1, awaiting center homing)");
        }
    } else {
        LOG_WRN("DEOS Steering ECU held in INIT (hw_ok=%d, wdt_ok=%d, configured=%d)",
                is_hardware_healthy() ? 1 : 0,
                watchdog_.is_active() ? 1 : 0,
                estimator_.is_configured() ? 1 : 0);
    }

    return 0;
}

void SteeringApp::run() {
    while (true) {
        k_sleep(K_MSEC(10));

        if (can_transport_.consume_bus_off_event()) {
            controller_.stop();
            LOG_ERR("CAN-FD entered BUS_OFF; cutting actuator output -> FAULT");
            deos_fault_raise(DEOS_FAULT_CAN_BUS_OFF, DEOS_FAULT_SEVERITY_CRITICAL);
        }

        if (atomic_cas(&unconfigured_arm_attempt_, 1, 0)) {
            controller_.stop();
            LOG_ERR("Arming attempted while steering mechanical constants are unconfigured -> FAULT");
            deos_fault_raise(DEOS_FAULT_INVALID_CONFIGURATION, DEOS_FAULT_SEVERITY_CRITICAL);
        }

        deos_state_t cur_state = deos_state_get();

        const bool allow_runtime_recal = (is_hardware_healthy() &&
                                          cur_state != DEOS_STATE_FAULT &&
                                          cur_state != DEOS_STATE_SAFE &&
                                          cur_state != DEOS_STATE_CALIBRATING);
        const domain::EstimatorUpdateResult upd = estimator_.update(allow_runtime_recal);

        if (upd.encoder_fault || upd.hall_fault) {
            controller_.stop();
            atomic_set(&sensors_healthy_, 0);
            const deos_fault_severity_t sev =
                (cur_state == DEOS_STATE_ACTIVE || cur_state == DEOS_STATE_READY)
                    ? DEOS_FAULT_SEVERITY_CRITICAL
                    : DEOS_FAULT_SEVERITY_ERROR;

            if (upd.encoder_fault &&
                (!enc_runtime_fault_latched_ || sev == DEOS_FAULT_SEVERITY_CRITICAL)) {
                enc_runtime_fault_latched_ = true;
                LOG_ERR("Runtime steering encoder read failure (state=%s)",
                        deos_state_name(cur_state));
                deos_fault_raise(STEERING_FAULT_ENCODER_NOT_READY, sev);
            }
            if (upd.hall_fault &&
                (!hall_runtime_fault_latched_ || sev == DEOS_FAULT_SEVERITY_CRITICAL)) {
                hall_runtime_fault_latched_ = true;
                LOG_ERR("Runtime Hall center-zero sensor read failure (state=%s)",
                        deos_state_name(cur_state));
                deos_fault_raise(STEERING_FAULT_HALL_NOT_READY, sev);
            }
            cur_state = deos_state_get();
        }

        if (upd.recalibrated) {
            deos_fault_clear(DEOS_FAULT_CAL_UNCALIBRATED);
            (void)deos_cal_set_valid_mask(kCalValidBit);
        }

        const domain::SteeringSensorSnapshot s = estimator_.get_snapshot();

        /* Auto-promote INIT -> STANDBY once GCS configures mechanical parameters */
        if (cur_state == DEOS_STATE_INIT &&
            is_hardware_healthy() &&
            watchdog_.is_active() &&
            s.hw_configured) {
            if (deos_state_set(DEOS_STATE_STANDBY) == 0) {
                (void)deos_send_heartbeat(DEOS_STATE_STANDBY);
                cur_state = DEOS_STATE_STANDBY;
                LOG_INF("GCS mechanical parameters configured -> promoted INIT -> STANDBY");
            }
        }

        k_mutex_lock(&app_lock_, K_FOREVER);
        const uint8_t cur_mode = steering_mode_;
        k_mutex_unlock(&app_lock_);

        const bool allow_drive = (is_hardware_healthy() &&
                                  watchdog_.is_active() &&
                                  s.hw_configured &&
                                  s.homed &&
                                  cur_mode != 2U &&
                                  cur_state == DEOS_STATE_ACTIVE);
        const domain::ControlTickResult ctrl_res =
            controller_.control_tick(s.wheel_angle_cdeg, allow_drive);

        if (ctrl_res == domain::ControlTickResult::OVERCURRENT) {
            LOG_ERR("Steering motor OVERCURRENT trip -> FAULT");
            deos_fault_raise(STEERING_FAULT_OVERCURRENT, DEOS_FAULT_SEVERITY_CRITICAL);
        } else if (ctrl_res == domain::ControlTickResult::CMD_TIMEOUT) {
            LOG_ERR("Steering command timeout in ACTIVE -> FAULT");
            deos_fault_raise(STEERING_FAULT_CMD_TIMEOUT, DEOS_FAULT_SEVERITY_CRITICAL);
        }

        deos_cal_tick();
        status_indicator_.update(deos_state_get(), s.hall_active, k_uptime_get_32());
        watchdog_.feed();
    }
}

} // namespace steering::app
