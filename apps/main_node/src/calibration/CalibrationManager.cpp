#include "CalibrationManager.hpp"
#include "../MainApp.hpp"
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <string.h>

LOG_MODULE_REGISTER(cal_manager, LOG_LEVEL_INF);

/*
 * Safe physical calibration order for ALL_AUTO:
 *   1. IMU (0x13)      : static bias while vehicle is completely still
 *   2. Traction (0x10) : throttle 0% offset (no motor rotation)
 * Future Brake (0x12) and Steering (0x11) routines append right after Traction.
 */
static const struct {
    deos_node_id_t node;
    uint8_t routine_id;
    uint16_t timeout_s;
} kAutoSequence[] = {
    { DEOS_NODE_IMU,      DEOS_CAL_ROUTINE_IMU_STATIC_BIAS,        10 },
    { DEOS_NODE_TRACTION, DEOS_CAL_ROUTINE_TRACTION_THROTTLE_ZERO, 10 },
};

static constexpr uint8_t kAutoSeqCount =
    static_cast<uint8_t>(sizeof(kAutoSequence) / sizeof(kAutoSequence[0]));

extern "C" {
static int cal_response_rx_cb(const deos_message_t *msg, void *user_data) {
    auto *mgr = static_cast<CalibrationManager *>(user_data);
    if (mgr) {
        mgr->on_cal_response(msg);
    }
    return 0;
}
}

void CalibrationManager::init(MainApp &app) {
    app_ = &app;

    /* Listen for calibration responses from external CAN nodes */
    deos_register_handler(DEOS_CLASS_RESPONSE, DEOS_SERVICE_CALIBRATION,
                          DEOS_CMD_CAL_START, cal_response_rx_cb, this);
    deos_register_handler(DEOS_CLASS_RESPONSE, DEOS_SERVICE_CALIBRATION,
                          DEOS_CMD_CAL_GET_STATUS, cal_response_rx_cb, this);

    deos_cal_routine_ops_t ops = {};
    ops.routine_id        = DEOS_CAL_ROUTINE_ALL_AUTO;
    ops.default_timeout_s = 60;
    ops.valid_bit         = (1U << 0);
    ops.start             = CalibrationManager::start_cb;
    ops.step              = CalibrationManager::step_cb;
    ops.abort             = CalibrationManager::abort_cb;
    ops.save              = nullptr; /* Each target node persists its own NVS record */
    ops.clear             = nullptr;

    int rc = deos_cal_register_routine(&ops, this);
    if (rc != 0) {
        LOG_ERR("Failed to register ALL_AUTO calibration routine: %d", rc);
    }
}

void CalibrationManager::on_cal_response(const deos_message_t *msg) {
    if (!msg || phase_ == Phase::IDLE || current_idx_ >= kAutoSeqCount) {
        return;
    }
    if (msg->source != kAutoSequence[current_idx_].node || msg->payload_len < 1) {
        return;
    }

    uint8_t result_code = msg->payload[0];
    if (msg->command == DEOS_CMD_CAL_START) {
        remote_start_result_ = result_code;
        remote_start_ack_ = true;
    } else if (msg->command == DEOS_CMD_CAL_GET_STATUS &&
               result_code == DEOS_RESULT_SUCCESS &&
               msg->payload_len >= (1 + sizeof(struct deos_calibration_status_payload))) {
        const auto *st = reinterpret_cast<const struct deos_calibration_status_payload *>(
            &msg->payload[1]);
        remote_cal_state_ = st->cal_state;
        remote_fault_id_  = deos_get_u16_le(reinterpret_cast<const uint8_t *>(&st->last_fault_id));
        remote_status_valid_ = true;
    }
}

int CalibrationManager::start_cb(const struct deos_calibration_start_payload *req,
                                 uint16_t *out_fault_id, void *ctx) {
    return static_cast<CalibrationManager *>(ctx)->handle_start(req, out_fault_id);
}

int CalibrationManager::step_cb(uint8_t *progress_pct, uint8_t *step_id,
                                uint16_t *out_fault_id, void *ctx) {
    return static_cast<CalibrationManager *>(ctx)->handle_step(progress_pct, step_id, out_fault_id);
}

void CalibrationManager::abort_cb(void *ctx) {
    static_cast<CalibrationManager *>(ctx)->handle_abort();
}

int CalibrationManager::handle_start(const struct deos_calibration_start_payload *req,
                                     uint16_t *out_fault_id) {
    if (!app_) {
        *out_fault_id = DEOS_FAULT_INTERNAL_SOFTWARE_ERROR;
        return DEOS_CAL_STEP_FAILED;
    }

    deos_state_t st = app_->get_state();
    if ((st != DEOS_STATE_STANDBY && st != DEOS_STATE_CALIBRATING) ||
        app_->safety_manager.is_estop_triggered()) {
        LOG_WRN("ALL_AUTO rejected: state=%u, estop=%d",
                static_cast<unsigned>(st), app_->safety_manager.is_estop_triggered());
        *out_fault_id = DEOS_FAULT_CAL_PRECONDITION_FAILED;
        return DEOS_CAL_STEP_FAILED;
    }

    /* Enforce global CALIBRATING state across the entire vehicle */
    if (st != DEOS_STATE_CALIBRATING) {
        app_->set_state(DEOS_STATE_CALIBRATING);
    }

    flags_       = req->flags | DEOS_CAL_FLAG_AUTO_SAVE;
    current_idx_ = 0;
    phase_       = Phase::SEND_START;
    last_poll_ms_ = 0;

    LOG_INF("ALL_AUTO calibration sequence started (%u steps)", kAutoSeqCount);
    return DEOS_CAL_STEP_RUNNING;
}

int CalibrationManager::handle_step(uint8_t *progress_pct, uint8_t *step_id,
                                    uint16_t *out_fault_id) {
    if (!app_ || app_->safety_manager.is_estop_triggered() ||
        app_->get_state() != DEOS_STATE_CALIBRATING) {
        handle_abort();
        *out_fault_id = DEOS_FAULT_CAL_PRECONDITION_FAILED;
        return DEOS_CAL_STEP_FAILED;
    }

    if (current_idx_ >= kAutoSeqCount) {
        phase_ = Phase::IDLE;
        *progress_pct = 100;
        *step_id = kAutoSeqCount;
        app_->set_state(DEOS_STATE_STANDBY);
        LOG_INF("ALL_AUTO calibration sequence completed -> STANDBY");
        return DEOS_CAL_STEP_DONE;
    }

    const auto &entry = kAutoSequence[current_idx_];
    const bool is_local_imu = (entry.node == DEOS_NODE_IMU);
    const int64_t now_ms = k_uptime_get();

    *step_id = current_idx_;
    *progress_pct = static_cast<uint8_t>((current_idx_ * 100U) / kAutoSeqCount);

    if (phase_ == Phase::SEND_START) {
        struct deos_calibration_start_payload start_pl = {};
        start_pl.routine_id = entry.routine_id;
        start_pl.flags      = flags_;
        deos_put_u16_le(reinterpret_cast<uint8_t *>(&start_pl.timeout_s), entry.timeout_s);
        deos_put_i32_le(reinterpret_cast<uint8_t *>(&start_pl.arg0), 0);

        remote_start_ack_    = false;
        remote_status_valid_ = false;
        step_deadline_ms_    = now_ms + (static_cast<int64_t>(entry.timeout_s) * 1000LL);
        last_poll_ms_        = now_ms;

        int rc = deos_send(entry.node, DEOS_PRIO_CONFIG, DEOS_CLASS_REQUEST,
                           DEOS_SERVICE_CALIBRATION, DEOS_CMD_CAL_START,
                           &start_pl, sizeof(start_pl));
        if (rc != 0) {
            LOG_ERR("ALL_AUTO failed to send CAL_START to %s: %d",
                    deos_node_name(entry.node), rc);
            app_->set_state(DEOS_STATE_STANDBY);
            phase_ = Phase::IDLE;
            *out_fault_id = DEOS_FAULT_COMMUNICATION_TIMEOUT;
            return DEOS_CAL_STEP_FAILED;
        }

        LOG_INF("ALL_AUTO step %u/%u: started %s on %s",
                current_idx_ + 1U, kAutoSeqCount,
                deos_cal_routine_name(entry.routine_id), deos_node_name(entry.node));
        phase_ = is_local_imu ? Phase::POLL_STATUS : Phase::WAIT_START_RESP;
        return DEOS_CAL_STEP_RUNNING;
    }

    if (now_ms >= step_deadline_ms_) {
        LOG_ERR("ALL_AUTO step %s on %s timed out",
                deos_cal_routine_name(entry.routine_id), deos_node_name(entry.node));
        deos_send(entry.node, DEOS_PRIO_CONFIG, DEOS_CLASS_REQUEST,
                  DEOS_SERVICE_CALIBRATION, DEOS_CMD_CAL_ABORT, nullptr, 0);
        app_->set_state(DEOS_STATE_STANDBY);
        phase_ = Phase::IDLE;
        *out_fault_id = DEOS_FAULT_CAL_TIMEOUT;
        return DEOS_CAL_STEP_FAILED;
    }

    if (phase_ == Phase::WAIT_START_RESP) {
        if (!remote_start_ack_) {
            return DEOS_CAL_STEP_RUNNING;
        }
        if (remote_start_result_ != DEOS_RESULT_SUCCESS) {
            LOG_ERR("ALL_AUTO target %s rejected CAL_START (res=%u)",
                    deos_node_name(entry.node), remote_start_result_);
            app_->set_state(DEOS_STATE_STANDBY);
            phase_ = Phase::IDLE;
            *out_fault_id = DEOS_FAULT_CAL_PRECONDITION_FAILED;
            return DEOS_CAL_STEP_FAILED;
        }
        phase_ = Phase::POLL_STATUS;
        last_poll_ms_ = 0;
        return DEOS_CAL_STEP_RUNNING;
    }

    /* Phase::POLL_STATUS */
    uint8_t target_state = DEOS_CAL_STATE_IN_PROGRESS;
    uint16_t target_fault = 0;

    if (is_local_imu) {
        struct deos_calibration_status_payload st = {};
        if (deos_cal_get_status_for_node(entry.node, &st) == 0) {
            target_state = st.cal_state;
            target_fault = deos_get_u16_le(reinterpret_cast<const uint8_t *>(&st.last_fault_id));
        }
    } else {
        if ((now_ms - last_poll_ms_) >= 200LL) {
            last_poll_ms_ = now_ms;
            deos_send(entry.node, DEOS_PRIO_CONFIG, DEOS_CLASS_REQUEST,
                      DEOS_SERVICE_CALIBRATION, DEOS_CMD_CAL_GET_STATUS, nullptr, 0);
        }
        if (!remote_status_valid_) {
            return DEOS_CAL_STEP_RUNNING;
        }
        target_state = remote_cal_state_;
        target_fault = remote_fault_id_;
        remote_status_valid_ = false;
    }

    if (target_state == DEOS_CAL_STATE_SAVED ||
        target_state == DEOS_CAL_STATE_COMPLETED_UNSAVED) {
        current_idx_++;
        phase_ = Phase::SEND_START;
        return DEOS_CAL_STEP_RUNNING;
    }

    if (target_state == DEOS_CAL_STATE_FAILED || target_state == DEOS_CAL_STATE_ABORTED) {
        LOG_ERR("ALL_AUTO step %s failed/aborted (state=%s, fault=0x%04X)",
                deos_cal_routine_name(entry.routine_id),
                deos_cal_state_name(target_state), target_fault);
        app_->set_state(DEOS_STATE_STANDBY);
        phase_ = Phase::IDLE;
        *out_fault_id = (target_fault != 0) ? target_fault : DEOS_FAULT_CAL_PRECONDITION_FAILED;
        return DEOS_CAL_STEP_FAILED;
    }

    return DEOS_CAL_STEP_RUNNING;
}

void CalibrationManager::handle_abort() {
    if (phase_ != Phase::IDLE && current_idx_ < kAutoSeqCount) {
        const auto &entry = kAutoSequence[current_idx_];
        deos_send(entry.node, DEOS_PRIO_CONFIG, DEOS_CLASS_REQUEST,
                  DEOS_SERVICE_CALIBRATION, DEOS_CMD_CAL_ABORT, nullptr, 0);
    }
    phase_ = Phase::IDLE;
    if (app_ && app_->get_state() == DEOS_STATE_CALIBRATING &&
        !app_->safety_manager.is_estop_triggered()) {
        app_->set_state(DEOS_STATE_STANDBY);
    }
}

