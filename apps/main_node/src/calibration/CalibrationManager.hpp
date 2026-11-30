#pragma once

#include <deos/deos.h>
#include <deos/deos_cal.h>
#include <stdint.h>

class MainApp;

class CalibrationManager {
public:
    void init(MainApp &app);
    void on_cal_response(const deos_message_t *msg);

private:
    enum class Phase : uint8_t {
        IDLE = 0,
        SEND_START,
        WAIT_START_RESP,
        POLL_STATUS,
    };

    struct SeqEntry {
        deos_node_id_t node;
        uint8_t routine_id;
        uint16_t timeout_s;
    };

    static int start_cb(const struct deos_calibration_start_payload *req,
                        uint16_t *out_fault_id, void *ctx);
    static int step_cb(uint8_t *progress_pct, uint8_t *step_id,
                       uint16_t *out_fault_id, void *ctx);
    static void abort_cb(void *ctx);

    int handle_start(const struct deos_calibration_start_payload *req,
                     uint16_t *out_fault_id);
    int handle_step(uint8_t *progress_pct, uint8_t *step_id,
                    uint16_t *out_fault_id);
    void handle_abort();

    MainApp *app_ = nullptr;
    Phase phase_ = Phase::IDLE;
    uint8_t flags_ = 0;
    uint8_t current_idx_ = 0;
    int64_t last_poll_ms_ = 0;
    int64_t step_deadline_ms_ = 0;

    /* Remote response tracking (written by RX thread, read in main tick) */
    volatile bool remote_start_ack_ = false;
    volatile uint8_t remote_start_result_ = DEOS_RESULT_SUCCESS;
    volatile bool remote_status_valid_ = false;
    volatile uint8_t remote_cal_state_ = DEOS_CAL_STATE_IDLE;
    volatile uint16_t remote_fault_id_ = 0;
};

