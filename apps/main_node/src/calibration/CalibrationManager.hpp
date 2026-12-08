#pragma once

#include <deos/deos.h>
#include <deos/deos_cal.h>
#include <zephyr/kernel.h>
#include <stdint.h>

class IEstopStatus;

/**
 * @brief Orchestrates system-wide ALL_AUTO calibration across local and CAN nodes.
 *
 * Decoupled from MainApp and GPIO hardware: queries E-STOP via IEstopStatus and
 * global state via deos_state. Thread-safe across CAN RX responses and main-loop
 * deos_cal_tick() via lock_.
 */
class CalibrationManager {
public:
    CalibrationManager() = default;
    CalibrationManager(const CalibrationManager&) = delete;
    CalibrationManager& operator=(const CalibrationManager&) = delete;

    void init(const IEstopStatus &estop);

private:
    enum class Phase : uint8_t {
        IDLE = 0,
        SEND_START,
        WAIT_START_RESP,
        POLL_STATUS,
    };

    static int cal_response_rx_cb(const deos_message_t *msg, void *user_data);
    static int start_cb(const struct deos_calibration_start_payload *req,
                        uint16_t *out_fault_id, void *ctx);
    static int step_cb(uint8_t *progress_pct, uint8_t *step_id,
                       uint16_t *out_fault_id, void *ctx);
    static void abort_cb(void *ctx);

    void on_cal_response(const deos_message_t *msg);

    int handle_start(const struct deos_calibration_start_payload *req,
                     uint16_t *out_fault_id);
    int handle_step(uint8_t *progress_pct, uint8_t *step_id,
                    uint16_t *out_fault_id);
    void handle_abort();

    const IEstopStatus *estop_ = nullptr;
    struct k_mutex lock_{};

    Phase phase_ = Phase::IDLE;
    uint8_t flags_ = 0;
    uint8_t current_idx_ = 0;
    int64_t last_poll_ms_ = 0;
    int64_t step_deadline_ms_ = 0;

    bool remote_start_ack_ = false;
    uint8_t remote_start_result_ = DEOS_RESULT_SUCCESS;
    bool remote_status_valid_ = false;
    uint8_t remote_cal_state_ = DEOS_CAL_STATE_IDLE;
    uint16_t remote_fault_id_ = 0;
};
