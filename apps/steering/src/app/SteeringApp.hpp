#pragma once

#include <stdint.h>
#include <deos/deos.h>
#include <deos/deos_cal.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

#include "../domain/SteeringController.hpp"
#include "../domain/SteeringPositionEstimator.hpp"
#include "../hal/ICanTransport.hpp"
#include "../hal/IStatusIndicator.hpp"
#include "../hal/IWatchdog.hpp"
#include "SteeringParamStore.hpp"

namespace steering::app {

/**
 * @brief Top-level DEOS Steering ECU application coordinator (SRP / DIP).
 *
 * Completely hardware-independent: contains zero Devicetree, GPIO, QDEC, PWM,
 * or board-specific includes. All hardware dependencies are injected via interfaces.
 */
class SteeringApp {
public:
    SteeringApp(domain::SteeringPositionEstimator &estimator,
                domain::SteeringController &controller,
                SteeringParamStore &param_store,
                hal::IStatusIndicator &status_indicator,
                hal::ICanTransport &can_transport,
                hal::IWatchdog &watchdog);

    SteeringApp(const SteeringApp &) = delete;
    SteeringApp &operator=(const SteeringApp &) = delete;

    /**
     * @brief Initialize hardware modules, IWDG, DEOS core, state callbacks,
     *        calibration, parameter store, and CAN-FD transport.
     */
    int init();

    /**
     * @brief Execute the 10 ms real-time sensing, closed-loop control, and IWDG loop.
     */
    [[noreturn]] void run();

private:
    static constexpr uint16_t kCalValidBit         = (1U << 0);
    static constexpr uint8_t  kCalDebounceTicks    = 3U;  /* 30 ms stable Hall index dwell */
    static constexpr int64_t  kCalMaxStepCounts    = 8;   /* Low-speed / stationary guard per 10 ms */
    /* TODO(kinematics): Replace draft wheelbase/floor constants with final vehicle model */
    static constexpr double   kDraftWheelbaseM     = 1.50;
    static constexpr double   kDraftMinSpeedMps    = 0.50;
    static constexpr double   kRadToCdeg           = 5729.577951308232; /* 18000 / pi */

    /* DEOS State Callbacks */
    static int state_validate_cb(deos_state_t current_state,
                                 deos_state_t requested_state,
                                 deos_node_id_t requester,
                                 void *ctx);
    static void state_change_cb(deos_state_t old_state,
                                deos_state_t new_state,
                                deos_node_id_t requester,
                                bool from_global_broadcast,
                                void *ctx);

    /* Functional Motion (SETPOINT) & Steering Telemetry Handlers */
    static int motion_cmd_vel_cb(const deos_message_t *msg, void *user_data);
    static int motion_angular_vel_cb(const deos_message_t *msg, void *user_data);
    static int motion_steering_angle_cb(const deos_message_t *msg, void *user_data);
    static deos_result_t steering_status_cb(const deos_message_t *req,
                                            uint8_t *out_buf,
                                            uint8_t *out_len,
                                            void *user_data);

    /* STEERING_ZERO_CENTER Calibration Routine Callbacks (RAM-only, #22) */
    static int cal_start_cb(const struct deos_calibration_start_payload *req,
                            uint16_t *out_fault_id, void *ctx);
    static int cal_step_cb(uint8_t *progress_pct, uint8_t *step_id,
                           uint16_t *out_fault_id, void *ctx);
    static void cal_abort_cb(void *ctx);
    static int cal_save_cb(void *ctx);
    static int cal_clear_cb(void *ctx);

    bool is_hardware_healthy() const;
    int validate_state_transition(deos_state_t current_state,
                                  deos_state_t requested_state,
                                  deos_node_id_t requester);
    void on_state_changed(deos_state_t old_state,
                          deos_state_t new_state,
                          deos_node_id_t requester,
                          bool from_global_broadcast);

    int16_t compute_draft_target_angle_cdeg(int16_t linear_x_mm_s,
                                            int16_t angular_z_mrad_s) const;
    int handle_motion_cmd_vel(const deos_message_t *msg);
    int handle_motion_angular_vel(const deos_message_t *msg);
    int handle_motion_steering_angle(const deos_message_t *msg);
    deos_result_t handle_steering_status(const deos_message_t *req,
                                         uint8_t *out_buf,
                                         uint8_t *out_len);

    domain::SteeringPositionEstimator &estimator_;
    domain::SteeringController &controller_;
    SteeringParamStore &param_store_;
    hal::IStatusIndicator &status_indicator_;
    hal::ICanTransport &can_transport_;
    hal::IWatchdog &watchdog_;

    mutable struct k_mutex app_lock_{};
    atomic_t sensors_healthy_{ATOMIC_INIT(0)};
    atomic_t actuators_healthy_{ATOMIC_INIT(0)};
    atomic_t unconfigured_arm_attempt_{ATOMIC_INIT(0)};
    bool enc_runtime_fault_latched_{false};
    bool hall_runtime_fault_latched_{false};
    bool can_bus_off_active_{false};
    int16_t chassis_yaw_rate_{0};
    int16_t last_cmd_linear_x_mm_s_{0};
    int16_t last_cmd_angular_z_mrad_s_{0};

    /* Calibration staging state (supports DRY_RUN and explicit CAL_SAVE_RESULT) */
    int64_t cal_pending_zero_counts_{0};
    int64_t cal_prev_counts_{0};
    bool    cal_prev_counts_seeded_{false};
    bool    cal_pending_valid_{false};
    uint8_t cal_stable_ticks_{0U};
};

} // namespace steering::app
