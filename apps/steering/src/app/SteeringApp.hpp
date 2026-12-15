#pragma once

#include <stdint.h>
#include <deos/deos.h>
#include <deos/deos_cal.h>
#include <zephyr/kernel.h>

#include "../domain/SteeringController.hpp"
#include "../domain/SteeringPositionEstimator.hpp"
#include "../hal/ICanTransport.hpp"
#include "../hal/IStatusIndicator.hpp"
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
                hal::ICanTransport &can_transport);

    SteeringApp(const SteeringApp &) = delete;
    SteeringApp &operator=(const SteeringApp &) = delete;

    /**
     * @brief Initialize hardware modules, DEOS core, state callbacks, calibration,
     *        parameter store, and CAN-FD transport.
     */
    int init();

    /**
     * @brief Execute the 10 ms real-time sensing, closed-loop control, and supervision loop.
     */
    [[noreturn]] void run();

private:
    static constexpr uint16_t kCalValidBit = (1U << 0);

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

    /* Functional Steering Command Handlers */
    static int set_target_angle_cb(const deos_message_t *msg, void *user_data);
    static int set_mode_cb(const deos_message_t *msg, void *user_data);
    static int get_status_cb(const deos_message_t *msg, void *user_data);

    /* STEERING_ZERO_CENTER Calibration Routine Callbacks (RAM-only, #22) */
    static int cal_start_cb(const struct deos_calibration_start_payload *req,
                            uint16_t *out_fault_id, void *ctx);
    static int cal_step_cb(uint8_t *progress_pct, uint8_t *step_id,
                           uint16_t *out_fault_id, void *ctx);
    static void cal_abort_cb(void *ctx);
    static int cal_save_cb(void *ctx);
    static int cal_clear_cb(void *ctx);

    int validate_state_transition(deos_state_t current_state,
                                  deos_state_t requested_state,
                                  deos_node_id_t requester) const;
    void on_state_changed(deos_state_t old_state,
                          deos_state_t new_state,
                          deos_node_id_t requester,
                          bool from_global_broadcast);

    int handle_set_target_angle(const deos_message_t *msg);
    int handle_set_mode(const deos_message_t *msg);
    int handle_get_status(const deos_message_t *msg);

    domain::SteeringPositionEstimator &estimator_;
    domain::SteeringController &controller_;
    SteeringParamStore &param_store_;
    hal::IStatusIndicator &status_indicator_;
    hal::ICanTransport &can_transport_;

    mutable struct k_mutex app_lock_{};
    bool sensors_healthy_{false};
    uint8_t steering_mode_{0U};
    int16_t chassis_yaw_rate_{0};
};

} // namespace steering::app
