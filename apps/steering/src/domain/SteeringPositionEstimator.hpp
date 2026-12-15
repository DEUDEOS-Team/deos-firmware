#pragma once

#include <zephyr/kernel.h>

#include "../hal/IEncoderDriver.hpp"
#include "../hal/IHallSensor.hpp"
#include "SteeringTypes.hpp"

namespace steering::domain {

/**
 * @brief Hardware-independent steering angle estimator and Hall zero-recalibration gate (SRP / DIP).
 *
 * Depends strictly on IEncoderDriver and IHallSensor interfaces. Owns:
 *  - Multi-turn wrap-safe encoder accumulation (RAM-only, #22)
 *  - Dynamic SSOT mechanical scaling (CPR * gearbox_ratio * ratio_weight, #21/#25)
 *  - Rising-edge Hall zero-recalibration gated by +-10.00 deg tyre-angle tolerance
 *  - Thread-safe snapshots across main control loop and CAN RX threads (#24)
 */
class SteeringPositionEstimator {
public:
    SteeringPositionEstimator(hal::IEncoderDriver &encoder, hal::IHallSensor &hall);

    SteeringPositionEstimator(const SteeringPositionEstimator &) = delete;
    SteeringPositionEstimator &operator=(const SteeringPositionEstimator &) = delete;

    /**
     * @brief Initialize injected encoder & Hall drivers and reset RAM estimator state to unconfigured.
     * @return 0 if both drivers initialized cleanly, negative errno otherwise.
     */
    int init(bool *out_hall_ready, bool *out_encoder_ready);

    /**
     * @brief Return the underlying encoder hardware's compile-time CPR (0 if unspecified).
     */
    uint32_t hw_encoder_cpr() const;

    /**
     * @brief Validate and apply a complete or partial mechanical configuration in RAM.
     * @return 0 if all 3 fields are valid and active, -EINVAL if out of range, -EAGAIN if incomplete.
     */
    int set_hw_config(const SteeringHwConfig &cfg, bool *out_cpr_mismatch);

    /**
     * @brief Thread-safe copy of the active mechanical configuration.
     */
    SteeringHwConfig get_hw_config() const;

    /**
     * @brief Reset mechanical configuration in RAM back to unconfigured (0 / NAN).
     */
    void reset_hw_config();

    /**
     * @brief True iff encoder_cpr, gearbox_ratio, and ratio_weight are all valid.
     */
    bool is_configured() const;

    /**
     * @brief Sample encoder & Hall sensor, update angles, and run tolerance-gated Hall zeroing.
     * @return true if Hall zero-recalibration triggered on this tick.
     */
    bool update(bool allow_recal);

    /**
     * @brief Capture current RAM encoder count as the session zero reference (homed = true).
     */
    void set_zero_here();

    /**
     * @brief Thread-safe snapshot of the latest sensor state.
     */
    SteeringSensorSnapshot get_snapshot() const;

private:
    static bool is_cfg_complete(const SteeringHwConfig &cfg);
    void apply_encoder_sample_locked(uint32_t cur_hw);
    void recompute_angles_locked();

    hal::IEncoderDriver &encoder_;
    hal::IHallSensor &hall_;

    mutable struct k_mutex lock_{};
    SteeringSensorSnapshot state_{};
    SteeringHwConfig hw_cfg_{};
    uint32_t prev_hw_count_{0U};
    bool hw_count_seeded_{false};
    bool prev_hall_{false};
};

} // namespace steering::domain
