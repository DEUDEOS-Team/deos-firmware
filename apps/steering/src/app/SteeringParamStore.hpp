#pragma once

#include <stdint.h>
#include <deos/deos.h>
#include <zephyr/kernel.h>

#include "../domain/SteeringController.hpp"
#include "../domain/SteeringPositionEstimator.hpp"

namespace steering::app {

/**
 * @brief Ground Control parameter management & NVS persistence store (SRP / DIP).
 *
 * Owns:
 *  - DEOS CONFIG/REQUEST parameter handlers (0xE0..0xE3)
 *  - NVS persistence of mechanical constants ONLY (key 0x0220, schema v1; never zero_offset_counts, #22)
 *  - Runtime software endstops, PID gains, and safety thresholds (mutex-protected, #24)
 *  - DEOS_FAULT_INVALID_CONFIGURATION & CPR mismatch fault synchronization (#21/#25)
 */
class SteeringParamStore {
public:
    SteeringParamStore(domain::SteeringPositionEstimator &estimator,
                       domain::SteeringController &controller);

    SteeringParamStore(const SteeringParamStore &) = delete;
    SteeringParamStore &operator=(const SteeringParamStore &) = delete;

    /**
     * @brief Initialize NVS storage, clean legacy RAM-only keys (#22), and load
     *        persisted GCS mechanical constants if present (otherwise raise INVALID_CONFIGURATION).
     */
    void init();

    /**
     * @brief Register GET/SET/SAVE/RESTORE parameter handlers on DEOS_SERVICE_STEERING.
     */
    void register_handlers();

    /**
     * @brief Thread-safe query of software endstop angle limits (in 0.01 deg).
     */
    void get_angle_limits(int16_t &out_min_cdeg, int16_t &out_max_cdeg) const;

private:
    static constexpr uint16_t kHwCfgNvsKey    = 0x0220U;
    static constexpr uint8_t  kHwCfgSchemaVer = 1U;

    static void put_f32_le(uint8_t *dst, float val);
    static float get_f32_le(const uint8_t *src);

    static int get_parameter_cb(const deos_message_t *msg, void *user_data);
    static int set_parameter_cb(const deos_message_t *msg, void *user_data);
    static int save_parameters_cb(const deos_message_t *msg, void *user_data);
    static int restore_defaults_cb(const deos_message_t *msg, void *user_data);

    int handle_get_parameter(const deos_message_t *msg);
    int handle_set_parameter(const deos_message_t *msg);
    int handle_save_parameters(const deos_message_t *msg);
    int handle_restore_defaults(const deos_message_t *msg);
    void update_config_fault_state(bool cpr_mismatch);

    domain::SteeringPositionEstimator &estimator_;
    domain::SteeringController &controller_;

    mutable struct k_mutex cfg_lock_{};
    int16_t  min_angle_cdeg_{domain::kDefaultMinAngleCdeg};
    int16_t  max_angle_cdeg_{domain::kDefaultMaxAngleCdeg};
    uint16_t kp_centi_{domain::kDefaultPidKpCenti};
    uint16_t ki_centi_{domain::kDefaultPidKiCenti};
    uint16_t kd_centi_{domain::kDefaultPidKdCenti};
    uint16_t deadband_cdeg_{domain::kDefaultDeadbandCdeg};
    uint16_t current_limit_deci_a_{domain::kDefaultCurrentLimDa};
    uint16_t cmd_timeout_ms_{domain::kDefaultCmdTimeoutMs};
};

} // namespace steering::app
