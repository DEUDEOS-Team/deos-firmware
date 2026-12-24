#pragma once

#include <stdint.h>
#include <deos/deos.h>
#include <zephyr/kernel.h>

#include "../domain/SteeringController.hpp"
#include "../domain/SteeringPositionEstimator.hpp"

namespace steering::app {

/**
 * @brief Ground Control parameter management & non-blocking NVS persistence store (SRP / DIP).
 *
 * Owns:
 *  - DEOS CONFIG/REQUEST parameter handlers (0xE0..0xE3) with broadcast & OPERATOR ACL guards
 *  - Asynchronous NVS persistence (k_work) of mechanical constants + PID/safety thresholds
 *    (key 0x0220, schema v2 with v1 migration; never zero_offset_counts, #22)
 *  - Strict payload-length and range validation (preventing watchdog disable or overflow)
 *  - DEOS_FAULT_INVALID_CONFIGURATION & STEERING_FAULT_CPR_MISMATCH synchronization (#21/#25)
 */
class SteeringParamStore {
public:
    SteeringParamStore(domain::SteeringPositionEstimator &estimator,
                       domain::SteeringController &controller);

    SteeringParamStore(const SteeringParamStore &) = delete;
    SteeringParamStore &operator=(const SteeringParamStore &) = delete;

    /**
     * @brief Initialize NVS storage, clean legacy RAM-only keys (#22), and load
     *        persisted GCS parameters (v2 or migrated v1; otherwise raise INVALID_CONFIGURATION).
     */
    void init();

    /**
     * @brief Register READ/WRITE/SAVE/RESTORE_DEFAULTS handlers on DEOS_SERVICE_PARAMETERS (0x03).
     */
    void register_handlers();

    /**
     * @brief Thread-safe query of software endstop angle limits (in 0.01 deg).
     */
    void get_angle_limits(int16_t &out_min_cdeg, int16_t &out_max_cdeg) const;

private:
    enum class NvsOp : uint8_t {
        NONE = 0,
        SAVE,
        RESTORE_DELETE,
    };

    static constexpr uint16_t kHwCfgNvsKey      = 0x0220U;
    static constexpr uint16_t kHwCfgSchemaVerV1 = 1U;
    static constexpr uint16_t kHwCfgSchemaVerV2 = 2U;

    static bool is_broadcast_msg(const deos_message_t *msg);
    static bool is_operator_source(deos_node_id_t source);
    static bool is_config_write_allowed_in_state(deos_state_t state);
    static bool is_runtime_cfg_valid(const domain::SteeringPersistedConfigV2 &cfg);

    static void put_f32_le(uint8_t *dst, float val);
    static float get_f32_le(const uint8_t *src);

    static deos_result_t param_read_cb(const deos_message_t *req,
                                       uint8_t *out_buf,
                                       uint8_t *out_len,
                                       void *user_data);
    static deos_result_t param_write_cb(const deos_message_t *cmd,
                                        uint8_t *out_resp_buf,
                                        uint8_t *out_resp_len,
                                        void *user_data);
    static int save_parameters_cb(const deos_message_t *msg, void *user_data);
    static int restore_defaults_cb(const deos_message_t *msg, void *user_data);
    static void nvs_work_handler(struct k_work *work);

    deos_result_t handle_param_read(const deos_message_t *req,
                                    uint8_t *out_buf,
                                    uint8_t *out_len);
    deos_result_t handle_param_write(const deos_message_t *cmd);
    int handle_save_parameters(const deos_message_t *msg);
    int handle_restore_defaults(const deos_message_t *msg);
    void execute_nvs_work();
    void apply_runtime_cfg(const domain::SteeringPersistedConfigV2 &cfg);
    void reset_runtime_defaults();
    void sync_config_faults(bool cpr_mismatch);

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

    struct NvsWorkContext {
        struct k_work work;
        SteeringParamStore *owner;
    };

    NvsWorkContext nvs_work_ctx_{{}, nullptr};
    bool nvs_busy_{false};
    NvsOp pending_nvs_op_{NvsOp::NONE};
    deos_message_t pending_nvs_req_{};
    domain::SteeringPersistedConfigV2 pending_nvs_cfg_{};
};

} // namespace steering::app
