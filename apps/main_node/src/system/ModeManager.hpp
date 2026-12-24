#pragma once

#include "IVehicleModeProvider.hpp"
#include "../AppConfig.hpp"

#include <deos/deos.h>
#include <zephyr/sys/atomic.h>

/**
 * @brief Authoritative vehicle operating mode manager on MAIN_STM32.
 *
 * Owns the vehicle-wide ICD v2.0 operating mode (MANUAL, AUTONOMOUS, SERVICE,
 * TEST) and exposes DEOS SYSTEM / MODE (0x02) Pattern A handlers:
 *   - REQUEST / SUBSCRIBE: readable/subscribable by any authenticated node.
 *   - COMMAND: strictly operator-only (defense-in-depth on top of AccessPolicy)
 *     and rejected while the vehicle is armed/moving or calibrating (only
 *     allowed in STANDBY, SAFE, or FAULT).
 */
class ModeManager : public IVehicleModeProvider {
public:
    ModeManager() = default;
    ModeManager(const ModeManager &) = delete;
    ModeManager &operator=(const ModeManager &) = delete;

    /**
     * @brief Register DEOS SYSTEM / MODE telemetry & command handlers on DEOS_NODE_MAIN_STM32.
     * Must be called after deos_init() and before deos_start().
     */
    int register_handlers();

    deos_mode_t get_mode() const override;

    /**
     * @brief Programmatically change mode (enforcing mode validity and safe state rules).
     * @return 0 on success, -EINVAL on invalid mode, -EACCES if vehicle state forbids switching.
     */
    int set_mode(deos_mode_t new_mode, deos_node_id_t requester = DEOS_NODE_MAIN_STM32);

    static bool is_valid_mode(deos_mode_t mode);
    static bool is_mode_change_allowed_in_state(deos_state_t state);
    static const char *mode_name(deos_mode_t mode);

private:
    static deos_result_t mode_telemetry_cb(const deos_message_t *req,
                                           uint8_t *out_buf,
                                           uint8_t *out_len,
                                           void *user_data);
    static deos_result_t mode_command_cb(const deos_message_t *cmd,
                                         uint8_t *out_resp_buf,
                                         uint8_t *out_resp_len,
                                         void *user_data);

    deos_result_t handle_get_mode(uint8_t *out_buf, uint8_t *out_len) const;
    deos_result_t handle_set_mode(const deos_message_t *cmd,
                                  uint8_t *out_resp_buf,
                                  uint8_t *out_resp_len);

    atomic_t current_mode_ = ATOMIC_INIT(static_cast<atomic_val_t>(AppConfig::kDefaultVehicleMode));
};
