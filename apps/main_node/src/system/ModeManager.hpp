#pragma once

#include "IVehicleModeProvider.hpp"
#include "../AppConfig.hpp"

#include <deos/deos.h>
#include <zephyr/sys/atomic.h>

/**
 * @brief Authoritative vehicle operating mode manager on MAIN_STM32.
 *
 * Owns the vehicle-wide ICD operating mode (DEOS_MODE_NORMAL, MANUAL,
 * AUTONOMOUS, SERVICE, TEST) and exposes DEOS SYSTEM GET_MODE / SET_MODE
 * protocol handlers:
 *   - GET_MODE (REQUEST): readable by any authenticated node on the network.
 *   - SET_MODE (COMMAND / REQUEST): strictly operator-only (defense-in-depth on
 *     top of AccessPolicy) and rejected while the vehicle is armed/moving or
 *     calibrating (only allowed in STANDBY, SAFE, or FAULT).
 */
class ModeManager : public IVehicleModeProvider {
public:
    ModeManager() = default;
    ModeManager(const ModeManager &) = delete;
    ModeManager &operator=(const ModeManager &) = delete;

    /**
     * @brief Register DEOS GET_MODE and SET_MODE handlers on DEOS_NODE_MAIN_STM32.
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
    static int get_mode_rx_cb(const deos_message_t *msg, void *user_data);
    static int set_mode_rx_cb(const deos_message_t *msg, void *user_data);

    int handle_get_mode(const deos_message_t *msg) const;
    int handle_set_mode(const deos_message_t *msg);

    atomic_t current_mode_ = ATOMIC_INIT(static_cast<atomic_val_t>(AppConfig::kDefaultVehicleMode));
};
