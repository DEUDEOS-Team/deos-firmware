#include "ModeManager.hpp"
#include "../network/AccessPolicy.hpp"

#include <deos/deos_dtc.h>
#include <deos/deos_frame.h>
#include <deos/deos_state.h>
#include <errno.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(main_node_app);

bool ModeManager::is_valid_mode(deos_mode_t mode) {
    switch (mode) {
    case DEOS_MODE_MANUAL:
    case DEOS_MODE_AUTONOMOUS:
    case DEOS_MODE_SERVICE:
    case DEOS_MODE_TEST:
        return true;
    default:
        return false;
    }
}

bool ModeManager::is_mode_change_allowed_in_state(deos_state_t state) {
    /*
     * Switching operating mode (e.g. MANUAL <-> AUTONOMOUS) while actuators are
     * armed or moving (READY / ACTIVE) or mid-calibration (CALIBRATING) is unsafe.
     * Allow mode selection only when disarmed/halted (STANDBY, SAFE, FAULT).
     */
    return (state == DEOS_STATE_STANDBY ||
            state == DEOS_STATE_SAFE ||
            state == DEOS_STATE_FAULT);
}

const char *ModeManager::mode_name(deos_mode_t mode) {
    switch (mode) {
    case DEOS_MODE_MANUAL:     return "MANUAL";
    case DEOS_MODE_AUTONOMOUS: return "AUTONOMOUS";
    case DEOS_MODE_SERVICE:    return "SERVICE";
    case DEOS_MODE_TEST:       return "TEST";
    default:                   return "UNKNOWN";
    }
}

deos_mode_t ModeManager::get_mode() const {
    return static_cast<deos_mode_t>(atomic_get(&current_mode_));
}

int ModeManager::set_mode(deos_mode_t new_mode, deos_node_id_t requester) {
    if (!is_valid_mode(new_mode)) {
        return -EINVAL;
    }

    const deos_state_t cur_state = deos_state_get();
    if (!is_mode_change_allowed_in_state(cur_state)) {
        LOG_WRN("MODE(%s) from %s (0x%02X) rejected in state %s (must be STANDBY/SAFE/FAULT)",
                mode_name(new_mode), deos_node_name(requester), requester,
                deos_state_name(cur_state));
        deos_dtc_raise(DEOS_DTC_MODE_CHANGE_REJECTED, DEOS_DTC_SEVERITY_WARNING);
        return -EACCES;
    }

    const deos_mode_t old_mode =
        static_cast<deos_mode_t>(atomic_set(&current_mode_, static_cast<atomic_val_t>(new_mode)));
    if (old_mode != new_mode) {
        LOG_INF("Vehicle Mode changed: %s -> %s (by %s 0x%02X in state %s)",
                mode_name(old_mode), mode_name(new_mode),
                deos_node_name(requester), requester, deos_state_name(cur_state));
    }
    return 0;
}

int ModeManager::register_handlers() {
    int rc = deos_register_telemetry_handler(DEOS_SERVICE_SYSTEM, DEOS_CMD_SYSTEM_MODE,
                                             mode_telemetry_cb, this);
    if (rc != 0) {
        LOG_ERR("Failed to register SYSTEM/MODE telemetry handler: %d", rc);
        return rc;
    }

    rc = deos_register_command_handler(DEOS_SERVICE_SYSTEM, DEOS_CMD_SYSTEM_MODE,
                                       mode_command_cb, this);
    if (rc != 0) {
        LOG_ERR("Failed to register SYSTEM/MODE command handler: %d", rc);
        return rc;
    }

    LOG_INF("ModeManager initialized (default mode=%s)", mode_name(get_mode()));
    return 0;
}

deos_result_t ModeManager::mode_telemetry_cb(const deos_message_t *req,
                                             uint8_t *out_buf,
                                             uint8_t *out_len,
                                             void *user_data) {
    ARG_UNUSED(req);
    const auto *self = static_cast<const ModeManager *>(user_data);
    return self ? self->handle_get_mode(out_buf, out_len) : DEOS_RESULT_INTERNAL_ERROR;
}

deos_result_t ModeManager::mode_command_cb(const deos_message_t *cmd,
                                           uint8_t *out_resp_buf,
                                           uint8_t *out_resp_len,
                                           void *user_data) {
    auto *self = static_cast<ModeManager *>(user_data);
    return (self && cmd) ? self->handle_set_mode(cmd, out_resp_buf, out_resp_len)
                         : DEOS_RESULT_INTERNAL_ERROR;
}

deos_result_t ModeManager::handle_get_mode(uint8_t *out_buf, uint8_t *out_len) const {
    out_buf[0] = static_cast<uint8_t>(get_mode());
    *out_len = 1U;
    return DEOS_RESULT_SUCCESS;
}

deos_result_t ModeManager::handle_set_mode(const deos_message_t *cmd,
                                           uint8_t *out_resp_buf,
                                           uint8_t *out_resp_len) {
    if (cmd->payload_len != 1U) {
        LOG_WRN("MODE invalid payload len: %u (from %s 0x%02X)",
                cmd->payload_len, deos_node_name(cmd->source), cmd->source);
        deos_dtc_raise(DEOS_DTC_MODE_CHANGE_REJECTED, DEOS_DTC_SEVERITY_WARNING);
        return DEOS_RESULT_INVALID_PARAMETER;
    }

    const auto req_mode = static_cast<deos_mode_t>(cmd->payload[0]);
    if (!is_valid_mode(req_mode)) {
        LOG_WRN("MODE out-of-range value 0x%02X (from %s 0x%02X)",
                static_cast<unsigned int>(cmd->payload[0]),
                deos_node_name(cmd->source), cmd->source);
        deos_dtc_raise(DEOS_DTC_MODE_CHANGE_REJECTED, DEOS_DTC_SEVERITY_WARNING);
        return DEOS_RESULT_OUT_OF_RANGE;
    }

    /* Defense-in-depth: OPERATOR may set any mode; AUTONOMY (Pi) may enter SERVICE or exit SERVICE -> MANUAL */
    const AccessPolicy::Role role = AccessPolicy::role_of(cmd->source);
    const bool autonomy_service_allowed =
        (role == AccessPolicy::Role::AUTONOMY &&
         (req_mode == DEOS_MODE_SERVICE ||
          (req_mode == DEOS_MODE_MANUAL && get_mode() == DEOS_MODE_SERVICE)));
    if (role != AccessPolicy::Role::OPERATOR && !autonomy_service_allowed) {
        LOG_WRN("MODE(%s) command from unauthorized source %s (0x%02X) rejected",
                mode_name(req_mode), deos_node_name(cmd->source), cmd->source);
        deos_dtc_raise(DEOS_DTC_MODE_CHANGE_REJECTED, DEOS_DTC_SEVERITY_WARNING);
        return DEOS_RESULT_NOT_ALLOWED;
    }

    const int rc = set_mode(req_mode, cmd->source);
    if (rc != 0) {
        return DEOS_RESULT_NOT_ALLOWED;
    }

    out_resp_buf[0] = static_cast<uint8_t>(get_mode());
    *out_resp_len = 1U;
    return DEOS_RESULT_SUCCESS;
}
