#include "ModeManager.hpp"
#include "../network/AccessPolicy.hpp"

#include <deos/deos_fault.h>
#include <deos/deos_frame.h>
#include <deos/deos_state.h>
#include <errno.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(main_node_app);

bool ModeManager::is_valid_mode(deos_mode_t mode) {
    switch (mode) {
    case DEOS_MODE_NORMAL:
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
    case DEOS_MODE_NORMAL:     return "NORMAL";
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
        LOG_WRN("SET_MODE(%s) from %s (0x%02X) rejected in state %s (must be STANDBY/SAFE/FAULT)",
                mode_name(new_mode), deos_node_name(requester), requester,
                deos_state_name(cur_state));
        deos_fault_raise(DEOS_FAULT_MODE_CHANGE_REJECTED, DEOS_FAULT_SEVERITY_WARNING);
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
    int rc = deos_register_handler(DEOS_CLASS_REQUEST, DEOS_SERVICE_SYSTEM,
                                   DEOS_CMD_SYSTEM_GET_MODE, get_mode_rx_cb, this);
    if (rc != 0) {
        LOG_ERR("Failed to register GET_MODE handler: %d", rc);
        return rc;
    }

    rc = deos_register_handler(DEOS_CLASS_COMMAND, DEOS_SERVICE_SYSTEM,
                               DEOS_CMD_SYSTEM_SET_MODE, set_mode_rx_cb, this);
    if (rc != 0) {
        LOG_ERR("Failed to register SET_MODE (COMMAND) handler: %d", rc);
        return rc;
    }

    rc = deos_register_handler(DEOS_CLASS_REQUEST, DEOS_SERVICE_SYSTEM,
                               DEOS_CMD_SYSTEM_SET_MODE, set_mode_rx_cb, this);
    if (rc != 0) {
        LOG_ERR("Failed to register SET_MODE (REQUEST) handler: %d", rc);
        return rc;
    }

    LOG_INF("ModeManager initialized (default mode=%s)", mode_name(get_mode()));
    return 0;
}

int ModeManager::get_mode_rx_cb(const deos_message_t *msg, void *user_data) {
    auto *self = static_cast<const ModeManager *>(user_data);
    return (self && msg) ? self->handle_get_mode(msg) : -EINVAL;
}

int ModeManager::set_mode_rx_cb(const deos_message_t *msg, void *user_data) {
    auto *self = static_cast<ModeManager *>(user_data);
    return (self && msg) ? self->handle_set_mode(msg) : -EINVAL;
}

int ModeManager::handle_get_mode(const deos_message_t *msg) const {
    if (msg->destination == DEOS_NODE_GLOBAL_BROADCAST ||
        msg->destination == DEOS_NODE_CAN_BROADCAST) {
        return 0;
    }

    const uint8_t mode_byte = static_cast<uint8_t>(get_mode());
    return deos_send_response(msg, DEOS_RESULT_SUCCESS, &mode_byte, sizeof(mode_byte));
}

int ModeManager::handle_set_mode(const deos_message_t *msg) {
    const bool is_broadcast = (msg->destination == DEOS_NODE_GLOBAL_BROADCAST ||
                               msg->destination == DEOS_NODE_CAN_BROADCAST);

    /* Defense-in-depth: only OPERATOR nodes may mutate the vehicle operating mode */
    if (AccessPolicy::role_of(msg->source) != AccessPolicy::Role::OPERATOR) {
        LOG_WRN("SET_MODE from unauthorized source %s (0x%02X) rejected",
                deos_node_name(msg->source), msg->source);
        deos_fault_raise(DEOS_FAULT_MODE_CHANGE_REJECTED, DEOS_FAULT_SEVERITY_WARNING);
        if (!is_broadcast) {
            deos_send_response(msg, DEOS_RESULT_NOT_ALLOWED, nullptr, 0U);
        }
        return -EACCES;
    }

    if (msg->payload_len != 1U) {
        LOG_WRN("SET_MODE invalid payload len: %u (from %s 0x%02X)",
                msg->payload_len, deos_node_name(msg->source), msg->source);
        deos_fault_raise(DEOS_FAULT_MODE_CHANGE_REJECTED, DEOS_FAULT_SEVERITY_WARNING);
        if (!is_broadcast) {
            deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, nullptr, 0U);
        }
        return -EINVAL;
    }

    const auto req_mode = static_cast<deos_mode_t>(msg->payload[0]);
    if (!is_valid_mode(req_mode)) {
        LOG_WRN("SET_MODE out-of-range value 0x%02X (from %s 0x%02X)",
                static_cast<unsigned int>(msg->payload[0]),
                deos_node_name(msg->source), msg->source);
        deos_fault_raise(DEOS_FAULT_MODE_CHANGE_REJECTED, DEOS_FAULT_SEVERITY_WARNING);
        if (!is_broadcast) {
            deos_send_response(msg, DEOS_RESULT_OUT_OF_RANGE, nullptr, 0U);
        }
        return -EINVAL;
    }

    const int rc = set_mode(req_mode, msg->source);
    if (!is_broadcast) {
        if (rc == 0) {
            const uint8_t cur_byte = static_cast<uint8_t>(get_mode());
            deos_send_response(msg, DEOS_RESULT_SUCCESS, &cur_byte, sizeof(cur_byte));
        } else {
            deos_send_response(msg, DEOS_RESULT_NOT_ALLOWED, nullptr, 0U);
        }
    }
    return rc;
}
