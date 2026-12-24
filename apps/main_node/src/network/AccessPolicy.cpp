#include "AccessPolicy.hpp"
#include "../AppConfig.hpp"

#include <deos/deos_dtc.h>
#include <deos/deos_frame.h>
#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>

LOG_MODULE_DECLARE(main_node_app);

namespace {

constexpr uint32_t kManualAutonomyCmdWarnRateMs = 1000U;
atomic_t g_last_manual_autonomy_warn_ms = ATOMIC_INIT(0);

bool should_log_manual_autonomy_warning(uint32_t now_ms) {
    atomic_val_t prev = atomic_get(&g_last_manual_autonomy_warn_ms);
    if (prev != 0 && (now_ms - static_cast<uint32_t>(prev)) < kManualAutonomyCmdWarnRateMs) {
        return false;
    }
    const atomic_val_t next = (now_ms == 0U) ? 1 : static_cast<atomic_val_t>(now_ms);
    return atomic_cas(&g_last_manual_autonomy_warn_ms, prev, next);
}

} // namespace

const IVehicleModeProvider *AccessPolicy::s_mode_provider_ = nullptr;

void AccessPolicy::set_mode_provider(const IVehicleModeProvider *provider) {
    s_mode_provider_ = provider;
}

deos_mode_t AccessPolicy::current_mode() {
    return s_mode_provider_ ? s_mode_provider_->get_mode() : AppConfig::kDefaultVehicleMode;
}

AccessPolicy::Role AccessPolicy::role_of(deos_node_id_t node_id) {
    switch (node_id) {
    case DEOS_NODE_GROUND_CONTROL:
    case DEOS_NODE_DIAG_TOOL:
        return Role::OPERATOR;

    case DEOS_NODE_ROS_BRIDGE:
        return Role::AUTONOMY;

    case DEOS_NODE_TRACTION:
    case DEOS_NODE_STEERING:
    case DEOS_NODE_BRAKE:
    case DEOS_NODE_BMS_MAIN:
    case DEOS_NODE_BMS_AUX:
    case DEOS_NODE_BMS_GATEWAY:
        return Role::VEHICLE_ECU;

    default:
        return Role::NONE;
    }
}

const char *AccessPolicy::role_name(Role role) {
    switch (role) {
    case Role::OPERATOR:    return "OPERATOR";
    case Role::AUTONOMY:    return "AUTONOMY";
    case Role::VEHICLE_ECU: return "VEHICLE_ECU";
    default:                return "NONE";
    }
}

bool AccessPolicy::is_source_allowed_on_transport(deos_node_id_t source_node,
                                                  deos_transport_t incoming_transport) {
    /* Invalid and broadcast IDs may never be used as a packet source */
    if (source_node == DEOS_NODE_INVALID ||
        source_node == DEOS_NODE_CAN_BROADCAST ||
        source_node == DEOS_NODE_GLOBAL_BROADCAST) {
        return false;
    }

    /* Physical User USB CDC diagnostic port: full source exception for bench/vehicle testing */
    if (incoming_transport == DEOS_TRANSPORT_USB_CDC) {
        return true;
    }

    /* Local/hosted nodes may never arrive from non-diagnostic external wires */
    if (source_node == DEOS_NODE_MAIN_STM32 || source_node == DEOS_NODE_IMU) {
        return false;
    }

    switch (incoming_transport) {
    case DEOS_TRANSPORT_ETH_ROS_BRIDGE:
        return (source_node == DEOS_NODE_ROS_BRIDGE);

    case DEOS_TRANSPORT_UART_LORA:
        return (source_node == DEOS_NODE_GROUND_CONTROL);

    case DEOS_TRANSPORT_CAN_FD:
        return (role_of(source_node) == Role::VEHICLE_ECU ||
                source_node == DEOS_NODE_DIAG_TOOL);

    default:
        return false;
    }
}

bool AccessPolicy::is_emergency_fault_state_cmd(const deos_message_t &msg) {
    return (msg.service == DEOS_SERVICE_SYSTEM &&
            msg.command == DEOS_CMD_SYSTEM_STATE &&
            msg.message_class == DEOS_CLASS_COMMAND &&
            msg.payload_len == 1U &&
            static_cast<deos_state_t>(msg.payload[0]) == DEOS_STATE_FAULT);
}

bool AccessPolicy::is_safe_state_cmd(const deos_message_t &msg) {
    return (msg.service == DEOS_SERVICE_SYSTEM &&
            msg.command == DEOS_CMD_SYSTEM_STATE &&
            msg.message_class == DEOS_CLASS_COMMAND &&
            msg.payload_len == 1U &&
            static_cast<deos_state_t>(msg.payload[0]) == DEOS_STATE_SAFE);
}

bool AccessPolicy::is_calibration_write_cmd(uint8_t command) {
    return (command == DEOS_CMD_CAL_START ||
            command == DEOS_CMD_CAL_ABORT ||
            command == DEOS_CMD_CAL_SAVE_RESULT ||
            command == DEOS_CMD_CAL_CLEAR_RESULT);
}

bool AccessPolicy::is_message_authorized(const deos_message_t &msg) {
    const Role role = role_of(msg.source);
    if (role == Role::NONE) {
        return false;
    }

    /* Fail-safe exception: any authenticated node may force FAULT */
    if (is_emergency_fault_state_cmd(msg)) {
        return true;
    }

    /*
     * SAFE state: strictly OPERATOR or a configured physical E-STOP owner node.
     * Autonomy (ROS_BRIDGE) and non-E-STOP ECUs may only escalate to FAULT.
     */
    if (is_safe_state_cmd(msg)) {
        return (role == Role::OPERATOR || AppConfig::is_estop_owner_node(msg.source));
    }

    /* Passive telemetry, responses, and async events are allowed for all valid roles */
    if (msg.message_class == DEOS_CLASS_RESPONSE ||
        msg.message_class == DEOS_CLASS_STATUS ||
        msg.message_class == DEOS_CLASS_EVENT) {
        return true;
    }

    /* Service-specific management ACL (v2.0 Pattern A: class distinguishes read vs write) */
    switch (msg.service) {
    case DEOS_SERVICE_SYSTEM:
        if (msg.message_class == DEOS_CLASS_COMMAND) {
            if (msg.command == DEOS_CMD_SYSTEM_STATE) {
                /* Normal state changes: operator & autonomy only (fine-grained rules in MainApp) */
                return (role == Role::OPERATOR || role == Role::AUTONOMY);
            }
            if (msg.command == DEOS_CMD_SYSTEM_MODE) {
                if (role == Role::OPERATOR) {
                    return true;
                }
                if (role == Role::AUTONOMY && msg.payload_len == 1U) {
                    const auto req_mode = static_cast<deos_mode_t>(msg.payload[0]);
                    return (req_mode == DEOS_MODE_SERVICE ||
                            (req_mode == DEOS_MODE_MANUAL && current_mode() == DEOS_MODE_SERVICE));
                }
                return false;
            }
        }
        return true;

    case DEOS_SERVICE_DIAGNOSTIC:
        if (msg.message_class == DEOS_CLASS_COMMAND &&
            msg.command == DEOS_CMD_DIAG_CLEAR_DTCS) {
            /* Autonomy PC and ECUs must never clear latched vehicle faults */
            return (role == Role::OPERATOR);
        }
        return true;

    case DEOS_SERVICE_CALIBRATION:
        if (msg.message_class == DEOS_CLASS_COMMAND &&
            is_calibration_write_cmd(msg.command)) {
            /* Calibration actions are strictly operator-controlled */
            return (role == Role::OPERATOR);
        }
        return true;

    case DEOS_SERVICE_PARAMETERS:
        /* Parameter reads are open to valid roles; WRITE/SAVE/RESTORE_DEFAULTS are operator-only */
        return (msg.message_class == DEOS_CLASS_REQUEST || role == Role::OPERATOR);

    case DEOS_SERVICE_OTA:
        /* Status queries are open to operator & autonomy (Pi) */
        if (msg.message_class == DEOS_CLASS_REQUEST) {
            return (role == Role::OPERATOR || role == Role::AUTONOMY);
        }
        if (msg.message_class == DEOS_CLASS_COMMAND) {
            if (role != Role::OPERATOR && role != Role::AUTONOMY) {
                return false;
            }
            const deos_state_t st = deos_state_get();
            const bool disarmed = (st == DEOS_STATE_STANDBY ||
                                   st == DEOS_STATE_SAFE ||
                                   st == DEOS_STATE_FAULT);
            if (!disarmed) {
                return false;
            }
            /* Post-reboot confirm works in any mode while disarmed (e.g. cold boot into MANUAL) */
            if (msg.command == DEOS_CMD_OTA_CONFIRM) {
                return true;
            }
            /* All flashing commands require DEOS_MODE_SERVICE */
            return (current_mode() == DEOS_MODE_SERVICE);
        }
        return false;

    case DEOS_SERVICE_MOTION:
    case DEOS_SERVICE_TRACTION:
    case DEOS_SERVICE_STEERING:
    case DEOS_SERVICE_BRAKE:
    case DEOS_SERVICE_BMS:
    case DEOS_SERVICE_IMU:
    case DEOS_SERVICE_LIGHTING:
        /* Router does not block actuator, telemetry, or unified motion traffic */
        return true;

    default:
        return true;
    }
}

int AccessPolicy::check_ingress(const deos_message_t *msg,
                                deos_transport_t incoming_transport) {
    if (!msg) {
        return -EINVAL;
    }

    /* Layer 1: Anti-spoofing (source ID must match the physical ingress transport) */
    if (!is_source_allowed_on_transport(msg->source, incoming_transport)) {
        LOG_WRN("[ACL] Source spoofing blocked: %s (0x%02X) is not permitted on %s",
                deos_node_name(msg->source), msg->source,
                deos_transport_name(incoming_transport));
        deos_dtc_raise(DEOS_DTC_ROUTER_SOURCE_SPOOFING, DEOS_DTC_SEVERITY_WARNING);
        return -EPERM;
    }

    /* Physical User USB CDC diagnostic port: full exception to route any packet anywhere */
    if (incoming_transport == DEOS_TRANSPORT_USB_CDC) {
        return 0;
    }

    /* Layer 2: Role-based management authorization */
    if (!is_message_authorized(*msg)) {
        const Role role = role_of(msg->source);
        LOG_WRN("[ACL] Unauthorized %s command: %s (0x%02X, role=%s) -> %s (0x%02X) | Srv=%s Cmd=%s(0x%02X)",
                deos_class_name(msg->message_class),
                deos_node_name(msg->source), msg->source, role_name(role),
                deos_node_name(msg->destination), msg->destination,
                deos_service_name(msg->service),
                deos_command_name(msg->service, msg->command), msg->command);
        deos_dtc_raise(DEOS_DTC_ROUTER_ACCESS_DENIED, DEOS_DTC_SEVERITY_WARNING);
        return -EACCES;
    }

    /* Non-blocking advisory warning: ROS_BRIDGE sending COMMAND/SETPOINT while in MANUAL mode */
    if (current_mode() == DEOS_MODE_MANUAL &&
        msg->source == DEOS_NODE_ROS_BRIDGE &&
        (msg->message_class == DEOS_CLASS_COMMAND ||
         msg->message_class == DEOS_CLASS_SETPOINT) &&
        !is_emergency_fault_state_cmd(*msg)) {
        if (should_log_manual_autonomy_warning(k_uptime_get_32())) {
            LOG_WRN("[MODE] ROS_BRIDGE sent %s in MANUAL mode (forwarded): "
                    "dst=%s (0x%02X) Srv=%s Cmd=%s(0x%02X)",
                    deos_class_name(msg->message_class),
                    deos_node_name(msg->destination), msg->destination,
                    deos_service_name(msg->service),
                    deos_command_name(msg->service, msg->command), msg->command);
            deos_dtc_raise(DEOS_DTC_AUTONOMY_CMD_IN_MANUAL, DEOS_DTC_SEVERITY_WARNING);
        }
    }

    return 0;
}

