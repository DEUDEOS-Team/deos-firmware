#pragma once

#include "../system/IVehicleModeProvider.hpp"
#include <deos/deos.h>
#include <stdint.h>

/**
 * @brief Main Node router ingress security and authorization policy.
 *
 * Pure domain policy class (no mutexes, no threads, no transport coupling)
 * invoked via deos_router_set_ingress_filter() before local dispatch or
 * forwarding to other transports. Enforces two independent defense layers:
 *   1. Source-to-transport binding (anti-spoofing / Reverse Path Filtering)
 *   2. Role- and mode-based command authorization (RBAC / ACL with FAULT
 *      fail-safe, operator / configured physical E-STOP owner SAFE authority,
 *      and ICD vehicle operating mode gating via IVehicleModeProvider)
 */
class AccessPolicy {
public:
    enum class Role : uint8_t {
        NONE = 0,
        OPERATOR,    /* GROUND_CONTROL (LoRa), TEXTUAL / DIAG_TOOL (Ethernet) */
        AUTONOMY,    /* ROS_BRIDGE (Raspberry Pi) */
        VEHICLE_ECU, /* On-vehicle CAN-FD ECUs (TRACTION, STEERING, BRAKE, BMS_*) */
    };

    /**
     * @brief Bind the read-only vehicle operating mode provider (DIP).
     * Must be set during boot before transports start routing traffic.
     */
    static void set_mode_provider(const IVehicleModeProvider *provider);

    /**
     * @brief Router ingress filter entry point (matches deos_router_filter_fn_t).
     *
     * @return 0 if permitted, -EPERM on source spoofing / transport mismatch,
     *         -EACCES on unauthorized role/command, -EINVAL on null message.
     */
    static int check_ingress(const deos_message_t *msg,
                             deos_transport_t incoming_transport);

    /**
     * @brief Map a DEOS node ID to its security role on this vehicle.
     */
    static Role role_of(deos_node_id_t node_id);

    /**
     * @brief Layer 1: Verify that source_node is physically allowed on incoming_transport.
     */
    static bool is_source_allowed_on_transport(deos_node_id_t source_node,
                                               deos_transport_t incoming_transport);

    /**
     * @brief Layer 2: Verify that msg->source's role is authorized for this service/command.
     */
    static bool is_message_authorized(const deos_message_t &msg);

private:
    static deos_mode_t current_mode();
    static bool is_emergency_fault_state_cmd(const deos_message_t &msg);
    static bool is_safe_state_cmd(const deos_message_t &msg);
    static bool is_parameter_write_cmd(uint8_t command);
    static bool is_calibration_write_cmd(uint8_t command);
    static const char *role_name(Role role);

    static const IVehicleModeProvider *s_mode_provider_;
};

