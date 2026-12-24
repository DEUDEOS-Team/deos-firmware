#pragma once

#include "AutonomyLinkMonitor.hpp"
#include "EcuSession.hpp"
#include "../system/IVehicleModeProvider.hpp"

#include <deos/deos.h>
#include <zephyr/kernel.h>
#include <stddef.h>
#include <stdint.h>

/**
 * @brief Supervises all critical vehicle ECUs on CAN-FD:
 *        - Boot & STANDBY GET_STATE discovery (500 ms/node)
 *        - Explicit SUBSCRIBE(HEARTBEAT) ACK handshake
 *        - STANDBY -> READY arming readiness gate
 *        - 2-stage self-recovery watchdog -> CRITICAL FAULT escalation
 *
 * Completely decoupled from MainApp: reads/escalates global state directly via
 * deos_state and delegates per-ECU lifecycle invariants to EcuSession.
 */
class NodeSupervisor {
public:
    using LinkState = EcuSession::LinkState;
    using NodeStatus = EcuSession::Snapshot;

    static constexpr size_t kCriticalNodeCount = AppConfig::kCriticalEcuCount;

    NodeSupervisor();
    NodeSupervisor(const NodeSupervisor&) = delete;
    NodeSupervisor& operator=(const NodeSupervisor&) = delete;

    /**
     * @brief Initialize critical ECU sessions, bind mode provider for autonomy
     *        liveness supervision, and register DEOS RX handlers.
     * Must be called after deos_init() and before deos_start().
     */
    void init(const IVehicleModeProvider &mode_provider);

    /**
     * @brief Send initial boot-time GET_STATE discovery probes while in INIT.
     */
    void begin_boot_discovery();

    /**
     * @brief Record a verified (wire-valid, anti-spoofed) liveness timestamp
     *        for DEOS_NODE_ROS_BRIDGE without inspecting message contents.
     */
    void record_autonomy_liveness(int64_t now_ms);

    /**
     * @brief Periodic supervisor tick (called from main loop).
     */
    void tick();

    /**
     * @brief Arming gate predicate for STANDBY -> READY transitions (CAN ECUs).
     */
    bool are_all_critical_nodes_ready() const;

    /**
     * @brief True when DEOS_NODE_ROS_BRIDGE has recent verified traffic or
     *        heartbeat within the ready/arming liveness window.
     */
    bool is_autonomy_link_alive() const;

    /**
     * @brief True when any configured remote physical E-STOP owner ECU reports DEOS_STATE_SAFE.
     */
    bool is_remote_estop_active() const;

    /**
     * @brief Thread-safe status snapshot for a supervised critical ECU.
     */
    bool get_node_status(deos_node_id_t node_id, NodeStatus &out) const;

private:
    static int heartbeat_rx_cb(const deos_message_t *msg, void *user_data);
    static int get_state_resp_rx_cb(const deos_message_t *msg, void *user_data);
    static int subscribe_resp_rx_cb(const deos_message_t *msg, void *user_data);

    void on_heartbeat(const deos_message_t *msg);
    void on_get_state_response(const deos_message_t *msg);
    void on_subscribe_response(const deos_message_t *msg);

    EcuSession *find_session_locked(deos_node_id_t node_id);
    const EcuSession *find_session_locked(deos_node_id_t node_id) const;

    static void execute_event_decision(deos_node_id_t node_id,
                                       deos_state_t global_state,
                                       const EcuSession::EventDecision &decision,
                                       deos_result_t sub_result = DEOS_RESULT_SUCCESS);
    static void send_get_state(deos_node_id_t node_id);
    static void send_heartbeat_subscribe(deos_node_id_t node_id, uint16_t interval_ms);
    static void send_state_enforcement(deos_node_id_t node_id, deos_state_t target_state);

    mutable struct k_mutex lock_;
    const IVehicleModeProvider *mode_provider_ = nullptr;
    EcuSession sessions_[kCriticalNodeCount];
    AutonomyLinkMonitor autonomy_monitor_;
};
