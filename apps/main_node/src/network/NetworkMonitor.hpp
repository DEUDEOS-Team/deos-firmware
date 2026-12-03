#pragma once

#include "MonitoredNode.hpp"

#include <deos/deos.h>
#include <zephyr/kernel.h>
#include <stddef.h>
#include <stdint.h>

/**
 * @brief Coordinates DEOS critical-node discovery, subscription ACKs,
 *        arming readiness, and 2-stage self-recovery watchdog.
 *
 * Completely decoupled from MainApp: reads/escalates global state directly
 * via deos_state and delegates per-node invariants to MonitoredNode.
 */
class NetworkMonitor {
public:
    using LinkState = MonitoredNode::LinkState;
    using NodeStatus = MonitoredNode::Snapshot;

    static constexpr size_t kCriticalNodeCount = 5U;

    NetworkMonitor();

    /**
     * @brief Initialize critical-node table and register DEOS RX handlers.
     * Must be called after deos_init() and before deos_start().
     */
    void init();

    /**
     * @brief Send initial boot-time GET_STATE discovery probes while in INIT.
     */
    void begin_boot_discovery();

    /**
     * @brief Periodic supervisor tick (called from main loop).
     */
    void tick();

    /**
     * @brief Arming gate predicate for STANDBY -> READY transitions.
     */
    bool are_all_critical_nodes_ready() const;

    /**
     * @brief Thread-safe snapshot lookup for a tracked critical node.
     */
    bool get_node_status(deos_node_id_t node_id, NodeStatus &out) const;

private:
    static int heartbeat_rx_cb(const deos_message_t *msg, void *user_data);
    static int get_state_resp_rx_cb(const deos_message_t *msg, void *user_data);
    static int subscribe_resp_rx_cb(const deos_message_t *msg, void *user_data);

    void on_heartbeat(const deos_message_t *msg);
    void on_get_state_response(const deos_message_t *msg);
    void on_subscribe_response(const deos_message_t *msg);

    MonitoredNode *find_node_locked(deos_node_id_t node_id);
    const MonitoredNode *find_node_locked(deos_node_id_t node_id) const;

    static void execute_event_decision(deos_node_id_t node_id,
                                       deos_state_t global_state,
                                       const MonitoredNode::EventDecision &decision,
                                       deos_result_t sub_result = DEOS_RESULT_SUCCESS);
    static void send_get_state(deos_node_id_t node_id);
    static void send_heartbeat_subscribe(deos_node_id_t node_id);
    static void send_state_enforcement(deos_node_id_t node_id, deos_state_t target_state);

    mutable struct k_mutex lock_;
    MonitoredNode nodes_[kCriticalNodeCount];
};
