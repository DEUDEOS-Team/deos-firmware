#pragma once

#include <deos/deos.h>
#include <zephyr/kernel.h>
#include <stddef.h>
#include <stdint.h>

class MainApp;

class NetworkMonitor {
public:
    enum class LinkState : uint8_t {
        DISCOVERING = 0, /* Not subscribed yet; polled via GET_STATE in STANDBY */
        SUBSCRIBING,     /* SUBSCRIBE(HEARTBEAT) sent; awaiting RESPONSE ACK */
        ONLINE,          /* Subscription ACK confirmed; monitored by heartbeat watchdog */
        RECOVERING,      /* Heartbeat missed (>2500 ms); 1000 ms self-recovery window */
    };

    struct NodeStatus {
        deos_node_id_t node_id;
        LinkState link_state;
        deos_state_t reported_state;
        int64_t last_heartbeat_ms;
    };

    NetworkMonitor();

    /**
     * @brief Bind to MainApp and register DEOS network/response handlers.
     * Must be called after deos_init() and before deos_start().
     */
    void init(MainApp &app);

    /**
     * @brief Send initial boot-time GET_STATE discovery probes while in INIT.
     * Unresponsive nodes remain in DISCOVERING and are retried periodically in STANDBY.
     */
    void begin_boot_discovery();

    /**
     * @brief Periodic 10 ms supervisor tick called from MainApp::run().
     * Handles STANDBY discovery polling (500 ms/node), subscribe ACK timeouts,
     * heartbeat watchdog detection, and 1000 ms self-recovery / CRITICAL fault escalation.
     */
    void tick();

    /**
     * @brief Arming gate predicate for STANDBY -> READY transitions.
     * Returns true only when every critical node is ONLINE (subscription ACKed),
     * has a fresh heartbeat, and reports DEOS_STATE_STANDBY.
     */
    bool are_all_critical_nodes_ready() const;

    /**
     * @brief Copy a thread-safe snapshot of a critical node's status.
     */
    bool get_node_status(deos_node_id_t node_id, NodeStatus &out) const;

    static constexpr size_t kCriticalNodeCount = 5U;

private:
    struct CriticalNodeEntry {
        deos_node_id_t node_id;
        LinkState link;
        deos_state_t reported_state;
        int64_t last_heartbeat_ms;
        int64_t last_probe_ms;
        int64_t last_subscribe_req_ms;
        int64_t recovery_started_ms;
    };

    static constexpr uint16_t kHeartbeatIntervalMs    = 1000U;
    static constexpr int64_t  kDiscoveryPollMs        = 500;
    static constexpr int64_t  kSubscribeAckTimeoutMs  = 500;
    static constexpr int64_t  kSubscribeMinRetryMs    = 200;
    static constexpr int64_t  kWatchdogTimeoutMs      = 2500;
    static constexpr int64_t  kRecoveryWindowMs       = 1000;
    static constexpr int64_t  kRecoveryProbeIntervalMs = 250;

    static int heartbeat_rx_cb(const deos_message_t *msg, void *user_data);
    static int get_state_resp_rx_cb(const deos_message_t *msg, void *user_data);
    static int subscribe_resp_rx_cb(const deos_message_t *msg, void *user_data);

    void on_heartbeat(const deos_message_t *msg);
    void on_get_state_response(const deos_message_t *msg);
    void on_subscribe_response(const deos_message_t *msg);

    CriticalNodeEntry *find_node_locked(deos_node_id_t node_id);
    const CriticalNodeEntry *find_node_locked(deos_node_id_t node_id) const;

    static deos_state_t next_state_step(deos_state_t node_state, deos_state_t target_state);
    static const char *link_state_name(LinkState state);

    static void send_get_state(deos_node_id_t node_id);
    static void send_heartbeat_subscribe(deos_node_id_t node_id);
    static void send_state_enforcement(deos_node_id_t node_id, deos_state_t target_state);

    MainApp *app_ = nullptr;
    mutable struct k_mutex lock_;
    CriticalNodeEntry nodes_[kCriticalNodeCount];
};
