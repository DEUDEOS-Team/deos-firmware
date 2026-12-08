#pragma once

#include "../AppConfig.hpp"
#include <deos/deos.h>
#include <stdint.h>

/**
 * @brief Encapsulated per-ECU communication, subscription, and watchdog session.
 *
 * Pure domain state machine (no mutexes, no network I/O, no MainApp coupling).
 * All lifecycle invariants are enforced internally; NodeSupervisor executes the
 * returned EventDecision / TickAction after releasing its synchronization lock.
 */
class EcuSession {
public:
    enum class LinkState : uint8_t {
        DISCOVERING = 0, /* Not subscribed; polled via GET_STATE in STANDBY */
        SUBSCRIBING,     /* SUBSCRIBE(HEARTBEAT) sent; awaiting RESPONSE ACK */
        SUBSCRIBED,      /* SUBSCRIBE ACK confirmed; monitored by heartbeat watchdog */
        RECOVERING,      /* Heartbeat missed (>kWatchdogTimeoutMs); self-recovery window active */
    };

    struct Snapshot {
        deos_node_id_t node_id;
        LinkState link_state;
        deos_state_t reported_state;
        int64_t last_heartbeat_ms;
        bool heartbeat_fresh;
    };

    struct EventDecision {
        bool escalate_fault = false;
        bool escalate_safe = false;
        bool send_subscribe = false;
        bool subscribe_accepted = false;
        bool subscribe_rejected = false;
        bool recovered = false;
        bool waiting_in_init = false;
        bool announced_standby = false;
        uint16_t subscribe_interval_ms = 0U;
        deos_state_t enforce_state = DEOS_STATE_UNKNOWN;
        deos_state_t reported_state = DEOS_STATE_UNKNOWN;
    };

    enum class TickAction : uint8_t {
        NONE = 0,
        SEND_GET_STATE,
        START_RECOVERY_PROBE,
        RAISE_CRITICAL_TIMEOUT_FAULT,
    };

    static constexpr int64_t kDiscoveryPollMs         = AppConfig::kEcuDiscoveryPollMs;
    static constexpr int64_t kSubscribeAckTimeoutMs   = AppConfig::kEcuSubscribeAckTimeoutMs;
    static constexpr int64_t kSubscribeMinRetryMs     = AppConfig::kEcuSubscribeMinRetryMs;
    static constexpr int64_t kRecoveryProbeIntervalMs = AppConfig::kEcuRecoveryProbeIntervalMs;

    EcuSession() = default;
    explicit EcuSession(const AppConfig::EcuMonitoringProfile &profile,
                        bool is_estop_owner = false);

    void reset(const AppConfig::EcuMonitoringProfile &profile,
               bool is_estop_owner = false);
    void seed_boot_probe(int64_t now_ms, int64_t stagger_offset_ms);

    EventDecision on_get_state_response(deos_state_t reported_state,
                                        deos_state_t global_state,
                                        int64_t now_ms);

    EventDecision on_subscribe_response(deos_result_t result,
                                        deos_state_t global_state,
                                        int64_t now_ms);

    EventDecision on_heartbeat(deos_state_t reported_state,
                               deos_state_t global_state,
                               int64_t now_ms);

    TickAction tick(deos_state_t global_state, int64_t now_ms);

    bool is_ready_for_arming(int64_t now_ms) const;
    bool is_estop_owner() const { return is_estop_owner_; }
    bool is_reporting_safe() const { return reported_state_ == DEOS_STATE_SAFE; }
    Snapshot snapshot(int64_t now_ms) const;
    deos_node_id_t node_id() const { return profile_.node_id; }
    uint16_t heartbeat_interval_ms() const { return profile_.heartbeat_interval_ms; }
    int64_t watchdog_timeout_ms() const { return profile_.watchdog_timeout_ms; }
    int64_t recovery_window_ms() const { return profile_.recovery_window_ms; }

    static const char *link_state_name(LinkState state);

private:
    bool is_heartbeat_fresh(int64_t now_ms) const;
    void transition_to_subscribed(int64_t now_ms);
    void transition_to_recovering(int64_t now_ms);
    void transition_to_discovering(int64_t now_ms, bool clear_reported_state);

    static deos_state_t next_state_step(deos_state_t node_state, deos_state_t target_state);

    AppConfig::EcuMonitoringProfile profile_{
        .node_id = DEOS_NODE_INVALID,
        .heartbeat_interval_ms = 0U,
        .watchdog_timeout_ms = 0,
        .recovery_window_ms = 0,
    };
    bool is_estop_owner_ = false;
    LinkState link_ = LinkState::DISCOVERING;
    deos_state_t reported_state_ = DEOS_STATE_UNKNOWN;
    int64_t last_heartbeat_ms_ = 0;
    int64_t last_probe_ms_ = 0;
    int64_t last_subscribe_req_ms_ = 0;
    int64_t recovery_started_ms_ = 0;
};
