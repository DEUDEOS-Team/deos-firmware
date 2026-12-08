#pragma once

#include "IEstopStatus.hpp"
#include "../AppConfig.hpp"
#include "../io/EstopSwitch.hpp"

#include <deos/deos.h>
#include <stdint.h>

class NodeSupervisor;

/**
 * @brief Unified local + remote physical E-STOP coordinator (SRP / DIP).
 *
 * Encapsulates whether MAIN_STM32 hosts a local physical E-STOP button
 * (AppConfig::kMainHasLocalEstop) and/or delegates E-STOP ownership to one or
 * more supervised CAN-FD ECUs (AppConfig::kEstopOwnerNodes).
 */
class EstopCoordinator : public IEstopStatus {
public:
    EstopCoordinator() = default;

    EstopCoordinator(const EstopCoordinator&) = delete;
    EstopCoordinator& operator=(const EstopCoordinator&) = delete;

    /**
     * @brief Initialize local physical E-STOP GPIO if MAIN_STM32 is an E-STOP owner.
     */
    int init_hardware();

    /**
     * @brief Bind NodeSupervisor for remote E-STOP status and authorize remote
     *        E-STOP owners in deos_state (call after deos_init()).
     */
    void configure_policy(const NodeSupervisor &supervisor);

    /**
     * @brief IEstopStatus: true if local E-STOP is active/faulted OR any remote
     *        E-STOP owner ECU is currently reporting DEOS_STATE_SAFE.
     */
    bool is_estop_active() const override;

    /**
     * @brief True when local physical E-STOP hardware is triggered or uninitialized.
     */
    bool is_local_estop_blocking() const;

    /**
     * @brief State transition interlock check for MainApp::validate_state_transition().
     *
     * Always permits SAFE/FAULT. Blocks non-emergency transitions on local E-STOP,
     * and blocks arming/calibration on remote E-STOP while permitting operator
     * SAFE -> STANDBY broadcast propagation to avoid remote recovery deadlocks.
     */
    bool allows_state_transition(deos_state_t current_state,
                                 deos_state_t requested_state) const;

    /**
     * @brief Evaluate local E-STOP state at boot; returns true if SAFE was triggered.
     */
    bool handle_boot_state();

    /**
     * @brief Monitor local physical E-STOP rising/falling edges from the main loop.
     */
    void poll_local_edges();

    /**
     * @brief Wait up to timeout_ms, waking immediately on local E-STOP EXTI edges when enabled.
     */
    void wait_for_next_cycle(uint32_t timeout_ms);

    /**
     * @brief Defense-in-depth: when a remote E-STOP owner transitions MAIN_STM32
     *        into SAFE via GLOBAL_BROADCAST, emit one CAN_BROADCAST SET_STATE(SAFE)
     *        as MAIN_STM32 so all CAN ECUs enter SAFE even without local SAFE allowlists.
     */
    void reassert_remote_safe_on_can(deos_state_t old_state,
                                     deos_state_t new_state,
                                     deos_node_id_t requester,
                                     bool from_global_broadcast) const;

private:
    EstopSwitch local_switch_{};
    const NodeSupervisor *supervisor_ = nullptr;
    bool last_local_triggered_ = false;
};
