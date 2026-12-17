#include "EstopCoordinator.hpp"
#include "../network/NodeSupervisor.hpp"

#include <deos/deos_fault.h>
#include <deos/deos_frame.h>
#include <deos/deos_state.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(main_node_app);

int EstopCoordinator::init_hardware() {
    if constexpr (AppConfig::kMainHasLocalEstop) {
        return local_switch_.init();
    } else {
        LOG_INF("Local MAIN_STM32 physical E-STOP disabled (delegated to remote E-STOP owner ECU)");
        return 0;
    }
}

void EstopCoordinator::configure_policy(const NodeSupervisor &supervisor) {
    supervisor_ = &supervisor;

    if constexpr (AppConfig::kMainHasLocalEstop) {
        if (local_switch_.is_polling_fallback()) {
            deos_fault_raise(DEOS_FAULT_ESTOP_HARDWARE_FAULT, DEOS_FAULT_SEVERITY_WARNING);
        }
    }

    deos_node_id_t local_nodes[8];
    const int local_count = deos_get_local_nodes(local_nodes, 8);

    for (size_t i = 0U; i < AppConfig::kEstopOwnerCount; i++) {
        const deos_node_id_t owner = AppConfig::kEstopOwnerNodes[i];
        if (owner == DEOS_NODE_MAIN_STM32) {
            continue;
        }
        for (int n = 0; n < local_count; n++) {
            if (local_nodes[n] == owner) {
                continue;
            }
            const int rc = deos_state_allow_safe_source_for_node(local_nodes[n], owner);
            if (rc == 0) {
                LOG_INF("Authorized remote E-STOP owner %s (0x%02X) for SAFE on local %s (0x%02X)",
                        deos_node_name(owner), owner,
                        deos_node_name(local_nodes[n]), local_nodes[n]);
            } else {
                LOG_ERR("Failed to authorize remote E-STOP owner 0x%02X on 0x%02X: %d",
                        owner, local_nodes[n], rc);
            }
        }
    }
}

bool EstopCoordinator::is_local_estop_blocking() const {
    if constexpr (AppConfig::kMainHasLocalEstop) {
        return (!local_switch_.is_ready() || local_switch_.is_triggered());
    } else {
        return false;
    }
}

bool EstopCoordinator::is_estop_active() const {
    if (is_local_estop_blocking()) {
        return true;
    }
    return (supervisor_ != nullptr && supervisor_->is_remote_estop_active());
}

bool EstopCoordinator::allows_state_transition(deos_state_t current_state,
                                               deos_state_t requested_state) const {
    if (requested_state == DEOS_STATE_SAFE || requested_state == DEOS_STATE_FAULT) {
        return true;
    }

    /* Local physical E-STOP blocks all non-emergency transitions (including SAFE -> STANDBY) */
    if (is_local_estop_blocking()) {
        return false;
    }

    /*
     * Remote E-STOP owner reporting SAFE blocks arming and calibration.
     * Operator SAFE -> STANDBY is still forwarded so the remote E-STOP owner can
     * confirm whether its physical button has been released (if still pressed, it
     * rejects STANDBY and re-escalates MAIN_STM32 to SAFE on its next heartbeat).
     */
    if (supervisor_ != nullptr && supervisor_->is_remote_estop_active()) {
        if (current_state == DEOS_STATE_SAFE && requested_state == DEOS_STATE_STANDBY) {
            return true;
        }
        return false;
    }

    return true;
}

bool EstopCoordinator::handle_boot_state() {
    if constexpr (AppConfig::kMainHasLocalEstop) {
        last_local_triggered_ = local_switch_.is_triggered();
        if (last_local_triggered_) {
            LOG_ERR("!!! E-STOP ACTIVE AT BOOT -> SAFE !!!");
            (void)deos_state_trigger_estop();
            return true;
        }
    }
    return false;
}

void EstopCoordinator::poll_local_edges() {
    if constexpr (AppConfig::kMainHasLocalEstop) {
        const bool estop_pressed = local_switch_.is_triggered();

        if (estop_pressed && !last_local_triggered_) {
            LOG_ERR("!!! EMERGENCY STOP TRIGGERED !!!");
            (void)deos_state_trigger_estop();
        } else if (!estop_pressed && last_local_triggered_) {
            (void)deos_state_release_estop();
            LOG_INF("E-STOP Released. Remaining in latched %s awaiting operator SET_STATE(STANDBY).",
                    deos_state_name(deos_state_get()));
        }
        last_local_triggered_ = estop_pressed;
    }
}

void EstopCoordinator::wait_for_next_cycle(uint32_t timeout_ms) {
    if constexpr (AppConfig::kMainHasLocalEstop) {
        local_switch_.wait_for_edge(timeout_ms);
    } else {
        k_sleep(K_MSEC(timeout_ms));
    }
}

void EstopCoordinator::reassert_remote_safe_on_can(deos_state_t old_state,
                                                   deos_state_t new_state,
                                                   deos_node_id_t requester,
                                                   bool from_global_broadcast) const {
    if (old_state == DEOS_STATE_SAFE ||
        new_state != DEOS_STATE_SAFE ||
        !from_global_broadcast ||
        requester == DEOS_NODE_MAIN_STM32 ||
        !AppConfig::is_estop_owner_node(requester)) {
        return;
    }

    const uint8_t state_byte = static_cast<uint8_t>(DEOS_STATE_SAFE);
    const int ret = deos_send(DEOS_NODE_CAN_BROADCAST, DEOS_PRIO_EMERGENCY,
                              DEOS_CLASS_COMMAND, DEOS_SERVICE_SYSTEM,
                              DEOS_CMD_SYSTEM_SET_STATE, &state_byte, sizeof(state_byte));
    if (ret != 0) {
        LOG_ERR("Failed to re-assert remote E-STOP SAFE on CAN_BROADCAST: %d", ret);
        deos_fault_raise(DEOS_FAULT_ROUTER_EMERGENCY_TX_FAILED, DEOS_FAULT_SEVERITY_ERROR);
    } else {
        LOG_INF("Re-asserted remote E-STOP SAFE (from %s) on CAN_BROADCAST as MAIN_STM32",
                deos_node_name(requester));
    }
}
