#include "MainApp.hpp"
#include "AppConfig.hpp"
#include "network/AccessPolicy.hpp"

#include <deos/deos_cal.h>
#include <deos/deos_fault.h>
#include <deos/deos_state.h>
#include <deos/deos_storage.h>
#include <errno.h>
#include <vehicle/safety_config.h>
#include <vehicle/topology.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(main_node_app, LOG_LEVEL_INF);

MainApp& MainApp::getInstance() {
    static MainApp instance;
    return instance;
}

int MainApp::state_validate_cb(deos_state_t current_state,
                               deos_state_t requested_state,
                               deos_node_id_t requester,
                               void *ctx) {
    auto *app = static_cast<const MainApp *>(ctx);
    if (!app) {
        return -EINVAL;
    }
    return app->validate_state_transition(current_state, requested_state, requester);
}

void MainApp::state_change_cb(deos_state_t old_state,
                              deos_state_t new_state,
                              deos_node_id_t requester,
                              void *ctx) {
    auto *app = static_cast<MainApp *>(ctx);
    if (!app) {
        return;
    }
    app->on_state_changed(old_state, new_state, requester);
}

void MainApp::autonomy_liveness_cb(int64_t now_ms, void *ctx) {
    auto *sup = static_cast<NodeSupervisor *>(ctx);
    if (sup) {
        sup->record_autonomy_liveness(now_ms);
    }
}

int MainApp::validate_state_transition(deos_state_t current_state,
                                       deos_state_t requested_state,
                                       deos_node_id_t requester) const {
    /*
     * Mode- and role-enforced state transition rules for ROS_BRIDGE:
     *   - Outside DEOS_MODE_AUTONOMOUS, ROS_BRIDGE may only escalate to FAULT.
     *   - Even in DEOS_MODE_AUTONOMOUS, arming (STANDBY -> READY) and clearing
     *     latched SAFE/FAULT strictly require operator action.
     */
    if (requester == DEOS_NODE_ROS_BRIDGE) {
        if (requested_state != DEOS_STATE_FAULT && !mode_manager_.is_autonomous_mode()) {
            LOG_WRN("ROS_BRIDGE %s -> %s rejected in mode %s (AUTONOMOUS mode required)",
                    deos_state_name(current_state), deos_state_name(requested_state),
                    ModeManager::mode_name(mode_manager_.get_mode()));
            deos_fault_raise(DEOS_FAULT_STATE_TRANSITION_REJECTED, DEOS_FAULT_SEVERITY_WARNING);
            return -EACCES;
        }
        if ((current_state == DEOS_STATE_STANDBY && requested_state == DEOS_STATE_READY) ||
            ((current_state == DEOS_STATE_SAFE || current_state == DEOS_STATE_FAULT) &&
             requested_state == DEOS_STATE_STANDBY)) {
            LOG_WRN("ROS_BRIDGE not permitted for %s -> %s (operator action required)",
                    deos_state_name(current_state), deos_state_name(requested_state));
            deos_fault_raise(DEOS_FAULT_STATE_TRANSITION_REJECTED, DEOS_FAULT_SEVERITY_WARNING);
            return -EACCES;
        }
    }

    /* Unified local + remote physical E-STOP interlock */
    if (!estop_coordinator_.allows_state_transition(current_state, requested_state)) {
        LOG_WRN("Transition %s -> %s rejected: physical E-STOP interlock is active",
                deos_state_name(current_state), deos_state_name(requested_state));
        deos_fault_raise(DEOS_FAULT_STATE_TRANSITION_REJECTED, DEOS_FAULT_SEVERITY_WARNING);
        return -EACCES;
    }

    /* Arming gate (STANDBY -> READY): vehicle hardware & critical CAN ECUs only */
    if (current_state == DEOS_STATE_STANDBY && requested_state == DEOS_STATE_READY) {
        if (mode_manager_.get_mode() == DEOS_MODE_SERVICE) {
            LOG_WRN("STANDBY -> READY rejected in SERVICE mode (switch mode before arming)");
            deos_fault_raise(DEOS_FAULT_STATE_TRANSITION_REJECTED, DEOS_FAULT_SEVERITY_WARNING);
            return -EACCES;
        }
#if defined(CONFIG_WATCHDOG)
        if (!hw_watchdog_.is_active()) {
            LOG_ERR("STANDBY -> READY rejected: hardware IWDG is not active");
            deos_fault_raise(DEOS_FAULT_STATE_TRANSITION_REJECTED, DEOS_FAULT_SEVERITY_ERROR);
            return -EACCES;
        }
#endif
        if (!node_supervisor_.are_all_critical_nodes_ready()) {
            LOG_WRN("STANDBY -> READY rejected: critical nodes not all subscribed in STANDBY");
            deos_fault_raise(DEOS_FAULT_ARMING_BLOCKED_ECU_NOT_READY, DEOS_FAULT_SEVERITY_WARNING);
            return -EACCES;
        }
    }

    /* Driving engagement gate (READY -> ACTIVE): require live ROS_BRIDGE in AUTONOMOUS mode */
    if (current_state == DEOS_STATE_READY && requested_state == DEOS_STATE_ACTIVE) {
        if (mode_manager_.is_autonomous_mode() && !node_supervisor_.is_autonomy_link_alive()) {
            LOG_WRN("READY -> ACTIVE rejected in AUTONOMOUS mode: ROS_BRIDGE link not alive");
            deos_fault_raise(DEOS_FAULT_STATE_TRANSITION_REJECTED, DEOS_FAULT_SEVERITY_WARNING);
            return -EACCES;
        }
    }

    return 0;
}

void MainApp::propagate_state_unicast(deos_state_t new_state,
                                      deos_node_id_t requester,
                                      bool skip_can_safety_nodes) const {
    const deos_priority_t prio = (new_state == DEOS_STATE_SAFE || new_state == DEOS_STATE_FAULT)
                                     ? DEOS_PRIO_EMERGENCY : DEOS_PRIO_CONTROL;
    const uint8_t state_byte = static_cast<uint8_t>(new_state);

    /* Align hosted local IMU node directly without generating dummy loopback traffic */
    if (requester != DEOS_NODE_IMU) {
        (void)deos_state_set_for_node(DEOS_NODE_IMU, new_state);
    }

    auto send_state = [&](deos_node_id_t dst) {
        if (dst == DEOS_NODE_MAIN_STM32 || dst == DEOS_NODE_IMU || dst == requester) {
            return;
        }
        const int ret = deos_send(dst, prio, DEOS_CLASS_COMMAND,
                                  DEOS_SERVICE_SYSTEM, DEOS_CMD_SYSTEM_SET_STATE,
                                  &state_byte, sizeof(state_byte));
        if (ret != 0) {
            LOG_WRN("Failed to send unicast state %s to %s (0x%02X): %d",
                    deos_state_name(new_state), deos_node_name(dst), dst, ret);
        }
    };

    if (!skip_can_safety_nodes) {
        static constexpr deos_node_id_t kSafetyNodes[] = DEOS_VEHICLE_SAFETY_NODES;
        for (deos_node_id_t dst : kSafetyNodes) {
            send_state(dst);
        }
    }

    /* Notify off-vehicle peers (ROS 2 Bridge & Ground Control) from vehicle/topology.h */
    static constexpr deos_node_id_t kExternalPeers[] = DEOS_VEHICLE_EXTERNAL_PEERS;
    for (deos_node_id_t dst : kExternalPeers) {
        send_state(dst);
    }
}

void MainApp::on_state_changed(deos_state_t old_state,
                               deos_state_t new_state,
                               deos_node_id_t requester) {
    /* Apply local safety / exterior lighting effects before any transport operation */
    lighting_controller_.update(new_state, k_uptime_get_32());
    LOG_INF("System State changed to: %s (requester=%s)",
            deos_state_name(new_state), deos_node_name(requester));

    const bool from_remote_vehicle_ecu =
        (requester != DEOS_NODE_MAIN_STM32 &&
         requester != DEOS_NODE_IMU &&
         deos_vehicle_is_safety_node(requester));

    /* Record diagnostic escalation fault on MAIN_STM32 when a remote ECU triggers FAULT */
    if (new_state == DEOS_STATE_FAULT && from_remote_vehicle_ecu) {
        deos_fault_raise(DEOS_FAULT_REMOTE_ECU_FAULT_ESCALATION, DEOS_FAULT_SEVERITY_ERROR);
    }

    /*
     * Do NOT propagate Main's own local INIT -> STANDBY boot completion, so endpoints
     * still running their own hardware self-tests in INIT are never forced into STANDBY.
     *
     * When a remote vehicle ECU directly escalated FAULT to all DEOS_VEHICLE_SAFETY_NODES
     * over CAN-FD, skip re-sending to CAN safety nodes (preventing duplicate CAN fan-out)
     * while still aligning local IMU and notifying off-vehicle peers (ROS_BRIDGE / GCS).
     */
    const bool is_local_boot_standby =
        (old_state == DEOS_STATE_INIT && new_state == DEOS_STATE_STANDBY);
    if (!is_local_boot_standby) {
        const bool skip_can_safety_nodes =
            (new_state == DEOS_STATE_FAULT && from_remote_vehicle_ecu);
        propagate_state_unicast(new_state, requester, skip_can_safety_nodes);
    }
}

bool MainApp::is_estop_triggered() const {
    return estop_coordinator_.is_estop_active();
}

bool MainApp::are_all_critical_nodes_ready() const {
    return node_supervisor_.are_all_critical_nodes_ready();
}

bool MainApp::is_autonomy_link_alive() const {
    return node_supervisor_.is_autonomy_link_alive();
}

int MainApp::init() {
    int ret = lighting_controller_.init();
    if (ret != 0) return ret;

    ret = estop_coordinator_.init_hardware();
    if (ret != 0) return ret;

    ret = hw_watchdog_.init();
    if (ret != 0) return ret;

    struct deos_config config = {
        .node_id = DEOS_NODE_MAIN_STM32,
        .router_enabled = true,
        .hosted_nodes_enabled = true,
    };

    ret = deos_init(&config);
    if (ret != 0) {
        LOG_ERR("DEOS init failed: %d", ret);
        return ret;
    }

    hw_watchdog_.report_boot_reset_cause();

    /* Node identity and capability metadata (GET_NODE_INFO) */
    const uint32_t supported_services = (1U << DEOS_SERVICE_SYSTEM) |
                                        (1U << DEOS_SERVICE_CALIBRATION) |
                                        (1U << DEOS_SERVICE_DIAGNOSTIC) |
                                        (1U << DEOS_SERVICE_LIGHTING);
    deos_set_node_info(DEOS_HW_TYPE_STM32H5, 1, 0, 0, 0, supported_services);

    const int storage_rc = deos_storage_init();
    if (storage_rc != 0) {
        LOG_WRN("DEOS NVS storage init returned %d (calibration persistence degraded)", storage_rc);
        deos_fault_raise(DEOS_FAULT_LOCAL_STORAGE_ERROR, DEOS_FAULT_SEVERITY_ERROR);
    }

    /* Register subsystem handlers before starting transports or core */
    ret = mode_manager_.register_handlers();
    if (ret != 0) {
        return ret;
    }
    AccessPolicy::set_mode_provider(&mode_manager_);
    node_supervisor_.init(mode_manager_);
    lighting_controller_.register_handlers();

    /* Hosted IMU (registers DEOS_NODE_IMU before state & E-STOP policies bind all local nodes) */
    imu_sensor_.init();

    /* Centralized state machine authority & vehicle topology (SSOT from apps/common/include/vehicle/) */
    deos_vehicle_configure_all_endpoint_state_sources();
    deos_vehicle_configure_topology();
    deos_state_set_callbacks(MainApp::state_validate_cb, MainApp::state_change_cb, this);
    estop_coordinator_.configure_policy(node_supervisor_);
    calibration_manager_.init(estop_coordinator_);

    /* Phase 1: Register routing policy + all transports (CAN initialized last to avoid boot race) */
    ret = transport_manager_.init_all(MainApp::autonomy_liveness_cb, &node_supervisor_);
    if (ret != 0) {
        return ret;
    }

    return 0;
}

deos_state_t MainApp::get_state() const {
    return deos_state_get();
}

int MainApp::set_state(deos_state_t new_state) {
    return deos_state_set(new_state);
}

deos_mode_t MainApp::get_mode() const {
    return mode_manager_.get_mode();
}

void MainApp::run() {
    deos_start();

    /* Phase 2: Start Ethernet and LoRa worker threads now that core and routing are active */
    transport_manager_.start_all();

    LOG_INF("Main System Controller (Brain) loop started.");

    /* Start initial critical-node discovery while in INIT */
    node_supervisor_.begin_boot_discovery();

    if (!estop_coordinator_.handle_boot_state()) {
        set_state(DEOS_STATE_STANDBY);
    }

    /* Arm STM32 hardware IWDG right before entering supervisor loop */
    const int wdt_rc = hw_watchdog_.start();
    if (wdt_rc != 0) {
        LOG_ERR("Hardware IWDG failed to start (%d); arming blocked until resolved", wdt_rc);
        deos_fault_raise(DEOS_FAULT_WATCHDOG_INIT_FAILED, DEOS_FAULT_SEVERITY_ERROR);
    }

    while (1) {
        /* --- HARDWARE E-STOP INTERLOCK (LATCHED SAFE) --- */
        estop_coordinator_.poll_local_edges();

        /* --- CALIBRATION ENGINE TICK (O(1) lockless no-op when idle) --- */
        deos_cal_tick();

        /* --- NODE SUPERVISOR (500 ms discovery + 2-stage recovery watchdog) --- */
        node_supervisor_.tick();

        /* --- EXTERIOR LIGHTING CONTROLLER --- */
        lighting_controller_.update(get_state(), k_uptime_get_32());

        /* --- HARDWARE WATCHDOG FEED --- */
        hw_watchdog_.feed();

        /* Sleep up to kMainLoopPeriodMs, waking immediately (<1 ms) on local E-STOP EXTI edge */
        estop_coordinator_.wait_for_next_cycle(AppConfig::kMainLoopPeriodMs);
    }
}
