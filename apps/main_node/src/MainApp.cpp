#include "MainApp.hpp"
#include "AppConfig.hpp"

#include <deos/deos_cal.h>
#include <deos/deos_fault.h>
#include <deos/deos_state.h>
#include <deos/deos_storage.h>
#include <errno.h>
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
                              bool from_global_broadcast,
                              void *ctx) {
    auto *app = static_cast<MainApp *>(ctx);
    if (!app) {
        return;
    }
    app->on_state_changed(old_state, new_state, requester, from_global_broadcast);
}

void MainApp::autonomy_rx_activity_cb(const deos_message_t &msg, int64_t now_ms, void *ctx) {
    auto *sup = static_cast<NodeSupervisor *>(ctx);
    if (sup) {
        sup->notify_autonomy_activity(msg, now_ms);
    }
}

int MainApp::validate_state_transition(deos_state_t current_state,
                                       deos_state_t requested_state,
                                       deos_node_id_t requester) const {
    /* Operator-only lock: ROS_BRIDGE cannot arm STANDBY->READY or clear SAFE/FAULT */
    if (requester == DEOS_NODE_ROS_BRIDGE) {
        if ((current_state == DEOS_STATE_STANDBY && requested_state == DEOS_STATE_READY) ||
            ((current_state == DEOS_STATE_SAFE || current_state == DEOS_STATE_FAULT) &&
             requested_state == DEOS_STATE_STANDBY)) {
            LOG_WRN("ROS_BRIDGE not permitted for %s -> %s (operator action required)",
                    deos_state_name(current_state), deos_state_name(requested_state));
            return -EACCES;
        }
    }

    /* Physical E-STOP interlock: block arming, calibration, or recovery while pressed or faulted */
    if ((!estop_switch_.is_ready() || estop_switch_.is_triggered()) &&
        requested_state != DEOS_STATE_SAFE &&
        requested_state != DEOS_STATE_FAULT) {
        LOG_WRN("Transition to %s rejected: physical E-STOP is active or uninitialized",
                deos_state_name(requested_state));
        return -EACCES;
    }

    /* Arming gate: safety hardware (IWDG) and all critical ECUs must be ready */
    if (current_state == DEOS_STATE_STANDBY && requested_state == DEOS_STATE_READY) {
#if defined(CONFIG_WATCHDOG)
        if (!hw_watchdog_.is_active()) {
            LOG_ERR("STANDBY -> READY rejected: hardware IWDG is not active");
            return -EACCES;
        }
#endif
        if (!node_supervisor_.are_all_critical_nodes_ready()) {
            LOG_WRN("STANDBY -> READY rejected: critical nodes not all subscribed in STANDBY");
            return -EACCES;
        }
    }

    return 0;
}

void MainApp::on_state_changed(deos_state_t old_state,
                               deos_state_t new_state,
                               deos_node_id_t requester,
                               bool from_global_broadcast) {
    ARG_UNUSED(requester);

    /* Apply local safety / exterior lighting effects before any transport operation */
    lighting_controller_.update(new_state, k_uptime_get_32());
    LOG_INF("System State changed to: %s", deos_state_name(new_state));

    /*
     * Avoid re-broadcasting an external GLOBAL_BROADCAST (router already forwarded it).
     * Also do NOT broadcast Main's own local INIT -> STANDBY boot completion, so endpoints
     * still running their own hardware self-tests in INIT are never forced into STANDBY.
     */
    const bool is_local_boot_standby =
        (old_state == DEOS_STATE_INIT && new_state == DEOS_STATE_STANDBY);
    if (!from_global_broadcast && !is_local_boot_standby) {
        const deos_priority_t prio = (new_state == DEOS_STATE_SAFE || new_state == DEOS_STATE_FAULT)
                                         ? DEOS_PRIO_EMERGENCY : DEOS_PRIO_CONTROL;
        const uint8_t state_byte = static_cast<uint8_t>(new_state);
        const int ret = deos_send(DEOS_NODE_GLOBAL_BROADCAST, prio, DEOS_CLASS_COMMAND,
                                  DEOS_SERVICE_SYSTEM, DEOS_CMD_SYSTEM_SET_STATE,
                                  &state_byte, sizeof(state_byte));
        if (ret != 0) {
            LOG_WRN("Failed to broadcast state %s: %d", deos_state_name(new_state), ret);
        }
    }
}

bool MainApp::is_estop_triggered() const {
    return estop_switch_.is_triggered();
}

bool MainApp::are_all_critical_nodes_ready() const {
    return node_supervisor_.are_all_critical_nodes_ready();
}

int MainApp::init() {
    int ret = lighting_controller_.init();
    if (ret != 0) return ret;

    ret = estop_switch_.init();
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
                                        (1U << DEOS_SERVICE_LIGHTING);
    deos_set_node_info(DEOS_HW_TYPE_STM32H5, 1, 0, 0, 0, supported_services);

    const int storage_rc = deos_storage_init();
    if (storage_rc != 0) {
        LOG_WRN("DEOS NVS storage init returned %d (calibration persistence degraded)", storage_rc);
    }

    /* Register subsystem handlers before starting transports or core */
    node_supervisor_.init();
    lighting_controller_.register_handlers();

    /* Centralized state machine authority */
    deos_state_allow_source(DEOS_NODE_GROUND_CONTROL);
    deos_state_allow_source(DEOS_NODE_TEXTUAL);
    deos_state_allow_source(DEOS_NODE_DIAG_TOOL);
    deos_state_allow_source(DEOS_NODE_ROS_BRIDGE);
    deos_state_set_callbacks(MainApp::state_validate_cb, MainApp::state_change_cb, this);

    /* Hosted IMU and vehicle-wide calibration orchestrator */
    imu_sensor_.init();
    calibration_manager_.init(estop_switch_);

    /* Phase 1: Register routing policy + all transports (CAN initialized last to avoid boot race) */
    ret = transport_manager_.init_all(MainApp::autonomy_rx_activity_cb, &node_supervisor_);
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

void MainApp::run() {
    deos_start();

    /* Phase 2: Start Ethernet and LoRa worker threads now that core and routing are active */
    transport_manager_.start_all();

    LOG_INF("Main System Controller (Brain) loop started.");

    /* Start initial critical-node discovery while in INIT */
    node_supervisor_.begin_boot_discovery();

    bool last_estop_state = estop_switch_.is_triggered();
    if (last_estop_state) {
        LOG_ERR("!!! E-STOP ACTIVE AT BOOT -> SAFE !!!");
        deos_fault_raise(DEOS_FAULT_ESTOP_TRIGGERED, DEOS_FAULT_SEVERITY_CRITICAL);
    } else {
        set_state(DEOS_STATE_STANDBY);
    }

    /* Arm STM32 hardware IWDG right before entering supervisor loop */
    const int wdt_rc = hw_watchdog_.start();
    if (wdt_rc != 0) {
        LOG_ERR("Hardware IWDG failed to start (%d); arming blocked until resolved", wdt_rc);
        deos_fault_raise(DEOS_FAULT_INTERNAL_SOFTWARE_ERROR, DEOS_FAULT_SEVERITY_ERROR);
    }

    while (1) {
        const bool estop_pressed = estop_switch_.is_triggered();

        /* --- HARDWARE E-STOP INTERLOCK (LATCHED SAFE) --- */
        if (estop_pressed && !last_estop_state) {
            LOG_ERR("!!! EMERGENCY STOP TRIGGERED !!!");
            deos_fault_raise(DEOS_FAULT_ESTOP_TRIGGERED, DEOS_FAULT_SEVERITY_CRITICAL);
        } else if (!estop_pressed && last_estop_state) {
            deos_fault_set_inactive(DEOS_FAULT_ESTOP_TRIGGERED);
            LOG_INF("E-STOP Released. Remaining in latched %s awaiting operator SET_STATE(STANDBY).",
                    deos_state_name(get_state()));
        }
        last_estop_state = estop_pressed;

        /* --- CALIBRATION ENGINE TICK (O(1) lockless no-op when idle) --- */
        deos_cal_tick();

        /* --- NODE SUPERVISOR (500 ms discovery + 2-stage recovery watchdog) --- */
        node_supervisor_.tick();

        /* --- EXTERIOR LIGHTING CONTROLLER --- */
        lighting_controller_.update(get_state(), k_uptime_get_32());

        /* --- HARDWARE WATCHDOG FEED --- */
        hw_watchdog_.feed();

        /* Sleep up to kMainLoopPeriodMs, waking immediately (<1 ms) on any E-STOP EXTI edge */
        estop_switch_.wait_for_edge(AppConfig::kMainLoopPeriodMs);
    }
}
