#pragma once

#include <deos/deos.h>
#include <stdint.h>
#include "calibration/CalibrationManager.hpp"
#include "io/Gy85Driver.hpp"
#include "io/ImuSensor.hpp"
#include "io/LightingController.hpp"
#include "network/NodeSupervisor.hpp"
#include "system/EstopCoordinator.hpp"
#include "system/HardwareWatchdog.hpp"
#include "system/ModeManager.hpp"
#include "transport/TransportManager.hpp"

class MainApp {
public:
    static MainApp& getInstance();

    int init();
    void run();

    deos_state_t get_state() const;
    int set_state(deos_state_t new_state);
    deos_mode_t get_mode() const;

    /* Encapsulated read-only subsystem queries */
    bool is_estop_triggered() const;
    bool are_all_critical_nodes_ready() const;
    bool is_autonomy_link_alive() const;

private:
    MainApp() : imu_sensor_(gy85_driver_) {}
    ~MainApp() = default;

    MainApp(const MainApp&) = delete;
    MainApp& operator=(const MainApp&) = delete;

    static int state_validate_cb(deos_state_t current_state,
                                 deos_state_t requested_state,
                                 deos_node_id_t requester,
                                 void *ctx);
    static void state_change_cb(deos_state_t old_state,
                                deos_state_t new_state,
                                deos_node_id_t requester,
                                void *ctx);
    static void autonomy_liveness_cb(int64_t now_ms, void *ctx);

    int validate_state_transition(deos_state_t current_state,
                                  deos_state_t requested_state,
                                  deos_node_id_t requester) const;
    void on_state_changed(deos_state_t old_state,
                          deos_state_t new_state,
                          deos_node_id_t requester);
    void propagate_state_unicast(deos_state_t new_state,
                                 deos_node_id_t requester,
                                 bool skip_can_safety_nodes) const;

    ModeManager mode_manager_;
    NodeSupervisor node_supervisor_;
    LightingController lighting_controller_;
    EstopCoordinator estop_coordinator_;
    HardwareWatchdog hw_watchdog_;
    Gy85Driver gy85_driver_;
    ImuSensor imu_sensor_;
    CalibrationManager calibration_manager_;
    TransportManager transport_manager_;
};
