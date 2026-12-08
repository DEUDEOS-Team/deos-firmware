#pragma once

#include <deos/deos.h>
#include <stdint.h>
#include "calibration/CalibrationManager.hpp"
#include "io/ImuSensor.hpp"
#include "io/LightingController.hpp"
#include "network/NodeSupervisor.hpp"
#include "system/EstopCoordinator.hpp"
#include "system/HardwareWatchdog.hpp"
#include "transport/TransportManager.hpp"

class MainApp {
public:
    static MainApp& getInstance();

    int init();
    void run();

    deos_state_t get_state() const;
    int set_state(deos_state_t new_state);

    /* Encapsulated read-only subsystem queries */
    bool is_estop_triggered() const;
    bool are_all_critical_nodes_ready() const;

private:
    MainApp() = default;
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
                                bool from_global_broadcast,
                                void *ctx);
    static void autonomy_rx_activity_cb(const deos_message_t &msg, int64_t now_ms, void *ctx);

    int validate_state_transition(deos_state_t current_state,
                                  deos_state_t requested_state,
                                  deos_node_id_t requester) const;
    void on_state_changed(deos_state_t old_state,
                          deos_state_t new_state,
                          deos_node_id_t requester,
                          bool from_global_broadcast);

    NodeSupervisor node_supervisor_;
    LightingController lighting_controller_;
    EstopCoordinator estop_coordinator_;
    HardwareWatchdog hw_watchdog_;
    ImuSensor imu_sensor_;
    CalibrationManager calibration_manager_;
    TransportManager transport_manager_;
};
