#pragma once

#include <deos/deos.h>
#include <stdint.h>
#include "io/LedController.hpp"
#include "io/SafetyManager.hpp"
#include "network/NetworkMonitor.hpp"
#include "calibration/CalibrationManager.hpp"

class MainApp {
public:
    static MainApp& getInstance();

    int init();
    void run();

    deos_state_t get_state() const;
    int set_state(deos_state_t new_state);

    /* Encapsulated subsystem queries & controlled actions */
    bool is_estop_triggered() const;
    bool are_all_critical_nodes_ready() const;

    /* Internal DEOS callback dispatch entry points */
    int validate_state_transition(deos_state_t current_state,
                                  deos_state_t requested_state,
                                  deos_node_id_t requester) const;
    void on_state_changed(deos_state_t old_state,
                          deos_state_t new_state,
                          deos_node_id_t requester,
                          bool from_global_broadcast);
    int handle_lighting_command(const deos_message_t *msg);
    int handle_lighting_status_request(const deos_message_t *msg) const;

private:
    MainApp() = default;
    ~MainApp() = default;

    // Non-copyable
    MainApp(const MainApp&) = delete;
    MainApp& operator=(const MainApp&) = delete;

    NetworkMonitor network_monitor_;
    LedController led_controller_;
    SafetyManager safety_manager_;
    CalibrationManager calibration_manager_;
};
