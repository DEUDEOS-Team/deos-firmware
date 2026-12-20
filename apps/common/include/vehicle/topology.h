#ifndef DEOS_VEHICLE_TOPOLOGY_H
#define DEOS_VEHICLE_TOPOLOGY_H

#include <deos/deos.h>
#include <deos/deos_fault.h>
#include <deos/deos_icd.h>
#include <deos/deos_state.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file topology.h
 * @brief Vehicle-wide active node topology Single Source of Truth (C & C++17 compatible).
 *
 * Centralizes active system node lists so neither deos_core nor individual
 * applications hardcode peer lists in multiple places:
 *
 * 1. DEOS_VEHICLE_ALL_ACTIVE_NODES:
 *    All active logical nodes in the DEOS network (on-vehicle ECUs, hosted
 *    nodes, router, and external peers). Used for:
 *      - Direct endpoint CRITICAL fault DEOS_PRIO_EMERGENCY unicast SET_STATE
 *        fan-out (sibling hosted nodes on the same MCU transition locally with
 *        zero CAN traffic; remote nodes receive unicast SET_STATE directly).
 *      - MainApp unicast state propagation across the system.
 *
 * 2. DEOS_VEHICLE_FAULT_EVENT_TARGETS:
 *    Observer nodes that receive automatic, edge-triggered
 *    DEOS_CMD_DIAG_FAULT_EVENT (0x05, DEOS_CLASS_EVENT) notifications whenever
 *    any node newly activates or escalates an ERROR or CRITICAL fault.
 */
#define DEOS_VEHICLE_ALL_ACTIVE_NODES \
    { DEOS_NODE_GROUND_CONTROL,       \
      DEOS_NODE_MAIN_STM32,           \
      DEOS_NODE_ROS_BRIDGE,           \
      DEOS_NODE_TRACTION,             \
      DEOS_NODE_STEERING,             \
      DEOS_NODE_BRAKE,                \
      DEOS_NODE_IMU,                  \
      DEOS_NODE_BMS_MAIN,             \
      DEOS_NODE_BMS_AUX,              \
      DEOS_NODE_BMS_GATEWAY }

#define DEOS_VEHICLE_FAULT_EVENT_TARGETS \
    { DEOS_NODE_GROUND_CONTROL }

/**
 * @brief Returns true if @p node_id belongs to DEOS_VEHICLE_ALL_ACTIVE_NODES.
 */
static inline bool deos_vehicle_is_active_node(deos_node_id_t node_id)
{
    static const deos_node_id_t nodes[] = DEOS_VEHICLE_ALL_ACTIVE_NODES;
    const size_t count = sizeof(nodes) / sizeof(nodes[0]);

    for (size_t i = 0U; i < count; i++) {
        if (nodes[i] == node_id) {
            return true;
        }
    }
    return false;
}

/**
 * @brief Register DEOS_VEHICLE_ALL_ACTIVE_NODES as direct unicast emergency
 *        escalation targets in deos_state.
 */
static inline void deos_vehicle_configure_emergency_targets(void)
{
    static const deos_node_id_t nodes[] = DEOS_VEHICLE_ALL_ACTIVE_NODES;
    const size_t count = sizeof(nodes) / sizeof(nodes[0]);

    (void)deos_state_clear_emergency_targets();
    for (size_t i = 0U; i < count; i++) {
        (void)deos_state_add_emergency_target(nodes[i]);
    }
}

/**
 * @brief Register DEOS_VEHICLE_FAULT_EVENT_TARGETS as automatic ERROR/CRITICAL
 *        DEOS_CMD_DIAG_FAULT_EVENT recipients in deos_fault.
 */
static inline void deos_vehicle_configure_fault_event_targets(void)
{
    static const deos_node_id_t targets[] = DEOS_VEHICLE_FAULT_EVENT_TARGETS;
    const size_t count = sizeof(targets) / sizeof(targets[0]);

    (void)deos_fault_clear_event_targets();
    for (size_t i = 0U; i < count; i++) {
        (void)deos_fault_add_event_target(targets[i]);
    }
}

/**
 * @brief Configure both emergency state escalation peers and automatic fault
 *        event notification targets from the vehicle topology SSOT.
 *
 * Call once after deos_init() (and after deos_register_local_node() for hosted nodes).
 */
static inline void deos_vehicle_configure_topology(void)
{
    deos_vehicle_configure_emergency_targets();
    deos_vehicle_configure_fault_event_targets();
}

#ifdef __cplusplus
}
#endif

#endif /* DEOS_VEHICLE_TOPOLOGY_H */
