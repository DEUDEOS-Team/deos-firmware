#ifndef DEOS_VEHICLE_TOPOLOGY_H
#define DEOS_VEHICLE_TOPOLOGY_H

#include <deos/deos.h>
#include <deos/deos_fault.h>
#include <deos/deos_icd.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file topology.h
 * @brief Vehicle-wide diagnostic/event routing topology Single Source of Truth
 *        (C & C++17 compatible).
 *
 * Centralizes vehicle-level observer node lists so neither deos_core nor
 * individual applications hardcode notification targets:
 *
 * - DEOS_VEHICLE_FAULT_EVENT_TARGETS:
 *   Observer nodes that receive automatic, edge-triggered unicast
 *   DEOS_CMD_DIAG_FAULT_EVENT (0x04, DEOS_CLASS_EVENT, 10 B payload, no
 *   END_OF_LIST) notifications whenever any node newly activates or escalates
 *   an ERROR or CRITICAL fault.
 */
#define DEOS_VEHICLE_FAULT_EVENT_TARGETS \
    { DEOS_NODE_GROUND_CONTROL }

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
 * @brief Configure vehicle-level topology targets in deos_core.
 *
 * Call once after deos_init() (and after deos_register_local_node() for hosted nodes).
 */
static inline void deos_vehicle_configure_topology(void)
{
    deos_vehicle_configure_fault_event_targets();
}

#ifdef __cplusplus
}
#endif

#endif /* DEOS_VEHICLE_TOPOLOGY_H */
