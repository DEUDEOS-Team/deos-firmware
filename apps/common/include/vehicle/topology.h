#ifndef DEOS_VEHICLE_TOPOLOGY_H
#define DEOS_VEHICLE_TOPOLOGY_H

#include <deos/deos.h>
#include <deos/deos_dtc.h>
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
 * - DEOS_VEHICLE_DTC_EVENT_TARGETS:
 *   Observer nodes that receive automatic, unsolicited unicast
 *   DEOS_CMD_DIAG_DTC (0x01, DEOS_CLASS_EVENT, 10 B raw record, no
 *   END_OF_LIST) notifications whenever any node creates a DTC, changes its
 *   state (INACTIVE <-> ACTIVE <-> LATCHED), or escalates its severity.
 */
#define DEOS_VEHICLE_DTC_EVENT_TARGETS \
    { DEOS_NODE_GROUND_CONTROL }

/**
 * @brief Register DEOS_VEHICLE_DTC_EVENT_TARGETS as automatic DTC event
 *        recipients in deos_dtc.
 */
static inline void deos_vehicle_configure_dtc_event_targets(void)
{
    static const deos_node_id_t targets[] = DEOS_VEHICLE_DTC_EVENT_TARGETS;
    const size_t count = sizeof(targets) / sizeof(targets[0]);

    (void)deos_dtc_clear_event_targets();
    for (size_t i = 0U; i < count; i++) {
        (void)deos_dtc_add_event_target(targets[i]);
    }
}

/**
 * @brief Configure vehicle-level topology targets in deos_core.
 *
 * Call once after deos_init() (and after deos_register_local_node() for hosted nodes).
 */
static inline void deos_vehicle_configure_topology(void)
{
    deos_vehicle_configure_dtc_event_targets();
}

#ifdef __cplusplus
}
#endif

#endif /* DEOS_VEHICLE_TOPOLOGY_H */
