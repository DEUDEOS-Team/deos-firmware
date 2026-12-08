#ifndef DEOS_VEHICLE_SAFETY_CONFIG_H
#define DEOS_VEHICLE_SAFETY_CONFIG_H

#include <deos/deos_icd.h>
#include <deos/deos_state.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file safety_config.h
 * @brief Vehicle-wide safety topology Single Source of Truth (C & C++17 compatible).
 *
 * Lists every vehicle ECU hosting a physical E-STOP mushroom button.
 * Operator nodes (GROUND_CONTROL, TEXTUAL, DIAG_TOOL) and MAIN_STM32 are
 * inherently permitted for DEOS_STATE_SAFE; listing additional CAN ECUs here
 * authorizes them across BOTH Main Node (AppConfig / AccessPolicy /
 * EstopCoordinator / NodeSupervisor) and every endpoint ECU that calls
 * deos_vehicle_register_safe_sources().
 *
 * Examples:
 *   - E-STOP only on MAIN_STM32:       { DEOS_NODE_MAIN_STM32 }
 *   - E-STOP moved to TRACTION:        { DEOS_NODE_TRACTION }
 *   - Dual E-STOP (MAIN + TRACTION):   { DEOS_NODE_MAIN_STM32, DEOS_NODE_TRACTION }
 */
#define DEOS_VEHICLE_ESTOP_OWNERS { DEOS_NODE_MAIN_STM32 }

/**
 * @brief Authorize all configured remote physical E-STOP owner nodes to command
 *        DEOS_STATE_SAFE on @p local_node.
 *
 * Safe to call in both C and C++ endpoint init() paths after deos_init().
 */
static inline void deos_vehicle_register_safe_sources(deos_node_id_t local_node)
{
    static const deos_node_id_t owners[] = DEOS_VEHICLE_ESTOP_OWNERS;
    const size_t count = sizeof(owners) / sizeof(owners[0]);

    for (size_t i = 0U; i < count; i++) {
        if (owners[i] != local_node && owners[i] != DEOS_NODE_MAIN_STM32) {
            (void)deos_state_allow_safe_source_for_node(local_node, owners[i]);
        }
    }
}

#ifdef __cplusplus
}
#endif

#endif /* DEOS_VEHICLE_SAFETY_CONFIG_H */
