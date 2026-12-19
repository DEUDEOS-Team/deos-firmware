#ifndef DEOS_VEHICLE_SAFETY_CONFIG_H
#define DEOS_VEHICLE_SAFETY_CONFIG_H

#include <deos/deos.h>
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
 * 1. DEOS_VEHICLE_ESTOP_OWNERS lists every vehicle ECU hosting a physical E-STOP
 *    mushroom button. Operator nodes (GROUND_CONTROL, DIAG_TOOL) and
 *    MAIN_STM32 are inherently permitted for DEOS_STATE_SAFE; listing additional
 *    CAN ECUs here authorizes them across BOTH Main Node and all endpoint ECUs.
 *
 *    Examples:
 *      - E-STOP only on MAIN_STM32:       { DEOS_NODE_MAIN_STM32 }
 *      - E-STOP moved to TRACTION:        { DEOS_NODE_TRACTION }
 *      - Dual E-STOP (MAIN + TRACTION):   { DEOS_NODE_MAIN_STM32, DEOS_NODE_TRACTION }
 *
 * 2. DEOS_VEHICLE_ENDPOINT_STATE_SOURCES defines the canonical SET_STATE source
 *    allowlist for CAN-FD endpoint ECUs (TRACTION, STEERING, BRAKE, BMS_*).
 *    In the unicast-only architecture, external operator/autonomy SET_STATE
 *    requests target MAIN_STM32 (gated by AccessPolicy + MainApp) which fans out
 *    unicast SET_STATE commands to each vehicle ECU; direct unicast operator
 *    SET_STATE frames are also authorized via this list, and deos_state restricts
 *    DEOS_STATE_SAFE to operators + MAIN_STM32 + DEOS_VEHICLE_ESTOP_OWNERS.
 */
#define DEOS_VEHICLE_ESTOP_OWNERS { DEOS_NODE_MAIN_STM32 }

#define DEOS_VEHICLE_ENDPOINT_STATE_SOURCES \
    { DEOS_NODE_MAIN_STM32,                 \
      DEOS_NODE_GROUND_CONTROL,             \
      DEOS_NODE_DIAG_TOOL,                  \
      DEOS_NODE_ROS_BRIDGE }

/**
 * @brief Authorize all configured remote physical E-STOP owner nodes to command
 *        DEOS_STATE_SAFE on @p local_node.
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

/**
 * @brief Configure both normal SET_STATE allowlist and remote physical E-STOP
 *        SAFE sources for a single CAN-FD endpoint logical node.
 *
 * Call after deos_init() (and deos_register_local_node() for hosted nodes).
 */
static inline void deos_vehicle_configure_endpoint_state_sources(deos_node_id_t local_node)
{
    static const deos_node_id_t sources[] = DEOS_VEHICLE_ENDPOINT_STATE_SOURCES;
    const size_t count = sizeof(sources) / sizeof(sources[0]);

    for (size_t i = 0U; i < count; i++) {
        if (sources[i] != local_node) {
            (void)deos_state_allow_source_for_node(local_node, sources[i]);
        }
    }

    deos_vehicle_register_safe_sources(local_node);
}

/**
 * @brief Configure standard endpoint state + SAFE sources on all registered
 *        local nodes (primary + hosted) of this board.
 */
static inline void deos_vehicle_configure_all_endpoint_state_sources(void)
{
    deos_node_id_t local_nodes[8];
    const int count = deos_get_local_nodes(local_nodes, 8);

    for (int i = 0; i < count; i++) {
        deos_vehicle_configure_endpoint_state_sources(local_nodes[i]);
    }
}

#ifdef __cplusplus
}
#endif

#endif /* DEOS_VEHICLE_SAFETY_CONFIG_H */
