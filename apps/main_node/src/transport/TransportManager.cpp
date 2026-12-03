#include "TransportManager.hpp"
#include "eth_ros_bridge.hpp"
#include "eth_textual.hpp"
#include "uart_lora.hpp"

#include <deos/deos_can.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(main_node_app);

deos_transport_t TransportManager::routing_policy(deos_node_id_t destination) {
    if (destination == DEOS_NODE_MAIN_STM32 || destination == DEOS_NODE_IMU) {
        return DEOS_TRANSPORT_LOCAL;
    } else if (destination == DEOS_NODE_GLOBAL_BROADCAST) {
        return DEOS_TRANSPORT_BROADCAST_ALL;
    } else if (destination == DEOS_NODE_CAN_BROADCAST) {
        return DEOS_TRANSPORT_CAN_FD;
    } else if (destination == DEOS_NODE_GROUND_CONTROL) {
        return DEOS_TRANSPORT_UART_LORA;
    } else if (destination == DEOS_NODE_ROS_BRIDGE) {
        return DEOS_TRANSPORT_ETH_ROS_BRIDGE;
    } else if (destination == DEOS_NODE_DIAG_TOOL) {
        return DEOS_TRANSPORT_ETH_TEXTUAL;
    } else if (destination >= DEOS_NODE_TRACTION && destination <= DEOS_NODE_BMS_GATEWAY) {
        return DEOS_TRANSPORT_CAN_FD;
    }
    return DEOS_TRANSPORT_UNKNOWN;
}

int TransportManager::init_all() {
    deos_router_set_lookup_fn(routing_policy);

    app_transports_[0] = {"ETH_TEXTUAL", &EthTextual::getInstance(), false};
    app_transports_[1] = {"ETH_ROS_BRIDGE", &EthRosBridge::getInstance(), false};
    app_transports_[2] = {"UART_LORA", &UartLora::getInstance(), false};

    /*
     * Phase 1A: Initialize and register all application-owned transports BEFORE starting CAN-FD.
     * This ensures transport_tx_registry[] is completely populated before can_rx begins routing.
     */
    for (size_t i = 0; i < kAppTransportCount; i++) {
        int rc = app_transports_[i].transport->init();
        if (rc == 0) {
            app_transports_[i].initialized = true;
        } else {
            LOG_ERR("Transport %s init failed (%d); continuing in degraded mode",
                    app_transports_[i].name, rc);
        }
    }

    /* Phase 1B: Initialize primary CAN-FD vehicle backbone last */
    int can_rc = deos_can_transport_init(nullptr);
    if (can_rc != 0) {
        LOG_ERR("Primary CAN-FD transport init failed: %d", can_rc);
        return can_rc;
    }

    return 0;
}

void TransportManager::start_all() {
    for (size_t i = 0; i < kAppTransportCount; i++) {
        if (!app_transports_[i].initialized) {
            continue;
        }
        int rc = app_transports_[i].transport->start();
        if (rc != 0) {
            LOG_ERR("Transport %s start failed: %d", app_transports_[i].name, rc);
        }
    }
}
