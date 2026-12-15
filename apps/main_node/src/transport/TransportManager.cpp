#include "TransportManager.hpp"
#include "../AppConfig.hpp"
#include "../network/AccessPolicy.hpp"
#include "uart_lora.hpp"

#include <deos/deos_can.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(main_node_app);

namespace {

constexpr size_t kEthStackSize = 2048U;

K_KERNEL_STACK_DEFINE(eth_txt_tx_stack, kEthStackSize);
K_KERNEL_STACK_DEFINE(eth_txt_rx_stack, kEthStackSize);
K_KERNEL_STACK_DEFINE(eth_ros_tx_stack, kEthStackSize);
K_KERNEL_STACK_DEFINE(eth_ros_rx_stack, kEthStackSize);

} // namespace

TransportManager *TransportManager::s_instance_ = nullptr;

TransportManager::TransportManager()
    : eth_textual_(EthUdpTransport::Config{
          .transport_id = DEOS_TRANSPORT_ETH_TEXTUAL,
          .router_tx_trampoline = eth_textual_tx_cb,
          .label = "Textual",
          .tx_thread_name = "eth_txt_tx",
          .rx_thread_name = "eth_txt_rx",
          .peer_ipv4 = AppConfig::kRpiPeerIpv4,
          .port = AppConfig::kTextualUdpPort,
          .tx_stack = eth_txt_tx_stack,
          .tx_stack_size = K_KERNEL_STACK_SIZEOF(eth_txt_tx_stack),
          .rx_stack = eth_txt_rx_stack,
          .rx_stack_size = K_KERNEL_STACK_SIZEOF(eth_txt_rx_stack),
          .on_valid_rx_cb = nullptr,
          .on_valid_rx_ctx = nullptr,
      }),
      eth_ros_bridge_(EthUdpTransport::Config{
          .transport_id = DEOS_TRANSPORT_ETH_ROS_BRIDGE,
          .router_tx_trampoline = eth_ros_bridge_tx_cb,
          .label = "ROS Bridge",
          .tx_thread_name = "eth_ros_tx",
          .rx_thread_name = "eth_ros_rx",
          .peer_ipv4 = AppConfig::kRpiPeerIpv4,
          .port = AppConfig::kRosBridgeUdpPort,
          .tx_stack = eth_ros_tx_stack,
          .tx_stack_size = K_KERNEL_STACK_SIZEOF(eth_ros_tx_stack),
          .rx_stack = eth_ros_rx_stack,
          .rx_stack_size = K_KERNEL_STACK_SIZEOF(eth_ros_rx_stack),
          .on_valid_rx_cb = ros_bridge_rx_cb,
          .on_valid_rx_ctx = this,
      }),
      uart_lora_(uart_lora_tx_cb) {
    s_instance_ = this;
}

int TransportManager::eth_textual_tx_cb(const deos_message_t *msg) {
    return s_instance_ ? s_instance_->eth_textual_.send(msg) : -ENODEV;
}

int TransportManager::eth_ros_bridge_tx_cb(const deos_message_t *msg) {
    return s_instance_ ? s_instance_->eth_ros_bridge_.send(msg) : -ENODEV;
}

int TransportManager::uart_lora_tx_cb(const deos_message_t *msg) {
    return s_instance_ ? s_instance_->uart_lora_.send(msg) : -ENODEV;
}

void TransportManager::ros_bridge_rx_cb(const deos_message_t &msg, int64_t now_ms, void *ctx) {
    auto *self = static_cast<TransportManager *>(ctx);
    if (!self || !self->autonomy_liveness_cb_) {
        return;
    }

    /*
     * Wire format was already validated by EthUdpTransport (deos_frame_decode).
     * Verify Layer-1 anti-spoofing (source binding) without inspecting command
     * or payload contents; any authentic ROS_BRIDGE frame refreshes liveness.
     */
    if (AccessPolicy::is_source_allowed_on_transport(msg.source, DEOS_TRANSPORT_ETH_ROS_BRIDGE)) {
        self->autonomy_liveness_cb_(now_ms, self->autonomy_liveness_ctx_);
    }
}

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
    } else if (destination == DEOS_NODE_TEXTUAL) {
        return DEOS_TRANSPORT_ETH_TEXTUAL;
    } else if ((destination >= DEOS_NODE_TRACTION && destination <= DEOS_NODE_BMS_GATEWAY) ||
               destination == DEOS_NODE_DIAG_TOOL) {
        return DEOS_TRANSPORT_CAN_FD;
    }
    return DEOS_TRANSPORT_UNKNOWN;
}

int TransportManager::init_all(AutonomyLivenessCallback autonomy_liveness_cb,
                               void *autonomy_liveness_ctx) {
    s_instance_ = this;
    autonomy_liveness_cb_ = autonomy_liveness_cb;
    autonomy_liveness_ctx_ = autonomy_liveness_ctx;

    deos_router_set_lookup_fn(routing_policy);
    deos_router_set_ingress_filter(AccessPolicy::check_ingress);

    app_transports_[0] = {"ETH_TEXTUAL", &eth_textual_, false};
    app_transports_[1] = {"ETH_ROS_BRIDGE", &eth_ros_bridge_, false};
    app_transports_[2] = {"UART_LORA", &uart_lora_, false};

    /*
     * Phase 1A: Initialize and register all application-owned transports BEFORE starting CAN-FD.
     * Ensures transport_tx_registry[] is completely populated before can_rx begins routing.
     */
    for (size_t i = 0; i < kAppTransportCount; i++) {
        const int rc = app_transports_[i].transport->init();
        if (rc == 0) {
            app_transports_[i].initialized = true;
        } else {
            LOG_ERR("Transport %s init failed (%d); continuing in degraded mode",
                    app_transports_[i].name, rc);
        }
    }

    /* Phase 1B: Initialize primary CAN-FD vehicle backbone last */
    const int can_rc = deos_can_transport_init(nullptr);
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
        const int rc = app_transports_[i].transport->start();
        if (rc != 0) {
            LOG_ERR("Transport %s start failed: %d", app_transports_[i].name, rc);
        }
    }
}
