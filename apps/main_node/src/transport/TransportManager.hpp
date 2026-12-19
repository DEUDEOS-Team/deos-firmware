#pragma once

#include "../ITransport.hpp"
#include "EthUdpTransport.hpp"
#include "UsbCdcTransport.hpp"
#include "uart_lora.hpp"
#include <deos/deos.h>
#include <stddef.h>
#include <stdint.h>

/**
 * @brief Owns the DEOS routing policy and two-phase transport lifecycle on Main STM32.
 *
 * Manages Ethernet UDP (ROS Bridge port 5001), LoRa UART, User USB CDC ACM
 * (diagnostic & promiscuous traffic mirror), and the CAN-FD primary backbone.
 */
class TransportManager {
public:
    using AutonomyLivenessCallback = void (*)(int64_t now_ms, void *ctx);

    TransportManager();
    TransportManager(const TransportManager&) = delete;
    TransportManager& operator=(const TransportManager&) = delete;

    int init_all(AutonomyLivenessCallback autonomy_liveness_cb = nullptr,
                 void *autonomy_liveness_ctx = nullptr);
    void start_all();

    static deos_transport_t routing_policy(deos_node_id_t destination);

private:
    static constexpr size_t kAppTransportCount = 3U;

    struct ManagedTransport {
        const char *name;
        ITransport *transport;
        bool initialized;
    };

    static int eth_ros_bridge_tx_cb(const deos_message_t *msg);
    static int uart_lora_tx_cb(const deos_message_t *msg);
    static int usb_cdc_tx_cb(const deos_message_t *msg);
    static void ros_bridge_rx_cb(const deos_message_t &msg, int64_t now_ms, void *ctx);

    static TransportManager *s_instance_;

    EthUdpTransport eth_ros_bridge_;
    UartLora uart_lora_;
    UsbCdcTransport usb_cdc_;
    AutonomyLivenessCallback autonomy_liveness_cb_ = nullptr;
    void *autonomy_liveness_ctx_ = nullptr;
    ManagedTransport app_transports_[kAppTransportCount] = {};
};
