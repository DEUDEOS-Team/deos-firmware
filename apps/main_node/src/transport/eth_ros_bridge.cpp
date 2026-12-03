#include "eth_ros_bridge.hpp"

#include <deos/deos.h>
#include <deos/deos_fault.h>
#include <deos/deos_frame.h>
#include <errno.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/socket.h>

LOG_MODULE_REGISTER(eth_ros_bridge, LOG_LEVEL_INF);

#define ROS_BRIDGE_TX_QUEUE_SIZE     16
#define ROS_BRIDGE_THREAD_STACK_SIZE 2048
#define ROS_BRIDGE_THREAD_PRIO       5
#define ROS_BRIDGE_UDP_PORT          5001
#define ROS_BRIDGE_IPV4_ADDR         "192.168.1.20"

static K_KERNEL_STACK_DEFINE(ros_bridge_rx_stack, ROS_BRIDGE_THREAD_STACK_SIZE);
static K_KERNEL_STACK_DEFINE(ros_bridge_tx_stack, ROS_BRIDGE_THREAD_STACK_SIZE);
static struct k_thread ros_bridge_rx_thread_data;
static struct k_thread ros_bridge_tx_thread_data;

EthRosBridge& EthRosBridge::getInstance() {
    static EthRosBridge instance;
    return instance;
}

EthRosBridge::EthRosBridge() {
    k_msgq_init(&m_tx_q, m_tx_q_buffer, sizeof(deos_message_t), ROS_BRIDGE_TX_QUEUE_SIZE);
}

int EthRosBridge::tx_callback(const deos_message_t *msg) {
    return getInstance().send(msg);
}

int EthRosBridge::send(const deos_message_t *msg) {
    if (!msg) {
        return -EINVAL;
    }
    if (!m_initialized || m_sock < 0) {
        return -ENODEV;
    }

    if (k_msgq_put(&m_tx_q, msg, K_NO_WAIT) != 0) {
        LOG_WRN("ROS Bridge TX queue full, dropping message");
        deos_fault_raise(DEOS_FAULT_ETH_TX_QUEUE_FULL, DEOS_FAULT_SEVERITY_WARNING);
        return -ENOSPC;
    }
    return 0;
}

void EthRosBridge::tx_thread_entry(void *p1, void *p2, void *p3) {
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    static_cast<EthRosBridge *>(p1)->tx_thread();
}

void EthRosBridge::tx_thread() {
    deos_message_t msg;
    uint8_t tx_buf[DEOS_MAX_PAYLOAD_LEN + DEOS_UNIVERSAL_HEADER_SIZE + 8U];
    LOG_INF("ROS Bridge UDP TX Thread started");

    while (1) {
        if (k_msgq_get(&m_tx_q, &msg, K_FOREVER) != 0) {
            continue;
        }

        const int encoded_len = deos_frame_encode(&msg, tx_buf + 1, sizeof(tx_buf) - 1U);
        if (encoded_len > 0) {
            tx_buf[0] = static_cast<uint8_t>(encoded_len);
            const int sent = zsock_sendto(m_sock, tx_buf, static_cast<size_t>(encoded_len + 1), 0,
                                          reinterpret_cast<const struct sockaddr *>(&m_bridge_addr),
                                          sizeof(m_bridge_addr));
            if (sent < 0) {
                LOG_ERR("UDP Send failed (%d)", errno);
                deos_fault_raise(DEOS_FAULT_ETH_TX_SEND_FAILED, DEOS_FAULT_SEVERITY_WARNING);
            } else {
                LOG_DBG("ROS Bridge TX: [%s (0x%02X) -> %s (0x%02X)] Class: %s, Svc: %s, Cmd: 0x%02X, Len: %u",
                        deos_node_name(msg.source), msg.source,
                        deos_node_name(msg.destination), msg.destination,
                        deos_class_name(msg.message_class),
                        deos_service_name(msg.service),
                        msg.command, msg.payload_len);
            }
        } else {
            LOG_ERR("Failed to encode universal frame for ROS bridge: %d", encoded_len);
        }
    }
}

void EthRosBridge::rx_thread_entry(void *p1, void *p2, void *p3) {
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    static_cast<EthRosBridge *>(p1)->rx_thread();
}

void EthRosBridge::rx_thread() {
    uint8_t rx_buf[DEOS_MAX_PAYLOAD_LEN + DEOS_UNIVERSAL_HEADER_SIZE + 8U];

    while (1) {
        struct sockaddr_in client_addr{};
        socklen_t client_addr_len = sizeof(client_addr);

        const int received = zsock_recvfrom(m_sock, rx_buf, sizeof(rx_buf), 0,
                                            reinterpret_cast<struct sockaddr *>(&client_addr),
                                            &client_addr_len);
        if (received < 0) {
            LOG_ERR("UDP Recv failed: %d", errno);
            k_msleep(1000);
            continue;
        }

        if (client_addr.sin_addr.s_addr != m_bridge_addr.sin_addr.s_addr ||
            client_addr.sin_port != m_bridge_addr.sin_port || received == 0) {
            continue;
        }

        const uint8_t rx_len = rx_buf[0];
        if (rx_len < DEOS_UNIVERSAL_HEADER_SIZE ||
            rx_len > sizeof(rx_buf) - 1U ||
            received != static_cast<int>(rx_len) + 1) {
            LOG_WRN("Invalid UDP frame received (len=%u, rx=%d)", rx_len, received);
            deos_fault_raise(DEOS_FAULT_ETH_FRAME_DECODE_ERR, DEOS_FAULT_SEVERITY_WARNING);
            continue;
        }

        deos_feed_frame(rx_buf + 1, rx_len, DEOS_TRANSPORT_ETH_ROS_BRIDGE);
    }
}

int EthRosBridge::init() {
    if (m_initialized) {
        return 0;
    }

    m_bridge_addr.sin_family = AF_INET;
    m_bridge_addr.sin_port = htons(ROS_BRIDGE_UDP_PORT);
    if (zsock_inet_pton(AF_INET, ROS_BRIDGE_IPV4_ADDR, &m_bridge_addr.sin_addr) != 1) {
        LOG_ERR("Invalid ROS Bridge IPv4 address");
        return -EINVAL;
    }

    m_sock = zsock_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (m_sock < 0) {
        const int error = errno;
        LOG_ERR("Failed to create UDP socket: %d", error);
        deos_fault_raise(DEOS_FAULT_ETH_SOCKET_CREATE_FAILED, DEOS_FAULT_SEVERITY_ERROR);
        return -error;
    }

    struct sockaddr_in bind_addr{};
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    bind_addr.sin_port = htons(ROS_BRIDGE_UDP_PORT);
    if (zsock_bind(m_sock, reinterpret_cast<struct sockaddr *>(&bind_addr),
                   sizeof(bind_addr)) < 0) {
        const int error = errno;
        LOG_ERR("Failed to bind UDP socket: %d", error);
        deos_fault_raise(DEOS_FAULT_ETH_SOCKET_BIND_FAILED, DEOS_FAULT_SEVERITY_ERROR);
        zsock_close(m_sock);
        m_sock = -1;
        return -error;
    }

    int rc = deos_router_register_transport(DEOS_TRANSPORT_ETH_ROS_BRIDGE, tx_callback);
    if (rc != 0) {
        zsock_close(m_sock);
        m_sock = -1;
        return rc;
    }

    m_initialized = true;
    LOG_INF("ROS Bridge UDP initialized on port %d, peer %s:%d",
            ROS_BRIDGE_UDP_PORT, ROS_BRIDGE_IPV4_ADDR, ROS_BRIDGE_UDP_PORT);
    return 0;
}

int EthRosBridge::start() {
    if (!m_initialized) {
        return -EPERM;
    }
    if (m_started) {
        return 0;
    }

    k_thread_create(&ros_bridge_tx_thread_data, ros_bridge_tx_stack,
                    K_KERNEL_STACK_SIZEOF(ros_bridge_tx_stack),
                    tx_thread_entry, this, nullptr, nullptr,
                    ROS_BRIDGE_THREAD_PRIO, 0, K_NO_WAIT);
    k_thread_name_set(&ros_bridge_tx_thread_data, "eth_ros_tx");

    k_thread_create(&ros_bridge_rx_thread_data, ros_bridge_rx_stack,
                    K_KERNEL_STACK_SIZEOF(ros_bridge_rx_stack),
                    rx_thread_entry, this, nullptr, nullptr,
                    ROS_BRIDGE_THREAD_PRIO, 0, K_NO_WAIT);
    k_thread_name_set(&ros_bridge_rx_thread_data, "eth_ros_rx");

    m_started = true;
    return 0;
}
