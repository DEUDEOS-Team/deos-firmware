#include "eth_textual.hpp"

#include <deos/deos.h>
#include <deos/deos_fault.h>
#include <deos/deos_frame.h>
#include <errno.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/socket.h>

LOG_MODULE_REGISTER(eth_textual, LOG_LEVEL_INF);

#define TEXTUAL_TX_QUEUE_SIZE     16
#define TEXTUAL_THREAD_STACK_SIZE 2048
#define TEXTUAL_THREAD_PRIO       5
#define TEXTUAL_TCP_PORT          5000
#define TEXTUAL_MAGIC_1           0xAAU
#define TEXTUAL_MAGIC_2           0x55U
#define TEXTUAL_RX_CHUNK_SIZE     128U

static K_KERNEL_STACK_DEFINE(textual_server_stack, TEXTUAL_THREAD_STACK_SIZE);
static K_KERNEL_STACK_DEFINE(textual_tx_stack, TEXTUAL_THREAD_STACK_SIZE);
static struct k_thread textual_server_thread_data;
static struct k_thread textual_tx_thread_data;

EthTextual& EthTextual::getInstance() {
    static EthTextual instance;
    return instance;
}

EthTextual::EthTextual() {
    k_mutex_init(&m_sock_lock);
    k_msgq_init(&m_tx_q, m_tx_q_buffer, sizeof(deos_message_t), TEXTUAL_TX_QUEUE_SIZE);
}

int EthTextual::tx_callback(const deos_message_t *msg) {
    return getInstance().send(msg);
}

int EthTextual::send(const deos_message_t *msg) {
    if (!msg) {
        return -EINVAL;
    }

    k_mutex_lock(&m_sock_lock, K_FOREVER);
    const bool has_client = (m_active_client_sock >= 0);
    k_mutex_unlock(&m_sock_lock);

    if (!has_client) {
        return -ENOTCONN;
    }

    if (k_msgq_put(&m_tx_q, msg, K_NO_WAIT) != 0) {
        LOG_WRN("Textual TX queue full, dropping message");
        deos_fault_raise(DEOS_FAULT_ETH_TX_QUEUE_FULL, DEOS_FAULT_SEVERITY_WARNING);
        return -ENOSPC;
    }
    return 0;
}

void EthTextual::tx_thread_entry(void *p1, void *p2, void *p3) {
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    static_cast<EthTextual *>(p1)->tx_thread();
}

void EthTextual::tx_thread() {
    deos_message_t msg;
    uint8_t tx_buf[DEOS_MAX_PAYLOAD_LEN + DEOS_UNIVERSAL_HEADER_SIZE + 8U];
    LOG_INF("Textual TCP TX Thread started");

    while (1) {
        if (k_msgq_get(&m_tx_q, &msg, K_FOREVER) != 0) {
            continue;
        }

        tx_buf[0] = TEXTUAL_MAGIC_1;
        tx_buf[1] = TEXTUAL_MAGIC_2;
        const int encoded_len = deos_frame_encode(&msg, tx_buf + 3, sizeof(tx_buf) - 3U);
        if (encoded_len <= 0) {
            LOG_ERR("Failed to encode universal frame for Textual: %d", encoded_len);
            continue;
        }
        tx_buf[2] = static_cast<uint8_t>(encoded_len);

        bool send_failed = false;
        int err_code = 0;

        /* Hold m_sock_lock around zsock_send so server_thread cannot close the fd concurrently */
        k_mutex_lock(&m_sock_lock, K_FOREVER);
        if (m_active_client_sock >= 0) {
            const int sent = zsock_send(m_active_client_sock, tx_buf,
                                        static_cast<size_t>(3 + encoded_len), 0);
            if (sent < 0) {
                err_code = errno;
                send_failed = true;
                /* Signal server_thread (sole close owner) to tear down the connection */
                (void)zsock_shutdown(m_active_client_sock, ZSOCK_SHUT_RDWR);
            }
        }
        k_mutex_unlock(&m_sock_lock);

        if (send_failed) {
            LOG_ERR("TCP Send failed (%d), signaling client disconnect", err_code);
            deos_fault_raise(DEOS_FAULT_ETH_TX_SEND_FAILED, DEOS_FAULT_SEVERITY_WARNING);
        } else {
            LOG_DBG("Textual UI TX: [%s (0x%02X) -> %s (0x%02X)] Class: %s, Svc: %s, Cmd: 0x%02X, Len: %u",
                    deos_node_name(msg.source), msg.source,
                    deos_node_name(msg.destination), msg.destination,
                    deos_class_name(msg.message_class),
                    deos_service_name(msg.service),
                    msg.command, msg.payload_len);
        }
    }
}

void EthTextual::server_thread_entry(void *p1, void *p2, void *p3) {
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    static_cast<EthTextual *>(p1)->server_thread();
}

void EthTextual::server_thread() {
    int serv_sock = zsock_socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (serv_sock < 0) {
        LOG_ERR("Failed to create TCP socket: %d", errno);
        deos_fault_raise(DEOS_FAULT_ETH_SOCKET_CREATE_FAILED, DEOS_FAULT_SEVERITY_ERROR);
        return;
    }

    struct sockaddr_in bind_addr{};
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    bind_addr.sin_port = htons(TEXTUAL_TCP_PORT);

    if (zsock_bind(serv_sock, reinterpret_cast<struct sockaddr *>(&bind_addr),
                   sizeof(bind_addr)) < 0) {
        LOG_ERR("Failed to bind TCP socket: %d", errno);
        deos_fault_raise(DEOS_FAULT_ETH_SOCKET_BIND_FAILED, DEOS_FAULT_SEVERITY_ERROR);
        zsock_close(serv_sock);
        return;
    }

    if (zsock_listen(serv_sock, 1) < 0) {
        LOG_ERR("Failed to listen on TCP socket: %d", errno);
        deos_fault_raise(DEOS_FAULT_ETH_SOCKET_BIND_FAILED, DEOS_FAULT_SEVERITY_ERROR);
        zsock_close(serv_sock);
        return;
    }

    LOG_INF("Textual TCP Server listening on port %d", TEXTUAL_TCP_PORT);

    uint8_t rx_chunk[TEXTUAL_RX_CHUNK_SIZE];
    uint8_t frame_buf[DEOS_MAX_PAYLOAD_LEN + DEOS_UNIVERSAL_HEADER_SIZE];

    while (1) {
        struct sockaddr_in client_addr{};
        socklen_t client_addr_len = sizeof(client_addr);

        LOG_INF("Waiting for Textual UI connection...");
        int client = zsock_accept(serv_sock, reinterpret_cast<struct sockaddr *>(&client_addr),
                                  &client_addr_len);
        if (client < 0) {
            LOG_ERR("Accept failed: %d", errno);
            k_msleep(1000);
            continue;
        }

        LOG_INF("Textual UI Connected!");
        k_mutex_lock(&m_sock_lock, K_FOREVER);
        m_active_client_sock = client;
        k_mutex_unlock(&m_sock_lock);

        enum class RxState : uint8_t {
            WAIT_MAGIC_1,
            WAIT_MAGIC_2,
            WAIT_LEN,
            WAIT_PAYLOAD,
        };

        RxState rx_state = RxState::WAIT_MAGIC_1;
        uint8_t expected_len = 0;
        uint8_t frame_pos = 0;

        /* Buffered RX reads (up to 128 B per syscall instead of 1-byte recv loop) */
        while (1) {
            const int n = zsock_recv(client, rx_chunk, sizeof(rx_chunk), 0);
            if (n <= 0) {
                LOG_INF("Textual UI Disconnected.");
                break;
            }

            for (int i = 0; i < n; i++) {
                const uint8_t byte_in = rx_chunk[i];

                switch (rx_state) {
                case RxState::WAIT_MAGIC_1:
                    if (byte_in == TEXTUAL_MAGIC_1) {
                        rx_state = RxState::WAIT_MAGIC_2;
                    }
                    break;

                case RxState::WAIT_MAGIC_2:
                    if (byte_in == TEXTUAL_MAGIC_2) {
                        rx_state = RxState::WAIT_LEN;
                    } else if (byte_in != TEXTUAL_MAGIC_1) {
                        rx_state = RxState::WAIT_MAGIC_1;
                    }
                    break;

                case RxState::WAIT_LEN:
                    if (byte_in < DEOS_UNIVERSAL_HEADER_SIZE ||
                        byte_in > sizeof(frame_buf)) {
                        LOG_WRN("Invalid frame length %u received after magic word", byte_in);
                        deos_fault_raise(DEOS_FAULT_ETH_FRAME_DECODE_ERR,
                                         DEOS_FAULT_SEVERITY_WARNING);
                        rx_state = RxState::WAIT_MAGIC_1;
                    } else {
                        expected_len = byte_in;
                        frame_pos = 0;
                        rx_state = RxState::WAIT_PAYLOAD;
                    }
                    break;

                case RxState::WAIT_PAYLOAD:
                    frame_buf[frame_pos++] = byte_in;
                    if (frame_pos >= expected_len) {
                        deos_feed_frame(frame_buf, expected_len, DEOS_TRANSPORT_ETH_TEXTUAL);
                        rx_state = RxState::WAIT_MAGIC_1;
                    }
                    break;
                }
            }
        }

        /* Sole close owner: synchronize with tx_thread before closing the fd */
        k_mutex_lock(&m_sock_lock, K_FOREVER);
        m_active_client_sock = -1;
        zsock_close(client);
        k_mutex_unlock(&m_sock_lock);
    }
}

int EthTextual::init() {
    if (m_initialized) {
        return 0;
    }

    int rc = deos_router_register_transport(DEOS_TRANSPORT_ETH_TEXTUAL, tx_callback);
    if (rc != 0) {
        return rc;
    }

    m_initialized = true;
    LOG_INF("Textual Ethernet interface initialized");
    return 0;
}

int EthTextual::start() {
    if (!m_initialized) {
        return -EPERM;
    }
    if (m_started) {
        return 0;
    }

    k_thread_create(&textual_tx_thread_data, textual_tx_stack,
                    K_KERNEL_STACK_SIZEOF(textual_tx_stack),
                    tx_thread_entry, this, nullptr, nullptr,
                    TEXTUAL_THREAD_PRIO, 0, K_NO_WAIT);
    k_thread_name_set(&textual_tx_thread_data, "eth_txt_tx");

    k_thread_create(&textual_server_thread_data, textual_server_stack,
                    K_KERNEL_STACK_SIZEOF(textual_server_stack),
                    server_thread_entry, this, nullptr, nullptr,
                    TEXTUAL_THREAD_PRIO, 0, K_NO_WAIT);
    k_thread_name_set(&textual_server_thread_data, "eth_txt_srv");

    m_started = true;
    return 0;
}
