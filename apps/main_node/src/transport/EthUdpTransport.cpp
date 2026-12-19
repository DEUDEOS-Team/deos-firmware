#include "EthUdpTransport.hpp"
#include "../AppConfig.hpp"

#include <deos/deos_fault.h>
#include <deos/deos_frame.h>
#include <errno.h>
#include <sys/time.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(eth_udp, LOG_LEVEL_INF);

EthUdpTransport::EthUdpTransport(const Config &cfg) : cfg_(cfg) {
    k_mutex_init(&rx_ts_lock_);
    k_msgq_init(&tx_q_, tx_q_buffer_, sizeof(deos_message_t), kTxQueueSize);
}

int EthUdpTransport::send(const deos_message_t *msg) {
    if (!msg) {
        return -EINVAL;
    }
    if (!initialized_ || sock_ < 0) {
        return -ENODEV;
    }

    if (k_msgq_put(&tx_q_, msg, K_NO_WAIT) != 0) {
        LOG_WRN("%s TX queue full, dropping message", cfg_.label);
        deos_net_stats_record_drop_queue_full(cfg_.transport_id);
        deos_fault_raise(DEOS_FAULT_ETH_TX_QUEUE_FULL, DEOS_FAULT_SEVERITY_WARNING);
        return -ENOSPC;
    }
    return 0;
}

int64_t EthUdpTransport::last_rx_ms() const {
    k_mutex_lock(&rx_ts_lock_, K_FOREVER);
    const int64_t ts = last_rx_ms_;
    k_mutex_unlock(&rx_ts_lock_);
    return ts;
}

void EthUdpTransport::tx_thread_entry(void *p1, void *p2, void *p3) {
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    static_cast<EthUdpTransport *>(p1)->tx_thread();
}

void EthUdpTransport::tx_thread() {
    deos_message_t msg;
    uint8_t tx_buf[DEOS_MAX_PAYLOAD_LEN + DEOS_UNIVERSAL_HEADER_SIZE + 1U];
    LOG_INF("%s UDP TX Thread started (connected peer %s:%u)",
            cfg_.label, cfg_.peer_ipv4, cfg_.port);

    while (1) {
        if (k_msgq_get(&tx_q_, &msg, K_FOREVER) != 0) {
            continue;
        }

        const int encoded_len = deos_frame_encode(&msg, tx_buf + 1, sizeof(tx_buf) - 1U);
        if (encoded_len <= 0) {
            LOG_ERR("%s failed to encode universal frame: %d", cfg_.label, encoded_len);
            deos_fault_raise(DEOS_FAULT_INTERNAL_SOFTWARE_ERROR, DEOS_FAULT_SEVERITY_ERROR);
            continue;
        }

        tx_buf[0] = static_cast<uint8_t>(encoded_len);
        const int sent = zsock_send(sock_, tx_buf, static_cast<size_t>(encoded_len + 1), 0);
        if (sent < 0) {
            LOG_ERR("%s UDP send failed (%d)", cfg_.label, errno);
            deos_fault_raise(DEOS_FAULT_ETH_TX_SEND_FAILED, DEOS_FAULT_SEVERITY_WARNING);
        } else {
            LOG_DBG("%s TX: [%s (0x%02X) -> %s (0x%02X)] Class: %s, Svc: %s, Cmd: 0x%02X, Len: %u",
                    cfg_.label,
                    deos_node_name(msg.source), msg.source,
                    deos_node_name(msg.destination), msg.destination,
                    deos_class_name(msg.message_class),
                    deos_service_name(msg.service),
                    msg.command, msg.payload_len);
        }
    }
}

void EthUdpTransport::rx_thread_entry(void *p1, void *p2, void *p3) {
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    static_cast<EthUdpTransport *>(p1)->rx_thread();
}

void EthUdpTransport::rx_thread() {
    uint8_t rx_buf[DEOS_MAX_PAYLOAD_LEN + DEOS_UNIVERSAL_HEADER_SIZE + 8U];

    while (1) {
        const int received = zsock_recv(sock_, rx_buf, sizeof(rx_buf), 0);
        if (received < 0) {
            if (errno == ECONNREFUSED || errno == EAGAIN || errno == EWOULDBLOCK) {
                /* Ignore transient ICMP port-unreachable when peer app is restarting */
                continue;
            }
            LOG_ERR("%s UDP recv failed: %d", cfg_.label, errno);
            deos_fault_raise(DEOS_FAULT_ETH_RX_RECV_FAILED, DEOS_FAULT_SEVERITY_ERROR);
            k_msleep(200);
            continue;
        }

        if (received == 0) {
            continue;
        }

        const uint8_t rx_len = rx_buf[0];
        if (rx_len < DEOS_UNIVERSAL_HEADER_SIZE ||
            rx_len > sizeof(rx_buf) - 1U ||
            received != static_cast<int>(rx_len) + 1) {
            LOG_WRN("%s invalid UDP frame (len=%u, rx=%d)", cfg_.label, rx_len, received);
            deos_net_stats_record_crc_error(cfg_.transport_id);
            deos_fault_raise(DEOS_FAULT_ETH_FRAME_DECODE_ERR, DEOS_FAULT_SEVERITY_WARNING);
            continue;
        }

        deos_message_t decoded{};
        const int dec_rc = deos_frame_decode(rx_buf + 1, rx_len, &decoded);
        if (dec_rc != 0) {
            LOG_WRN("%s corrupt DEOS frame (%d)", cfg_.label, dec_rc);
            deos_net_stats_record_crc_error(cfg_.transport_id);
            deos_fault_raise(DEOS_FAULT_FRAME_DECODE_FAILED, DEOS_FAULT_SEVERITY_WARNING);
            continue;
        }

        const int64_t now = k_uptime_get();
        k_mutex_lock(&rx_ts_lock_, K_FOREVER);
        last_rx_ms_ = now;
        k_mutex_unlock(&rx_ts_lock_);

        /*
         * Record verified wire-valid liveness BEFORE dispatching into core so
         * state transitions triggered by this frame (e.g. ROS_BRIDGE sending
         * READY -> ACTIVE) immediately observe fresh link liveness.
         */
        if (cfg_.on_valid_rx_cb) {
            cfg_.on_valid_rx_cb(decoded, now, cfg_.on_valid_rx_ctx);
        }

        deos_feed_message(&decoded, cfg_.transport_id);
    }
}

int EthUdpTransport::init() {
    if (initialized_) {
        return 0;
    }

    struct sockaddr_in peer_addr{};
    peer_addr.sin_family = AF_INET;
    peer_addr.sin_port = htons(cfg_.port);
    if (zsock_inet_pton(AF_INET, cfg_.peer_ipv4, &peer_addr.sin_addr) != 1) {
        LOG_ERR("%s invalid peer IPv4 address: %s", cfg_.label, cfg_.peer_ipv4);
        return -EINVAL;
    }

    sock_ = zsock_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock_ < 0) {
        const int error = errno;
        LOG_ERR("%s failed to create UDP socket: %d", cfg_.label, error);
        deos_fault_raise(DEOS_FAULT_ETH_SOCKET_CREATE_FAILED, DEOS_FAULT_SEVERITY_ERROR);
        return -error;
    }

    struct sockaddr_in bind_addr{};
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    bind_addr.sin_port = htons(cfg_.port);
    if (zsock_bind(sock_, reinterpret_cast<struct sockaddr *>(&bind_addr),
                   sizeof(bind_addr)) < 0) {
        const int error = errno;
        LOG_ERR("%s failed to bind UDP port %u: %d", cfg_.label, cfg_.port, error);
        deos_fault_raise(DEOS_FAULT_ETH_SOCKET_BIND_FAILED, DEOS_FAULT_SEVERITY_ERROR);
        zsock_close(sock_);
        sock_ = -1;
        return -error;
    }

    /* Connected UDP: kernel-level peer filtering + zero per-packet route lookup */
    if (zsock_connect(sock_, reinterpret_cast<struct sockaddr *>(&peer_addr),
                      sizeof(peer_addr)) < 0) {
        const int error = errno;
        LOG_ERR("%s failed to connect UDP peer %s:%u: %d",
                cfg_.label, cfg_.peer_ipv4, cfg_.port, error);
        deos_fault_raise(DEOS_FAULT_ETH_SOCKET_BIND_FAILED, DEOS_FAULT_SEVERITY_ERROR);
        zsock_close(sock_);
        sock_ = -1;
        return -error;
    }

    /* Bound TX wait so a down link never stalls the TX worker thread indefinitely */
    struct timeval snd_tv{};
    snd_tv.tv_sec = 0;
    snd_tv.tv_usec = AppConfig::kUdpSendTimeoutUs;
    (void)zsock_setsockopt(sock_, SOL_SOCKET, SO_SNDTIMEO, &snd_tv, sizeof(snd_tv));

    const int rc = deos_router_register_transport(cfg_.transport_id, cfg_.router_tx_trampoline);
    if (rc != 0) {
        zsock_close(sock_);
        sock_ = -1;
        return rc;
    }

    initialized_ = true;
    LOG_INF("%s UDP initialized (port %u <-> %s:%u)",
            cfg_.label, cfg_.port, cfg_.peer_ipv4, cfg_.port);
    return 0;
}

int EthUdpTransport::start() {
    if (!initialized_) {
        return -EPERM;
    }
    if (started_) {
        return 0;
    }

    k_thread_create(&tx_thread_data_, cfg_.tx_stack, cfg_.tx_stack_size,
                    tx_thread_entry, this, nullptr, nullptr,
                    kThreadPrio, 0, K_NO_WAIT);
    k_thread_name_set(&tx_thread_data_, cfg_.tx_thread_name);

    k_thread_create(&rx_thread_data_, cfg_.rx_stack, cfg_.rx_stack_size,
                    rx_thread_entry, this, nullptr, nullptr,
                    kThreadPrio, 0, K_NO_WAIT);
    k_thread_name_set(&rx_thread_data_, cfg_.rx_thread_name);

    started_ = true;
    return 0;
}
