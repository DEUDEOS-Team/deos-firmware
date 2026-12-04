#pragma once

#include "../ITransport.hpp"
#include <deos/deos.h>
#include <zephyr/kernel.h>
#include <zephyr/net/socket.h>
#include <stddef.h>
#include <stdint.h>

/**
 * @brief Reusable connected-UDP transport for fixed-peer DEOS Ethernet links.
 *
 * Wire format: [len (1 byte)][universal_frame (9..69 bytes)]
 * Uses zsock_bind() + zsock_connect() so the network stack filters non-peer
 * datagrams in-kernel and avoids repeated route/address lookups on TX.
 */
class EthUdpTransport : public ITransport {
public:
    struct Config {
        deos_transport_t transport_id;
        deos_transport_tx_fn_t router_tx_trampoline;
        const char *label;
        const char *tx_thread_name;
        const char *rx_thread_name;
        const char *peer_ipv4;
        uint16_t port;
        k_thread_stack_t *tx_stack;
        size_t tx_stack_size;
        k_thread_stack_t *rx_stack;
        size_t rx_stack_size;
        void (*on_valid_rx_cb)(const deos_message_t &msg, int64_t now_ms, void *ctx);
        void *on_valid_rx_ctx;
    };

    explicit EthUdpTransport(const Config &cfg);
    EthUdpTransport(const EthUdpTransport&) = delete;
    EthUdpTransport& operator=(const EthUdpTransport&) = delete;

    int init() override;
    int start() override;
    int send(const deos_message_t *msg) override;

    int64_t last_rx_ms() const;

private:
    static constexpr size_t kTxQueueSize = 16U;
    static constexpr int    kThreadPrio  = 5;

    void tx_thread();
    void rx_thread();

    static void tx_thread_entry(void *p1, void *p2, void *p3);
    static void rx_thread_entry(void *p1, void *p2, void *p3);

    Config cfg_;
    bool initialized_ = false;
    bool started_ = false;
    int sock_ = -1;

    struct k_thread tx_thread_data_{};
    struct k_thread rx_thread_data_{};
    struct k_msgq tx_q_{};
    alignas(4) char tx_q_buffer_[kTxQueueSize * sizeof(deos_message_t)]{};

    mutable struct k_mutex rx_ts_lock_{};
    int64_t last_rx_ms_ = 0;
};
