#pragma once

#include "../ITransport.hpp"
#include <zephyr/kernel.h>

class EthTextual : public ITransport {
public:
    static EthTextual& getInstance();

    int init() override;
    int start() override;
    int send(const deos_message_t *msg) override;

private:
    EthTextual();
    ~EthTextual() = default;

    EthTextual(const EthTextual&) = delete;
    EthTextual& operator=(const EthTextual&) = delete;

    void tx_thread();
    void server_thread();

    static void tx_thread_entry(void *p1, void *p2, void *p3);
    static void server_thread_entry(void *p1, void *p2, void *p3);
    static int tx_callback(const deos_message_t *msg);

    bool m_initialized = false;
    bool m_started = false;
    int m_active_client_sock = -1;
    mutable struct k_mutex m_sock_lock;

    struct k_msgq m_tx_q;
    char m_tx_q_buffer[16 * sizeof(deos_message_t)];
};
