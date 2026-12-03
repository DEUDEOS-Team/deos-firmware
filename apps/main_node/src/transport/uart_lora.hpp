#pragma once

#include "../ITransport.hpp"
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/ring_buffer.h>
#include <stdint.h>

class UartLora : public ITransport {
public:
    explicit UartLora(deos_transport_tx_fn_t router_tx_trampoline);
    ~UartLora() override = default;

    UartLora(const UartLora&) = delete;
    UartLora& operator=(const UartLora&) = delete;

    int init() override;
    int start() override;
    int send(const deos_message_t *msg) override;

private:
    enum class TxItemKind : uint8_t {
        DEOS_MESSAGE = 0,
        ACK_FRAME,
    };

    struct TxItem {
        TxItemKind kind;
        union {
            deos_message_t msg;
            uint16_t ack_crc;
        };
    };

    void tx_thread();
    void rx_thread();

    void queue_ack(uint16_t crc);
    void send_lora_frame(uint8_t flag, const uint8_t *payload, uint8_t len);
    void send_deos_lora(uint8_t flag, const deos_message_t *msg);

    static void tx_thread_entry(void *p1, void *p2, void *p3);
    static void rx_thread_entry(void *p1, void *p2, void *p3);
    static void uart_isr_cb(const struct device *dev, void *user_data);

    deos_transport_tx_fn_t m_router_tx_trampoline;
    const struct device *m_uart_dev;
    bool m_initialized = false;
    bool m_started = false;

    struct ring_buf m_rx_rb;
    uint8_t m_rx_rb_buffer[1024];

    struct ring_buf m_tx_rb;
    uint8_t m_tx_rb_buffer[512];

    struct k_msgq m_tx_q;
    alignas(4) char m_tx_q_buffer[16 * sizeof(TxItem)];

    struct k_sem m_rx_sem;
    struct k_sem m_tx_space_sem;
    atomic_t m_rx_overflow = ATOMIC_INIT(0);
    atomic_t m_uart_err = ATOMIC_INIT(0);
};
