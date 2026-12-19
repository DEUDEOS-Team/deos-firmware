#pragma once

#include "../ITransport.hpp"
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/ring_buffer.h>

/**
 * @brief Non-blocking User USB CDC ACM diagnostic & traffic-mirror transport.
 *
 * Uses the exact same L2 framing as apps/diagnosis_control_node, uart_lora,
 * and tools/can_diagnostics_web:
 *   [0xAA][0x55][Flag: 1B][Length: 1B][Payload: Length B][CRC16_LO][CRC16_HI]
 * where CRC16 = crc16_itu_t(0xFFFF, [Flag, Length, Payload...]) (little-endian).
 *
 * Designed as a hot-pluggable best-effort diagnostic port:
 *   - When USB is unplugged or no host is reading, TX frames drop silently and
 *     atomically without blocking the router, tripping IWDG, or raising faults.
 *   - Incoming host frames feed DEOS core on DEOS_TRANSPORT_USB_CDC so they can
 *     be routed to any local or remote transport (CAN-FD, Ethernet, LoRa, Local).
 */
class UsbCdcTransport final : public ITransport {
public:
    explicit UsbCdcTransport(deos_transport_tx_fn_t router_tx_trampoline);
    ~UsbCdcTransport() override = default;

    UsbCdcTransport(const UsbCdcTransport &) = delete;
    UsbCdcTransport &operator=(const UsbCdcTransport &) = delete;

    int init() override;
    int start() override;
    int send(const deos_message_t *msg) override;

private:
    static constexpr size_t kTxQueueSize = 32U;
    static constexpr size_t kTxRingSize  = 2048U;
    static constexpr size_t kRxRingSize  = 1024U;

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
    void queue_ack(uint16_t acked_crc);
    void send_wire_packet(uint8_t flag, const uint8_t *payload, size_t len);

    static void tx_thread_entry(void *p1, void *p2, void *p3);
    static void rx_thread_entry(void *p1, void *p2, void *p3);
    static void uart_isr_cb(const struct device *dev, void *user_data);

    deos_transport_tx_fn_t router_tx_trampoline_;
    const struct device *uart_dev_ = nullptr;
    bool initialized_ = false;
    bool started_ = false;

    struct ring_buf rx_rb_{};
    uint8_t rx_rb_buffer_[kRxRingSize]{};

    struct ring_buf tx_rb_{};
    uint8_t tx_rb_buffer_[kTxRingSize]{};

    struct k_msgq tx_q_{};
    alignas(4) char tx_q_buffer_[kTxQueueSize * sizeof(TxItem)]{};

    struct k_sem rx_sem_{};
    atomic_t rx_drop_count_ = ATOMIC_INIT(0);
    atomic_t tx_drop_count_ = ATOMIC_INIT(0);
};
