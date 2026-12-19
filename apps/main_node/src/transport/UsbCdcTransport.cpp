#include "UsbCdcTransport.hpp"

#include <deos/deos.h>
#include <deos/deos_frame.h>
#include <errno.h>
#include <string.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/irq.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/crc.h>

LOG_MODULE_REGISTER(usb_cdc_trp, LOG_LEVEL_INF);

namespace {

constexpr uint8_t kMagic1             = 0xAAU;
constexpr uint8_t kMagic2             = 0x55U;
constexpr uint8_t kFlagNone           = 0x00U;
constexpr uint8_t kFlagAckReq         = 0x01U;
constexpr uint8_t kFlagIsAck          = 0x02U;
constexpr size_t  kWireOverhead       = 6U;
constexpr size_t  kUniversalMaxLen    = DEOS_UNIVERSAL_HEADER_SIZE + DEOS_MAX_PAYLOAD_LEN;
constexpr size_t  kWireMaxLen         = kWireOverhead + kUniversalMaxLen;
constexpr size_t  kIsrChunkSize       = 64U;
constexpr size_t  kTxThreadStackSize  = 2048U;
constexpr size_t  kRxThreadStackSize  = 3072U;
constexpr int     kThreadPrio         = 5;

K_KERNEL_STACK_DEFINE(usb_cdc_tx_stack, kTxThreadStackSize);
K_KERNEL_STACK_DEFINE(usb_cdc_rx_stack, kRxThreadStackSize);
struct k_thread usb_cdc_tx_thread_data;
struct k_thread usb_cdc_rx_thread_data;

} // namespace

UsbCdcTransport::UsbCdcTransport(deos_transport_tx_fn_t router_tx_trampoline)
    : router_tx_trampoline_(router_tx_trampoline) {
#if DT_NODE_HAS_STATUS(DT_ALIAS(usb_diag_uart), okay)
    uart_dev_ = DEVICE_DT_GET(DT_ALIAS(usb_diag_uart));
#endif
    ring_buf_init(&rx_rb_, kRxRingSize, rx_rb_buffer_);
    ring_buf_init(&tx_rb_, kTxRingSize, tx_rb_buffer_);
    k_msgq_init(&tx_q_, tx_q_buffer_, sizeof(TxItem), kTxQueueSize);
    k_sem_init(&rx_sem_, 0, 1);
}

int UsbCdcTransport::send(const deos_message_t *msg) {
    if (!msg) {
        return -EINVAL;
    }
    if (!initialized_ || !uart_dev_) {
        return 0;
    }

    TxItem item{};
    item.kind = TxItemKind::DEOS_MESSAGE;
    item.msg = *msg;

    if (k_msgq_put(&tx_q_, &item, K_NO_WAIT) != 0) {
        /* Best-effort diagnostic tap: drop silently when host is absent or slow */
        atomic_inc(&tx_drop_count_);
        deos_net_stats_record_drop_queue_full(DEOS_TRANSPORT_USB_CDC);
    }
    return 0;
}

void UsbCdcTransport::queue_ack(uint16_t acked_crc) {
    TxItem item{};
    item.kind = TxItemKind::ACK_FRAME;
    item.ack_crc = acked_crc;

    if (k_msgq_put(&tx_q_, &item, K_NO_WAIT) != 0) {
        atomic_inc(&tx_drop_count_);
        deos_net_stats_record_drop_queue_full(DEOS_TRANSPORT_USB_CDC);
    }
}

void UsbCdcTransport::uart_isr_cb(const struct device *dev, void *user_data) {
    auto *self = static_cast<UsbCdcTransport *>(user_data);

    while (true) {
        uart_irq_update(dev);
        if (uart_irq_is_pending(dev) <= 0) {
            break;
        }

        if (uart_irq_rx_ready(dev)) {
            uint8_t tmp[kIsrChunkSize];
            const int recv_len = uart_fifo_read(dev, tmp, sizeof(tmp));
            if (recv_len > 0) {
                const uint32_t written = ring_buf_put(&self->rx_rb_, tmp,
                                                      static_cast<uint32_t>(recv_len));
                if (written < static_cast<uint32_t>(recv_len)) {
                    atomic_add(&self->rx_drop_count_,
                               static_cast<atomic_val_t>(static_cast<uint32_t>(recv_len) - written));
                }
                k_sem_give(&self->rx_sem_);
            }
        }

        if (uart_irq_tx_ready(dev)) {
            uint8_t tmp[kIsrChunkSize];
            const uint32_t avail = ring_buf_peek(&self->tx_rb_, tmp, sizeof(tmp));
            if (avail > 0U) {
                const int sent = uart_fifo_fill(dev, tmp, static_cast<int>(avail));
                if (sent > 0) {
                    (void)ring_buf_get(&self->tx_rb_, nullptr, static_cast<uint32_t>(sent));
                }
            } else {
                uart_irq_tx_disable(dev);
            }
        }
    }
}

void UsbCdcTransport::send_wire_packet(uint8_t flag, const uint8_t *payload, size_t len) {
    if (!uart_dev_ || len > kUniversalMaxLen || (len > 0U && !payload)) {
        return;
    }

    uint8_t wire[kWireMaxLen];
    wire[0] = kMagic1;
    wire[1] = kMagic2;
    wire[2] = flag;
    wire[3] = static_cast<uint8_t>(len);
    if (len > 0U) {
        memcpy(&wire[4], payload, len);
    }

    const uint16_t crc = crc16_itu_t(0xFFFFU, &wire[2], 2U + len);
    const size_t wire_len = kWireOverhead + len;
    wire[4U + len] = static_cast<uint8_t>(crc & 0xFFU);
    wire[5U + len] = static_cast<uint8_t>((crc >> 8) & 0xFFU);

    /* Whole-frame atomicity: never emit partial frames when USB host is disconnected */
    const unsigned int key = irq_lock();
    if (ring_buf_space_get(&tx_rb_) < wire_len) {
        irq_unlock(key);
        atomic_inc(&tx_drop_count_);
        deos_net_stats_record_drop_queue_full(DEOS_TRANSPORT_USB_CDC);
        return;
    }
    (void)ring_buf_put(&tx_rb_, wire, static_cast<uint32_t>(wire_len));
    irq_unlock(key);

    uart_irq_tx_enable(uart_dev_);
}

void UsbCdcTransport::tx_thread_entry(void *p1, void *p2, void *p3) {
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    static_cast<UsbCdcTransport *>(p1)->tx_thread();
}

void UsbCdcTransport::tx_thread() {
    TxItem item{};
    uint8_t frame_buf[kUniversalMaxLen];
    LOG_INF("User USB CDC ACM TX Thread started");

    while (1) {
        if (k_msgq_get(&tx_q_, &item, K_FOREVER) != 0) {
            continue;
        }

        if (item.kind == TxItemKind::ACK_FRAME) {
            const uint8_t ack_payload[2] = {
                static_cast<uint8_t>(item.ack_crc & 0xFFU),
                static_cast<uint8_t>((item.ack_crc >> 8) & 0xFFU),
            };
            send_wire_packet(kFlagIsAck, ack_payload, sizeof(ack_payload));
            continue;
        }

        const int encoded_len = deos_frame_encode(&item.msg, frame_buf, sizeof(frame_buf));
        if (encoded_len > 0) {
            send_wire_packet(kFlagNone, frame_buf, static_cast<size_t>(encoded_len));
        } else {
            LOG_DBG("USB CDC failed to encode universal frame: %d", encoded_len);
        }
    }
}

void UsbCdcTransport::rx_thread_entry(void *p1, void *p2, void *p3) {
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    static_cast<UsbCdcTransport *>(p1)->rx_thread();
}

void UsbCdcTransport::rx_thread() {
    LOG_INF("User USB CDC ACM RX Thread started");

    enum class RxState : uint8_t {
        MAGIC_1 = 0,
        MAGIC_2,
        FLAG,
        LENGTH,
        PAYLOAD,
        CRC_LO,
        CRC_HI,
    };

    RxState state = RxState::MAGIC_1;
    uint8_t frame_buf[kUniversalMaxLen];
    size_t frame_pos = 0U;
    uint8_t rx_flag = 0U;
    uint8_t rx_len = 0U;
    uint8_t crc_lo = 0U;
    deos_message_t msg{};

    while (1) {
        k_sem_take(&rx_sem_, K_FOREVER);

        const atomic_val_t rx_drops = atomic_set(&rx_drop_count_, 0);
        if (rx_drops > 0) {
            deos_net_stats_record_drop_queue_full(DEOS_TRANSPORT_USB_CDC);
            LOG_WRN("User USB CDC RX ring overflow: dropped %ld byte(s)",
                    static_cast<long>(rx_drops));
        }

        uint8_t b = 0U;
        while (ring_buf_get(&rx_rb_, &b, 1U) == 1U) {
            switch (state) {
            case RxState::MAGIC_1:
                if (b == kMagic1) {
                    state = RxState::MAGIC_2;
                }
                break;

            case RxState::MAGIC_2:
                if (b == kMagic2) {
                    state = RxState::FLAG;
                } else if (b != kMagic1) {
                    state = RxState::MAGIC_1;
                }
                break;

            case RxState::FLAG:
                rx_flag = b;
                state = RxState::LENGTH;
                break;

            case RxState::LENGTH:
                rx_len = b;
                frame_pos = 0U;
                if (rx_len > kUniversalMaxLen) {
                    deos_net_stats_record_crc_error(DEOS_TRANSPORT_USB_CDC);
                    LOG_WRN("USB CDC RX invalid frame length: %u (max %u)",
                            rx_len, static_cast<unsigned>(kUniversalMaxLen));
                    state = (b == kMagic1) ? RxState::MAGIC_2 : RxState::MAGIC_1;
                } else if (rx_len == 0U) {
                    state = RxState::CRC_LO;
                } else {
                    state = RxState::PAYLOAD;
                }
                break;

            case RxState::PAYLOAD:
                frame_buf[frame_pos++] = b;
                if (frame_pos >= rx_len) {
                    state = RxState::CRC_LO;
                }
                break;

            case RxState::CRC_LO:
                crc_lo = b;
                state = RxState::CRC_HI;
                break;

            case RxState::CRC_HI: {
                const uint16_t rx_crc = static_cast<uint16_t>(crc_lo) |
                                        (static_cast<uint16_t>(b) << 8);
                const uint8_t hdr[2] = {rx_flag, rx_len};
                uint16_t calc_crc = crc16_itu_t(0xFFFFU, hdr, sizeof(hdr));
                if (rx_len > 0U) {
                    calc_crc = crc16_itu_t(calc_crc, frame_buf, rx_len);
                }

                if (calc_crc != rx_crc) {
                    deos_net_stats_record_crc_error(DEOS_TRANSPORT_USB_CDC);
                    LOG_WRN("USB CDC RX CRC mismatch: rx=0x%04X calc=0x%04X flag=0x%02X len=%u",
                            rx_crc, calc_crc, rx_flag, rx_len);
                } else {
                    if (rx_flag == kFlagAckReq) {
                        queue_ack(rx_crc);
                    }

                    if (rx_flag == kFlagIsAck) {
                        /* L2 ACK consumed; do not decode as DEOS message */
                    } else if (rx_len < DEOS_UNIVERSAL_HEADER_SIZE) {
                        deos_net_stats_record_crc_error(DEOS_TRANSPORT_USB_CDC);
                        LOG_WRN("USB CDC RX frame too short (len=%u)", rx_len);
                    } else if (deos_frame_decode(frame_buf, rx_len, &msg) != 0) {
                        deos_net_stats_record_crc_error(DEOS_TRANSPORT_USB_CDC);
                        LOG_WRN("USB CDC RX deos_frame_decode failed (len=%u)", rx_len);
                    } else {
                        deos_feed_message(&msg, DEOS_TRANSPORT_USB_CDC);
                    }
                }
                state = RxState::MAGIC_1;
                break;
            }
            }
        }
    }
}

int UsbCdcTransport::init() {
    if (initialized_) {
        return 0;
    }

    if (!uart_dev_ || !device_is_ready(uart_dev_)) {
        LOG_ERR("User USB CDC ACM device (usb-diag-uart) is not ready");
        return -ENODEV;
    }

    const int isr_rc = uart_irq_callback_user_data_set(uart_dev_, uart_isr_cb, this);
    if (isr_rc != 0) {
        LOG_ERR("Failed to register User USB CDC ISR: %d", isr_rc);
        return isr_rc;
    }

    const int reg_rc = deos_router_register_transport(DEOS_TRANSPORT_USB_CDC,
                                                      router_tx_trampoline_);
    if (reg_rc != 0) {
        LOG_ERR("Failed to register USB_CDC transport with DEOS router: %d", reg_rc);
        return reg_rc;
    }

    initialized_ = true;
    LOG_INF("User USB CDC ACM transport initialized (%s)", uart_dev_->name);
    return 0;
}

int UsbCdcTransport::start() {
    if (!initialized_) {
        return -ENODEV;
    }
    if (started_) {
        return 0;
    }

    uart_irq_rx_enable(uart_dev_);

    k_thread_create(&usb_cdc_tx_thread_data, usb_cdc_tx_stack,
                    K_KERNEL_STACK_SIZEOF(usb_cdc_tx_stack),
                    tx_thread_entry, this, nullptr, nullptr,
                    kThreadPrio, 0, K_NO_WAIT);
    k_thread_name_set(&usb_cdc_tx_thread_data, "usb_cdc_tx");

    k_thread_create(&usb_cdc_rx_thread_data, usb_cdc_rx_stack,
                    K_KERNEL_STACK_SIZEOF(usb_cdc_rx_stack),
                    rx_thread_entry, this, nullptr, nullptr,
                    kThreadPrio, 0, K_NO_WAIT);
    k_thread_name_set(&usb_cdc_rx_thread_data, "usb_cdc_rx");

    started_ = true;
    return 0;
}
