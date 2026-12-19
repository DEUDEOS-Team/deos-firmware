#include "uart_lora.hpp"

#include <deos/deos.h>
#include <deos/deos_fault.h>
#include <deos/deos_frame.h>
#include <errno.h>
#include <string.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/crc.h>

#define LORA_AUX_NODE DT_NODELABEL(lora_aux)
static const struct gpio_dt_spec aux_pin = GPIO_DT_SPEC_GET(LORA_AUX_NODE, gpios);

LOG_MODULE_REGISTER(uart_lora, LOG_LEVEL_INF);

#define LORA_TX_QUEUE_SIZE        16
#define LORA_RX_THREAD_STACK_SIZE 3072
#define LORA_TX_THREAD_STACK_SIZE 2048
#define LORA_THREAD_PRIO          5
#define RX_RING_BUF_SIZE          1024
#define TX_RING_BUF_SIZE          512
#define ISR_CHUNK_SIZE            32

/* Framing Constants */
#define LORA_MAGIC_1      0xAAU
#define LORA_MAGIC_2      0x55U
#define LORA_FLAG_NONE    0x00U
#define LORA_FLAG_ACK_REQ 0x01U
#define LORA_FLAG_IS_ACK  0x02U
#define LORA_MAX_PAYLOAD  100U

static K_KERNEL_STACK_DEFINE(lora_rx_stack, LORA_RX_THREAD_STACK_SIZE);
static K_KERNEL_STACK_DEFINE(lora_tx_stack, LORA_TX_THREAD_STACK_SIZE);
static struct k_thread lora_rx_thread_data;
static struct k_thread lora_tx_thread_data;

UartLora::UartLora(deos_transport_tx_fn_t router_tx_trampoline)
    : m_router_tx_trampoline(router_tx_trampoline),
      m_uart_dev(DEVICE_DT_GET(DT_ALIAS(lora_uart))) {
    ring_buf_init(&m_rx_rb, RX_RING_BUF_SIZE, m_rx_rb_buffer);
    ring_buf_init(&m_tx_rb, TX_RING_BUF_SIZE, m_tx_rb_buffer);
    k_msgq_init(&m_tx_q, m_tx_q_buffer, sizeof(TxItem), LORA_TX_QUEUE_SIZE);
    k_sem_init(&m_rx_sem, 0, K_SEM_MAX_LIMIT);
    k_sem_init(&m_tx_space_sem, 0, 1);
}

int UartLora::send(const deos_message_t *msg) {
    if (!msg) {
        return -EINVAL;
    }
    if (!m_initialized) {
        return -ENODEV;
    }

    TxItem item{};
    item.kind = TxItemKind::DEOS_MESSAGE;
    item.msg = *msg;

    if (k_msgq_put(&m_tx_q, &item, K_NO_WAIT) != 0) {
        LOG_WRN("LoRa TX queue full, dropping message");
        deos_net_stats_record_drop_queue_full(DEOS_TRANSPORT_UART_LORA);
        deos_fault_raise(DEOS_FAULT_LORA_TX_QUEUE_FULL, DEOS_FAULT_SEVERITY_WARNING);
        return -ENOSPC;
    }
    return 0;
}

void UartLora::queue_ack(uint16_t crc) {
    TxItem item{};
    item.kind = TxItemKind::ACK_FRAME;
    item.ack_crc = crc;

    if (k_msgq_put(&m_tx_q, &item, K_NO_WAIT) != 0) {
        LOG_WRN("LoRa TX queue full, dropping ACK for CRC 0x%04X", crc);
        deos_net_stats_record_drop_queue_full(DEOS_TRANSPORT_UART_LORA);
        deos_fault_raise(DEOS_FAULT_LORA_TX_QUEUE_FULL, DEOS_FAULT_SEVERITY_WARNING);
    }
}

void UartLora::uart_isr_cb(const struct device *dev, void *user_data) {
    auto *instance = static_cast<UartLora *>(user_data);
    bool wake_rx = false;

    uart_irq_update(dev);

    if (uart_irq_rx_ready(dev)) {
        uint8_t chunk[ISR_CHUNK_SIZE];
        int n;
        while ((n = uart_fifo_read(dev, chunk, sizeof(chunk))) > 0) {
            const uint32_t written = ring_buf_put(&instance->m_rx_rb, chunk,
                                                  static_cast<uint32_t>(n));
            if (written < static_cast<uint32_t>(n)) {
                atomic_set(&instance->m_rx_overflow, 1);
            }
            wake_rx = true;
        }
    }

    /* Non-blocking interrupt-driven UART TX drain (eliminates busy-wait uart_poll_out) */
    if (uart_irq_tx_ready(dev)) {
        uint8_t *tx_data = nullptr;
        const uint32_t avail = ring_buf_get_claim(&instance->m_tx_rb, &tx_data, ISR_CHUNK_SIZE);
        if (avail > 0U) {
            const int sent = uart_fifo_fill(dev, tx_data, static_cast<int>(avail));
            const uint32_t consumed = (sent > 0) ? static_cast<uint32_t>(sent) : 0U;
            ring_buf_get_finish(&instance->m_tx_rb, consumed);
            if (consumed > 0U) {
                k_sem_give(&instance->m_tx_space_sem);
            }
        } else {
            ring_buf_get_finish(&instance->m_tx_rb, 0U);
            uart_irq_tx_disable(dev);
        }
    }

    /* Never log inside ISR: defer UART error reporting to rx_thread */
    const int err = uart_err_check(dev);
    if (err != 0) {
        atomic_or(&instance->m_uart_err, err);
        wake_rx = true;
    }

    if (wake_rx) {
        k_sem_give(&instance->m_rx_sem);
    }
}

void UartLora::send_lora_frame(uint8_t flag, const uint8_t *payload, uint8_t len) {
    /* Assemble complete frame on stack and stream via interrupt-driven TX ring buffer */
    uint8_t wire[LORA_MAX_PAYLOAD + 6U];
    wire[0] = LORA_MAGIC_1;
    wire[1] = LORA_MAGIC_2;
    wire[2] = flag;
    wire[3] = len;

    uint16_t crc = crc16_itu_t(0xFFFFU, &flag, 1U);
    crc = crc16_itu_t(crc, &len, 1U);
    if (len > 0U && payload != nullptr) {
        memcpy(&wire[4], payload, len);
        crc = crc16_itu_t(crc, payload, len);
    }
    wire[4U + len] = static_cast<uint8_t>(crc & 0xFFU);
    wire[5U + len] = static_cast<uint8_t>((crc >> 8) & 0xFFU);

    const uint32_t total = static_cast<uint32_t>(len) + 6U;
    uint32_t offset = 0U;

    while (offset < total) {
        const uint32_t written = ring_buf_put(&m_tx_rb, &wire[offset], total - offset);
        if (written > 0U) {
            offset += written;
            uart_irq_tx_enable(m_uart_dev);
        } else {
            uart_irq_tx_enable(m_uart_dev);
            if (k_sem_take(&m_tx_space_sem, K_MSEC(50)) != 0) {
                LOG_WRN("LoRa UART TX ring buffer stalled, dropping remainder");
                deos_net_stats_record_drop_queue_full(DEOS_TRANSPORT_UART_LORA);
                deos_fault_raise(DEOS_FAULT_LORA_TX_QUEUE_FULL, DEOS_FAULT_SEVERITY_WARNING);
                break;
            }
        }
    }
}

void UartLora::send_deos_lora(uint8_t flag, const deos_message_t *msg) {
    uint8_t buf[LORA_MAX_PAYLOAD];
    const int encoded_len = deos_frame_encode(msg, buf, sizeof(buf));
    if (encoded_len > 0) {
        send_lora_frame(flag, buf, static_cast<uint8_t>(encoded_len));
    } else {
        LOG_ERR("Failed to encode universal frame: %d", encoded_len);
        deos_fault_raise(DEOS_FAULT_INTERNAL_SOFTWARE_ERROR, DEOS_FAULT_SEVERITY_ERROR);
    }
}

void UartLora::tx_thread_entry(void *p1, void *p2, void *p3) {
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    static_cast<UartLora *>(p1)->tx_thread();
}

void UartLora::tx_thread() {
    TxItem item{};
    LOG_INF("LoRa TX Thread started (interrupt-driven TX + fast CRC16-ITU-T)");

    while (1) {
        if (k_msgq_get(&m_tx_q, &item, K_FOREVER) != 0) {
            continue;
        }

        if (item.kind == TxItemKind::ACK_FRAME) {
            const uint8_t ack_payload[2] = {
                static_cast<uint8_t>(item.ack_crc & 0xFFU),
                static_cast<uint8_t>((item.ack_crc >> 8) & 0xFFU),
            };
            send_lora_frame(LORA_FLAG_IS_ACK, ack_payload, sizeof(ack_payload));
            LOG_DBG("LoRa ACK TX queued (CRC 0x%04X)", item.ack_crc);
        } else {
            send_deos_lora(LORA_FLAG_NONE, &item.msg);
            LOG_DBG("LoRa TX: [%s (0x%02X) -> %s (0x%02X)] Class: %s, Svc: %s, Cmd: 0x%02X, Len: %u",
                    deos_node_name(item.msg.source), item.msg.source,
                    deos_node_name(item.msg.destination), item.msg.destination,
                    deos_class_name(item.msg.message_class),
                    deos_service_name(item.msg.service),
                    item.msg.command, item.msg.payload_len);
        }
    }
}

void UartLora::rx_thread_entry(void *p1, void *p2, void *p3) {
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    static_cast<UartLora *>(p1)->rx_thread();
}

void UartLora::rx_thread() {
    LOG_INF("LoRa RX Thread started");

    enum class RxState : uint8_t {
        WAIT_MAGIC1,
        WAIT_MAGIC2,
        WAIT_FLAG,
        WAIT_LENGTH,
        WAIT_PAYLOAD,
        WAIT_CRC1,
        WAIT_CRC2,
    };

    RxState rx_state = RxState::WAIT_MAGIC1;
    uint8_t rx_len = 0;
    uint8_t rx_flag = 0;
    uint8_t rx_buf[LORA_MAX_PAYLOAD];
    uint8_t rx_idx = 0;
    uint16_t rx_crc = 0;

    while (1) {
        if (atomic_cas(&m_rx_overflow, 1, 0)) {
            LOG_WRN("LoRa RX ring buffer overflow");
            deos_net_stats_record_drop_queue_full(DEOS_TRANSPORT_UART_LORA);
            deos_fault_raise(DEOS_FAULT_LORA_RX_BUFFER_OVERFLOW, DEOS_FAULT_SEVERITY_WARNING);
        }

        const atomic_val_t uart_err = atomic_set(&m_uart_err, 0);
        if (uart_err != 0) {
            LOG_WRN("LoRa UART error flags cleared: 0x%lx", static_cast<unsigned long>(uart_err));
            deos_fault_raise(DEOS_FAULT_LORA_UART_HW_ERR, DEOS_FAULT_SEVERITY_WARNING);
        }

        uint8_t c;
        if (ring_buf_get(&m_rx_rb, &c, 1U) == 1U) {
            switch (rx_state) {
            case RxState::WAIT_MAGIC1:
                if (c == LORA_MAGIC_1) {
                    rx_state = RxState::WAIT_MAGIC2;
                }
                break;

            case RxState::WAIT_MAGIC2:
                if (c == LORA_MAGIC_2) {
                    rx_state = RxState::WAIT_FLAG;
                } else if (c != LORA_MAGIC_1) {
                    rx_state = RxState::WAIT_MAGIC1;
                }
                break;

            case RxState::WAIT_FLAG:
                rx_flag = c;
                rx_state = RxState::WAIT_LENGTH;
                break;

            case RxState::WAIT_LENGTH:
                rx_len = c;
                rx_idx = 0;
                if (rx_len > LORA_MAX_PAYLOAD) {
                    rx_state = RxState::WAIT_MAGIC1;
                } else if (rx_len == 0U) {
                    rx_state = RxState::WAIT_CRC1;
                } else {
                    rx_state = RxState::WAIT_PAYLOAD;
                }
                break;

            case RxState::WAIT_PAYLOAD:
                rx_buf[rx_idx++] = c;
                if (rx_idx >= rx_len) {
                    rx_state = RxState::WAIT_CRC1;
                }
                break;

            case RxState::WAIT_CRC1:
                rx_crc = c;
                rx_state = RxState::WAIT_CRC2;
                break;

            case RxState::WAIT_CRC2: {
                rx_crc |= static_cast<uint16_t>(c) << 8;

                uint16_t calc_crc = crc16_itu_t(0xFFFFU, &rx_flag, 1U);
                calc_crc = crc16_itu_t(calc_crc, &rx_len, 1U);
                if (rx_len > 0U) {
                    calc_crc = crc16_itu_t(calc_crc, rx_buf, rx_len);
                }

                if (calc_crc == rx_crc) {
                    if (rx_flag == LORA_FLAG_ACK_REQ) {
                        queue_ack(calc_crc);
                    }

                    if (rx_flag != LORA_FLAG_IS_ACK) {
                        if (rx_len >= DEOS_UNIVERSAL_HEADER_SIZE) {
                            deos_feed_frame(rx_buf, rx_len, DEOS_TRANSPORT_UART_LORA);
                        } else {
                            LOG_WRN("LoRa frame too short for DEOS header (len=%u)", rx_len);
                            deos_net_stats_record_crc_error(DEOS_TRANSPORT_UART_LORA);
                            deos_fault_raise(DEOS_FAULT_LORA_FRAME_MALFORMED,
                                             DEOS_FAULT_SEVERITY_WARNING);
                        }
                    }
                } else {
                    LOG_WRN("LoRa CRC mismatch (calc=0x%04X, rx=0x%04X, flag=0x%02X, len=%u)",
                            calc_crc, rx_crc, rx_flag, rx_len);
                    deos_net_stats_record_crc_error(DEOS_TRANSPORT_UART_LORA);
                    deos_fault_raise(DEOS_FAULT_LORA_CRC_MISMATCH, DEOS_FAULT_SEVERITY_WARNING);
                }

                rx_state = RxState::WAIT_MAGIC1;
                break;
            }
            }
        } else {
            k_sem_take(&m_rx_sem, K_FOREVER);
        }
    }
}

int UartLora::init() {
    if (m_initialized) {
        return 0;
    }

    if (!device_is_ready(m_uart_dev)) {
        LOG_ERR("LoRa UART device not ready!");
        deos_fault_raise(DEOS_FAULT_LORA_DEV_NOT_READY, DEOS_FAULT_SEVERITY_ERROR);
        return -ENODEV;
    }

    if (!gpio_is_ready_dt(&aux_pin)) {
        LOG_WRN("LoRa AUX pin not ready");
        deos_fault_raise(DEOS_FAULT_LORA_AUX_NOT_READY, DEOS_FAULT_SEVERITY_WARNING);
    } else {
        gpio_pin_configure_dt(&aux_pin, GPIO_INPUT);
    }

    const int rc = deos_router_register_transport(DEOS_TRANSPORT_UART_LORA, m_router_tx_trampoline);
    if (rc != 0) {
        return rc;
    }

    m_initialized = true;
    LOG_INF("LoRa UART interface initialized");
    return 0;
}

int UartLora::start() {
    if (!m_initialized) {
        return -EPERM;
    }
    if (m_started) {
        return 0;
    }

    uart_irq_callback_user_data_set(m_uart_dev, uart_isr_cb, this);
    uart_irq_rx_enable(m_uart_dev);
    uart_irq_err_enable(m_uart_dev);

    k_thread_create(&lora_tx_thread_data, lora_tx_stack,
                    K_KERNEL_STACK_SIZEOF(lora_tx_stack),
                    tx_thread_entry, this, nullptr, nullptr,
                    LORA_THREAD_PRIO, 0, K_NO_WAIT);
    k_thread_name_set(&lora_tx_thread_data, "lora_tx");

    k_thread_create(&lora_rx_thread_data, lora_rx_stack,
                    K_KERNEL_STACK_SIZEOF(lora_rx_stack),
                    rx_thread_entry, this, nullptr, nullptr,
                    LORA_THREAD_PRIO, 0, K_NO_WAIT);
    k_thread_name_set(&lora_rx_thread_data, "lora_rx");

    m_started = true;
    return 0;
}
