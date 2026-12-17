#include <stdint.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/can.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/ring_buffer.h>
#include <deos/deos_can.h>
#include <deos/deos_frame.h>
#include "sd_logger.h"

LOG_MODULE_REGISTER(diagnosis_control_node, LOG_LEVEL_DBG);

#define CAN_RX_QUEUE_SIZE            32
#define UART_MAGIC_1                 0xAA
#define UART_MAGIC_2                 0x55
#define BRIDGE_FLAG_NONE             0x00U
#define BRIDGE_FLAG_ACK_REQ          0x01U
#define BRIDGE_FLAG_IS_ACK           0x02U
#define BRIDGE_WIRE_OVERHEAD         6U
#define DEOS_UNIVERSAL_FRAME_MAX_LEN (DEOS_UNIVERSAL_HEADER_SIZE + DEOS_MAX_PAYLOAD_LEN)
#define BRIDGE_WIRE_MAX_LEN          (BRIDGE_WIRE_OVERHEAD + DEOS_UNIVERSAL_FRAME_MAX_LEN)
#define BRIDGE_TX_RING_SIZE          2048
#define BRIDGE_RX_RING_SIZE          1024
#define HOST_RX_THREAD_STACK_SIZE    2048
#define HOST_RX_THREAD_PRIO          5

K_MSGQ_DEFINE(can_rx_msgq, sizeof(struct can_frame), CAN_RX_QUEUE_SIZE, 4);
RING_BUF_DECLARE(bridge_tx_rb, BRIDGE_TX_RING_SIZE);
RING_BUF_DECLARE(bridge_rx_rb, BRIDGE_RX_RING_SIZE);
K_SEM_DEFINE(bridge_rx_sem, 0, 1);

static atomic_t can_rx_drop_count = ATOMIC_INIT(0);
static atomic_t bridge_tx_drop_count = ATOMIC_INIT(0);
static atomic_t bridge_rx_drop_count = ATOMIC_INIT(0);

static const struct device *can_dev;
static const struct device *uart_bridge;

/* CAN RX ISR: enqueue only, never log or decode here */
static void can_rx_callback(const struct device *dev, struct can_frame *frame, void *user_data)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(user_data);

    if (k_msgq_put(&can_rx_msgq, frame, K_NO_WAIT) != 0)
    {
        atomic_inc(&can_rx_drop_count);
    }
}

/* Non-blocking interrupt-driven CDC ACM ISR for both RX and TX */
static void bridge_uart_isr(const struct device *dev, void *user_data)
{
    ARG_UNUSED(user_data);

    while (true)
    {
        uart_irq_update(dev);
        if (uart_irq_is_pending(dev) <= 0)
        {
            break;
        }
        if (uart_irq_rx_ready(dev))
        {
            uint8_t tmp[64];
            int recv_len = uart_fifo_read(dev, tmp, sizeof(tmp));
            if (recv_len > 0)
            {
                uint32_t written = ring_buf_put(&bridge_rx_rb, tmp, (uint32_t)recv_len);
                if (written < (uint32_t)recv_len)
                {
                    atomic_add(&bridge_rx_drop_count, (atomic_val_t)((uint32_t)recv_len - written));
                }
                k_sem_give(&bridge_rx_sem);
            }
        }

        if (uart_irq_tx_ready(dev))
        {
            uint8_t tmp[64];
            uint32_t avail = ring_buf_peek(&bridge_tx_rb, tmp, sizeof(tmp));
            if (avail > 0)
            {
                int sent = uart_fifo_fill(dev, tmp, (int)avail);
                if (sent > 0)
                {
                    ring_buf_get(&bridge_tx_rb, NULL, (uint32_t)sent);
                }
            }
            else
            {
                uart_irq_tx_disable(dev);
            }
        }
    }
}

/*
 * Non-blocking framed TX over USB CDC ACM (DEOS Linker / LoRa L2 compatible):
 * Wire format: [0xAA][0x55][Flag: 1B][Length: 1B][Payload: Length B][crc_lo][crc_hi]
 * where crc = crc16_itu_t(0xFFFF, [Flag, Length, Payload], 2 + len) (little-endian).
 */
static int send_bridge_packet_uart(uint8_t flag, const uint8_t *payload, size_t len)
{
    if (len > DEOS_UNIVERSAL_FRAME_MAX_LEN || (len > 0U && !payload))
    {
        return -EINVAL;
    }

    uint8_t wire[BRIDGE_WIRE_MAX_LEN];
    wire[0] = UART_MAGIC_1;
    wire[1] = UART_MAGIC_2;
    wire[2] = flag;
    wire[3] = (uint8_t)len;
    if (len > 0U)
    {
        memcpy(&wire[4], payload, len);
    }

    uint16_t crc = crc16_itu_t(0xFFFFU, &wire[2], 2U + len);
    size_t wire_len = BRIDGE_WIRE_OVERHEAD + len;
    wire[4U + len] = (uint8_t)(crc & 0xFFU);
    wire[5U + len] = (uint8_t)((crc >> 8) & 0xFFU);

    /* Ensure whole-frame atomicity so a full ring buffer never writes a partial frame */
    unsigned int key = irq_lock();
    if (ring_buf_space_get(&bridge_tx_rb) < wire_len)
    {
        irq_unlock(key);
        atomic_inc(&bridge_tx_drop_count);
        return -ENOSPC;
    }
    ring_buf_put(&bridge_tx_rb, wire, (uint32_t)wire_len);
    irq_unlock(key);

    uart_irq_tx_enable(uart_bridge);
    return 0;
}

static int send_frame_uart(const uint8_t *universal_frame, size_t len)
{
    if (!universal_frame || len < DEOS_UNIVERSAL_HEADER_SIZE || len > DEOS_UNIVERSAL_FRAME_MAX_LEN)
    {
        return -EINVAL;
    }
    return send_bridge_packet_uart(BRIDGE_FLAG_NONE, universal_frame, len);
}

static int send_ack_uart(uint16_t acked_crc)
{
    uint8_t ack_payload[2] = {
        (uint8_t)(acked_crc & 0xFFU),
        (uint8_t)((acked_crc >> 8) & 0xFFU),
    };
    return send_bridge_packet_uart(BRIDGE_FLAG_IS_ACK, ack_payload, sizeof(ack_payload));
}

typedef enum {
    RX_STATE_MAGIC_1 = 0,
    RX_STATE_MAGIC_2,
    RX_STATE_FLAG,
    RX_STATE_LENGTH,
    RX_STATE_PAYLOAD,
    RX_STATE_CRC_LO,
    RX_STATE_CRC_HI,
} host_rx_state_t;

/*
 * Host (USB CDC ACM) -> CAN-FD bridge thread:
 * Parses [0xAA][0x55][Flag: 1B][Length: 1B][Payload: Length B][crc_lo][crc_hi],
 * verifies CRC-16/CCITT-FALSE over [Flag, Length, Payload], replies with Flag=0x02
 * ACK when Flag=0x01, normalizes GROUND_CONTROL -> DIAG_TOOL for CAN-FD, and transmits.
 */
static void host_rx_thread_fn(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    host_rx_state_t state = RX_STATE_MAGIC_1;
    uint8_t frame_buf[DEOS_UNIVERSAL_FRAME_MAX_LEN];
    size_t frame_pos = 0;
    uint8_t rx_flag = 0;
    uint8_t rx_len = 0;
    uint8_t crc_lo = 0;

    deos_message_t msg;
    struct can_frame tx_frame;

    while (1)
    {
        k_sem_take(&bridge_rx_sem, K_FOREVER);

        atomic_val_t rx_drops = atomic_set(&bridge_rx_drop_count, 0);
        if (rx_drops > 0)
        {
            LOG_WRN("Host CDC RX ring overflow: dropped %ld byte(s)", (long)rx_drops);
        }

        uint8_t b;
        while (ring_buf_get(&bridge_rx_rb, &b, 1) == 1)
        {
            switch (state)
            {
            case RX_STATE_MAGIC_1:
                if (b == UART_MAGIC_1)
                {
                    state = RX_STATE_MAGIC_2;
                }
                break;

            case RX_STATE_MAGIC_2:
                if (b == UART_MAGIC_2)
                {
                    state = RX_STATE_FLAG;
                }
                else if (b != UART_MAGIC_1)
                {
                    state = RX_STATE_MAGIC_1;
                }
                break;

            case RX_STATE_FLAG:
                rx_flag = b;
                state = RX_STATE_LENGTH;
                break;

            case RX_STATE_LENGTH:
                rx_len = b;
                frame_pos = 0;
                if (rx_len > DEOS_UNIVERSAL_FRAME_MAX_LEN)
                {
                    LOG_WRN("Host RX invalid frame length: %u (max %u)",
                            rx_len, (unsigned)DEOS_UNIVERSAL_FRAME_MAX_LEN);
                    state = (b == UART_MAGIC_1) ? RX_STATE_MAGIC_2 : RX_STATE_MAGIC_1;
                }
                else if (rx_len == 0U)
                {
                    state = RX_STATE_CRC_LO;
                }
                else
                {
                    state = RX_STATE_PAYLOAD;
                }
                break;

            case RX_STATE_PAYLOAD:
                frame_buf[frame_pos++] = b;
                if (frame_pos >= rx_len)
                {
                    state = RX_STATE_CRC_LO;
                }
                break;

            case RX_STATE_CRC_LO:
                crc_lo = b;
                state = RX_STATE_CRC_HI;
                break;

            case RX_STATE_CRC_HI:
            {
                uint16_t rx_crc = (uint16_t)crc_lo | ((uint16_t)b << 8);
                uint8_t hdr[2] = { rx_flag, rx_len };
                uint16_t calc_crc = crc16_itu_t(0xFFFFU, hdr, sizeof(hdr));
                if (rx_len > 0U)
                {
                    calc_crc = crc16_itu_t(calc_crc, frame_buf, rx_len);
                }

                if (calc_crc != rx_crc)
                {
                    LOG_WRN("Host RX CRC mismatch: rx=0x%04X calc=0x%04X flag=0x%02X len=%u",
                            rx_crc, calc_crc, rx_flag, rx_len);
                }
                else
                {
                    if (rx_flag == BRIDGE_FLAG_ACK_REQ)
                    {
                        (void)send_ack_uart(rx_crc);
                    }

                    if (rx_flag == BRIDGE_FLAG_IS_ACK)
                    {
                        /* L2 ACK consumed; do not decode or forward to CAN */
                    }
                    else if (rx_len < DEOS_UNIVERSAL_HEADER_SIZE)
                    {
                        LOG_WRN("Host RX frame too short (len=%u)", rx_len);
                    }
                    else if (deos_frame_decode(frame_buf, rx_len, &msg) != 0)
                    {
                        LOG_WRN("Host RX deos_frame_decode failed (len=%u)", rx_len);
                    }
                    else
                    {
                        if (msg.source == DEOS_NODE_GROUND_CONTROL)
                        {
                            msg.source = DEOS_NODE_DIAG_TOOL;
                        }

                        if (deos_can_encode_frame(&msg, &tx_frame) != 0)
                        {
                            LOG_WRN("Host RX deos_can_encode_frame failed");
                        }
                        else
                        {
                            int ret = can_send(can_dev, &tx_frame, K_MSEC(50), NULL, NULL);
                            if (ret != 0)
                            {
                                LOG_WRN("CAN TX failed: %d", ret);
                            }
                            else
                            {
                                sd_logger_enqueue(&msg, true);
                                LOG_DBG("HOST->CAN | src=0x%02X dst=0x%02X cls=%u svc=0x%02X cmd=0x%02X len=%u",
                                        msg.source, msg.destination, msg.message_class,
                                        msg.service, msg.command, msg.payload_len);
                            }
                        }
                    }
                }
                state = RX_STATE_MAGIC_1;
                break;
            }
            }
        }
    }
}

K_THREAD_STACK_DEFINE(host_rx_stack, HOST_RX_THREAD_STACK_SIZE);
static struct k_thread host_rx_thread_data;

int main(void)
{
    can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_can_primary));
    if (!device_is_ready(can_dev))
    {
        LOG_ERR("CAN-FD device is not ready");
        return -ENODEV;
    }

    /* Check bridge CDC ACM readiness before starting CAN */
    uart_bridge = DEVICE_DT_GET(DT_ALIAS(bridge_uart));
    if (!device_is_ready(uart_bridge))
    {
        LOG_ERR("USB CDC ACM bridge device is not ready");
        return -ENODEV;
    }

    int ret = uart_irq_callback_user_data_set(uart_bridge, bridge_uart_isr, NULL);
    if (ret != 0)
    {
        LOG_ERR("Failed to register bridge UART ISR: %d", ret);
        return ret;
    }
    uart_irq_rx_enable(uart_bridge);

    /*
     * Active CAN-FD mode (bidirectional host <-> CAN-FD bridge):
     * - CAN_MODE_FD: 500k nominal / 2M data from overlay
     * - Normal active mode so host-originated frames can be transmitted on CAN-FD
     */
    ret = can_set_mode(can_dev, CAN_MODE_FD);
    if (ret != 0)
    {
        LOG_ERR("Failed to set CAN-FD mode: %d", ret);
        return ret;
    }

    /* Promiscuous 29-bit extended-ID filter to capture all DEOS traffic on the bus */
    const struct can_filter rx_filter = {
        .flags = CAN_FILTER_IDE,
        .id = 0,
        .mask = 0,
    };

    int filter_id = can_add_rx_filter(can_dev, can_rx_callback, NULL, &rx_filter);
    if (filter_id < 0)
    {
        LOG_ERR("Failed to add CAN RX filter: %d", filter_id);
        return filter_id;
    }

    ret = can_start(can_dev);
    if (ret != 0)
    {
        LOG_ERR("Failed to start CAN device: %d", ret);
        return ret;
    }

    k_thread_create(&host_rx_thread_data,
                    host_rx_stack,
                    K_THREAD_STACK_SIZEOF(host_rx_stack),
                    host_rx_thread_fn,
                    NULL, NULL, NULL,
                    HOST_RX_THREAD_PRIO, 0, K_NO_WAIT);
    k_thread_name_set(&host_rx_thread_data, "host_rx");

    /* Optional SPI microSD JSONL logger (non-fatal if no card is inserted) */
    (void)sd_logger_init();

    LOG_INF("DEOS bidirectional CAN-FD <-> USB CDC ACM bridge started (CAN=%s, CDC=%s, SD=%s)",
            can_dev->name, uart_bridge->name, sd_logger_is_active() ? "on" : "off");

    struct can_frame frame;
    deos_message_t msg;
    uint8_t buf[DEOS_UNIVERSAL_FRAME_MAX_LEN];

    while (1)
    {
        if (k_msgq_get(&can_rx_msgq, &frame, K_FOREVER) == 0)
        {
            atomic_val_t can_drops = atomic_set(&can_rx_drop_count, 0);
            if (can_drops > 0)
            {
                LOG_WRN("CAN RX queue overflow: dropped %ld frame(s)", (long)can_drops);
            }

            atomic_val_t tx_drops = atomic_set(&bridge_tx_drop_count, 0);
            if (tx_drops > 0)
            {
                LOG_WRN("Bridge TX ring overflow: dropped %ld frame(s)", (long)tx_drops);
            }

            if (deos_can_decode_frame(&frame, &msg) == 0)
            {
                sd_logger_enqueue(&msg, false);
                int msg_len = deos_frame_encode(&msg, buf, sizeof(buf));

                LOG_DBG("CAN->HOST | src=0x%02X dst=0x%02X cls=%u svc=0x%02X cmd=0x%02X seq=%u len=%u",
                        msg.source, msg.destination, msg.message_class,
                        msg.service, msg.command, msg.sequence, msg.payload_len);

                if (msg_len > 0)
                {
                    send_frame_uart(buf, (size_t)msg_len);
                }
                else
                {
                    LOG_WRN("Encode failed: %d", msg_len);
                }
            }
            else
            {
                LOG_DBG("Raw CAN RX | id=0x%08X flags=0x%02X dlc=%u",
                        frame.id, frame.flags, frame.dlc);
            }
        }
    }

    return 0;
}
