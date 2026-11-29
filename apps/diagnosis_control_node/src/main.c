#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <deos/deos_can.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/uart.h>
#include <deos/deos_frame.h>

LOG_MODULE_REGISTER(diagnosis_control_node, LOG_LEVEL_DBG);

#define CAN_RX_QUEUE_SIZE 32

K_MSGQ_DEFINE(can_rx_msgq, sizeof(struct can_frame), CAN_RX_QUEUE_SIZE, 4);
static atomic_t rx_drop_count = ATOMIC_INIT(0);

/* ISR context: enqueue only, never log or decode here */
static void can_rx_callback(const struct device *dev, struct can_frame *frame, void *user_data)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(user_data);

    if (k_msgq_put(&can_rx_msgq, frame, K_NO_WAIT) != 0)
    {
        atomic_inc(&rx_drop_count);
    }
}

int main(void)
{
    const struct device *can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_can_primary));
    if (!device_is_ready(can_dev))
    {
        LOG_ERR("CAN-FD device is not ready");
        return -ENODEV;
    }

    /*
     * Passive CAN-FD listen-only mode:
     * - CAN_MODE_FD: receive CAN-FD frames (500k nominal / 2M data from overlay)
     * - CAN_MODE_LISTENONLY: silent mode — no ACKs or error frames injected on bus
     * - No CAN_MODE_LOOPBACK: TX is NOT internally rewired to RX
     */
    int ret = can_set_mode(can_dev, CAN_MODE_FD | CAN_MODE_LISTENONLY);
    if (ret != 0)
    {
        LOG_ERR("Failed to set CAN-FD listen-only mode: %d", ret);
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

    LOG_INF("CAN-FD passive sniffer started on %s (listen-only, no ACK, no loopback)",
            can_dev->name);

    const struct device *uart_bridge = DEVICE_DT_GET(DT_ALIAS(bridge_uart));
    if (!device_is_ready(uart_bridge))
    {
        LOG_ERR("UART bridge device is not ready");
        return -ENODEV;
    }

    struct can_frame frame;
    deos_message_t msg;
    uint8_t buf[70];
    while (1)
    {
        if (k_msgq_get(&can_rx_msgq, &frame, K_FOREVER) == 0)
        {
            atomic_val_t drops = atomic_set(&rx_drop_count, 0);
            if (drops > 0)
            {
                LOG_WRN("CAN RX queue overflow: dropped %ld frame(s)", (long)drops);
            }
            
            if (deos_can_decode_frame(&frame, &msg) == 0)
            {
                int msg_len = deos_frame_encode(&msg, buf, 70);

                LOG_INF("DEOS RX | src=0x%02X dst=0x%02X cls=%u svc=0x%02X cmd=0x%02X seq=%u len=%u",
                        msg.source, msg.destination, msg.message_class,
                        msg.service, msg.command, msg.sequence, msg.payload_len);

                for (int i = 0; i < msg_len; i++)
                {
                     uart_poll_out(uart_bridge, buf[i]);
                }

                if (msg_len < 0) 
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