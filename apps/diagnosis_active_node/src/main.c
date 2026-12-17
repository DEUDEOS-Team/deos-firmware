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
#include <deos/deos_codec.h>
#include <deos/deos_frame.h>
#include "sd_logger.h"

LOG_MODULE_REGISTER(diagnosis_active_node, LOG_LEVEL_INF);

#define DIAG_LOCAL_NODE_ID           DEOS_NODE_DIAG_TOOL
#define IMU_SUB_INTERVAL_MS          100U   /* 10 Hz (set 20U for 50 Hz) */
#define IMU_SUB_LEASE_TTL_S          10U    /* Auto-expires if diag node disconnects */
#define IMU_SUB_INITIAL_DELAY_MS     500U
#define IMU_SUB_RENEW_PERIOD_MS      5000U  /* Renew at half-TTL for seamless recovery */
#define FAULT_SWEEP_STEP_DELAY_MS    150U   /* Stagger unicast GET_FAULTS across nodes */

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
static atomic_t local_tx_seq = ATOMIC_INIT(0);

static const struct device *can_dev;
static const struct device *uart_bridge;
static struct k_work_delayable imu_sub_work;
static struct k_work_delayable fault_sweep_work;
static K_MUTEX_DEFINE(fault_sweep_lock);

/*
 * All queryable DEOS vehicle nodes on the CAN-FD bus (and main_node-hosted IMU).
 * Per ICD_Fault_Management (GET_FAULTS 0x02), each node only answers unicast
 * requests addressed to its own node_id, so an all-node command fans out one
 * unicast REQUEST / DIAGNOSTIC (0x06) / GET_FAULTS (0x02) per node.
 */
static const deos_node_id_t fault_sweep_targets[] = {
    DEOS_NODE_MAIN_STM32,
    DEOS_NODE_TRACTION,
    DEOS_NODE_STEERING,
    DEOS_NODE_BRAKE,
    DEOS_NODE_IMU,
    DEOS_NODE_BMS_MAIN,
    DEOS_NODE_BMS_AUX,
    DEOS_NODE_BMS_GATEWAY,
};
static size_t fault_sweep_index;
static bool fault_sweep_active;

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

/*
 * Active DEOS TX helper for locally originated diagnostic commands/requests
 * (e.g. SUBSCRIBE to DEOS_NODE_IMU as DEOS_NODE_DIAG_TOOL).
 */
static int send_deos_message_can(const deos_message_t *msg)
{
    struct can_frame tx_frame;
    int ret = deos_can_encode_frame(msg, &tx_frame);
    if (ret != 0)
    {
        LOG_WRN("Local CAN encode failed: %d", ret);
        return ret;
    }

    ret = can_send(can_dev, &tx_frame, K_MSEC(50), NULL, NULL);
    if (ret != 0)
    {
        LOG_WRN("Local CAN TX failed (dst=0x%02X svc=0x%02X cmd=0x%02X): %d",
                msg->destination, msg->service, msg->command, ret);
        return ret;
    }

    sd_logger_enqueue(msg, true);

    /* Mirror locally originated TX frames to USB CDC ACM so the web UI observes them too */
    uint8_t uframe[DEOS_UNIVERSAL_FRAME_MAX_LEN];
    int ulen = deos_frame_encode(msg, uframe, sizeof(uframe));
    if (ulen > 0)
    {
        (void)send_frame_uart(uframe, (size_t)ulen);
    }

    return 0;
}

static void imu_subscribe_work_handler(struct k_work *work)
{
    ARG_UNUSED(work);

    deos_message_t sub_msg;
    memset(&sub_msg, 0, sizeof(sub_msg));
    sub_msg.priority = DEOS_PRIO_CONFIG;
    sub_msg.message_class = DEOS_CLASS_REQUEST;
    sub_msg.service = DEOS_SERVICE_SYSTEM;
    sub_msg.destination = DEOS_NODE_IMU;
    sub_msg.source = DIAG_LOCAL_NODE_ID;
    sub_msg.version = DEOS_PROTOCOL_VERSION;
    sub_msg.sequence = (uint8_t)(atomic_inc(&local_tx_seq) & 0xFF);
    sub_msg.command = DEOS_CMD_SYSTEM_SUBSCRIBE;

    struct deos_subscribe_req_payload req;
    req.target_service = (uint8_t)DEOS_SERVICE_SENSORS;
    req.target_command = (uint8_t)DEOS_CMD_SENSOR_IMU_DATA;
    deos_put_u16_le((uint8_t *)&req.interval_ms, IMU_SUB_INTERVAL_MS);
    deos_put_u16_le((uint8_t *)&req.lease_ttl_s, IMU_SUB_LEASE_TTL_S);

    memcpy(sub_msg.payload, &req, sizeof(req));
    sub_msg.payload_len = (uint8_t)sizeof(req);

    if (send_deos_message_can(&sub_msg) == 0)
    {
        LOG_INF("Sent IMU SUBSCRIBE (0x%02X -> 0x%02X, interval=%u ms, ttl=%u s)",
                sub_msg.source, sub_msg.destination,
                IMU_SUB_INTERVAL_MS, IMU_SUB_LEASE_TTL_S);
    }

    k_work_reschedule(&imu_sub_work, K_MSEC(IMU_SUB_RENEW_PERIOD_MS));
}

static int send_get_faults_request(deos_node_id_t target)
{
    deos_message_t req_msg;
    memset(&req_msg, 0, sizeof(req_msg));
    req_msg.priority = DEOS_PRIO_LOW;
    req_msg.message_class = DEOS_CLASS_REQUEST;
    req_msg.service = DEOS_SERVICE_DIAGNOSTIC;
    req_msg.destination = target;
    req_msg.source = DIAG_LOCAL_NODE_ID;
    req_msg.version = DEOS_PROTOCOL_VERSION;
    req_msg.sequence = (uint8_t)(atomic_inc(&local_tx_seq) & 0xFF);
    req_msg.command = DEOS_CMD_DIAG_GET_FAULTS;
    req_msg.payload_len = 0;

    return send_deos_message_can(&req_msg);
}

static void fault_sweep_work_handler(struct k_work *work)
{
    ARG_UNUSED(work);

    deos_node_id_t target = DEOS_NODE_INVALID;
    bool should_send = false;
    bool has_more = false;

    k_mutex_lock(&fault_sweep_lock, K_FOREVER);
    if (fault_sweep_active && fault_sweep_index < ARRAY_SIZE(fault_sweep_targets))
    {
        target = fault_sweep_targets[fault_sweep_index++];
        should_send = true;
        has_more = (fault_sweep_index < ARRAY_SIZE(fault_sweep_targets));
        if (!has_more)
        {
            fault_sweep_active = false;
        }
    }
    else
    {
        fault_sweep_active = false;
    }
    k_mutex_unlock(&fault_sweep_lock);

    if (should_send)
    {
        if (send_get_faults_request(target) == 0)
        {
            LOG_INF("Sent GET_FAULTS request -> 0x%02X (%s)",
                    target, deos_node_name(target));
        }
    }

    if (has_more)
    {
        k_work_reschedule(&fault_sweep_work, K_MSEC(FAULT_SWEEP_STEP_DELAY_MS));
    }
}

static void trigger_fault_sweep_all(void)
{
    k_mutex_lock(&fault_sweep_lock, K_FOREVER);
    fault_sweep_index = 0;
    fault_sweep_active = true;
    k_mutex_unlock(&fault_sweep_lock);

    LOG_INF("Starting on-command GET_FAULTS sweep across all %u vehicle nodes",
            (unsigned)ARRAY_SIZE(fault_sweep_targets));
    k_work_reschedule(&fault_sweep_work, K_NO_WAIT);
}

static inline int abs_i16(int16_t v)
{
    return (v < 0) ? -(int)v : (int)v;
}

static inline const char *sign_i16(int16_t v)
{
    return (v < 0) ? "-" : "+";
}

static void handle_local_rx_diagnostics(const deos_message_t *msg)
{
    if (msg->source == DEOS_NODE_IMU &&
        msg->destination == DIAG_LOCAL_NODE_ID &&
        msg->message_class == DEOS_CLASS_RESPONSE &&
        msg->service == DEOS_SERVICE_SYSTEM &&
        msg->command == DEOS_CMD_SYSTEM_SUBSCRIBE &&
        msg->payload_len >= sizeof(struct deos_subscribe_resp_payload))
    {
        uint8_t result = msg->payload[0];
        uint8_t target_svc = msg->payload[1];
        uint8_t target_cmd = msg->payload[2];
        uint16_t actual_ms = deos_get_u16_le(&msg->payload[3]);
        LOG_INF("IMU SUBSCRIBE ACK: result=%u svc=0x%02X cmd=0x%02X actual_interval=%u ms",
                result, target_svc, target_cmd, actual_ms);
        return;
    }

    if (msg->source == DEOS_NODE_IMU &&
        msg->message_class == DEOS_CLASS_STATUS &&
        msg->service == DEOS_SERVICE_SENSORS &&
        msg->command == DEOS_CMD_SENSOR_IMU_DATA &&
        msg->payload_len >= sizeof(struct deos_sensor_imu_payload))
    {
        int16_t accel_x = deos_get_i16_le(&msg->payload[0]);
        int16_t accel_y = deos_get_i16_le(&msg->payload[2]);
        int16_t accel_z = deos_get_i16_le(&msg->payload[4]);
        int16_t gyro_x  = deos_get_i16_le(&msg->payload[6]);
        int16_t gyro_y  = deos_get_i16_le(&msg->payload[8]);
        int16_t gyro_z  = deos_get_i16_le(&msg->payload[10]);
        int16_t mag_x   = deos_get_i16_le(&msg->payload[12]);
        int16_t mag_y   = deos_get_i16_le(&msg->payload[14]);
        int16_t mag_z   = deos_get_i16_le(&msg->payload[16]);

        int ax = abs_i16(accel_x), ay = abs_i16(accel_y), az = abs_i16(accel_z);
        int gx = abs_i16(gyro_x),  gy = abs_i16(gyro_y),  gz = abs_i16(gyro_z);

        LOG_INF("IMU | ACC=(%s%d.%02d,%s%d.%02d,%s%d.%02d)m/s2 "
                "GYRO=(%s%d.%02d,%s%d.%02d,%s%d.%02d)dps MAG=(%d,%d,%d)uT",
                sign_i16(accel_x), ax / 100, ax % 100,
                sign_i16(accel_y), ay / 100, ay % 100,
                sign_i16(accel_z), az / 100, az % 100,
                sign_i16(gyro_x),  gx / 100, gx % 100,
                sign_i16(gyro_y),  gy / 100, gy % 100,
                sign_i16(gyro_z),  gz / 100, gz % 100,
                (int)mag_x, (int)mag_y, (int)mag_z);
        return;
    }

    if (msg->service == DEOS_SERVICE_DIAGNOSTIC &&
        msg->command == DEOS_CMD_DIAG_GET_FAULTS &&
        msg->payload_len >= sizeof(struct deos_diagnostic_fault_payload))
    {
        uint16_t fault_id = deos_get_u16_le(&msg->payload[0]);
        if (fault_id == DEOS_FAULT_ID_END_OF_LIST)
        {
            LOG_INF("FAULT LIST END | src=0x%02X (%s)",
                    msg->source, deos_node_name(msg->source));
        }
        else
        {
            uint8_t severity = msg->payload[2];
            uint8_t state = msg->payload[3];
            uint16_t count = deos_get_u16_le(&msg->payload[4]);
            uint32_t last_ms = deos_get_u32_le(&msg->payload[6]);
            LOG_WRN("FAULT | src=0x%02X (%s) id=0x%04X (%s) sev=%s state=%u cnt=%u t=%u ms",
                    msg->source, deos_node_name(msg->source),
                    fault_id, deos_fault_name(fault_id),
                    deos_fault_severity_name((deos_fault_severity_t)severity),
                    state, count, last_ms);
        }
    }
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
                            msg.source = DIAG_LOCAL_NODE_ID;
                        }

                        if (msg.message_class == DEOS_CLASS_REQUEST &&
                            msg.service == DEOS_SERVICE_DIAGNOSTIC &&
                            msg.command == DEOS_CMD_DIAG_GET_FAULTS &&
                            (msg.destination == DEOS_NODE_CAN_BROADCAST ||
                             msg.destination == DEOS_NODE_GLOBAL_BROADCAST ||
                             msg.destination == DIAG_LOCAL_NODE_ID))
                        {
                            /*
                             * On-command all-node fault sweep: expand broadcast GET_FAULTS
                             * into staggered unicast GET_FAULTS requests per ICD_Fault_Management.
                             */
                            trigger_fault_sweep_all();
                        }
                        else if (msg.message_class == DEOS_CLASS_REQUEST &&
                                 msg.service == DEOS_SERVICE_DIAGNOSTIC &&
                                 msg.command == DEOS_CMD_DIAG_GET_FAULTS)
                        {
                            /* On-command single-node GET_FAULTS (normalize source to DIAG_TOOL & mirror) */
                            msg.source = DIAG_LOCAL_NODE_ID;
                            if (send_deos_message_can(&msg) == 0)
                            {
                                LOG_INF("Host GET_FAULTS -> 0x%02X (%s)",
                                        msg.destination, deos_node_name(msg.destination));
                            }
                        }
                        else if (deos_can_encode_frame(&msg, &tx_frame) != 0)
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
     * Active CAN-FD mode (bidirectional host <-> CAN-FD bridge + active DIAG_TOOL):
     * - CAN_MODE_FD: 500k nominal / 2M data from overlay
     * - Normal active mode so both host-originated and local DIAG_TOOL frames transmit on CAN-FD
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

    /* Schedule active IMU subscription as DEOS_NODE_DIAG_TOOL (0xF0) with periodic lease renewal */
    k_work_init_delayable(&imu_sub_work, imu_subscribe_work_handler);
    k_work_schedule(&imu_sub_work, K_MSEC(IMU_SUB_INITIAL_DELAY_MS));

    /* Initialize on-command all-node GET_FAULTS sweep work (triggered by host command) */
    k_work_init_delayable(&fault_sweep_work, fault_sweep_work_handler);

    LOG_INF("DEOS Active Diagnostic Node (0x%02X) started (CAN=%s, CDC=%s, SD=%s, IMU sub=%u ms, faults=on-demand)",
            DIAG_LOCAL_NODE_ID, can_dev->name, uart_bridge->name,
            sd_logger_is_active() ? "on" : "off", IMU_SUB_INTERVAL_MS);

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
                handle_local_rx_diagnostics(&msg);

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
