/*
 * DEOS Dummy CAN - Brake ECU Bench Test Controller (NUCLEO-H563ZI)
 *
 * Compatible wire-for-wire with apps/brake_can_test (Classic CAN 500 kbps,
 * 29-bit Extended IDs, 50 ms periodic command stream):
 *   TX CMD    : ID 0x00831203 (DLC=5) [0x01, flags, target_lo, target_hi, counter]
 *   TX PING   : ID 0x01C01203 (DLC=0)
 *   RX PONG   : ID 0x01C00312 (DLC=1) [0x09]
 *   RX STATUS : ID 0x0C830012 (DLC=8) [0x81, status, stroke_lo/hi, target_lo/hi, faults, last_cnt]
 *
 * Hardware pin mapping matches apps/main_node on NUCLEO-H563ZI:
 *   FDCAN1 RX = PD0, TX = PD1
 *   User Button = sw0 (PC13): toggles 0% <-> 100% brake
 *   LEDs = led0 (Green), led1 (Yellow), led2 (Red)
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/can.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>

LOG_MODULE_REGISTER(dummy_can, LOG_LEVEL_INF);

/* --- Protocol constants matching apps/brake_can_test/include/brake_can.h --- */
#define BRAKE_CMD_SET_TARGET    0x01U
#define BRAKE_CMD_STATUS_MARKER 0x81U
#define BRAKE_FLAG_NONE         0x00U
#define BRAKE_FLAG_EMERGENCY    0x01U
#define BRAKE_FLAG_RESET        0x02U

#define BRAKE_CAN_CMD_ID        0x00831203UL
#define BRAKE_CAN_STATUS_ID     0x0C830012UL
#define BRAKE_CAN_PING_ID       0x01C01203UL
#define BRAKE_CAN_PONG_ID       0x01C00312UL

#define BRAKE_STATUS_STANDBY    0U
#define BRAKE_STATUS_NORMAL     1U
#define BRAKE_STATUS_EMERGENCY  2U
#define BRAKE_STATUS_CAN_LOST   3U
#define BRAKE_STATUS_FAULT      4U

/* Timing constants */
#define LOOP_PERIOD_MS          10U
#define CMD_TX_PERIOD_MS        50U  /* brake_can_test timeout is 200 ms */
#define STATUS_LOG_PERIOD_MS    500U
#define STATUS_STALE_MS         500U
#define BUTTON_DEBOUNCE_MS      40U
#define RESET_BURST_FRAMES      5U   /* 5 x 50 ms = 250 ms RESET pulse, then 0% normal */

/* Hardware devices */
static const struct device *const can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_can_primary));
static const struct device *const console_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));

static const struct gpio_dt_spec led_green  = GPIO_DT_SPEC_GET_OR(DT_ALIAS(led0), gpios, {0});
static const struct gpio_dt_spec led_yellow = GPIO_DT_SPEC_GET_OR(DT_ALIAS(led1), gpios, {0});
static const struct gpio_dt_spec led_red    = GPIO_DT_SPEC_GET_OR(DT_ALIAS(led2), gpios, {0});
static const struct gpio_dt_spec user_btn   = GPIO_DT_SPEC_GET_OR(DT_ALIAS(sw0), gpios, {0});

CAN_MSGQ_DEFINE(can_rx_q, 16);

static atomic_t g_can_bus_off = ATOMIC_INIT(0);

/* Active command state */
struct tx_cmd_state {
    bool     stream_enabled;
    uint8_t  flags;
    uint16_t target_pct;      /* 0..10000 (0.00% .. 100.00%) */
    uint8_t  counter;
    uint8_t  reset_remaining; /* >0: sending RESET burst before returning to 0% normal */
};

/* Last received brake ECU telemetry */
struct rx_brake_status {
    bool     valid;
    uint32_t last_rx_ms;
    uint8_t  status;
    int16_t  measured_stroke_pct;
    int16_t  target_stroke_pct;
    uint8_t  fault_bits;
    uint8_t  last_accepted_counter;
};

static struct tx_cmd_state g_cmd = {
    .stream_enabled = true,
    .flags = BRAKE_FLAG_NONE,
    .target_pct = 0U,
    .counter = 0U,
    .reset_remaining = 0U,
};

static struct rx_brake_status g_rx_status = {0};
static uint32_t g_last_ping_ms = 0U;
static bool g_ping_pending = false;
static uint32_t g_tx_error_count = 0U;

static const char *brake_status_name(uint8_t status)
{
    switch (status) {
    case BRAKE_STATUS_STANDBY:   return "STANDBY";
    case BRAKE_STATUS_NORMAL:    return "NORMAL";
    case BRAKE_STATUS_EMERGENCY: return "EMERGENCY";
    case BRAKE_STATUS_CAN_LOST:  return "CAN_LOST";
    case BRAKE_STATUS_FAULT:     return "FAULT";
    default:                     return "UNKNOWN";
    }
}

static void print_help(void)
{
    LOG_INF("==========================================================");
    LOG_INF(" DEOS Dummy CAN -> Brake Test Controller (Classic CAN 500k)");
    LOG_INF(" FDCAN1 Pins: PD0 (RX) / PD1 (TX) | TX ID: 0x%08lX", (unsigned long)BRAKE_CAN_CMD_ID);
    LOG_INF("----------------------------------------------------------");
    LOG_INF("  [0] Freni BIRAK   (0%%, normal)");
    LOG_INF("  [1] TAM FREN      (100%%, normal)");
    LOG_INF("  [2] HAFIF FREN    (30%%, normal)");
    LOG_INF("  [3] YUKSEK FREN   (70%%, normal)");
    LOG_INF("  [e] ACIL FREN     (80%%, EMERGENCY flag - latch)");
    LOG_INF("  [r] RESET + BIRAK (RESET flag 250 ms -> 0%% normal)");
    LOG_INF("  [p] PING gonder   (ID 0x%08lX -> PONG 0x%08lX)",
            (unsigned long)BRAKE_CAN_PING_ID, (unsigned long)BRAKE_CAN_PONG_ID);
    LOG_INF("  [x] CAN akisini KES (CAN_LOST failsafe testi)");
    LOG_INF("  [h] Bu yardim menusunu goster");
    LOG_INF("  [Mavi Buton sw0]  0%% <-> 100%% toggle");
    LOG_INF("==========================================================");
}

static void can_state_change_cb(const struct device *dev, enum can_state state,
                                struct can_bus_err_cnt err_cnt, void *user_data)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(err_cnt);
    ARG_UNUSED(user_data);

    atomic_set(&g_can_bus_off, (state == CAN_STATE_BUS_OFF) ? 1 : 0);
}

static void init_gpio(void)
{
    if (led_green.port && gpio_is_ready_dt(&led_green)) {
        (void)gpio_pin_configure_dt(&led_green, GPIO_OUTPUT_INACTIVE);
    }
    if (led_yellow.port && gpio_is_ready_dt(&led_yellow)) {
        (void)gpio_pin_configure_dt(&led_yellow, GPIO_OUTPUT_INACTIVE);
    }
    if (led_red.port && gpio_is_ready_dt(&led_red)) {
        (void)gpio_pin_configure_dt(&led_red, GPIO_OUTPUT_INACTIVE);
    }
    if (user_btn.port && gpio_is_ready_dt(&user_btn)) {
        (void)gpio_pin_configure_dt(&user_btn, GPIO_INPUT);
    }
}

static int init_can(void)
{
    if (!device_is_ready(can_dev)) {
        LOG_ERR("CAN device is not ready");
        return -ENODEV;
    }

    int rc = can_set_mode(can_dev, CAN_MODE_NORMAL);
    if (rc != 0) {
        LOG_ERR("Failed to set CAN_MODE_NORMAL: %d", rc);
        return rc;
    }

    can_set_state_change_callback(can_dev, can_state_change_cb, NULL);

    struct can_filter status_filter = {
        .id = BRAKE_CAN_STATUS_ID,
        .mask = CAN_EXT_ID_MASK,
        .flags = CAN_FILTER_IDE,
    };
    int fid_status = can_add_rx_filter_msgq(can_dev, &can_rx_q, &status_filter);
    if (fid_status < 0) {
        LOG_ERR("Failed to add STATUS RX filter: %d", fid_status);
        return fid_status;
    }

    struct can_filter pong_filter = {
        .id = BRAKE_CAN_PONG_ID,
        .mask = CAN_EXT_ID_MASK,
        .flags = CAN_FILTER_IDE,
    };
    int fid_pong = can_add_rx_filter_msgq(can_dev, &can_rx_q, &pong_filter);
    if (fid_pong < 0) {
        LOG_ERR("Failed to add PONG RX filter: %d", fid_pong);
        return fid_pong;
    }

    rc = can_start(can_dev);
    if (rc != 0) {
        LOG_ERR("Failed to start CAN controller: %d", rc);
        return rc;
    }

    LOG_INF("CAN started (%s, Classic CAN 500 kbps, filters=%d,%d)",
            can_dev->name, fid_status, fid_pong);
    return 0;
}

static void send_ping(uint32_t now_ms)
{
    struct can_frame frame = {
        .id = BRAKE_CAN_PING_ID,
        .flags = CAN_FRAME_IDE,
        .dlc = 0U,
    };

    int rc = can_send(can_dev, &frame, K_MSEC(20), NULL, NULL);
    if (rc == 0) {
        g_last_ping_ms = now_ms;
        g_ping_pending = true;
        LOG_INF("[TX PING] -> Brake ECU (ID 0x%08lX)", (unsigned long)BRAKE_CAN_PING_ID);
    } else {
        LOG_WRN("[TX PING] Failed: %d (check wiring / termination / loopback=n on brake)", rc);
    }
}

static void send_brake_command(void)
{
    if (!g_cmd.stream_enabled) {
        return;
    }

    uint8_t tx_flags = g_cmd.flags;
    uint16_t tx_target = g_cmd.target_pct;

    if (g_cmd.reset_remaining > 0U) {
        tx_flags = BRAKE_FLAG_RESET;
        tx_target = 0U;
        g_cmd.reset_remaining--;
        if (g_cmd.reset_remaining == 0U) {
            g_cmd.flags = BRAKE_FLAG_NONE;
            g_cmd.target_pct = 0U;
            LOG_INF("[CMD] RESET tamamlandi -> normal 0%% (fren birakildi)");
        }
    }

    struct can_frame frame = {
        .id = BRAKE_CAN_CMD_ID,
        .flags = CAN_FRAME_IDE,
        .dlc = 5U,
    };
    frame.data[0] = BRAKE_CMD_SET_TARGET;
    frame.data[1] = tx_flags;
    frame.data[2] = (uint8_t)(tx_target & 0xFFU);
    frame.data[3] = (uint8_t)((tx_target >> 8) & 0xFFU);
    frame.data[4] = g_cmd.counter;

    int rc = can_send(can_dev, &frame, K_MSEC(20), NULL, NULL);
    if (rc == 0) {
        g_cmd.counter++;
        g_tx_error_count = 0U;
    } else {
        g_tx_error_count++;
        if (g_tx_error_count == 1U || (g_tx_error_count % 20U) == 0U) {
            LOG_WRN("[TX CMD] can_send failed (%d) x%u (hatta ACK veren baska node var mi?)",
                    rc, g_tx_error_count);
        }
    }
}

static void set_normal_target(uint16_t target_pct, const char *label)
{
    g_cmd.stream_enabled = true;
    g_cmd.reset_remaining = 0U;
    g_cmd.flags = BRAKE_FLAG_NONE;
    g_cmd.target_pct = target_pct;
    LOG_INF("[CMD] %s -> hedef=%u%% (raw=%u, flags=0x00)",
            label, (unsigned)(target_pct / 100U), (unsigned)target_pct);
}

static void handle_key(unsigned char key, uint32_t now_ms)
{
    switch (key) {
    case '0':
        set_normal_target(0U, "FRENI BIRAK");
        break;
    case '1':
        set_normal_target(10000U, "TAM FREN");
        break;
    case '2':
        set_normal_target(3000U, "HAFIF FREN");
        break;
    case '3':
        set_normal_target(7000U, "YUKSEK FREN");
        break;
    case 'e':
    case 'E':
        g_cmd.stream_enabled = true;
        g_cmd.reset_remaining = 0U;
        g_cmd.flags = BRAKE_FLAG_EMERGENCY;
        g_cmd.target_pct = 8000U;
        LOG_WRN("[CMD] ACIL FREN (EMERGENCY) -> hedef=80%% (flags=0x01, latch)");
        break;
    case 'r':
    case 'R':
        g_cmd.stream_enabled = true;
        g_cmd.flags = BRAKE_FLAG_RESET;
        g_cmd.target_pct = 0U;
        g_cmd.reset_remaining = RESET_BURST_FRAMES;
        LOG_INF("[CMD] RESET gonderiliyor (flags=0x02, hedef=0%%)...");
        break;
    case 'p':
    case 'P':
        send_ping(now_ms);
        break;
    case 'x':
    case 'X':
        g_cmd.stream_enabled = false;
        g_cmd.reset_remaining = 0U;
        LOG_WRN("[CMD] CAN komut akisi DURDURULDU (brake ECU 200 ms sonra CAN_LOST'a dusecek)");
        break;
    case 'h':
    case 'H':
    case '?':
        print_help();
        break;
    default:
        break;
    }
}

static void poll_console(uint32_t now_ms)
{
    if (!device_is_ready(console_dev)) {
        return;
    }

    unsigned char key = 0;
    while (uart_poll_in(console_dev, &key) == 0) {
        handle_key(key, now_ms);
    }
}

static void poll_button(uint32_t now_ms)
{
    static int last_raw = 0;
    static int stable_state = 0;
    static uint32_t last_change_ms = 0U;

    if (!user_btn.port || !gpio_is_ready_dt(&user_btn)) {
        return;
    }

    int raw = gpio_pin_get_dt(&user_btn);
    if (raw < 0) {
        return;
    }

    if (raw != last_raw) {
        last_raw = raw;
        last_change_ms = now_ms;
    }

    if ((now_ms - last_change_ms) >= BUTTON_DEBOUNCE_MS && raw != stable_state) {
        stable_state = raw;
        if (stable_state == 1) {
            if (!g_cmd.stream_enabled || g_cmd.target_pct == 0U) {
                set_normal_target(10000U, "BUTON -> TAM FREN");
            } else {
                set_normal_target(0U, "BUTON -> FRENI BIRAK");
            }
        }
    }
}

static void process_can_rx(uint32_t now_ms, uint32_t *next_status_log_ms)
{
    struct can_frame frame;

    while (k_msgq_get(&can_rx_q, &frame, K_NO_WAIT) == 0) {
        if (frame.id == BRAKE_CAN_PONG_ID) {
            if (g_ping_pending) {
                LOG_INF("[RX PONG] Brake ECU yanit verdi! RTT=%u ms (data0=0x%02X)",
                        (unsigned)(now_ms - g_last_ping_ms),
                        (frame.dlc > 0U) ? frame.data[0] : 0U);
                g_ping_pending = false;
            } else {
                LOG_INF("[RX PONG] Brake ECU PONG (dlc=%u)", frame.dlc);
            }
            continue;
        }

        if (frame.id == BRAKE_CAN_STATUS_ID && frame.dlc == 8U &&
            frame.data[0] == BRAKE_CMD_STATUS_MARKER) {
            uint8_t status = frame.data[1];
            int16_t stroke = (int16_t)((uint16_t)frame.data[2] | ((uint16_t)frame.data[3] << 8));
            int16_t target = (int16_t)((uint16_t)frame.data[4] | ((uint16_t)frame.data[5] << 8));
            uint8_t faults = frame.data[6];
            uint8_t last_cnt = frame.data[7];

            bool changed = (!g_rx_status.valid ||
                            g_rx_status.status != status ||
                            g_rx_status.target_stroke_pct != target ||
                            g_rx_status.fault_bits != faults);

            g_rx_status.valid = true;
            g_rx_status.last_rx_ms = now_ms;
            g_rx_status.status = status;
            g_rx_status.measured_stroke_pct = stroke;
            g_rx_status.target_stroke_pct = target;
            g_rx_status.fault_bits = faults;
            g_rx_status.last_accepted_counter = last_cnt;

            if (changed || (int32_t)(now_ms - *next_status_log_ms) >= 0) {
                LOG_INF("[RX BRAKE] Durum=%s (%u) | Strok=%d%% | Hedef=%d%% | Ariza=0x%02X | Cnt=%u",
                        brake_status_name(status), status, (int)stroke, (int)target,
                        faults, last_cnt);
                *next_status_log_ms = now_ms + STATUS_LOG_PERIOD_MS;
            }
        }
    }
}

static void update_leds(uint32_t now_ms)
{
    bool link_ok = g_rx_status.valid && ((now_ms - g_rx_status.last_rx_ms) <= STATUS_STALE_MS);
    bool fault_or_emerg = (atomic_get(&g_can_bus_off) != 0) ||
                          (g_cmd.flags == BRAKE_FLAG_EMERGENCY) ||
                          (g_tx_error_count >= 5U) ||
                          (link_ok && (g_rx_status.status == BRAKE_STATUS_FAULT ||
                                       g_rx_status.status == BRAKE_STATUS_EMERGENCY ||
                                       g_rx_status.status == BRAKE_STATUS_CAN_LOST));

    bool green_on  = g_cmd.stream_enabled && (link_ok ? true : ((now_ms % 1000U) < 500U));
    bool yellow_on = g_cmd.stream_enabled && (g_cmd.target_pct > 0U);
    bool red_on    = fault_or_emerg;

    if (led_green.port && gpio_is_ready_dt(&led_green)) {
        (void)gpio_pin_set_dt(&led_green, green_on ? 1 : 0);
    }
    if (led_yellow.port && gpio_is_ready_dt(&led_yellow)) {
        (void)gpio_pin_set_dt(&led_yellow, yellow_on ? 1 : 0);
    }
    if (led_red.port && gpio_is_ready_dt(&led_red)) {
        (void)gpio_pin_set_dt(&led_red, red_on ? 1 : 0);
    }
}

int main(void)
{
    init_gpio();

    int rc = init_can();
    if (rc != 0) {
        LOG_ERR("CAN initialization failed (%d); halting.", rc);
        if (led_red.port && gpio_is_ready_dt(&led_red)) {
            (void)gpio_pin_set_dt(&led_red, 1);
        }
        return rc;
    }

    print_help();
    LOG_INF("Baslangic durumu: 0%% (fren birakik) 50 ms periyotla gonderiliyor.");

    uint32_t now_ms = k_uptime_get_32();
    uint32_t next_tx_ms = now_ms;
    uint32_t next_status_log_ms = now_ms;
    bool prev_bus_off = false;

    while (true) {
        now_ms = k_uptime_get_32();

        bool bus_off = (atomic_get(&g_can_bus_off) != 0);
        if (bus_off != prev_bus_off) {
            prev_bus_off = bus_off;
            if (bus_off) {
                LOG_ERR("CAN BUS-OFF! Baglanti / 120 ohm sonlandirma / bitrate kontrol edin.");
            } else {
                LOG_INF("CAN bus-off durumundan cikti.");
            }
        }

        poll_console(now_ms);
        poll_button(now_ms);
        process_can_rx(now_ms, &next_status_log_ms);

        if ((int32_t)(now_ms - next_tx_ms) >= 0) {
            send_brake_command();
            next_tx_ms = now_ms + CMD_TX_PERIOD_MS;
        }

        update_leds(now_ms);
        k_sleep(K_MSEC(LOOP_PERIOD_MS));
    }

    return 0;
}
