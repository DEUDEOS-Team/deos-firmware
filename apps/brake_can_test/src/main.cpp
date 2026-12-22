/*
 * Fren CAN test kartı uygulaması: 10 ms kontrol döngüsü, CAN alım/gönderim,
 * CSV kaydı ve isteğe bağlı loopback komut üretimi.
 */

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/can.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "brake_can.h"
#include "brake_logic.h"

/* --- Donanım tanımları (devicetree) --- */
static const struct gpio_dt_spec motor_in1 = GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), motor_in1_gpios);
static const struct gpio_dt_spec motor_in2 = GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), motor_in2_gpios);
static const struct adc_dt_spec position_adc = ADC_DT_SPEC_GET(DT_PATH(zephyr_user));
static const struct device *const can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));
static const struct device *const console = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));

static struct adc_sequence position_sequence;
static int16_t position_sample;

CAN_MSGQ_DEFINE(rx_frames, 8);

static struct can_filter brake_rx_filter;
static int rx_filter_id = -1;
static bool is_can_ready;

static brake_state_t brake_state;
static uint32_t next_status_ms;
static uint32_t next_csv_ms;
static uint8_t last_accepted_counter;
static bool has_reported_motor_start;
static bool was_moving;
static uint16_t reported_target_pct;
static bool reported_emergency;

#if IS_ENABLED(CONFIG_BRAKE_CAN_LOOPBACK)
/* Komut çerçevesini baytlara yazar. ID'ler verbatim; ICD ile doğrulanmalıdır. */
static void encode_command_frame(const brake_command_t *command, uint8_t counter, struct can_frame *frame)
{
	frame->id = BRAKE_CAN_CMD_ID;
	frame->flags = CAN_FRAME_IDE;
	frame->dlc = 5;
	frame->data[0] = command->command;
	frame->data[1] = command->flags;
	frame->data[2] = (uint8_t)(command->target_pct & 0xFFU);
	frame->data[3] = (uint8_t)((command->target_pct >> 8) & 0xFFU);
	frame->data[4] = counter;
}
#endif

static void decode_command_frame(const struct can_frame *frame, brake_command_t *command)
{
	command->command = frame->data[0];
	command->flags = frame->data[1];
	command->target_pct = (uint16_t)frame->data[2] | ((uint16_t)frame->data[3] << 8);
	command->counter = frame->data[4];
}

static void handle_ping(void)
{
	struct can_frame pong = {};

	if (!is_can_ready) {
		return;
	}
	pong.id = BRAKE_CAN_PONG_ID;
	pong.flags = CAN_FRAME_IDE;
	pong.dlc = 1U;
	pong.data[0] = 0x09U;
	(void)can_send(can_dev, &pong, K_NO_WAIT, nullptr, nullptr);
}

static void handle_brake_command(const struct can_frame *frame, uint32_t now_ms)
{
	brake_command_t command = {};

	/* DLC 5 değilse çerçeve geçersiz mesaj sayılır; zaman aşımı sıfırlanmaz. */
	if (frame->dlc != 5U) {
		brake_logic_mark_invalid_message(&brake_state);
		return;
	}
	decode_command_frame(frame, &command);
	if (brake_accept_command(&brake_state, &command, now_ms)) {
		last_accepted_counter = command.counter;
	}
}

static void handle_rx_frame(const struct can_frame *frame, uint32_t now_ms)
{
	if (frame->id == BRAKE_CAN_PING_ID) {
		handle_ping();
		return;
	}
	if (frame->id == BRAKE_CAN_CMD_ID) {
		handle_brake_command(frame, now_ms);
	}
}

static bool init_adc(void)
{
	if (!adc_is_ready_dt(&position_adc)) {
		printk("HATA: ADC hazir degil.\n");
		return false;
	}
	if (adc_channel_setup_dt(&position_adc) < 0) {
		printk("HATA: ADC kanali ayarlanamadi.\n");
		return false;
	}
	if (adc_sequence_init_dt(&position_adc, &position_sequence) < 0) {
		printk("HATA: ADC ornekleme dizisi ayarlanamadi.\n");
		return false;
	}
	position_sequence.buffer = &position_sample;
	position_sequence.buffer_size = sizeof(position_sample);
	return true;
}

static bool init_gpio(void)
{
	if (!gpio_is_ready_dt(&motor_in1) || !gpio_is_ready_dt(&motor_in2)) {
		printk("HATA: Motor GPIO hazir degil.\n");
		return false;
	}
	if (gpio_pin_configure_dt(&motor_in1, GPIO_OUTPUT_INACTIVE) < 0 ||
	    gpio_pin_configure_dt(&motor_in2, GPIO_OUTPUT_INACTIVE) < 0) {
		printk("HATA: Motor GPIO ayarlanamadi.\n");
		return false;
	}
	return true;
}

static bool init_can(void)
{
	const can_mode_t mode = IS_ENABLED(CONFIG_BRAKE_CAN_LOOPBACK) ? CAN_MODE_LOOPBACK : CAN_MODE_NORMAL;

	if (!device_is_ready(can_dev)) {
		printk("HATA: CAN aygiti hazir degil.\n");
		return false;
	}
	if (can_set_mode(can_dev, mode) < 0) {
		printk("HATA: CAN modu ayarlanamadi.\n");
		return false;
	}

	/* 0x12 düğümüne gelen çerçeveler: üst bayt maskelenir, kaynak serbest kalır. */
	brake_rx_filter.id = BRAKE_NODE_BRAKE << 8;
	brake_rx_filter.mask = 0xFFU << 8;
	brake_rx_filter.flags = CAN_FILTER_IDE;
	rx_filter_id = can_add_rx_filter_msgq(can_dev, &rx_frames, &brake_rx_filter);
	if (rx_filter_id < 0) {
		printk("HATA: CAN RX filtresi eklenemedi (%d).\n", rx_filter_id);
		return false;
	}
	if (can_start(can_dev) < 0) {
		printk("HATA: CAN baslatilamadi.\n");
		return false;
	}
	is_can_ready = true;
	return true;
}

static void send_brake_status(const brake_state_t *state)
{
	struct can_frame frame = {};

	if (!is_can_ready) {
		return;
	}
	frame.id = BRAKE_CAN_STATUS_ID;
	frame.flags = CAN_FRAME_IDE;
	frame.dlc = 8;
	frame.data[0] = BRAKE_CMD_STATUS_MARKER;
	frame.data[1] = state->status;
	frame.data[2] = (uint8_t)(state->measured_stroke_pct & 0xFF);
	frame.data[3] = (uint8_t)((state->measured_stroke_pct >> 8) & 0xFF);
	frame.data[4] = (uint8_t)(state->target_stroke_pct & 0xFF);
	frame.data[5] = (uint8_t)((state->target_stroke_pct >> 8) & 0xFF);
	frame.data[6] = state->fault_bits;
	frame.data[7] = last_accepted_counter;
	(void)can_send(can_dev, &frame, K_NO_WAIT, nullptr, nullptr);
}

static void print_csv_row(const brake_state_t *state, uint32_t now_ms)
{
	printk("%u,%u,%u,%d,%d,%u,%u,0x%02X\n", (unsigned)now_ms, (unsigned)state->status,
	       (unsigned)(state->target_pct / 100U), (int)state->measured_stroke_pct,
	       (int)state->position_raw, (unsigned)brake_logic_motor_in1(state),
	       (unsigned)brake_logic_motor_in2(state), (unsigned)state->fault_bits);
}

static void print_events(const brake_state_t *state, uint32_t now_ms)
{
	const bool is_emergency = state->is_emergency_latched;

	if (state->target_pct != reported_target_pct || is_emergency != reported_emergency) {
		printk("%u,hedef,%u,%u,%d,%u\n", (unsigned)now_ms, (unsigned)state->status,
		       (unsigned)state->target_pct, (int)state->target_stroke_pct,
		       (unsigned)is_emergency);
		reported_target_pct = state->target_pct;
		reported_emergency = is_emergency;
	}
	if (state->is_moving && (!has_reported_motor_start || !was_moving)) {
		printk("%u,motor_ilk,%u,%u,%u,%d\n", (unsigned)now_ms, (unsigned)state->status,
		       (unsigned)brake_logic_motor_in1(state), (unsigned)brake_logic_motor_in2(state),
		       (int)state->measured_stroke_pct);
		has_reported_motor_start = true;
	}
	was_moving = state->is_moving;
}

#if IS_ENABLED(CONFIG_BRAKE_CAN_LOOPBACK)
static uint8_t tx_counter;
static uint32_t next_loopback_ms;
static bool loopback_enabled;
static brake_command_t loopback_command;

static void poll_console_keys(void)
{
	unsigned char key = 0;

	while (uart_poll_in(console, &key) == 0) {
		brake_command_t command = {.command = BRAKE_CMD_SET_TARGET, .flags = 0U,
					   .target_pct = 0U, .counter = 0U};
		switch (key) {
		case '1':
			command.target_pct = 3000U;
			break;
		case '2':
			command.target_pct = 7000U;
			break;
		case '3':
			command.flags = BRAKE_FLAG_EMERGENCY;
			command.target_pct = 8000U;
			break;
		case 'r':
			command.flags = BRAKE_FLAG_RESET;
			break;
		case 'x':
			loopback_enabled = false;
			continue;
		default:
			continue;
		}
		loopback_command = command;
		loopback_enabled = true;
	}
}

static void send_loopback_command(uint32_t now_ms)
{
	if (!loopback_enabled || !is_can_ready) {
		return;
	}
	if ((int32_t)(now_ms - next_loopback_ms) < 0) {
		return;
	}
	next_loopback_ms = now_ms + kStatusPeriodMs;

	struct can_frame frame = {};
	encode_command_frame(&loopback_command, tx_counter, &frame);
	(void)can_send(can_dev, &frame, K_NO_WAIT, nullptr, nullptr);
	tx_counter = (uint8_t)(tx_counter + 1U);
}
#else
static void poll_console_keys(void)
{
	(void)console;
}

static void send_loopback_command(uint32_t now_ms)
{
	(void)now_ms;
}
#endif

static bool read_position(void)
{
	const int rc = adc_read_dt(&position_adc, &position_sequence);

	return rc == 0 && position_sample >= 0 && position_sample <= (int16_t)kAdcMaxValue;
}

static bool write_motor_outputs(uint8_t in1, uint8_t in2)
{
	const int first = gpio_pin_set_dt(&motor_in1, in1);
	const int second = gpio_pin_set_dt(&motor_in2, in2);
	return first == 0 && second == 0;
}

static void process_can_rx(uint32_t now_ms)
{
	struct can_frame frame = {};

	while (k_msgq_get(&rx_frames, &frame, K_NO_WAIT) == 0) {
		handle_rx_frame(&frame, now_ms);
	}
}

int main(void)
{
	const bool gpio_ok = init_gpio();
	const bool adc_ok = init_adc();
	const bool can_ok = init_can();
	bool is_adc_ok = adc_ok;
	const uint32_t start_ms = (uint32_t)k_uptime_get_32();

	brake_logic_init(&brake_state, 0, start_ms);
	reported_target_pct = brake_state.target_pct;
	next_status_ms = start_ms;
	next_csv_ms = start_ms;
	if (!can_ok) {
		(void)write_motor_outputs(0U, 0U);
	}

	printk("zaman_ms,durum,hedef_pct,strok_pct,ham_adc,in1,in2,ariza\n");

	uint32_t next_loop_ms = start_ms;
	while (true) {
		const uint32_t now_ms = (uint32_t)k_uptime_get_32();

		poll_console_keys();
		process_can_rx(now_ms);
		send_loopback_command(now_ms);
		is_adc_ok = read_position();

		brake_logic_step(&brake_state, position_sample, is_adc_ok, gpio_ok, now_ms);

		if (!write_motor_outputs(brake_logic_motor_in1(&brake_state), brake_logic_motor_in2(&brake_state))) {
			brake_logic_set_gpio_fault(&brake_state);
			(void)write_motor_outputs(0U, 0U);
		}

		print_events(&brake_state, now_ms);
		if ((int32_t)(now_ms - next_csv_ms) >= 0) {
			print_csv_row(&brake_state, now_ms);
			next_csv_ms += kStatusPeriodMs;
		}
		if ((int32_t)(now_ms - next_status_ms) >= 0) {
			send_brake_status(&brake_state);
			next_status_ms += kStatusPeriodMs;
		}
		next_loop_ms += kControlPeriodMs;
		k_sleep(K_TIMEOUT_ABS_MS(next_loop_ms));
	}
	return 0;
}
