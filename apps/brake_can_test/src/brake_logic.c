/*
 * Fren karar mantigi. Zephyr ve donanim yok; girdi zaman, ham ADC, ADC/GPIO
 * durumu ve komut; cikti motor yonu, durum ve ariza bitleri.
 */

#include <stdlib.h>
#include <string.h>

#include "brake_logic.h"

static int16_t raw_to_stroke_pct_unclamped(int16_t position_raw)
{
	const int32_t zero = (int32_t)kRawAtZeroPercent;
	const int32_t full = (int32_t)kRawAtHundredPercent;

	return (int16_t)(((int32_t)position_raw - zero) * 100 / (full - zero));
}

int16_t brake_raw_to_stroke_pct(int16_t position_raw)
{
	const int16_t stroke = raw_to_stroke_pct_unclamped(position_raw);

	if (stroke < 0) {
		return 0;
	}
	if (stroke > 100) {
		return 100;
	}
	return stroke;
}

int16_t brake_percent_to_stroke_pct(uint16_t brake_pct, int16_t contact_pct)
{
	if (brake_pct == 0U) {
		return 0;
	}
	return (int16_t)((int32_t)contact_pct +
			 ((int32_t)brake_pct * (100 - (int32_t)contact_pct)) / 10000);
}

bool brake_is_command_valid(const brake_command_t *command)
{
	if (command->command != BRAKE_CMD_SET_TARGET) {
		return false;
	}
	if (command->target_pct > 10000U) {
		return false;
	}
	if ((command->flags & BRAKE_FLAGS_KNOWN) != command->flags) {
		return false;
	}
	if ((command->flags & BRAKE_FLAG_EMERGENCY) && (command->flags & BRAKE_FLAG_RESET)) {
		return false;
	}
	if ((command->flags & BRAKE_FLAG_EMERGENCY) && command->target_pct == 0U) {
		return false;
	}
	if ((command->flags & BRAKE_FLAG_RESET) && command->target_pct != 0U) {
		return false;
	}
	return true;
}

/* ARIZA'yı motoru durduran kalıcı nedenlerden türetir (stall ARIZA değil). */
static bool has_blocking_fault(const brake_state_t *state)
{
	return state->is_sensor_bad || state->is_gpio_bad || state->is_motion_timeout;
}

/* Yeni hedefte sıkışma ve hareket zaman aşımı denemesi sıfırlanır. */
static void reset_motion_state(brake_state_t *state, bool is_target_changed)
{
	if (is_target_changed) {
		state->fault_bits &= (uint8_t)~(kBrakeFaultStallBit |
						kBrakeFaultMotionTimeoutBit);
		state->is_stalled = false;
		state->stall_start_ms = state->last_command_ms;
		state->stall_raw = state->position_raw;
	}
	state->is_motion_timeout = false;
	state->move_start_ms = state->last_command_ms;
}

static void recompute_target_stroke(brake_state_t *state)
{
	state->target_stroke_pct = brake_percent_to_stroke_pct((uint16_t)(state->target_pct * 100U),
							       (int16_t)kContactStrokePct);
}

static void apply_reset(brake_state_t *state)
{
	state->is_fault_latched = false;
	state->fault_bits &= (uint8_t)~(kBrakeFaultStallBit | kBrakeFaultMotionTimeoutBit);
	state->is_emergency_latched = false;
	state->emergency_target_pct = 0U;
	state->target_pct = 0U;
	reset_motion_state(state, true);
}

static void apply_command(brake_state_t *state, const brake_command_t *command)
{
	const uint16_t requested_pct = (uint16_t)(command->target_pct / 100U);
	const bool is_emergency = (command->flags & BRAKE_FLAG_EMERGENCY) != 0U;
	const bool is_reset = (command->flags & BRAKE_FLAG_RESET) != 0U;

	if (is_reset) {
		apply_reset(state);
		recompute_target_stroke(state);
		return;
	}
	if (state->is_emergency_latched) {
		if (is_emergency && requested_pct > state->emergency_target_pct) {
			const uint16_t effective_pct =
				requested_pct < (uint16_t)state->measured_stroke_pct
					? (uint16_t)state->measured_stroke_pct
					: requested_pct;
			reset_motion_state(state, effective_pct != state->target_pct);
			state->emergency_target_pct = effective_pct;
			state->target_pct = effective_pct;
			recompute_target_stroke(state);
		}
		return;
	}
	if (is_emergency) {
		const uint16_t effective_pct = requested_pct < (uint16_t)state->measured_stroke_pct
						       ? (uint16_t)state->measured_stroke_pct
						       : requested_pct;
		state->is_emergency_latched = true;
		state->emergency_target_pct = effective_pct;
		state->target_pct = effective_pct;
		reset_motion_state(state, true);
		recompute_target_stroke(state);
		return;
	}
	reset_motion_state(state, requested_pct != state->target_pct);
	state->target_pct = requested_pct;
	recompute_target_stroke(state);
}

bool brake_accept_command(brake_state_t *state, const brake_command_t *command, uint32_t now_ms)
{
	if (!brake_is_command_valid(command)) {
		state->fault_bits |= kBrakeFaultInvalidMessageBit;
		return false;
	}
	if (state->has_valid_command && command->counter == state->last_counter) {
		return false;
	}
	/* ARIZA'dan yalnızca neden ortadan kalkmışken gelen RESET çıkarır. */
	if (has_blocking_fault(state)) {
		return false;
	}
	state->has_valid_command = true;
	state->last_command_ms = now_ms;
	state->last_counter = command->counter;
	state->fault_bits &= (uint8_t)~kBrakeFaultInvalidMessageBit;
	apply_command(state, command);
	return true;
}

void brake_logic_mark_invalid_message(brake_state_t *state)
{
	state->fault_bits |= kBrakeFaultInvalidMessageBit;
}

void brake_logic_init(brake_state_t *state, int16_t position_raw, uint32_t now_ms)
{
	memset(state, 0, sizeof(*state));
	state->position_raw = position_raw;
	state->measured_stroke_pct = brake_raw_to_stroke_pct(position_raw);
	state->status = BRAKE_STATUS_STANDBY;
	state->last_command_ms = now_ms;
	state->direction_rest_until_ms = now_ms;
	state->move_start_ms = now_ms;
	state->stall_start_ms = now_ms;
	state->stall_raw = position_raw;
}

static uint8_t compute_status(const brake_state_t *state)
{
	if (has_blocking_fault(state) || state->is_fault_latched) {
		return BRAKE_STATUS_FAULT;
	}
	if (state->is_emergency_latched) {
		return BRAKE_STATUS_EMERGENCY;
	}
	if (state->is_can_lost) {
		return BRAKE_STATUS_CAN_LOST;
	}
	return state->has_valid_command ? BRAKE_STATUS_NORMAL : BRAKE_STATUS_STANDBY;
}

static void update_can_loss(brake_state_t *state, uint32_t now_ms)
{
	if (!state->has_valid_command || now_ms - state->last_command_ms < kCanTimeoutMs) {
		state->is_can_lost = false;
		state->fault_bits &= (uint8_t)~kBrakeFaultCanLossBit;
		return;
	}
	state->is_can_lost = true;
	state->fault_bits |= kBrakeFaultCanLossBit;
	/* Acil kilitliyken hedef değişmez; normalde en az %50 fren yapılır. */
	if (!state->is_emergency_latched && state->target_pct < kCanLossBrakePct) {
		state->target_pct = kCanLossBrakePct;
		recompute_target_stroke(state);
	}
}

static void update_sensor(brake_state_t *state, int32_t position_raw, bool is_adc_ok)
{
	const bool in_range = is_adc_ok && position_raw >= (int32_t)kAdcMinRaw &&
			      position_raw <= (int32_t)kAdcMaxRaw;

	if (!in_range) {
		state->is_sensor_bad = true;
		state->fault_bits |= kBrakeFaultSensorBit;
		return;
	}
	state->is_sensor_bad = false;
	state->fault_bits &= (uint8_t)~kBrakeFaultSensorBit;
	state->position_raw = (int16_t)position_raw;
	state->measured_stroke_pct = brake_raw_to_stroke_pct(state->position_raw);
}

static void update_gpio(brake_state_t *state, bool is_gpio_ok)
{
	state->is_gpio_bad = !is_gpio_ok;
	if (!is_gpio_ok) {
		state->fault_bits |= kBrakeFaultGpioBit;
	}
}

static void stop_outputs(brake_state_t *state, uint32_t now_ms)
{
	if (state->motor_direction != kMotorStop) {
		const uint32_t rest_ms = state->is_emergency_latched ? kEmergencyDirectionRestMs
								     : kDirectionRestMs;

		state->previous_direction = state->motor_direction;
		state->is_rest_pending = true;
		state->direction_rest_until_ms = now_ms + rest_ms;
	}
	state->motor_direction = kMotorStop;
	state->is_moving = false;
	state->stall_start_ms = now_ms;
	state->stall_raw = state->position_raw;
	state->move_start_ms = now_ms;
}

/*
 * Hedef strok ile olculen strok farkina gore yon secilir. Motor surulurken
 * hedef bandina (+-2) girince durur; durduktan sonra %4 sapmadan yeniden
 * baslamaz.
 */
static uint8_t choose_direction(const brake_state_t *state)
{
	const int16_t error = (int16_t)(state->target_stroke_pct - state->measured_stroke_pct);
	const int16_t threshold = state->is_moving ? (int16_t)kPositionTolerancePct
						   : (int16_t)kRestartDistancePct;

	if (error > threshold) {
		return kMotorForward;
	}
	if (error < -threshold) {
		return kMotorReverse;
	}
	return kMotorStop;
}

static void update_stall_fault(brake_state_t *state, uint32_t now_ms)
{
	if (state->motor_direction == kMotorStop || state->is_stalled) {
		return;
	}
	if (abs(state->position_raw - state->stall_raw) >= (int16_t)kStallMinRawProgress) {
		state->stall_raw = state->position_raw;
		state->stall_start_ms = now_ms;
	}
	if (now_ms - state->stall_start_ms < kStallTimeoutMs) {
		return;
	}
	state->is_stalled = true;
	state->fault_bits |= kBrakeFaultStallBit;
	stop_outputs(state, now_ms);
}

static void update_motion_timeout(brake_state_t *state, uint32_t now_ms)
{
	if (state->motor_direction == kMotorStop || state->is_motion_timeout) {
		return;
	}
	if (now_ms - state->move_start_ms < kMoveTimeoutMs) {
		return;
	}
	state->is_motion_timeout = true;
	state->fault_bits |= kBrakeFaultMotionTimeoutBit;
	stop_outputs(state, now_ms);
}

static void drive_motor(brake_state_t *state, uint32_t now_ms)
{
	update_motion_timeout(state, now_ms);
	if (has_blocking_fault(state) || state->is_stalled) {
		stop_outputs(state, now_ms);
		return;
	}

	const uint8_t desired = choose_direction(state);
	if (desired == kMotorStop) {
		stop_outputs(state, now_ms);
		return;
	}

	/* Ters yone gecis: once (0,0), bekleme suresi bitince yeni yon. */
	if (state->motor_direction != kMotorStop && desired != state->motor_direction) {
		stop_outputs(state, now_ms);
		return;
	}
	if (state->motor_direction == kMotorStop && state->is_rest_pending &&
	    desired != state->previous_direction) {
		if ((int32_t)(state->direction_rest_until_ms - now_ms) > 0) {
			return;
		}
		state->is_rest_pending = false;
	}

	if (state->motor_direction == kMotorStop) {
		state->move_start_ms = now_ms;
		state->stall_start_ms = now_ms;
		state->stall_raw = state->position_raw;
	}
	state->motor_direction = desired;
	state->is_moving = true;
}

void brake_logic_step(brake_state_t *state, int32_t position_raw, bool is_adc_ok, bool is_gpio_ok,
		      uint32_t now_ms)
{
	update_can_loss(state, now_ms);
	update_sensor(state, position_raw, is_adc_ok);
	update_gpio(state, is_gpio_ok);
	if (has_blocking_fault(state)) {
		state->is_fault_latched = true;
	}
	recompute_target_stroke(state);

	drive_motor(state, now_ms);
	update_stall_fault(state, now_ms);
	state->status = compute_status(state);
}

void brake_logic_set_gpio_fault(brake_state_t *state)
{
	state->is_gpio_bad = true;
	state->fault_bits |= kBrakeFaultGpioBit;
	state->motor_direction = kMotorStop;
	state->is_moving = false;
}

uint8_t brake_logic_motor_in1(const brake_state_t *state)
{
	return state->motor_direction == kMotorForward ? 1U : 0U;
}

uint8_t brake_logic_motor_in2(const brake_state_t *state)
{
	return state->motor_direction == kMotorReverse ? 1U : 0U;
}
