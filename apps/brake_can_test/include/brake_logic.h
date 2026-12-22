#pragma once

/*
 * Zephyr'den ve donanimdan bagimsiz fren karar mantigi.
 * Zaman parametre olarak alinir; testte sahte zaman verilebilir.
 */

#include <stdbool.h>
#include <stdint.h>

#include "brake_can.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct brake_command {
	uint8_t command;
	uint8_t flags;
	uint16_t target_pct;
	uint8_t counter;
} brake_command_t;

typedef struct brake_state {
	uint32_t last_command_ms;
	bool has_valid_command;
	uint8_t last_counter;
	bool is_emergency_latched;
	bool is_estop_received;
	uint16_t emergency_target_pct;
	uint16_t target_pct;
	int16_t target_stroke_pct;
	int16_t measured_stroke_pct;
	int16_t position_raw;
	uint8_t fault_bits;
	bool is_sensor_bad;
	bool is_gpio_bad;
	bool is_can_lost;
	bool is_stalled;
	bool is_motion_timeout;
	uint8_t status;
	bool is_moving;
	uint8_t motor_direction;
	uint8_t previous_direction;
	bool is_rest_pending;
	uint32_t direction_rest_until_ms;
	uint32_t stall_start_ms;
	int16_t stall_raw;
	uint32_t move_start_ms;
	bool is_fault_latched;
} brake_state_t;

void brake_logic_init(brake_state_t *state, int16_t position_raw, uint32_t now_ms);
void brake_logic_mark_invalid_message(brake_state_t *state);
int16_t brake_raw_to_stroke_pct(int16_t position_raw);
int16_t brake_percent_to_stroke_pct(uint16_t brake_pct, int16_t contact_pct);

bool brake_is_command_valid(const brake_command_t *command);
bool brake_accept_command(brake_state_t *state, const brake_command_t *command, uint32_t now_ms);

void brake_logic_step(brake_state_t *state, int32_t position_raw, bool is_adc_ok, bool is_gpio_ok,
		      uint32_t now_ms);
void brake_logic_set_gpio_fault(brake_state_t *state);

uint8_t brake_logic_motor_in1(const brake_state_t *state);
uint8_t brake_logic_motor_in2(const brake_state_t *state);

#ifdef __cplusplus
}
#endif
