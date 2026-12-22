/*
 * Fren karar mantigi birim testleri (native_sim, ztest).
 * Bolum 4 davranislari, bolum 3 gecersiz komutlar ve basit aktuator modeli.
 */

#include <zephyr/ztest.h>

#include "brake_logic.h"

static brake_command_t make_command(uint8_t flags, uint16_t target_pct, uint8_t counter)
{
	brake_command_t command = {
		.command = BRAKE_CMD_SET_TARGET,
		.flags = flags,
		.target_pct = target_pct,
		.counter = counter,
	};

	return command;
}

static brake_command_t make_reset(uint8_t counter)
{
	return make_command(BRAKE_FLAG_RESET, 0U, counter);
}

static int16_t raw_for_stroke_pct(int16_t stroke_pct)
{
	return (int16_t)(kRawAtZeroPercent +
			 (((int32_t)stroke_pct *
			   (int32_t)(kRawAtHundredPercent - kRawAtZeroPercent)) /
			  100));
}

/* Tek bir 10 ms adimi: ADC/GPIO saglam. */
static void step_ok(brake_state_t *state, int32_t raw, uint32_t now_ms)
{
	brake_logic_step(state, raw, true, true, now_ms);
}

/* Basit aktuator modeli: motor yonune gore sabit hizla ham ADC degisir. */
static void run_actuator(brake_state_t *state, int32_t *raw, uint32_t *now_ms,
			 uint32_t duration_ms, int32_t raw_per_step)
{
	for (uint32_t elapsed = 0U; elapsed < duration_ms; elapsed += kControlPeriodMs) {
		if (brake_logic_motor_in1(state)) {
			*raw += raw_per_step;
		} else if (brake_logic_motor_in2(state)) {
			*raw -= raw_per_step;
		}
		step_ok(state, *raw, *now_ms);
		*now_ms += kControlPeriodMs;
	}
}

/* Uzun suruste CAN zaman asimi olmasin diye ayni komutu sayac artararak tazeler. */
static void run_actuator_with_commands(brake_state_t *state, int32_t *raw, uint32_t *now_ms,
				       uint32_t duration_ms, int32_t raw_per_step,
				       uint8_t flags, uint16_t target_pct, uint8_t *counter)
{
	uint32_t next_command_ms = *now_ms;

	for (uint32_t elapsed = 0U; elapsed < duration_ms; elapsed += kControlPeriodMs) {
		if ((int32_t)(*now_ms - next_command_ms) >= 0) {
			brake_command_t command = make_command(flags, target_pct, (*counter)++);

			(void)brake_accept_command(state, &command, *now_ms);
			next_command_ms = *now_ms + kStatusPeriodMs;
		}
		if (brake_logic_motor_in1(state)) {
			*raw += raw_per_step;
		} else if (brake_logic_motor_in2(state)) {
			*raw -= raw_per_step;
		}
		step_ok(state, *raw, *now_ms);
		*now_ms += kControlPeriodMs;
	}
}

ZTEST_SUITE(brake_logic, NULL, NULL, NULL, NULL, NULL);

/* 1. Acilis: motor (0,0), gecerli komut gelene kadar hareket etmez. */
ZTEST(brake_logic, test_standby_until_first_command)
{
	brake_state_t state;

	brake_logic_init(&state, kRawAtZeroPercent, 0U);
	for (uint32_t now = 0U; now < 1000U; now += kControlPeriodMs) {
		step_ok(&state, kRawAtZeroPercent, now);
		zassert_equal(brake_logic_motor_in1(&state), 0U);
		zassert_equal(brake_logic_motor_in2(&state), 0U);
		zassert_equal(state.status, BRAKE_STATUS_STANDBY);
	}
}

/* 2. Yuzde -> strok eslemesi. */
ZTEST(brake_logic, test_percent_to_stroke_mapping)
{
	zassert_equal(brake_percent_to_stroke_pct(0U, 0), 0);
	zassert_equal(brake_percent_to_stroke_pct(4000U, 0), 40);
	zassert_equal(brake_percent_to_stroke_pct(10000U, 0), 100);
	/* Temas noktasi ileride degisirse ayni formul kullanilir. */
	zassert_equal(brake_percent_to_stroke_pct(0U, 20), 0);
	zassert_equal(brake_percent_to_stroke_pct(5000U, 20), 60);
	zassert_equal(brake_percent_to_stroke_pct(10000U, 20), 100);
}

/* Kalibrasyon: ham 212 = %0, ham 2310 = %100. */
ZTEST(brake_logic, test_raw_to_stroke_calibration)
{
	zassert_equal(brake_raw_to_stroke_pct(212), 0);
	zassert_equal(brake_raw_to_stroke_pct(2310), 100);
	zassert_equal(brake_raw_to_stroke_pct(1261), 50);
}

/* 3. Normal komut: hedefe varir, +-2 icinde durur, istenmeden surmez. */
ZTEST(brake_logic, test_normal_command_reaches_and_stops)
{
	brake_state_t state;
	brake_command_t command = make_command(0U, 3000U, 1U);
	int32_t raw = kRawAtZeroPercent;
	uint32_t now = 0U;

	brake_logic_init(&state, (int16_t)raw, now);
	zassert_true(brake_accept_command(&state, &command, now));
	step_ok(&state, raw, now);
	zassert_equal(state.status, BRAKE_STATUS_NORMAL);
	zassert_equal(brake_logic_motor_in1(&state), 1U);

	{
		uint8_t counter = 1U;

		run_actuator_with_commands(&state, &raw, &now, 10000U, 2, 0U, 3000U, &counter);
	}

	zassert_true(state.measured_stroke_pct >= 28 &&
		     state.measured_stroke_pct <= 32);
	zassert_equal(brake_logic_motor_in1(&state), 0U);
	zassert_equal(brake_logic_motor_in2(&state), 0U);
	zassert_false(state.is_moving);
}

/* Hedefe yaklastiysa %4'ten az sapmada yeniden surmeye baslamaz. */
ZTEST(brake_logic, test_no_restart_within_deadband)
{
	brake_state_t state;
	brake_command_t command = make_command(0U, 5000U, 1U);

	brake_logic_init(&state, raw_for_stroke_pct(50), 0U);
	zassert_true(brake_accept_command(&state, &command, 0U));
	step_ok(&state, raw_for_stroke_pct(52), 10U);
	zassert_equal(brake_logic_motor_in1(&state), 0U);
	zassert_equal(brake_logic_motor_in2(&state), 0U);

	/* %4 sapma asilinca yeniden surer. */
	step_ok(&state, raw_for_stroke_pct(45), 20U);
	zassert_equal(brake_logic_motor_in1(&state), 1U);
}

/* 4a. Acil komut hemen uygulanir ve kilitlenir. */
ZTEST(brake_logic, test_emergency_latches)
{
	brake_state_t state;
	brake_command_t emergency = make_command(BRAKE_FLAG_EMERGENCY, 8000U, 1U);

	brake_logic_init(&state, kRawAtZeroPercent, 0U);
	zassert_true(brake_accept_command(&state, &emergency, 0U));
	step_ok(&state, kRawAtZeroPercent, 10U);
	zassert_true(state.is_emergency_latched);
	zassert_equal(state.target_pct, 80U);
	zassert_equal(state.status, BRAKE_STATUS_EMERGENCY);
	zassert_equal(brake_logic_motor_in1(&state), 1U);
}

/* 4b. Kilitliyken normal komutlar zaman asimini sifirlar, hedefi degistirmez. */
ZTEST(brake_logic, test_normal_command_while_emergency_latched)
{
	brake_state_t state;
	brake_command_t emergency = make_command(BRAKE_FLAG_EMERGENCY, 8000U, 1U);
	brake_command_t normal = make_command(0U, 0U, 2U);

	brake_logic_init(&state, kRawAtZeroPercent, 0U);
	zassert_true(brake_accept_command(&state, &emergency, 0U));
	zassert_true(brake_accept_command(&state, &normal, 50U));
	zassert_equal(state.target_pct, 80U);
	step_ok(&state, kRawAtZeroPercent, 100U);
	zassert_equal(state.status, BRAKE_STATUS_EMERGENCY);
	zassert_equal((state.fault_bits & kBrakeFaultCanLossBit), 0U);
}

/* 4c. Yeni acil komut yalnizca yukseltir; dusurmek hedefi degistirmez. */
ZTEST(brake_logic, test_emergency_only_escalates)
{
	brake_state_t state;
	brake_command_t emergency80 = make_command(BRAKE_FLAG_EMERGENCY, 8000U, 1U);
	brake_command_t emergency60 = make_command(BRAKE_FLAG_EMERGENCY, 6000U, 2U);
	brake_command_t emergency100 = make_command(BRAKE_FLAG_EMERGENCY, 10000U, 3U);

	brake_logic_init(&state, kRawAtZeroPercent, 0U);
	zassert_true(brake_accept_command(&state, &emergency80, 0U));
	zassert_true(brake_accept_command(&state, &emergency60, 50U));
	zassert_equal(state.target_pct, 80U);
	zassert_true(brake_accept_command(&state, &emergency100, 100U));
	zassert_equal(state.target_pct, 100U);
}

/* 4d. Yalnizca RESET cikarir; RESET sonrasi hedef %0 olur. */
ZTEST(brake_logic, test_reset_leaves_emergency)
{
	brake_state_t state;
	brake_command_t emergency = make_command(BRAKE_FLAG_EMERGENCY, 8000U, 1U);
	brake_command_t reset = make_reset(2U);

	brake_logic_init(&state, kRawAtZeroPercent, 0U);
	zassert_true(brake_accept_command(&state, &emergency, 0U));
	zassert_true(brake_accept_command(&state, &reset, 50U));
	zassert_false(state.is_emergency_latched);
	zassert_equal(state.target_pct, 0U);
	step_ok(&state, kRawAtZeroPercent, 60U);
	zassert_equal(state.status, BRAKE_STATUS_NORMAL);
}

/* 4e. Acil hedef mevcut stroktan dusukse geri cekilmez. */
ZTEST(brake_logic, test_emergency_does_not_retract)
{
	brake_state_t state;
	brake_command_t emergency = make_command(BRAKE_FLAG_EMERGENCY, 3000U, 1U);
	int32_t raw = raw_for_stroke_pct(80);

	brake_logic_init(&state, (int16_t)raw, 0U);
	zassert_true(brake_accept_command(&state, &emergency, 0U));
	step_ok(&state, raw, 10U);
	zassert_equal(brake_logic_motor_in1(&state), 0U);
	zassert_equal(brake_logic_motor_in2(&state), 0U);
	zassert_equal(state.status, BRAKE_STATUS_EMERGENCY);
}

/* 5. Yon degistirme: once (0,0), normalde 500 ms bekleme. */
ZTEST(brake_logic, test_direction_change_normal_waits_500ms)
{
	brake_state_t state;
	brake_command_t forward = make_command(0U, 8000U, 1U);
	brake_command_t reverse = make_command(0U, 2000U, 2U);
	uint32_t now = 0U;

	brake_logic_init(&state, raw_for_stroke_pct(50), now);
	zassert_true(brake_accept_command(&state, &forward, now));
	step_ok(&state, raw_for_stroke_pct(50), now);
	zassert_equal(brake_logic_motor_in1(&state), 1U);

	/* Ters hedef gelince once COAST. */
	zassert_true(brake_accept_command(&state, &reverse, now + 20U));
	step_ok(&state, raw_for_stroke_pct(50), now + 30U);
	zassert_equal(brake_logic_motor_in1(&state), 0U);
	zassert_equal(brake_logic_motor_in2(&state), 0U);

	/* 500 ms dolmadan ters yone gecmez; komut tazelenir. */
	uint8_t counter = 3U;
	for (uint32_t passed = 40U; passed <= 530U; passed += 10U) {
		if (passed % kStatusPeriodMs == 0U) {
			brake_command_t next = make_command(0U, 2000U, counter++);

			zassert_true(brake_accept_command(&state, &next, now + passed));
		}
		step_ok(&state, raw_for_stroke_pct(50), now + passed);
		if (passed < 520U) {
			zassert_equal(brake_logic_motor_in2(&state), 0U, "passed=%u", passed);
		}
	}
	zassert_equal(brake_logic_motor_in2(&state), 1U);
}

/* 5b. Acil yonde tersine gecerken bekleme 100 ms: geri cekilirken acil %80. */
ZTEST(brake_logic, test_direction_change_emergency_waits_100ms)
{
	brake_state_t state;
	brake_command_t reverse = make_command(0U, 2000U, 1U);
	brake_command_t emergency = make_command(BRAKE_FLAG_EMERGENCY, 8000U, 2U);
	uint32_t now = 0U;

	brake_logic_init(&state, raw_for_stroke_pct(70), now);
	zassert_true(brake_accept_command(&state, &reverse, now));
	step_ok(&state, raw_for_stroke_pct(70), now);
	zassert_equal(brake_logic_motor_in2(&state), 1U);

	zassert_true(brake_accept_command(&state, &emergency, now + 20U));
	step_ok(&state, raw_for_stroke_pct(70), now + 30U);
	zassert_equal(brake_logic_motor_in1(&state), 0U);
	zassert_equal(brake_logic_motor_in2(&state), 0U);

	brake_command_t next = make_command(BRAKE_FLAG_EMERGENCY, 8000U, 3U);

	zassert_true(brake_accept_command(&state, &next, now + 30U + kEmergencyDirectionRestMs - 10U));
	step_ok(&state, raw_for_stroke_pct(70), now + 30U + kEmergencyDirectionRestMs);
	zassert_equal(brake_logic_motor_in1(&state), 1U);
}

/* 6. CAN kaybi: 200 ms sonra CAN_KAYIP ve en az %50 fren. */
ZTEST(brake_logic, test_can_loss_raises_brake_to_50)
{
	brake_state_t state;
	brake_command_t command = make_command(0U, 2000U, 1U);

	brake_logic_init(&state, kRawAtZeroPercent, 0U);
	zassert_true(brake_accept_command(&state, &command, 0U));
	step_ok(&state, kRawAtZeroPercent, 10U);
	zassert_equal(state.status, BRAKE_STATUS_NORMAL);

	step_ok(&state, kRawAtZeroPercent, 199U);
	zassert_equal(state.status, BRAKE_STATUS_NORMAL);
	step_ok(&state, kRawAtZeroPercent, 200U);
	zassert_equal(state.status, BRAKE_STATUS_CAN_LOST);
	zassert_equal(state.target_pct, 50U);
	zassert_true((state.fault_bits & kBrakeFaultCanLossBit) != 0U);
}

/* 6b. Strok zaten yuksekse CAN kaybi geri cekmez; mesaj gelince duzelir. */
ZTEST(brake_logic, test_can_loss_does_not_retract_and_recovers)
{
	brake_state_t state;
	brake_command_t command = make_command(0U, 8000U, 1U);
	brake_command_t next = make_command(0U, 2000U, 2U);

	brake_logic_init(&state, raw_for_stroke_pct(80), 0U);
	zassert_true(brake_accept_command(&state, &command, 0U));
	step_ok(&state, raw_for_stroke_pct(80), 10U);
	step_ok(&state, raw_for_stroke_pct(80), 250U);
	zassert_equal(state.status, BRAKE_STATUS_CAN_LOST);
	zassert_equal(state.target_pct, 80U);

	zassert_true(brake_accept_command(&state, &next, 300U));
	step_ok(&state, raw_for_stroke_pct(80), 310U);
	zassert_equal(state.status, BRAKE_STATUS_NORMAL);
	zassert_equal(state.target_pct, 20U);
	zassert_equal((state.fault_bits & kBrakeFaultCanLossBit), 0U);
}

/* 6c. Acil kilitliyken CAN kaybi durumu ACIL birakir, hedef degismez. */
ZTEST(brake_logic, test_can_loss_while_emergency_keeps_latched)
{
	brake_state_t state;
	brake_command_t emergency = make_command(BRAKE_FLAG_EMERGENCY, 8000U, 1U);

	brake_logic_init(&state, raw_for_stroke_pct(80), 0U);
	zassert_true(brake_accept_command(&state, &emergency, 0U));
	step_ok(&state, raw_for_stroke_pct(80), 250U);
	zassert_equal(state.status, BRAKE_STATUS_EMERGENCY);
	zassert_equal(state.target_pct, 80U);
	zassert_true((state.fault_bits & kBrakeFaultCanLossBit) != 0U);
}

/* 7. Sikisma: 400 ms ilerlemeyince motor (0,0), bit1, tekrar denemez. */
ZTEST(brake_logic, test_stall_stops_motor_and_latches)
{
	brake_state_t state;
	brake_command_t command = make_command(0U, 5000U, 1U);

	uint8_t counter = 1U;

	brake_logic_init(&state, kRawAtZeroPercent, 0U);
	zassert_true(brake_accept_command(&state, &command, 0U));
	counter = 2U;
	step_ok(&state, kRawAtZeroPercent, 0U);
	zassert_equal(brake_logic_motor_in1(&state), 1U);

	for (uint32_t now = 10U; now < 400U; now += kControlPeriodMs) {
		if (now % kStatusPeriodMs == 0U) {
			brake_command_t next = make_command(0U, 5000U, counter++);

			zassert_true(brake_accept_command(&state, &next, now));
		}
		step_ok(&state, kRawAtZeroPercent, now);
		zassert_equal(brake_logic_motor_in1(&state), 1U, "now=%u", now);
	}
	if (400U % kStatusPeriodMs == 0U) {
		brake_command_t next = make_command(0U, 5000U, counter++);

		zassert_true(brake_accept_command(&state, &next, 400U));
	}
	step_ok(&state, kRawAtZeroPercent, 400U);
	zassert_equal(brake_logic_motor_in1(&state), 0U);
	zassert_true((state.fault_bits & kBrakeFaultStallBit) != 0U);
	zassert_equal(state.status, BRAKE_STATUS_NORMAL);

	/* Yeni hedef gelene kadar tekrar surmeye baslamaz. */
	for (uint32_t now = 410U; now < 1000U; now += kControlPeriodMs) {
		if (now % kStatusPeriodMs == 0U) {
			brake_command_t next = make_command(0U, 5000U, counter++);

			zassert_true(brake_accept_command(&state, &next, now));
		}
		step_ok(&state, kRawAtZeroPercent, now);
		zassert_equal(brake_logic_motor_in1(&state), 0U);
	}
}

/* 7b. Yeni hedef sikismayi tekrar dener. */
ZTEST(brake_logic, test_new_target_retries_after_stall)
{
	brake_state_t state;
	brake_command_t command = make_command(0U, 5000U, 1U);
	brake_command_t next = make_command(0U, 6000U, 2U);

	brake_logic_init(&state, kRawAtZeroPercent, 0U);
	zassert_true(brake_accept_command(&state, &command, 0U));
	for (uint32_t now = 0U; now <= 420U; now += kControlPeriodMs) {
		step_ok(&state, kRawAtZeroPercent, now);
	}
	zassert_true(state.is_stalled);
	zassert_true(brake_accept_command(&state, &next, 450U));
	step_ok(&state, kRawAtZeroPercent, 460U);
	zassert_equal(brake_logic_motor_in1(&state), 1U);
}

/* 8. Hareket zaman asimi: tek hareket 6000 ms'yi gecerse ARIZA, bit2. */
ZTEST(brake_logic, test_motion_timeout_faults)
{
	brake_state_t state;
	brake_command_t command = make_command(0U, 9000U, 1U);
	uint32_t now = 0U;

	brake_logic_init(&state, kRawAtZeroPercent, now);
	zassert_true(brake_accept_command(&state, &command, now));
	for (now = 0U; now < kMoveTimeoutMs; now += kControlPeriodMs) {
		/* Her adimda 16 ham ilerle: sıkışma sayılmaz, ADC aralikta kalir. */
		const int32_t raw = kRawAtZeroPercent +
				    (int32_t)((now / kControlPeriodMs) * 2U);

		step_ok(&state, raw > kAdcMaxRaw ? kAdcMaxRaw : raw, now);
		zassert_not_equal(state.status, BRAKE_STATUS_FAULT);
	}
	now = kMoveTimeoutMs;
	step_ok(&state, kAdcMaxRaw, now);
	zassert_equal(state.status, BRAKE_STATUS_FAULT);
	zassert_true((state.fault_bits & kBrakeFaultMotionTimeoutBit) != 0U);
	zassert_equal(brake_logic_motor_in1(&state), 0U);
	zassert_equal(brake_logic_motor_in2(&state), 0U);
}

/* 9. Sensor hatasi: ADC hatasi veya ham deger aralik disi -> ARIZA, bit0. */
ZTEST(brake_logic, test_sensor_fault_adc_error)
{
	brake_state_t state;

	brake_logic_init(&state, kRawAtZeroPercent, 0U);
	brake_logic_step(&state, kRawAtZeroPercent, false, true, 10U);
	zassert_equal(state.status, BRAKE_STATUS_FAULT);
	zassert_true((state.fault_bits & kBrakeFaultSensorBit) != 0U);
}

ZTEST(brake_logic, test_sensor_fault_out_of_range)
{
	brake_state_t state;

	brake_logic_init(&state, kRawAtZeroPercent, 0U);
	brake_logic_step(&state, kAdcMinRaw - 1, true, true, 10U);
	zassert_equal(state.status, BRAKE_STATUS_FAULT);
	brake_logic_step(&state, kAdcMaxRaw + 1, true, true, 20U);
	zassert_true((state.fault_bits & kBrakeFaultSensorBit) != 0U);
}

/* 10. GPIO hatasi: ARIZA, bit5. */
ZTEST(brake_logic, test_gpio_fault)
{
	brake_state_t state;

	brake_logic_init(&state, kRawAtZeroPercent, 0U);
	brake_logic_step(&state, kRawAtZeroPercent, true, false, 10U);
	zassert_equal(state.status, BRAKE_STATUS_FAULT);
	zassert_true((state.fault_bits & kBrakeFaultGpioBit) != 0U);
}

/* 11. ARIZA'dan cikis: yalnizca neden ortadan kalkmisken RESET. */
ZTEST(brake_logic, test_fault_exit_requires_reason_cleared_and_reset)
{
	brake_state_t state;
	brake_command_t normal = make_command(0U, 3000U, 2U);
	brake_command_t reset = make_reset(3U);

	brake_logic_init(&state, kRawAtZeroPercent, 0U);
	brake_logic_step(&state, kAdcMaxRaw + 50, true, true, 10U);
	zassert_equal(state.status, BRAKE_STATUS_FAULT);
	/* Neden surerken RESET cikarmaz. */
	zassert_false(brake_accept_command(&state, &reset, 20U));
	brake_logic_step(&state, kAdcMaxRaw + 50, true, true, 30U);
	zassert_equal(state.status, BRAKE_STATUS_FAULT);
	/* Normal komut da cikarmaz. */
	zassert_false(brake_accept_command(&state, &normal, 40U));
	/* Neden ortadan kalkti, ama RESET yok. */
	step_ok(&state, kRawAtZeroPercent, 50U);
	zassert_equal(state.status, BRAKE_STATUS_FAULT);
	zassert_true(brake_accept_command(&state, &reset, 60U));
	step_ok(&state, kRawAtZeroPercent, 70U);
	zassert_not_equal(state.status, BRAKE_STATUS_FAULT);
}

/* Bolum 3: gecersiz komut halleri. */
ZTEST(brake_logic, test_invalid_dlc_is_handled_in_main)
{
	brake_state_t state;

	brake_logic_init(&state, kRawAtZeroPercent, 0U);
	brake_logic_mark_invalid_message(&state);
	zassert_true((state.fault_bits & kBrakeFaultInvalidMessageBit) != 0U);
}

ZTEST(brake_logic, test_invalid_command_conditions)
{
	brake_state_t state;
	brake_command_t bad_versions[] = {
		{.command = 0x02U, .flags = 0U, .target_pct = 3000U, .counter = 1U},
		{.command = BRAKE_CMD_SET_TARGET, .flags = 0U, .target_pct = 10001U, .counter = 1U},
		{.command = BRAKE_CMD_SET_TARGET, .flags = 0x04U, .target_pct = 3000U, .counter = 1U},
		{.command = BRAKE_CMD_SET_TARGET,
		 .flags = BRAKE_FLAG_EMERGENCY | BRAKE_FLAG_RESET,
		 .target_pct = 3000U,
		 .counter = 1U},
		{.command = BRAKE_CMD_SET_TARGET,
		 .flags = BRAKE_FLAG_EMERGENCY,
		 .target_pct = 0U,
		 .counter = 1U},
		{.command = BRAKE_CMD_SET_TARGET,
		 .flags = BRAKE_FLAG_RESET,
		 .target_pct = 100U,
		 .counter = 1U},
	};

	brake_logic_init(&state, kRawAtZeroPercent, 0U);
	for (size_t i = 0; i < ARRAY_SIZE(bad_versions); i++) {
		state.fault_bits = 0U;
		state.target_pct = 0U;
		zassert_false(brake_accept_command(&state, &bad_versions[i], 10U),
			      "index=%zu", i);
		zassert_true((state.fault_bits & kBrakeFaultInvalidMessageBit) != 0U,
			     "index=%zu", i);
		zassert_equal(state.target_pct, 0U, "index=%zu", i);
	}
}

/* Sayaç donmus komut uygulanmaz ama bit4 yakmaz. */
ZTEST(brake_logic, test_frozen_counter_ignored_without_invalid_bit)
{
	brake_state_t state;
	brake_command_t command = make_command(0U, 3000U, 5U);
	brake_command_t duplicate = make_command(0U, 7000U, 5U);

	brake_logic_init(&state, kRawAtZeroPercent, 0U);
	zassert_true(brake_accept_command(&state, &command, 0U));
	zassert_false(brake_accept_command(&state, &duplicate, 50U));
	zassert_equal(state.target_pct, 30U);
	zassert_equal((state.fault_bits & kBrakeFaultInvalidMessageBit), 0U);
}

/* Gecersiz komut ve sayac donmus komut CAN zaman asimini sifirlamaz. */
ZTEST(brake_logic, test_invalid_and_duplicate_do_not_reset_timeout)
{
	brake_state_t state;
	brake_command_t command = make_command(0U, 3000U, 1U);
	brake_command_t invalid = {.command = 0x02U,
				   .flags = 0U,
				   .target_pct = 3000U,
				   .counter = 2U};
	brake_command_t duplicate = make_command(0U, 4000U, 1U);

	brake_logic_init(&state, kRawAtZeroPercent, 0U);
	zassert_true(brake_accept_command(&state, &command, 0U));
	zassert_false(brake_accept_command(&state, &invalid, 150U));
	zassert_false(brake_accept_command(&state, &duplicate, 180U));
	step_ok(&state, kRawAtZeroPercent, 199U);
	zassert_equal(state.status, BRAKE_STATUS_NORMAL);
	step_ok(&state, kRawAtZeroPercent, 200U);
	zassert_equal(state.status, BRAKE_STATUS_CAN_LOST);
}

/* Bit4 sonraki gecerli komutta soner. */
ZTEST(brake_logic, test_invalid_bit_clears_on_valid_command)
{
	brake_state_t state;
	brake_command_t invalid = {.command = 0x02U,
				   .flags = 0U,
				   .target_pct = 3000U,
				   .counter = 1U};
	brake_command_t valid = make_command(0U, 3000U, 2U);

	brake_logic_init(&state, kRawAtZeroPercent, 0U);
	zassert_false(brake_accept_command(&state, &invalid, 0U));
	zassert_true((state.fault_bits & kBrakeFaultInvalidMessageBit) != 0U);
	zassert_true(brake_accept_command(&state, &valid, 10U));
	zassert_equal((state.fault_bits & kBrakeFaultInvalidMessageBit), 0U);
}

/* 6 + aktuator modeli: S3 benzeri merdiven, her basamakta +-2. */
ZTEST(brake_logic, test_actuator_staircase_reaches_each_step)
{
	const uint16_t targets[] = {2500U, 5000U, 7500U, 10000U, 5000U, 0U};
	brake_state_t state;
	int32_t raw = kRawAtZeroPercent;
	uint32_t now = 0U;
	uint8_t counter = 1U;

	brake_logic_init(&state, (int16_t)raw, now);
	for (size_t i = 0; i < ARRAY_SIZE(targets); i++) {
		brake_command_t command = make_command(0U, targets[i], counter);
		counter++;

		zassert_true(brake_accept_command(&state, &command, now));
		run_actuator_with_commands(&state, &raw, &now, 16000U, 3, 0U, targets[i],
					   &counter);
		zassert_true(state.measured_stroke_pct >= (int16_t)(targets[i] / 100U) -
							 (int16_t)kPositionTolerancePct,
			     "index=%zu stroke=%d", i, state.measured_stroke_pct);
		zassert_true(state.measured_stroke_pct <= (int16_t)(targets[i] / 100U) +
							 (int16_t)kPositionTolerancePct,
			     "index=%zu stroke=%d", i, state.measured_stroke_pct);
		zassert_false(state.is_moving);
	}
}

/* S5 benzeri: %100'den %0'a inerken %60 altinda acil %80 ters yon. */
ZTEST(brake_logic, test_emergency_during_release_reverses)
{
	brake_state_t state;
	brake_command_t release = make_command(0U, 0U, 1U);
	brake_command_t emergency = make_command(BRAKE_FLAG_EMERGENCY, 8000U, 2U);
	int32_t raw = raw_for_stroke_pct(100);
	uint32_t now = 0U;

	brake_logic_init(&state, (int16_t)raw, now);
	zassert_true(brake_accept_command(&state, &release, now));
	run_actuator(&state, &raw, &now, 2000U, 3);
	zassert_equal(brake_logic_motor_in2(&state), 1U);

	while (state.measured_stroke_pct > 60) {
		run_actuator(&state, &raw, &now, kControlPeriodMs, 3);
	}
	zassert_true(brake_accept_command(&state, &emergency, now));
	/* Yon degisimi once COAST. */
	step_ok(&state, raw, now);
	zassert_equal(brake_logic_motor_in2(&state), 0U);
	zassert_equal(brake_logic_motor_in1(&state), 0U);
	/* 100 ms sonra ileri. */
	run_actuator(&state, &raw, &now, kEmergencyDirectionRestMs + kControlPeriodMs, 3);
	zassert_equal(brake_logic_motor_in1(&state), 1U);
	uint8_t counter = 2U;
	run_actuator_with_commands(&state, &raw, &now, 5000U, 3, BRAKE_FLAG_EMERGENCY, 8000U,
				   &counter);
	zassert_true(state.measured_stroke_pct >= 78 && state.measured_stroke_pct <= 82);
	zassert_equal(state.status, BRAKE_STATUS_EMERGENCY);
}
