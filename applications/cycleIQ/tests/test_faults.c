#include "test.h"

#include "core/faults.h"

#include <stdint.h>

#define BIT(fault) (1U << (fault))
#define FAULT_TIME_MS 1000
#define STUCK_TIME_MS 5000

typedef struct {
	params_t p;
	faults_t faults;
	faults_inputs_t in;
	float noise_nm; // on the unsmoothed torque
} rig_t;

// The stuck-torque check's filter follows a step within this time.
#define SETTLE_MS 500

static void run(rig_t *r, uint32_t ms) {
	for (uint32_t i = 0; i < ms; i++) {
		r->in.now_ms++;
		signal_f32_t *signals[] = { &r->in.pedalling, &r->in.torque_nm, &r->in.cadence_rpm, &r->in.braking };
		for (unsigned s = 0; s < 4; s++) {
			signals[s]->t_ms = r->in.now_ms;
		}
		r->in.raw_torque_nm = r->in.torque_nm.value + r->noise_nm;
		faults_step(&r->faults, &r->p, &r->in, 1);
	}
}

// Riding in TORQUE at 20 Nm with a PAS turning at 60 rpm and a released brake. Crosses the wrap.
static void rig_init(rig_t *r) {
	*r = (rig_t){ .in = { .now_ms = UINT32_MAX - SETTLE_MS - 500,
						  .mode = MODE_ID_TORQUE,
						  .check_sensors = true,
						  .assisting = true } };
	params_defaults(&r->p);
	r->in.pedalling = (signal_f32_t){ .status = SIGNAL_OK, .value = 1.0f };
	r->in.torque_nm = (signal_f32_t){ .status = SIGNAL_OK, .value = 20.0f };
	r->in.cadence_rpm = (signal_f32_t){ .status = SIGNAL_OK, .value = 60.0f };
	r->in.braking = (signal_f32_t){ .status = SIGNAL_OK, .value = 0.0f };
	run(r, SETTLE_MS);
}

// Nothing latched up to just under ms, then only this fault.
static void check_latches_after(rig_t *r, uint32_t ms, fault_id_t fault) {
	run(r, ms - 1);
	CHECK(r->faults.bits == 0);
	run(r, 1);
	CHECK(r->faults.bits == BIT(fault));
}

static void test_bits_match_the_protocol(void) {
	CHECK(FAULT_OUTPUT == 0 && FAULT_INPUT == 1 && FAULT_SENSOR == 2);
	CHECK(FAULT_STUCK_TORQUE == 3 && FAULT_HALL == 4 && FAULT_VESC == 5);
}

static void test_each_fault_is_logged_once_in_order(void) {
	faults_t faults = { 0 };
	for (uint8_t round = 0; round < 2; round++) {
		for (uint8_t i = 0; i < FAULT_COUNT; i++) {
			fault_snapshot_t at = { .uptime_s = 10U * round + i, .vesc_fault = i };
			faults_latch(&faults, (fault_id_t)(FAULT_COUNT - 1 - i), &at);
		}
	}
	CHECK(faults.bits == 0x3F && faults.log_count == FAULT_COUNT);
	for (uint8_t i = 0; i < FAULT_COUNT; i++) {
		CHECK(faults.log[i].fault == FAULT_COUNT - 1u - i);
		CHECK(faults.log[i].at.uptime_s == i && faults.log[i].at.vesc_fault == i);
	}
}

static void test_a_needed_sensor_latches_after_the_fault_time(void) {
	const uint8_t bad[] = { SIGNAL_INVALID, SIGNAL_STALE };
	for (unsigned i = 0; i < 6; i++) {
		rig_t r;
		rig_init(&r);
		r.in.mode = i / 2 == 0 ? MODE_ID_PAS : MODE_ID_TORQUE;
		signal_f32_t *sensors[] = { &r.in.pedalling, &r.in.torque_nm, &r.in.braking };
		signal_f32_t *sensor = sensors[i / 2];
		run(&r, 10);
		sensor->status = bad[i % 2];
		run(&r, FAULT_TIME_MS - 1);
		sensor->status = SIGNAL_OK; // one good reading restarts the time
		run(&r, 1);
		sensor->status = bad[i % 2];
		check_latches_after(&r, FAULT_TIME_MS, FAULT_SENSOR);

		sensor->status = SIGNAL_OK;
		run(&r, 1000);
		CHECK(r.faults.bits == BIT(FAULT_SENSOR) && r.faults.log_count == 1);
	}
}

static void test_a_sensor_the_mode_doesnt_need_never_latches(void) {
	rig_t r;
	rig_init(&r);
	r.in.pedalling.status = SIGNAL_INVALID;
	run(&r, 10 * FAULT_TIME_MS);
	CHECK(r.faults.bits == 0);

	rig_init(&r);
	r.in.mode = MODE_ID_PAS;
	r.in.torque_nm.status = SIGNAL_INVALID;
	r.in.braking.status = SIGNAL_ABSENT;
	run(&r, 10 * FAULT_TIME_MS);
	CHECK(r.faults.bits == 0);
}

static void test_a_missing_zero_isnt_a_failed_sensor(void) {
	rig_t r;
	rig_init(&r);
	r.in.torque_nm.status = SIGNAL_INVALID;
	r.in.torque_needs_zero = true;
	run(&r, 10 * FAULT_TIME_MS);
	CHECK(r.faults.bits == 0);
	r.in.torque_needs_zero = false;
	check_latches_after(&r, FAULT_TIME_MS, FAULT_SENSOR);
}

static void test_stuck_torque_with_a_stopped_or_unreadable_crank(void) {
	const uint8_t cadence[] = { SIGNAL_OK, SIGNAL_INVALID, SIGNAL_STALE };
	for (unsigned i = 0; i < sizeof(cadence); i++) {
		rig_t r;
		rig_init(&r);
		run(&r, 2 * STUCK_TIME_MS); // pedalling
		CHECK(r.faults.bits == 0);
		r.in.torque_nm.value = r.p.stuck_torque_nm + 0.1f;
		run(&r, SETTLE_MS);
		r.in.cadence_rpm = (signal_f32_t){ .status = cadence[i] };
		check_latches_after(&r, STUCK_TIME_MS, FAULT_STUCK_TORQUE);

		rig_init(&r);
		r.in.torque_nm.value = r.p.stuck_torque_nm - 0.1f;
		run(&r, SETTLE_MS);
		r.in.cadence_rpm = (signal_f32_t){ .status = cadence[i] };
		run(&r, 10 * STUCK_TIME_MS);
		CHECK(r.faults.bits == 0);
	}
}

static void test_turning_the_crank_restarts_the_stuck_time(void) {
	rig_t r;
	rig_init(&r);
	r.in.cadence_rpm.value = 0.0f;
	run(&r, STUCK_TIME_MS - 1);
	r.in.cadence_rpm.value = 20.0f;
	run(&r, 1);
	r.in.cadence_rpm.value = 0.0f;
	check_latches_after(&r, STUCK_TIME_MS, FAULT_STUCK_TORQUE);
}

static void test_letting_go_restarts_the_stuck_time(void) {
	rig_t r;
	rig_init(&r);
	r.in.cadence_rpm.value = 0.0f;
	run(&r, STUCK_TIME_MS - 100);
	r.in.torque_nm.value = 0.0f;
	run(&r, 99);
	r.in.torque_nm.value = 20.0f;
	run(&r, STUCK_TIME_MS);
	CHECK(r.faults.bits == 0);
	run(&r, 100);
	CHECK(r.faults.bits == BIT(FAULT_STUCK_TORQUE));
}

static void test_stuck_time_pauses_without_assist_or_a_reading(void) {
	rig_t r;
	rig_init(&r);
	r.in.cadence_rpm.value = 0.0f;
	run(&r, STUCK_TIME_MS - 1);
	r.in.assisting = false; // the brake, at the lights
	run(&r, 10 * STUCK_TIME_MS);
	r.in.assisting = true;
	r.in.torque_nm = (signal_f32_t){ .status = SIGNAL_INVALID };
	run(&r, FAULT_TIME_MS / 2);
	CHECK(r.faults.bits == 0);
	r.in.torque_nm = (signal_f32_t){ .status = SIGNAL_OK, .value = 20.0f };
	run(&r, 1);
	CHECK(r.faults.bits == BIT(FAULT_STUCK_TORQUE));
}

static void test_stuck_torque_doesnt_stop_a_pas_rider(void) {
	rig_t r;
	rig_init(&r);
	r.in.mode = MODE_ID_PAS;
	r.in.cadence_rpm.value = 0.0f; // the CAN sensor's, frozen like its torque
	run(&r, 10 * STUCK_TIME_MS);
	CHECK(r.faults.bits == 0);
}

static void test_without_cadence_still_torque_is_stuck(void) {
	rig_t r;
	rig_init(&r);
	r.in.cadence_rpm.status = SIGNAL_ABSENT;
	uint32_t seed = 42;
	for (uint32_t ms = 0; ms < STUCK_TIME_MS; ms++) {
		seed = seed * 1664525u + 1013904223u;
		r.noise_nm = 4.0f * ((float)(seed >> 16) / 65535.0f - 0.5f); // twice the spread
		run(&r, 1);
	}
	CHECK(r.faults.bits == BIT(FAULT_STUCK_TORQUE));
}

static void test_without_cadence_moving_torque_is_a_rider(void) {
	// Steep climbs that never drop below the stuck threshold.
	const float strokes_per_s[] = { 1.0f, 4.0f }; // 30 and 120 rpm
	for (unsigned i = 0; i < 2; i++) {
		rig_t r;
		rig_init(&r);
		r.in.cadence_rpm.status = SIGNAL_ABSENT;
		for (uint32_t ms = 0; ms < 60000; ms++) {
			r.in.torque_nm.value = 40.0f + 10.0f * sinf(6.2831853f * strokes_per_s[i] * (float)ms / 1000.0f);
			run(&r, 1);
		}
		CHECK(r.faults.bits == 0);
	}
}

static void test_without_cadence_a_movement_restarts_the_time_with_assist_off(void) {
	rig_t r;
	rig_init(&r);
	r.in.cadence_rpm.status = SIGNAL_ABSENT;
	run(&r, STUCK_TIME_MS - 10);
	r.in.assisting = false;
	r.in.torque_nm.value = 30.0f;
	run(&r, SETTLE_MS);
	r.in.assisting = true;
	check_latches_after(&r, STUCK_TIME_MS, FAULT_STUCK_TORQUE);
}

static void test_vesc_faults_latch_except_the_ones_that_clear_themselves(void) {
	for (unsigned code = 0; code <= UINT8_MAX; code++) {
		rig_t r;
		rig_init(&r);
		r.in.snapshot = (fault_snapshot_t){ .vesc_fault = (uint8_t)code, .uptime_s = 7 };
		run(&r, 1);
		bool latches = code != 0 && code != FAULTS_VESC_OVER_TEMP_FET && code != FAULTS_VESC_OVER_TEMP_MOTOR &&
				code != FAULTS_VESC_WATCHDOG_RESET;
		CHECK(r.faults.bits == (latches ? BIT(FAULT_VESC) : 0));
		CHECK(!latches || (r.faults.log[0].at.vesc_fault == code && r.faults.log[0].at.uptime_s == 7));
	}
}

static void test_sensor_fault_suppressed_before_mode_pick_and_on_input_fault(void) {
	rig_t r;
	rig_init(&r);
	r.in.check_sensors = false;
	r.in.torque_nm.status = SIGNAL_INVALID;
	r.in.braking.status = SIGNAL_INVALID;
	run(&r, 5 * FAULT_TIME_MS);
	CHECK(r.faults.bits == 0);
	CHECK(r.faults.torque_bad_ms == 0 && r.faults.brake_bad_ms == 0);

	// Enabling sensor checks starts counting from 0, not from the pre-pick time.
	r.in.check_sensors = true;
	check_latches_after(&r, FAULT_TIME_MS, FAULT_SENSOR);

	// While FAULT_INPUT is latched, FAULT_SENSOR never latches.
	rig_init(&r);
	fault_snapshot_t at = { .uptime_s = 1 };
	faults_latch(&r.faults, FAULT_INPUT, &at);
	r.in.braking.status = SIGNAL_INVALID;
	r.in.torque_nm.status = SIGNAL_INVALID;
	run(&r, 5 * FAULT_TIME_MS);
	CHECK(r.faults.bits == BIT(FAULT_INPUT) && r.faults.log_count == 1);
}

static hall_input_t valid_foc_hall(void) {
	// CycleIQ Mini default 120-degree FOC Hall table.
	return (hall_input_t){
		.mode = HALL_MODE_FOC, .port_ok = true, .state = 1, .table = { 255, 132, 199, 168, 65, 96, 32, 255 }
	};
}

static hall_input_t valid_foc_60_hall(void) {
	// 60-degree Hall spacing: states 0 and 7 are valid, states 2 and 5 are unused (255).
	return (hall_input_t){
		.mode = HALL_MODE_FOC, .port_ok = true, .state = 0, .table = { 0, 33, 255, 66, 100, 255, 133, 166 }
	};
}

static hall_input_t valid_bldc_hall(void) {
	return (hall_input_t){ .mode = HALL_MODE_BLDC, .port_ok = true, .state = 1, .table = { -1, 1, 3, 2, 5, 6, 4, -1 } };
}

static hall_input_t valid_bldc_60_hall(void) {
	return (hall_input_t){ .mode = HALL_MODE_BLDC, .port_ok = true, .state = 7, .table = { 1, 2, -1, 3, 4, -1, 5, 6 } };
}

static void test_hall_skipped_when_unconfigured(void) {
	rig_t r;
	rig_init(&r);
	r.in.hall = (hall_input_t){ .mode = HALL_MODE_NONE, .port_ok = false, .state = 7, .table = { 0 } };
	CHECK(faults_hall_passed(&r.faults, &r.in.hall));
	run(&r, 10000);
	CHECK(r.faults.bits == 0);
}

static void test_hall_state_debounce_and_pre_mode_pick(void) {
	// 120-degree table: states 1..6 are valid, 0, 7 and 8 are bad.
	rig_t r;
	rig_init(&r);
	r.in.hall = valid_foc_hall();
	for (uint8_t s = 1; s <= 6; s++) {
		r.in.hall.state = s;
		run(&r, 100);
	}
	CHECK(r.faults.bits == 0 && faults_hall_passed(&r.faults, &r.in.hall));

	// 0, 7 and out-of-range 8 debounce for FAULTS_HALL_DEBOUNCE_MS, even before mode pick.
	const uint8_t bad_states[] = { 0, 7, 8 };
	for (unsigned i = 0; i < sizeof(bad_states); i++) {
		rig_init(&r);
		r.in.check_sensors = false;
		r.in.hall = valid_foc_hall();
		r.in.hall.state = bad_states[i];
		run(&r, FAULTS_HALL_DEBOUNCE_MS - 1);
		CHECK(r.faults.bits == 0 && !faults_hall_passed(&r.faults, &r.in.hall));
		r.in.hall.state = 3; // one good sample resets debounce
		run(&r, 1);
		CHECK(r.faults.bits == 0 && faults_hall_passed(&r.faults, &r.in.hall));
		r.in.hall.state = bad_states[i];
		check_latches_after(&r, FAULTS_HALL_DEBOUNCE_MS, FAULT_HALL);

		// Recovery does not clear the latch.
		r.in.hall.state = 3;
		run(&r, 1000);
		CHECK(r.faults.bits == BIT(FAULT_HALL) && r.faults.log_count == 1);
	}
}

static void test_hall_foc_table_and_port_checks(void) {
	// CycleIQ 75_100 table and exact 0..200 boundary (2 invalid slots > 200).
	const int16_t good_tables[][8] = {
		{ 255, 164, 98, 128, 28, 0, 62, 255 },
		{ 201, 0, 33, 66, 100, 133, 200, 255 },
	};
	for (unsigned i = 0; i < sizeof(good_tables) / sizeof(good_tables[0]); i++) {
		rig_t r;
		rig_init(&r);
		r.in.hall = valid_foc_hall();
		for (int k = 0; k < 8; k++) {
			r.in.hall.table[k] = good_tables[i][k];
		}
		run(&r, 100);
		CHECK(r.faults.bits == 0 && faults_hall_passed(&r.faults, &r.in.hall));
	}

	// 60-degree FOC table: states {0, 1, 3, 4, 6, 7} pass; unused states {2, 5} latch after debounce.
	rig_t r;
	rig_init(&r);
	r.in.hall = valid_foc_60_hall();
	const uint8_t ok_60[] = { 0, 1, 3, 4, 6, 7 };
	for (unsigned i = 0; i < sizeof(ok_60); i++) {
		r.in.hall.state = ok_60[i];
		run(&r, 50);
	}
	CHECK(r.faults.bits == 0 && faults_hall_passed(&r.faults, &r.in.hall));
	const uint8_t bad_60[] = { 2, 5 };
	for (unsigned i = 0; i < sizeof(bad_60); i++) {
		rig_init(&r);
		r.in.hall = valid_foc_60_hall();
		r.in.hall.state = bad_60[i];
		check_latches_after(&r, FAULTS_HALL_DEBOUNCE_MS, FAULT_HALL);
	}

	// Dropping a valid slot (only 5 valid), negative/out-of-uint8 entry fails.
	const int16_t bad_vals[] = { 201, 255, -1, 256 };
	for (unsigned b = 0; b < sizeof(bad_vals) / sizeof(bad_vals[0]); b++) {
		for (int slot = 1; slot <= 6; slot++) {
			rig_init(&r);
			r.in.hall = valid_foc_hall();
			r.in.hall.table[slot] = bad_vals[b];
			check_latches_after(&r, FAULTS_HALL_DEBOUNCE_MS, FAULT_HALL);
		}
	}

	// Stray 7th valid entry in slot 0 or slot 7 fails (table must have exactly 6 valid slots).
	const int stray_slots[] = { 0, 7 };
	for (unsigned i = 0; i < sizeof(stray_slots) / sizeof(stray_slots[0]); i++) {
		rig_init(&r);
		r.in.hall = valid_foc_hall();
		r.in.hall.table[stray_slots[i]] = 10;
		check_latches_after(&r, FAULTS_HALL_DEBOUNCE_MS, FAULT_HALL);
	}

	// Duplicate entries (including all zeros) and wrong sensor port mode fail.
	rig_init(&r);
	r.in.hall = valid_foc_hall();
	r.in.hall.table[4] = r.in.hall.table[1];
	check_latches_after(&r, FAULTS_HALL_DEBOUNCE_MS, FAULT_HALL);

	rig_init(&r);
	r.in.hall = (hall_input_t){ .mode = HALL_MODE_FOC, .port_ok = true, .state = 2, .table = { 0 } };
	check_latches_after(&r, FAULTS_HALL_DEBOUNCE_MS, FAULT_HALL);

	rig_init(&r);
	r.in.hall = valid_foc_hall();
	r.in.hall.port_ok = false;
	check_latches_after(&r, FAULTS_HALL_DEBOUNCE_MS, FAULT_HALL);
}

static void test_hall_bldc_table_and_unknown_mode(void) {
	rig_t r;
	rig_init(&r);
	r.in.hall = valid_bldc_hall();
	run(&r, 100);
	CHECK(r.faults.bits == 0 && faults_hall_passed(&r.faults, &r.in.hall));

	// 60-degree BLDC table: states {0, 1, 3, 4, 6, 7} pass; unused states {2, 5} latch.
	rig_init(&r);
	r.in.hall = valid_bldc_60_hall();
	const uint8_t ok_60[] = { 0, 1, 3, 4, 6, 7 };
	for (unsigned i = 0; i < sizeof(ok_60); i++) {
		r.in.hall.state = ok_60[i];
		run(&r, 50);
	}
	CHECK(r.faults.bits == 0 && faults_hall_passed(&r.faults, &r.in.hall));
	r.in.hall.state = 2;
	check_latches_after(&r, FAULTS_HALL_DEBOUNCE_MS, FAULT_HALL);

	// Out-of-range entry (-1 leaving only 5 valid, 0, 7, -2) on each slot 1..6.
	const int16_t bad_vals[] = { -1, 0, 7, -2 };
	for (unsigned b = 0; b < sizeof(bad_vals) / sizeof(bad_vals[0]); b++) {
		for (int slot = 1; slot <= 6; slot++) {
			rig_init(&r);
			r.in.hall = valid_bldc_hall();
			r.in.hall.table[slot] = bad_vals[b];
			check_latches_after(&r, FAULTS_HALL_DEBOUNCE_MS, FAULT_HALL);
		}
	}

	// Stray non-(-1) entry in slot 0 or 7, duplicate step, and wrong sensor port mode fail.
	rig_init(&r);
	r.in.hall = valid_bldc_hall();
	r.in.hall.table[0] = 0;
	check_latches_after(&r, FAULTS_HALL_DEBOUNCE_MS, FAULT_HALL);

	rig_init(&r);
	r.in.hall = valid_bldc_hall();
	r.in.hall.table[2] = r.in.hall.table[1];
	check_latches_after(&r, FAULTS_HALL_DEBOUNCE_MS, FAULT_HALL);

	rig_init(&r);
	r.in.hall = valid_bldc_hall();
	r.in.hall.port_ok = false;
	check_latches_after(&r, FAULTS_HALL_DEBOUNCE_MS, FAULT_HALL);

	// Unknown mode value fails safe.
	rig_init(&r);
	r.in.hall = valid_foc_hall();
	r.in.hall.mode = (hall_mode_t)99;
	check_latches_after(&r, FAULTS_HALL_DEBOUNCE_MS, FAULT_HALL);
}

static void test_faults_hall_passed(void) {
	faults_t f = { 0 };
	params_t p;
	params_defaults(&p);
	faults_inputs_t in = { .hall = { .mode = HALL_MODE_NONE } };
	// Unconfigured passes immediately.
	CHECK(faults_hall_passed(&f, &in.hall));

	// Configured: false before the first good step, true once seen good and current reading is ok.
	in.hall = valid_foc_hall();
	CHECK(!faults_hall_passed(&f, &in.hall));
	faults_step(&f, &p, &in, 1);
	CHECK(faults_hall_passed(&f, &in.hall));

	// Current-tick bad reading immediately blocks before debounce latches.
	hall_input_t bad = valid_foc_hall();
	bad.state = 7;
	CHECK(!faults_hall_passed(&f, &bad));

	// Debounce running blocks even on a recovered reading until faults_step() clears it.
	in.hall = bad;
	faults_step(&f, &p, &in, 1);
	CHECK(!faults_hall_passed(&f, &bad));
	hall_input_t good = valid_foc_hall();
	CHECK(!faults_hall_passed(&f, &good));
	in.hall = good;
	faults_step(&f, &p, &in, 1);
	CHECK(faults_hall_passed(&f, &good));

	// Once FAULT_HALL latches, faults_hall_passed() returns true so SELFTEST can finish into FAULT.
	in.hall = bad;
	for (uint32_t ms = 0; ms < FAULTS_HALL_DEBOUNCE_MS; ms++) {
		faults_step(&f, &p, &in, 1);
	}
	CHECK((f.bits & BIT(FAULT_HALL)) != 0);
	CHECK(faults_hall_passed(&f, &bad));
}

void run_faults_tests(void) {
	RUN_TEST(test_bits_match_the_protocol);
	RUN_TEST(test_each_fault_is_logged_once_in_order);
	RUN_TEST(test_a_needed_sensor_latches_after_the_fault_time);
	RUN_TEST(test_a_sensor_the_mode_doesnt_need_never_latches);
	RUN_TEST(test_a_missing_zero_isnt_a_failed_sensor);
	RUN_TEST(test_sensor_fault_suppressed_before_mode_pick_and_on_input_fault);
	RUN_TEST(test_hall_skipped_when_unconfigured);
	RUN_TEST(test_hall_state_debounce_and_pre_mode_pick);
	RUN_TEST(test_hall_foc_table_and_port_checks);
	RUN_TEST(test_hall_bldc_table_and_unknown_mode);
	RUN_TEST(test_faults_hall_passed);
	RUN_TEST(test_stuck_torque_with_a_stopped_or_unreadable_crank);
	RUN_TEST(test_turning_the_crank_restarts_the_stuck_time);
	RUN_TEST(test_letting_go_restarts_the_stuck_time);
	RUN_TEST(test_stuck_time_pauses_without_assist_or_a_reading);
	RUN_TEST(test_stuck_torque_doesnt_stop_a_pas_rider);
	RUN_TEST(test_without_cadence_still_torque_is_stuck);
	RUN_TEST(test_without_cadence_moving_torque_is_a_rider);
	RUN_TEST(test_without_cadence_a_movement_restarts_the_time_with_assist_off);
	RUN_TEST(test_vesc_faults_latch_except_the_ones_that_clear_themselves);
}
