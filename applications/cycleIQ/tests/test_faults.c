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

void run_faults_tests(void) {
	RUN_TEST(test_bits_match_the_protocol);
	RUN_TEST(test_each_fault_is_logged_once_in_order);
	RUN_TEST(test_a_needed_sensor_latches_after_the_fault_time);
	RUN_TEST(test_a_sensor_the_mode_doesnt_need_never_latches);
	RUN_TEST(test_a_missing_zero_isnt_a_failed_sensor);
	RUN_TEST(test_sensor_fault_suppressed_before_mode_pick_and_on_input_fault);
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
