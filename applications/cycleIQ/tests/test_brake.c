#include "test.h"

#include "core/brake.h"
#include "core/core.h"

#include <string.h>

#define REF_V 3.3f

typedef struct {
	params_t p;
	brake_t brake;
	analog_input_t analog;
	brake_levers_input_t levers;
	uint32_t now_ms;
} rig_t;

static void rig_init(rig_t *r) {
	memset(r, 0, sizeof(*r));
	params_defaults(&r->p);
	brake_init(&r->brake);
	r->analog.ref_v = REF_V;
	r->now_ms = 1000;
}

static void rig_levers(rig_t *r, uint8_t count) {
	r->levers.status = SIGNAL_OK;
	r->levers.count = count;
	memset(r->levers.level, INPUT_LEVEL_UNKNOWN, sizeof(r->levers.level));
}

static void rig_volts(rig_t *r, float v) {
	r->analog.fresh = true;
	r->analog.voltage_v = v;
}

static void rig_step(rig_t *r) {
	r->now_ms++;
	brake_step(&r->brake, &r->p, &r->analog, &r->levers, r->now_ms);
}

static bool braking(const rig_t *r) {
	return signal_ok(&r->brake.braking, r->now_ms, 0) && r->brake.braking.value == 1.0f;
}

static bool released(const rig_t *r) {
	return signal_ok(&r->brake.braking, r->now_ms, 0) && r->brake.braking.value == 0.0f;
}

static void test_no_brake_is_absent(void) {
	rig_t r;
	rig_init(&r);
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_ABSENT);
}

static void test_digital_active_low(void) {
	rig_t r;
	rig_init(&r);
	r.p.brake_digital_active = PARAMS_BRAKE_DIGITAL_ACTIVE_LOW;
	rig_levers(&r, 1);

	rig_step(&r); // the sampler hasn't settled on a level yet
	CHECK(r.brake.braking.status == SIGNAL_INVALID);

	r.levers.level[0] = INPUT_LEVEL_HIGH;
	rig_step(&r);
	CHECK(released(&r));
	r.levers.level[0] = INPUT_LEVEL_LOW;
	rig_step(&r);
	CHECK(braking(&r));
	r.levers.level[0] = INPUT_LEVEL_HIGH;
	rig_step(&r);
	CHECK(released(&r));
}

static void test_digital_active_high(void) {
	rig_t r;
	rig_init(&r);
	r.p.brake_digital_active = PARAMS_BRAKE_DIGITAL_ACTIVE_HIGH;
	rig_levers(&r, 1);

	r.levers.level[0] = INPUT_LEVEL_LOW;
	rig_step(&r);
	CHECK(released(&r));
	r.levers.level[0] = INPUT_LEVEL_HIGH;
	rig_step(&r);
	CHECK(braking(&r));
	r.levers.level[0] = INPUT_LEVEL_LOW;
	rig_step(&r);
	CHECK(released(&r));
}

static void test_two_levers(void) {
	rig_t r;
	rig_init(&r);
	rig_levers(&r, 2);
	r.levers.level[0] = INPUT_LEVEL_HIGH;
	r.levers.level[1] = INPUT_LEVEL_HIGH;
	rig_step(&r);
	CHECK(released(&r));

	r.levers.level[1] = INPUT_LEVEL_LOW;
	rig_step(&r);
	CHECK(braking(&r));

	// One lever unreadable and the other released: not known to be released.
	r.levers.level[1] = INPUT_LEVEL_UNKNOWN;
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);

	// One lever unreadable and the other pulled: braking.
	r.levers.level[0] = INPUT_LEVEL_LOW;
	rig_step(&r);
	CHECK(braking(&r));
}

static void test_analog_threshold_with_hysteresis(void) {
	rig_t r;
	rig_init(&r);
	r.p.brake_analog_threshold_v = 1.5f;
	r.p.brake_analog_hysteresis_v = 0.2f;
	r.analog.status = SIGNAL_OK;

	rig_step(&r); // no samples yet
	CHECK(r.brake.braking.status == SIGNAL_INVALID);

	rig_volts(&r, 0.8f);
	rig_step(&r);
	CHECK(released(&r));
	CHECK_NEAR(r.brake.analog_v, 0.8, 0.002);

	rig_volts(&r, 1.45f);
	rig_step(&r);
	CHECK(released(&r));
	rig_volts(&r, 1.51f);
	rig_step(&r);
	CHECK(braking(&r));

	// Inside the hysteresis band it stays on.
	rig_volts(&r, 1.4f);
	rig_step(&r);
	CHECK(braking(&r));
	rig_volts(&r, 1.31f);
	rig_step(&r);
	CHECK(braking(&r));
	rig_volts(&r, 1.29f);
	rig_step(&r);
	CHECK(released(&r));

	// And off, the band doesn't turn it on.
	rig_volts(&r, 1.45f);
	rig_step(&r);
	CHECK(released(&r));

	// Hysteresis 0: one threshold.
	r.p.brake_analog_hysteresis_v = 0.0f;
	rig_volts(&r, 1.5f);
	rig_step(&r);
	CHECK(braking(&r));
	rig_volts(&r, 1.49f);
	rig_step(&r);
	CHECK(released(&r));
}

static void test_analog_rails_are_invalid(void) {
	rig_t r;
	rig_init(&r);
	r.analog.status = SIGNAL_OK;

	rig_volts(&r, 0.0f); // open, with a pull to ground, or shorted to ground
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
	rig_volts(&r, 0.09f);
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
	rig_volts(&r, 0.12f);
	rig_step(&r);
	CHECK(released(&r));

	rig_volts(&r, REF_V); // shorted to the supply
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
	rig_volts(&r, REF_V - 0.09f);
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
	rig_volts(&r, REF_V - 0.12f);
	rig_step(&r);
	CHECK(braking(&r));

	// A rail while braking doesn't leave it latched on once the reading is back.
	rig_volts(&r, REF_V);
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
	rig_volts(&r, 1.4f);
	rig_step(&r);
	CHECK(released(&r));

	// Braking on a digital lever wins over an analog rail.
	rig_levers(&r, 1);
	r.levers.level[0] = INPUT_LEVEL_LOW;
	rig_volts(&r, 0.0f);
	rig_step(&r);
	CHECK(braking(&r));

	// A release point inside the rail band would latch braking.
	r.levers.level[0] = INPUT_LEVEL_HIGH;
	r.p.brake_analog_threshold_v = 0.6f;
	r.p.brake_analog_hysteresis_v = 0.55f;
	rig_volts(&r, 1.0f);
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
	r.p.brake_analog_hysteresis_v = 0.5f - BRAKE_RAIL_MARGIN_V;
	rig_step(&r);
	CHECK(braking(&r));
	rig_volts(&r, 0.4f);
	rig_step(&r);
	CHECK(braking(&r));
	rig_volts(&r, 0.09f + BRAKE_RAIL_MARGIN_V);
	rig_step(&r);
	CHECK(released(&r));

	// A reference that can't hold the rail margins.
	r.levers.level[0] = INPUT_LEVEL_HIGH;
	rig_volts(&r, 1.0f);
	r.analog.ref_v = 0.0f;
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
	r.analog.ref_v = NAN;
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
}

static void test_analog_sample_gaps(void) {
	rig_t r;
	rig_init(&r);
	r.analog.status = SIGNAL_OK;
	rig_volts(&r, 2.0f);
	rig_step(&r);
	CHECK(braking(&r));

	// Ticks without samples keep the last reading for up to the gap.
	r.analog.fresh = false;
	r.analog.voltage_v = 0.0f;
	for (int i = 0; i < BRAKE_ANALOG_MAX_GAP_MS; i++) {
		rig_step(&r);
		CHECK(braking(&r));
	}
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);

	rig_volts(&r, 0.8f);
	rig_step(&r);
	CHECK(released(&r));
}

static void test_unread_brakes_are_invalid(void) {
	rig_t r;
	rig_init(&r);
	rig_levers(&r, 1);
	r.levers.level[0] = INPUT_LEVEL_LOW;
	rig_step(&r);
	CHECK(braking(&r));
	r.levers.status = SIGNAL_INVALID;
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);

	// One brake unread and the other released: not known to be released.
	r.levers.status = SIGNAL_OK;
	r.levers.level[0] = INPUT_LEVEL_HIGH;
	r.analog.status = SIGNAL_INVALID;
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
	r.analog.status = SIGNAL_OK;
	r.levers.status = SIGNAL_INVALID;
	rig_volts(&r, 0.8f);
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
	rig_volts(&r, 2.0f);
	rig_step(&r);
	CHECK(braking(&r));

	// Any status but OK and ABSENT is unread.
	r.analog.status = SIGNAL_STALE;
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID && r.brake.analog_v == 0.0f);
	r.analog.status = SIGNAL_ABSENT;
	r.levers.status = SIGNAL_STALE;
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);

	r.levers.status = SIGNAL_OK;
	brake_step(&r.brake, NULL, &r.analog, &r.levers, ++r.now_ms);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
	brake_step(&r.brake, &r.p, NULL, &r.levers, ++r.now_ms);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
	brake_step(&r.brake, &r.p, &r.analog, NULL, ++r.now_ms);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
	brake_step(NULL, &r.p, &r.analog, &r.levers, r.now_ms);
	brake_init(NULL);
}

static void test_core_step_wiring(void) {
	params_t p;
	params_defaults(&p);
	core_state_t state;
	core_init(&state);
	core_inputs_t in = { .params = &p, .now_ms = 5 };
	core_outputs_t out;
	core_step(&state, &in, &out);
	CHECK(state.brake.braking.status == SIGNAL_ABSENT);

	in.sensors.brake_analog =
			(analog_input_t){ .status = SIGNAL_OK, .fresh = true, .voltage_v = 2.418f, .ref_v = REF_V };
	core_step(&state, &in, &out);
	CHECK(signal_ok(&state.brake.braking, 5, 0) && state.brake.braking.value == 1.0f);
	CHECK_NEAR(state.brake.analog_v, 2.418, 0.002);
	CHECK(out.phase_current_a == 0.0f);

	in.sensors.brake_analog.ref_v = 0.0f; // the HAL didn't set the reference
	core_step(&state, &in, &out);
	CHECK(state.brake.braking.status == SIGNAL_INVALID);
	in.sensors.brake_digital = (brake_levers_input_t){ .status = SIGNAL_OK, .count = 1 };
	core_step(&state, &in, &out); // low: a pulled active-low lever
	CHECK(signal_ok(&state.brake.braking, 5, 0) && state.brake.braking.value == 1.0f);
}

void run_brake_tests(void) {
	RUN_TEST(test_no_brake_is_absent);
	RUN_TEST(test_digital_active_low);
	RUN_TEST(test_digital_active_high);
	RUN_TEST(test_two_levers);
	RUN_TEST(test_analog_threshold_with_hysteresis);
	RUN_TEST(test_analog_rails_are_invalid);
	RUN_TEST(test_analog_sample_gaps);
	RUN_TEST(test_unread_brakes_are_invalid);
	RUN_TEST(test_core_step_wiring);
}
