#include "test.h"

#include "core/batt_limit.h"

#define TICK_S 0.001f
#define SQRT3_BY_2 0.8660254f

// The battery target is 10 A, so with the trim at 0 the phase current is 20 A.
static batt_limit_inputs_t inputs(float battery_current_a) {
	return (batt_limit_inputs_t){ .phase_target_a = 80.0f,
		.battery_target_a = 10.0f,
		.duty = 0.5f / SQRT3_BY_2,
		.overmod_factor = 1.0f,
		.battery_current_a = battery_current_a };
}

static params_t default_params(void) {
	params_t p;
	params_defaults(&p);
	return p;
}

static void readings(void) {
	const float good_duties[] = { -1.0f, -0.0f, 0.5f, 1.0f };
	for (unsigned i = 0; i < sizeof(good_duties) / sizeof(good_duties[0]); i++) {
		CHECK(batt_limit_readings_ok(good_duties[i], -5.0f));
	}
	const float bad_duties[] = { 1.0001f, -1.0001f, NAN, INFINITY, -INFINITY };
	for (unsigned i = 0; i < sizeof(bad_duties) / sizeof(bad_duties[0]); i++) {
		CHECK(!batt_limit_readings_ok(bad_duties[i], 5.0f));
	}
	const float bad_currents_a[] = { NAN, INFINITY, -INFINITY };
	for (unsigned i = 0; i < sizeof(bad_currents_a) / sizeof(bad_currents_a[0]); i++) {
		CHECK(!batt_limit_readings_ok(0.5f, bad_currents_a[i]));
	}
}

static void feed_forward_follows_vescs_modulation(void) {
	params_t p = default_params();
	const float factors[] = { 1.0f, 1.25f, 1.5f };
	for (unsigned i = 0; i < sizeof(factors) / sizeof(factors[0]); i++) {
		for (int sign = -1; sign <= 1; sign += 2) {
			batt_limit_state_t s = { 0 };
			batt_limit_inputs_t in = inputs(10.0f);
			in.duty = 0.4f * (float)sign;
			in.overmod_factor = factors[i];
			batt_limit_output_t out = batt_limit_step(&s, &p, &in, TICK_S);
			CHECK(out.battery_bound);
			CHECK_NEAR(out.phase_a, 10.0f / (SQRT3_BY_2 * factors[i] * 0.4f), 0.001);
		}
	}

	batt_limit_state_t s = { 0 };
	batt_limit_inputs_t in = inputs(2.0f);
	in.battery_target_a = 2.0f;
	in.duty = 0.0f;
	CHECK_NEAR(batt_limit_step(&s, &p, &in, TICK_S).phase_a, 40.0, 0.001); // the 0.05 floor
}

static void the_lower_target_binds(void) {
	params_t p = default_params();
	batt_limit_state_t s = { 0 };
	batt_limit_inputs_t in = inputs(10.0f);
	in.phase_target_a = 19.9f;
	batt_limit_output_t out = batt_limit_step(&s, &p, &in, TICK_S);
	CHECK(!out.battery_bound && out.phase_a == 19.9f);
	in.phase_target_a = 20.1f;
	out = batt_limit_step(&s, &p, &in, TICK_S);
	CHECK(out.battery_bound);
	CHECK_NEAR(out.phase_a, 20.0, 0.001);

	in.battery_target_a = 0.0f; // a gear without battery current gives none
	CHECK(batt_limit_step(&s, &p, &in, TICK_S).phase_a == 0.0f);
}

static void trim_stops_at_20_percent_and_reverses(void) {
	params_t p = default_params();
	p.batt_limit_kp = 0.0f;
	p.batt_limit_ki_per_s = 50.0f;
	batt_limit_state_t s = { 0 };
	for (int i = 0; i < 2; i++) {
		batt_limit_inputs_t in = inputs(i ? 25.0f : -5.0f);
		batt_limit_output_t out = { 0 };
		for (int tick = 0; tick < 200; tick++) {
			out = batt_limit_step(&s, &p, &in, TICK_S);
		}
		CHECK_NEAR(out.phase_a, i ? 16.0 : 24.0, 0.001);
		CHECK_NEAR(s.integral, i ? -0.2 : 0.2, 1e-6);
	}

	// With the proportional part alone at the stop, the integral doesn't wind up behind it.
	p.batt_limit_kp = 1.0f;
	s = (batt_limit_state_t){ 0 };
	batt_limit_inputs_t in = inputs(0.0f);
	for (int tick = 0; tick < 100; tick++) {
		CHECK_NEAR(batt_limit_step(&s, &p, &in, TICK_S).phase_a, 24.0, 0.001);
	}
	CHECK(s.integral == 0.0f);
}

static void integral_holds_while_phase_binds(void) {
	params_t p = default_params();
	batt_limit_state_t s = { 0 };
	batt_limit_inputs_t in = inputs(5.0f);
	batt_limit_step(&s, &p, &in, TICK_S);
	float before = s.integral;
	CHECK(before > 0.0f);
	in.phase_target_a = 10.0f;
	for (int i = 0; i < 1000; i++) {
		batt_limit_step(&s, &p, &in, TICK_S);
	}
	CHECK(s.integral == before);
}

static void small_targets_dont_amplify_noise(void) {
	params_t p = default_params();
	batt_limit_state_t s = { 0 };
	batt_limit_inputs_t in = inputs(0.0f);
	in.battery_target_a = 0.5f; // the error is 0.5 of the 1 A floor, not all of 0.5 A
	CHECK_NEAR(batt_limit_step(&s, &p, &in, TICK_S).phase_a, 1.0f * (1.0f + 0.25f * 0.5f), 0.0001);
}

static void nan_is_kept(void) {
	params_t p = default_params();
	const float phase_targets_a[] = { 5.0f, 80.0f }; // phase-bound and battery-bound
	for (int i = 0; i < 2; i++) {
		batt_limit_inputs_t in = inputs(10.0f);
		in.phase_target_a = phase_targets_a[i];
		batt_limit_state_t s = { .integral = NAN };
		CHECK(isnan(batt_limit_step(&s, &p, &in, TICK_S).phase_a));
		s = (batt_limit_state_t){ .filtered_a = NAN, .filter_ready = true };
		CHECK(isnan(batt_limit_step(&s, &p, &in, TICK_S).phase_a));
		s = (batt_limit_state_t){ 0 };
		in.battery_target_a = NAN;
		CHECK(isnan(batt_limit_step(&s, &p, &in, TICK_S).phase_a));
	}
	batt_limit_inputs_t in = inputs(10.0f);
	in.phase_target_a = NAN;
	batt_limit_state_t s = { 0 };
	CHECK(isnan(batt_limit_step(&s, &p, &in, TICK_S).phase_a));
}

void run_batt_limit_tests(void) {
	RUN_TEST(readings);
	RUN_TEST(feed_forward_follows_vescs_modulation);
	RUN_TEST(the_lower_target_binds);
	RUN_TEST(trim_stops_at_20_percent_and_reverses);
	RUN_TEST(integral_holds_while_phase_binds);
	RUN_TEST(small_targets_dont_amplify_noise);
	RUN_TEST(nan_is_kept);
}
