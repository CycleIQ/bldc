#include "test.h"

#include "core/batt_limit.h"

#include <float.h>

#define DT_S 0.001f

static batt_limit_inputs_t inputs(float duty, float current_a) {
	batt_limit_inputs_t in = { .now_ms = 100, .phase_target_a = 80.0f, .battery_target_a = 10.0f };
	signal_update(&in.duty, duty, in.now_ms);
	signal_update(&in.battery_current_a, current_a, in.now_ms);
	return in;
}

static void feed_forward_and_trim(void) {
	params_t p;
	params_defaults(&p);
	batt_limit_state_t s = { 0 };
	batt_limit_inputs_t in = inputs(-0.5f, 10.0f);
	batt_limit_output_t out = batt_limit_step(&s, &p, &in, DT_S);
	CHECK(out.bound == BATT_LIMIT_BATTERY);
	CHECK_NEAR(out.phase_a, 20.0f, 0.001f);
	in.phase_target_a = 20.0f;
	CHECK(batt_limit_step(&s, &p, &in, DT_S).bound == BATT_LIMIT_PHASE);

	batt_limit_reset(&s);
	in = inputs(0.0f, 2.0f);
	in.battery_target_a = 2.0f;
	CHECK_NEAR(batt_limit_step(&s, &p, &in, DT_S).phase_a, 40.0f, 0.001f);

	p.batt_limit_kp = 1.0f;
	for (int i = 0; i < 2; i++) {
		batt_limit_reset(&s);
		in = inputs(0.5f, i ? 25.0f : 0.0f);
		for (int tick = 0; tick < 100; tick++) {
			out = batt_limit_step(&s, &p, &in, DT_S);
			CHECK_NEAR(out.phase_a, i ? 10.0f : 30.0f, 0.001f);
			CHECK(s.integral == 0.0f);
		}
	}
}

static void simulate(float duty, float gain) {
	params_t p;
	params_defaults(&p);
	batt_limit_state_t s = { 0 };
	batt_limit_inputs_t in = inputs(duty, 0.0f);
	float actual_a = 0.0f;
	uint32_t seed = 42;
	for (uint32_t tick = 0; tick < 1500; tick++) {
		seed = seed * 1664525u + 1013904223u;
		float noise_a = (float)(seed >> 16) / 65535.0f - 0.5f;
		in.now_ms = tick;
		signal_update(&in.duty, duty, tick);
		signal_update(&in.battery_current_a, actual_a + noise_a, tick);
		batt_limit_output_t out = batt_limit_step(&s, &p, &in, DT_S);
		CHECK(out.phase_a >= 0.0f && out.phase_a <= in.phase_target_a);
		CHECK(out.bound == BATT_LIMIT_BATTERY);
		actual_a += DT_S / 0.03f * (out.phase_a * duty * gain - actual_a);
		if (tick >= 449) {
			CHECK_NEAR(actual_a, in.battery_target_a, 0.05f * in.battery_target_a);
		}
	}
}

static void settles_with_noise_and_lag(void) {
	const float duties[] = { 0.2f, 0.5f, 0.9f };
	for (int i = 0; i < 3; i++) {
		simulate(duties[i], 0.8f);
		simulate(duties[i], 1.2f);
	}
}

static void phase_bound_and_reset(void) {
	params_t p;
	params_defaults(&p);
	batt_limit_inputs_t in = inputs(0.5f, 5.0f);
	batt_limit_state_t s = { 0 };
	batt_limit_step(&s, &p, &in, DT_S);
	float before = s.integral;
	CHECK(before > 0.0f);
	in.phase_target_a = 10.0f;
	for (int i = 0; i < 10000; i++) {
		batt_limit_output_t out = batt_limit_step(&s, &p, &in, DT_S);
		CHECK(out.bound == BATT_LIMIT_PHASE && out.phase_a == 10.0f);
	}
	CHECK(s.integral == before);
	in.phase_target_a = 80.0f;
	CHECK_NEAR(batt_limit_step(&s, &p, &in, DT_S).phase_a, 20.0f * (1.0f + p.batt_limit_kp * 0.5f + before), 0.001f);
	signal_update(&in.battery_current_a, 10.0f, in.now_ms);
	batt_limit_step(&s, &p, &in, DT_S);
	CHECK(s.filtered_a > 5.0f && s.filtered_a < 10.0f);
	batt_limit_reset(&s);
	CHECK_NEAR(batt_limit_step(&s, &p, &in, DT_S).phase_a, 20.0f, 0.001f);
}

static void sub_amp_error_floor(void) {
	params_t p;
	params_defaults(&p);
	batt_limit_state_t s = { 0 };
	batt_limit_inputs_t in = inputs(0.5f, 0.0f);
	in.battery_target_a = 0.5f;
	CHECK_NEAR(batt_limit_step(&s, &p, &in, DT_S).phase_a, 1.125f, 0.0001f);
}

static void integral_stops_and_reverses(void) {
	params_t p;
	params_defaults(&p);
	p.batt_limit_kp = 0.0f;
	p.batt_limit_ki_per_s = 50.0f;
	batt_limit_state_t s = { 0 };
	batt_limit_inputs_t in = inputs(0.5f, -5.0f);
	for (int i = 0; i < 2; i++) {
		signal_update(&in.battery_current_a, i ? 25.0f : -5.0f, in.now_ms);
		for (int tick = 0; tick < 10; tick++) {
			batt_limit_output_t out = batt_limit_step(&s, &p, &in, 0.01f);
			CHECK(out.bound == BATT_LIMIT_BATTERY);
			CHECK(fabsf(s.integral) <= 0.5f);
			if (tick >= 5) {
				CHECK(s.integral == (i ? -0.5f : 0.5f));
				CHECK_NEAR(out.phase_a, i ? 10.0f : 30.0f, 0.001f);
			}
		}
	}
}

static void expect_cut_from(batt_limit_state_t s, const params_t *p, const batt_limit_inputs_t *in, float dt_s) {
	batt_limit_output_t out = batt_limit_step(&s, p, in, dt_s);
	CHECK(out.bound == BATT_LIMIT_CUT && out.phase_a == 0.0f);
	CHECK(!s.filter_ready && s.filtered_a == 0.0f && s.integral == 0.0f);
}

static void expect_cut(const params_t *p, const batt_limit_inputs_t *in, float dt_s) {
	batt_limit_state_t s = { .integral = 0.3f, .filtered_a = 2.0f, .filter_ready = true };
	expect_cut_from(s, p, in, dt_s);
}

static void corrupted_state_cuts(void) {
	params_t p;
	params_defaults(&p);
	batt_limit_inputs_t in = inputs(0.5f, 5.0f);
	batt_limit_state_t s = { .integral = 0.6f, .filtered_a = 2.0f, .filter_ready = true };
	expect_cut_from(s, &p, &in, DT_S);
	s.integral = NAN;
	expect_cut_from(s, &p, &in, DT_S);
	s.integral = 0.0f;
	s.filtered_a = INFINITY;
	expect_cut_from(s, &p, &in, DT_S);
}

static void input_boundaries(void) {
	params_t p;
	params_defaults(&p);
	for (int sign = -1; sign <= 1; sign += 2) {
		batt_limit_state_t s = { 0 };
		batt_limit_inputs_t in = inputs((float)sign, 10.0f);
		in.now_ms += 2;
		batt_limit_output_t out = batt_limit_step(&s, &p, &in, 0.01f);
		CHECK(out.bound == BATT_LIMIT_BATTERY && out.phase_a == 10.0f);
		expect_cut(&p, &in, 0.0f);
		expect_cut(&p, &in, -DT_S);
		expect_cut(&p, &in, nextafterf(0.01f, INFINITY));
		in.duty.value *= nextafterf(1.0f, INFINITY);
		expect_cut(&p, &in, DT_S);
	}
}

static void invalid_inputs_cut(void) {
	params_t p;
	params_defaults(&p);
	batt_limit_inputs_t in = inputs(0.5f, 5.0f);
	expect_cut(NULL, &in, DT_S);
	expect_cut(&p, NULL, DT_S);
	expect_cut(&p, &in, NAN);
	expect_cut(&p, &in, 0.02f);
	for (int i = 0; i < 2; i++) {
		in = inputs(0.5f, 5.0f);
		signal_f32_t *signal = i ? &in.duty : &in.battery_current_a;
		signal->t_ms -= 3;
		expect_cut(&p, &in, DT_S);
		signal_set_absent(signal);
		expect_cut(&p, &in, DT_S);
		signal_set_invalid(signal, in.now_ms);
		expect_cut(&p, &in, DT_S);
		signal_update(signal, 0.0f, in.now_ms);
		signal->value = NAN;
		expect_cut(&p, &in, DT_S);
	}
	in = inputs(0.5f, 5.0f);
	in.battery_target_a = FLT_MAX;
	expect_cut(&p, &in, DT_S);
	in = inputs(1.1f, 5.0f);
	expect_cut(&p, &in, DT_S);
	in = inputs(0.5f, 5.0f);
	in.phase_target_a = 0.0f;
	expect_cut(&p, &in, DT_S);
	in.phase_target_a = 20.0f;
	in.battery_target_a = 0.0f;
	expect_cut(&p, &in, DT_S);
	in.battery_target_a = INFINITY;
	expect_cut(&p, &in, DT_S);
	in.battery_target_a = 10.0f;
	p.batt_limit_kp = NAN;
	expect_cut(&p, &in, DT_S);
	params_defaults(&p);
	p.batt_limit_ki_per_s = -1.0f;
	expect_cut(&p, &in, DT_S);
}

void run_batt_limit_tests(void) {
	RUN_TEST(feed_forward_and_trim);
	RUN_TEST(settles_with_noise_and_lag);
	RUN_TEST(phase_bound_and_reset);
	RUN_TEST(sub_amp_error_floor);
	RUN_TEST(integral_stops_and_reverses);
	RUN_TEST(corrupted_state_cuts);
	RUN_TEST(input_boundaries);
	RUN_TEST(invalid_inputs_cut);
}
