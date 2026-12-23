#include "test.h"

#include "core/limiters.h"
#include "core/params.h"

#include <stdint.h>

static limiters_inputs_t cool_inputs(uint32_t now_ms) {
	limiters_inputs_t in = {
		.now_ms = now_ms,
		.fet_temp_c = 25.0f,
		.battery_voltage_v = 13.0f * 3.8f,
	};
	signal_update(&in.motor_temp_c, 25.0f, now_ms);
	return in;
}

static void test_reason_protocol_numbers(void) {
	CHECK(LIMIT_REASON_NONE == 0);
	CHECK(LIMIT_REASON_SPEED == 1);
	CHECK(LIMIT_REASON_BATTERY == 2);
	CHECK(LIMIT_REASON_MOTOR_THERMAL == 3);
	CHECK(LIMIT_REASON_FET_THERMAL == 4);
	CHECK(LIMIT_REASON_LOW_VOLTAGE == 5);
}

static void test_motor_thermal_taper(void) {
	params_t p;
	params_defaults(&p);
	const struct {
		float temp_c;
		float scale;
		limit_reason_t reason;
	} cases[] = {
		{ 25.0f, 1.0f, LIMIT_REASON_NONE },
		{ 85.0f, 1.0f, LIMIT_REASON_NONE },
		{ 95.0f, 0.5f, LIMIT_REASON_MOTOR_THERMAL },
		{ 105.0f, 0.0f, LIMIT_REASON_MOTOR_THERMAL },
		{ 120.0f, 0.0f, LIMIT_REASON_MOTOR_THERMAL },
	};
	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		limiters_t state;
		limiters_init(&state);
		limiters_inputs_t in = cool_inputs(100);
		signal_update(&in.motor_temp_c, cases[i].temp_c, 100);
		limiters_output_t out = limiters_step(&state, &p, &in);
		CHECK_NEAR(out.scale, cases[i].scale, 1e-6);
		CHECK(!signbit(out.scale));
		CHECK(out.reason == cases[i].reason);
	}
}

static void test_fet_thermal_taper(void) {
	params_t p;
	params_defaults(&p);
	const struct {
		float temp_c;
		float scale;
		limit_reason_t reason;
	} cases[] = {
		{ 25.0f, 1.0f, LIMIT_REASON_NONE },
		{ 80.0f, 1.0f, LIMIT_REASON_NONE },
		{ 87.5f, 0.5f, LIMIT_REASON_FET_THERMAL },
		{ 95.0f, 0.0f, LIMIT_REASON_FET_THERMAL },
		{ 110.0f, 0.0f, LIMIT_REASON_FET_THERMAL },
	};
	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		limiters_t state;
		limiters_init(&state);
		limiters_inputs_t in = cool_inputs(100);
		in.fet_temp_c = cases[i].temp_c;
		limiters_output_t out = limiters_step(&state, &p, &in);
		CHECK_NEAR(out.scale, cases[i].scale, 1e-6);
		CHECK(!signbit(out.scale));
		CHECK(out.reason == cases[i].reason);
	}
}

static void test_low_voltage_taper(void) {
	params_t p;
	params_defaults(&p);
	p.battery_cells = 10;
	const struct {
		float cell_v;
		float scale;
		limit_reason_t reason;
	} cases[] = {
		{ 4.20f, 1.0f, LIMIT_REASON_NONE },
		{ 3.40f, 1.0f, LIMIT_REASON_NONE },
		{ 3.20f, 0.5f, LIMIT_REASON_LOW_VOLTAGE },
		{ 3.00f, 0.0f, LIMIT_REASON_LOW_VOLTAGE },
		{ 2.70f, 0.0f, LIMIT_REASON_LOW_VOLTAGE },
	};
	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		limiters_t state;
		limiters_init(&state);
		limiters_inputs_t in = cool_inputs(100);
		in.battery_voltage_v = cases[i].cell_v * (float)p.battery_cells;
		limiters_output_t out = limiters_step(&state, &p, &in);
		CHECK_NEAR(out.scale, cases[i].scale, 1e-6);
		CHECK(!signbit(out.scale));
		CHECK(out.reason == cases[i].reason);
	}
}

static void test_band_shifted_hysteresis_rising(void) {
	params_t p;
	params_defaults(&p); // motor: 85..105 C, hyst 5 C
	limiters_t state;
	limiters_init(&state);
	limiters_inputs_t in = cool_inputs(100);

	const struct {
		float temp_c;
		float scale;
		limit_reason_t reason;
	} steps[] = {
		{ 95.0f, 0.5f, LIMIT_REASON_MOTOR_THERMAL },  // worsen immediately
		{ 92.0f, 0.5f, LIMIT_REASON_MOTOR_THERMAL },  // inside deadband: hold
		{ 90.0f, 0.5f, LIMIT_REASON_MOTOR_THERMAL },  // deadband edge: still hold
		{ 88.0f, 0.6f, LIMIT_REASON_MOTOR_THERMAL },  // partial recovery: (105-88)/20 - 5/20 = 0.6
		{ 85.0f, 0.75f, LIMIT_REASON_MOTOR_THERMAL }, // at start: not yet 1.0
		{ 92.0f, 0.65f, LIMIT_REASON_MOTOR_THERMAL }, // re-worsen from 0.75 immediately
		{ 80.0f, 1.0f, LIMIT_REASON_NONE },           // start - hyst: full recovery
		{ 75.0f, 1.0f, LIMIT_REASON_NONE },
	};
	for (unsigned i = 0; i < sizeof(steps) / sizeof(steps[0]); i++) {
		signal_update(&in.motor_temp_c, steps[i].temp_c, 100);
		limiters_output_t out = limiters_step(&state, &p, &in);
		CHECK_NEAR(out.scale, steps[i].scale, 1e-5);
		CHECK(out.reason == steps[i].reason);
	}

	// Zero hysteresis recovers without a deadband.
	p.motor_temp_limit_hysteresis_c = 0.0f;
	signal_update(&in.motor_temp_c, 95.0f, 100);
	CHECK_NEAR(limiters_step(&state, &p, &in).scale, 0.5, 1e-5);
	signal_update(&in.motor_temp_c, 90.0f, 100);
	CHECK_NEAR(limiters_step(&state, &p, &in).scale, 0.75, 1e-5);
	signal_update(&in.motor_temp_c, 85.0f, 100);
	CHECK_NEAR(limiters_step(&state, &p, &in).scale, 1.0, 1e-5);
}

static void test_band_shifted_hysteresis_falling(void) {
	params_t p;
	params_defaults(&p); // cell voltage: 3.40..3.00 V, hyst 0.10 V, 13S
	limiters_t state;
	limiters_init(&state);
	limiters_inputs_t in = cool_inputs(100);

	const struct {
		float cell_v;
		float scale;
		limit_reason_t reason;
	} steps[] = {
		{ 3.20f, 0.5f, LIMIT_REASON_LOW_VOLTAGE },   // worsen immediately
		{ 3.25f, 0.5f, LIMIT_REASON_LOW_VOLTAGE },   // inside deadband: hold
		{ 3.30f, 0.5f, LIMIT_REASON_LOW_VOLTAGE },   // deadband edge: hold
		{ 3.35f, 0.625f, LIMIT_REASON_LOW_VOLTAGE }, // partial recovery
		{ 3.40f, 0.75f, LIMIT_REASON_LOW_VOLTAGE },  // at start: still derated
		{ 3.50f, 1.0f, LIMIT_REASON_NONE },          // start + hyst: full recovery
		{ 3.60f, 1.0f, LIMIT_REASON_NONE },
	};
	for (unsigned i = 0; i < sizeof(steps) / sizeof(steps[0]); i++) {
		in.battery_voltage_v = steps[i].cell_v * (float)p.battery_cells;
		limiters_output_t out = limiters_step(&state, &p, &in);
		CHECK_NEAR(out.scale, steps[i].scale, 1e-5);
		CHECK(out.reason == steps[i].reason);
	}
}

static void test_motor_temp_unfresh_holds_last_scale(void) {
	params_t p;
	params_defaults(&p);
	limiters_t state;
	limiters_init(&state);

	uint32_t t0 = UINT32_MAX - 10; // crosses wrap
	limiters_inputs_t in = cool_inputs(t0);
	signal_update(&in.motor_temp_c, 95.0f, t0);
	CHECK_NEAR(limiters_step(&state, &p, &in).scale, 0.5, 1e-5);

	// Stale by status.
	in.motor_temp_c.value = 25.0f;
	signal_set_stale(&in.motor_temp_c);
	limiters_output_t out = limiters_step(&state, &p, &in);
	CHECK_NEAR(out.scale, 0.5, 1e-5);
	CHECK(out.reason == LIMIT_REASON_MOTOR_THERMAL);

	// Invalid.
	signal_set_invalid(&in.motor_temp_c, t0 + 1);
	in.now_ms = t0 + 1;
	out = limiters_step(&state, &p, &in);
	CHECK_NEAR(out.scale, 0.5, 1e-5);

	// Absent.
	signal_set_absent(&in.motor_temp_c);
	out = limiters_step(&state, &p, &in);
	CHECK_NEAR(out.scale, 0.5, 1e-5);

	// Aged past ntc_hold_ms across the uint32_t wrap.
	signal_update(&in.motor_temp_c, 25.0f, t0);
	in.now_ms = t0 + (uint32_t)p.ntc_hold_ms + 1u;
	out = limiters_step(&state, &p, &in);
	CHECK_NEAR(out.scale, 0.5, 1e-5);

	// FET still updates while motor temp is absent.
	signal_set_absent(&in.motor_temp_c);
	in.fet_temp_c = 92.0f; // (95 - 92)/15 = 0.2
	out = limiters_step(&state, &p, &in);
	CHECK_NEAR(out.scale, 0.2, 1e-5);
	CHECK(out.reason == LIMIT_REASON_FET_THERMAL);
	CHECK_NEAR(state.motor_scale, 0.5, 1e-5);
}

static void test_readings_ok_and_hold_on_bad_vesc_reading(void) {
	CHECK(limiters_readings_ok(-40.0f, 0.001f));
	CHECK(limiters_readings_ok(600.0f, 100.0f));
	CHECK(!limiters_readings_ok(-40.1f, 48.0f));
	CHECK(!limiters_readings_ok(600.1f, 48.0f));
	CHECK(!limiters_readings_ok(NAN, 48.0f));
	CHECK(!limiters_readings_ok(INFINITY, 48.0f));
	CHECK(!limiters_readings_ok(-INFINITY, 48.0f));
	CHECK(!limiters_readings_ok(25.0f, 0.0f));
	CHECK(!limiters_readings_ok(25.0f, -1.0f));
	CHECK(!limiters_readings_ok(25.0f, NAN));
	CHECK(!limiters_readings_ok(25.0f, INFINITY));

	params_t p;
	params_defaults(&p);
	limiters_t state;
	limiters_init(&state);
	limiters_inputs_t in = cool_inputs(100);
	signal_update(&in.motor_temp_c, 95.0f, 100); // 0.5
	in.fet_temp_c = 89.0f;                       // 0.4
	in.battery_voltage_v = 13.0f * 3.12f;        // 0.3
	limiters_output_t out = limiters_step(&state, &p, &in);
	CHECK_NEAR(out.scale, 0.3, 1e-5);

	// Bad FET temp holds all three states even when motor and voltage look cool.
	signal_update(&in.motor_temp_c, 25.0f, 101);
	in.now_ms = 101;
	in.fet_temp_c = NAN;
	in.battery_voltage_v = 13.0f * 4.0f;
	out = limiters_step(&state, &p, &in);
	CHECK_NEAR(state.motor_scale, 0.5, 1e-5);
	CHECK_NEAR(state.fet_scale, 0.4, 1e-5);
	CHECK_NEAR(state.voltage_scale, 0.3, 1e-5);
	CHECK_NEAR(out.scale, 0.3, 1e-5);
	CHECK(out.reason == LIMIT_REASON_LOW_VOLTAGE);
}

static void test_lowest_wins_and_tie_break(void) {
	params_t p;
	params_defaults(&p);
	limiters_t state;
	limiters_inputs_t in = cool_inputs(100);

	// Motor == FET == voltage == 0.5 -> motor thermal wins.
	limiters_init(&state);
	signal_update(&in.motor_temp_c, 95.0f, 100);
	in.fet_temp_c = 87.5f;
	in.battery_voltage_v = 13.0f * 3.20f;
	limiters_output_t out = limiters_step(&state, &p, &in);
	CHECK_NEAR(out.scale, 0.5, 1e-5);
	CHECK(out.reason == LIMIT_REASON_MOTOR_THERMAL);

	// FET == voltage == 0.5, motor cool -> FET thermal wins.
	limiters_init(&state);
	signal_update(&in.motor_temp_c, 25.0f, 100);
	out = limiters_step(&state, &p, &in);
	CHECK_NEAR(out.scale, 0.5, 1e-5);
	CHECK(out.reason == LIMIT_REASON_FET_THERMAL);

	// Lowest wins regardless of priority.
	limiters_init(&state);
	signal_update(&in.motor_temp_c, 93.0f, 100); // 0.6
	in.fet_temp_c = 87.5f;                       // 0.5
	in.battery_voltage_v = 13.0f * 3.16f;        // 0.4
	out = limiters_step(&state, &p, &in);
	CHECK_NEAR(out.scale, 0.4, 1e-5);
	CHECK(out.reason == LIMIT_REASON_LOW_VOLTAGE);
}

static void test_nan_propagates_from_any_state(void) {
	params_t p;
	params_defaults(&p);
	for (int which = 0; which < 3; which++) {
		limiters_t state;
		limiters_init(&state);
		limiters_inputs_t in = cool_inputs(100);
		// Even with another limiter active (< 1.0), NaN must not be hidden.
		in.fet_temp_c = 90.0f;
		float *fields[3] = { &state.motor_scale, &state.fet_scale, &state.voltage_scale };
		*fields[which] = NAN;
		limiters_output_t out = limiters_step(&state, &p, &in);
		CHECK(isnan(out.scale));
		CHECK(isnan(*fields[which]));
	}
}

static void test_clear_invalid_keeps_finite_deratings(void) {
	limiters_t state = { .motor_scale = 0.0f, .fet_scale = 0.5f, .voltage_scale = NAN };
	limiters_clear_invalid(&state);
	CHECK(state.motor_scale == 0.0f && state.fet_scale == 0.5f && state.voltage_scale == 0.0f);

	state = (limiters_t){ .motor_scale = -0.1f, .fet_scale = INFINITY, .voltage_scale = 0.75f };
	limiters_clear_invalid(&state);
	CHECK(state.motor_scale == 0.0f && state.fet_scale == 0.0f && state.voltage_scale == 0.75f);

	state = (limiters_t){ .motor_scale = -INFINITY, .fet_scale = 1.0f, .voltage_scale = 0.25f };
	limiters_clear_invalid(&state);
	CHECK(state.motor_scale == 0.0f && state.fet_scale == 1.0f && state.voltage_scale == 0.25f);
}

void run_limiters_tests(void) {
	RUN_TEST(test_reason_protocol_numbers);
	RUN_TEST(test_motor_thermal_taper);
	RUN_TEST(test_fet_thermal_taper);
	RUN_TEST(test_low_voltage_taper);
	RUN_TEST(test_band_shifted_hysteresis_rising);
	RUN_TEST(test_band_shifted_hysteresis_falling);
	RUN_TEST(test_motor_temp_unfresh_holds_last_scale);
	RUN_TEST(test_readings_ok_and_hold_on_bad_vesc_reading);
	RUN_TEST(test_lowest_wins_and_tie_break);
	RUN_TEST(test_nan_propagates_from_any_state);
	RUN_TEST(test_clear_invalid_keeps_finite_deratings);
}
