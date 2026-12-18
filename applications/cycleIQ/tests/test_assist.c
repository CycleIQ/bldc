#include "test.h"

#include "core/assist.h"
#include "core/modes.h"
#include "core/params.h"

#include <string.h>

#define DT_S 0.001f

static assist_inputs_t inputs(float f, uint8_t gear, float speed_kph, float limit_kph) {
	assist_inputs_t in;
	memset(&in, 0, sizeof(in));
	in.now_ms = 1000;
	in.f = f;
	in.mode = MODE_ID_PAS;
	in.ride = MODE_RIDE_NORMAL;
	in.gear = gear;
	signal_update(&in.speed_cutoff_kph, speed_kph, in.now_ms);
	in.speed_limit_kph = limit_kph;
	return in;
}

enum { PHASE, BATTERY, UP, DOWN };

static float *table(params_t *p, uint8_t ride, uint8_t mode, int field) {
	float *t[MODE_RIDE_COUNT][MODE_COUNT][4] = {
		[MODE_RIDE_NORMAL] = {
			[MODE_ID_PAS] = { p->normal_pas_gear_phase_a, p->normal_pas_gear_battery_a,
					p->normal_pas_gear_ramp_up_a_per_s, p->normal_pas_gear_ramp_down_a_per_s },
			[MODE_ID_TORQUE] = { p->normal_torque_gear_phase_a, p->normal_torque_gear_battery_a,
					p->normal_torque_gear_ramp_up_a_per_s, p->normal_torque_gear_ramp_down_a_per_s },
		},
		[MODE_RIDE_MOUNTAIN] = {
			[MODE_ID_PAS] = { p->mountain_pas_gear_phase_a, p->mountain_pas_gear_battery_a,
					p->mountain_pas_gear_ramp_up_a_per_s, p->mountain_pas_gear_ramp_down_a_per_s },
			[MODE_ID_TORQUE] = { p->mountain_torque_gear_phase_a, p->mountain_torque_gear_battery_a,
					p->mountain_torque_gear_ramp_up_a_per_s, p->mountain_torque_gear_ramp_down_a_per_s },
		},
	};
	return t[ride][mode][field];
}

static const params_id_t table_ids[MODE_RIDE_COUNT][MODE_COUNT][4] = {
	[MODE_RIDE_NORMAL] = {
		[MODE_ID_PAS] = { PARAMS_ID_NORMAL_PAS_GEAR_PHASE_A, PARAMS_ID_NORMAL_PAS_GEAR_BATTERY_A,
				PARAMS_ID_NORMAL_PAS_GEAR_RAMP_UP_A_PER_S, PARAMS_ID_NORMAL_PAS_GEAR_RAMP_DOWN_A_PER_S },
		[MODE_ID_TORQUE] = { PARAMS_ID_NORMAL_TORQUE_GEAR_PHASE_A, PARAMS_ID_NORMAL_TORQUE_GEAR_BATTERY_A,
				PARAMS_ID_NORMAL_TORQUE_GEAR_RAMP_UP_A_PER_S, PARAMS_ID_NORMAL_TORQUE_GEAR_RAMP_DOWN_A_PER_S },
	},
	[MODE_RIDE_MOUNTAIN] = {
		[MODE_ID_PAS] = { PARAMS_ID_MOUNTAIN_PAS_GEAR_PHASE_A, PARAMS_ID_MOUNTAIN_PAS_GEAR_BATTERY_A,
				PARAMS_ID_MOUNTAIN_PAS_GEAR_RAMP_UP_A_PER_S, PARAMS_ID_MOUNTAIN_PAS_GEAR_RAMP_DOWN_A_PER_S },
		[MODE_ID_TORQUE] = { PARAMS_ID_MOUNTAIN_TORQUE_GEAR_PHASE_A, PARAMS_ID_MOUNTAIN_TORQUE_GEAR_BATTERY_A,
				PARAMS_ID_MOUNTAIN_TORQUE_GEAR_RAMP_UP_A_PER_S, PARAMS_ID_MOUNTAIN_TORQUE_GEAR_RAMP_DOWN_A_PER_S },
	},
};

static float lo(uint8_t ride, uint8_t mode, int field) {
	return params_meta[table_ids[ride][mode][field]].min_f32;
}

static float hi(uint8_t ride, uint8_t mode, int field) {
	return params_meta[table_ids[ride][mode][field]].max_f32;
}

static void set_gear(
		params_t *p, uint8_t ride, uint8_t mode, uint8_t gear, float phase_a, float battery_a, float up, float down) {
	table(p, ride, mode, PHASE)[gear - 1] = phase_a;
	table(p, ride, mode, BATTERY)[gear - 1] = battery_a;
	table(p, ride, mode, UP)[gear - 1] = up;
	table(p, ride, mode, DOWN)[gear - 1] = down;
}

static void steps(assist_state_t *s, const params_t *p, const assist_inputs_t *in, int n) {
	for (int i = 0; i < n; i++) {
		assist_step(s, p, in, DT_S);
	}
}

static void test_fade_at_25_kph(void) {
	const struct {
		float speed_kph;
		float fade;
	} cases[] = {
		{ 0.0f, 1.0f },
		{ 22.0f, 1.0f },
		{ 23.0f, 1.0f },
		{ 24.0f, 0.5f },
		{ 25.0f, 0.0f },
		{ 26.0f, 0.0f },
		{ -3.0f, 1.0f },
		{ -24.0f, 0.5f },
		{ -26.0f, 0.0f },
	};
	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		assist_inputs_t in = inputs(1.0f, 1, cases[i].speed_kph, 25.0f);
		CHECK_NEAR(assist_fade(&in), cases[i].fade, 1e-6);
	}
}

static void test_fade_none_never_fades(void) {
	const float speeds_kph[] = { 0.0f, 23.0f, 25.0f, 45.0f, 300.0f };
	for (unsigned i = 0; i < sizeof(speeds_kph) / sizeof(speeds_kph[0]); i++) {
		assist_inputs_t in = inputs(1.0f, 1, speeds_kph[i], 0.0f);
		in.speed_limit_none = true;
		CHECK_NEAR(assist_fade(&in), 1.0, 0.0);
	}
}

static void test_fade_invalid_speed_or_limit(void) {
	assist_inputs_t in = inputs(1.0f, 1, 10.0f, 25.0f);
	signal_set_invalid(&in.speed_cutoff_kph, in.now_ms);
	CHECK_NEAR(assist_fade(&in), 0.0, 0.0);
	in.speed_limit_none = true;
	CHECK_NEAR(assist_fade(&in), 0.0, 0.0);

	in = inputs(1.0f, 1, 10.0f, 25.0f);
	in.now_ms += ASSIST_SPEED_MAX_AGE_MS + 1; // stale
	CHECK_NEAR(assist_fade(&in), 0.0, 0.0);
	in = inputs(1.0f, 1, 10.0f, 25.0f);
	signal_set_absent(&in.speed_cutoff_kph);
	CHECK_NEAR(assist_fade(&in), 0.0, 0.0);

	const float bad_limits_kph[] = { 0.0f, -25.0f, NAN, INFINITY };
	for (unsigned i = 0; i < sizeof(bad_limits_kph) / sizeof(bad_limits_kph[0]); i++) {
		in = inputs(1.0f, 1, 10.0f, bad_limits_kph[i]);
		CHECK_NEAR(assist_fade(&in), 0.0, 0.0);
	}
	CHECK_NEAR(assist_fade(0), 0.0, 0.0);
}

static void test_gear_tables(void) {
	params_t p;
	params_defaults(&p);
	for (uint8_t ride = 0; ride < MODE_RIDE_COUNT; ride++) {
		for (uint8_t mode = 0; mode < MODE_COUNT; mode++) {
			for (uint8_t gear = 1; gear <= ASSIST_GEAR_COUNT; gear++) {
				set_gear(&p, ride, mode, gear, 50.0f * ride + 10.0f * mode + gear, 50.0f * ride + 5.0f * mode + gear,
						100.0f + gear, 200.0f + gear);
			}
		}
	}
	CHECK(params_validate(&p, 0));
	assist_gear_t g;
	CHECK(assist_gear(&p, MODE_ID_TORQUE, MODE_RIDE_MOUNTAIN, 4, &g));
	CHECK_NEAR(g.phase_a, 64.0, 0.0);
	CHECK_NEAR(g.battery_a, 59.0, 0.0);
	CHECK_NEAR(g.ramp_up_a_per_s, 104.0, 0.0);
	CHECK_NEAR(g.ramp_down_a_per_s, 204.0, 0.0);
	CHECK(assist_gear(&p, MODE_ID_PAS, MODE_RIDE_NORMAL, 1, &g));
	CHECK_NEAR(g.phase_a, 1.0, 0.0);
	CHECK(assist_gear(&p, MODE_ID_PAS, MODE_RIDE_MOUNTAIN, 5, &g));
	CHECK_NEAR(g.phase_a, 55.0, 0.0);

	CHECK(!assist_gear(&p, MODE_ID_PAS, MODE_RIDE_NORMAL, 0, &g));
	CHECK_NEAR(g.phase_a, 0.0, 0.0);
	CHECK(!assist_gear(&p, MODE_ID_PAS, MODE_RIDE_NORMAL, ASSIST_GEAR_COUNT + 1, &g));
	CHECK(!assist_gear(&p, MODE_COUNT, MODE_RIDE_NORMAL, 1, &g));
	CHECK(!assist_gear(&p, MODE_ID_PAS, MODE_RIDE_COUNT, 1, &g));
	CHECK(!assist_gear(0, MODE_ID_PAS, MODE_RIDE_NORMAL, 1, &g));
	CHECK(!assist_gear(&p, MODE_ID_PAS, MODE_RIDE_NORMAL, 1, 0));

	// Out-of-range values would mean more assist or a ramp that never ends.
	for (uint8_t ride = 0; ride < MODE_RIDE_COUNT; ride++) {
		for (uint8_t mode = 0; mode < MODE_COUNT; mode++) {
			params_defaults(&p);
			table(&p, ride, mode, BATTERY)[1] = NAN;
			table(&p, ride, mode, PHASE)[2] = hi(ride, mode, PHASE) + 1.0f;
			table(&p, ride, mode, UP)[3] = lo(ride, mode, UP) - 1.0f;
			table(&p, ride, mode, DOWN)[4] = lo(ride, mode, DOWN) - 1.0f;
			CHECK(assist_gear(&p, mode, ride, 1, &g));
			for (uint8_t gear = 2; gear <= 5; gear++) {
				CHECK(!assist_gear(&p, mode, ride, gear, &g));
				CHECK_NEAR(g.phase_a + g.battery_a + g.ramp_up_a_per_s + g.ramp_down_a_per_s, 0.0, 0.0);
			}
		}
	}
}

static void test_defaults(void) {
	params_t p;
	params_defaults(&p);
	assist_gear_t g;
	for (uint8_t ride = 0; ride < MODE_RIDE_COUNT; ride++) {
		for (uint8_t mode = 0; mode < MODE_COUNT; mode++) {
			float last_phase_a = 0.0f;
			for (uint8_t gear = 1; gear <= ASSIST_GEAR_COUNT; gear++) {
				CHECK(assist_gear(&p, mode, ride, gear, &g));
				CHECK(g.phase_a > last_phase_a);
				CHECK(g.battery_a <= g.phase_a);
				last_phase_a = g.phase_a;
			}
		}
	}
}

static params_t ramp_params(void) {
	params_t p;
	params_defaults(&p);
	set_gear(&p, MODE_RIDE_NORMAL, MODE_ID_PAS, 1, 6.0f, 2.0f, 40.0f, 20.0f);
	set_gear(&p, MODE_RIDE_NORMAL, MODE_ID_PAS, 3, 16.0f, 8.0f, 40.0f, 80.0f);
	return p;
}

static void test_gear_up_and_down_ramp(void) {
	params_t p = ramp_params();
	assist_state_t s = { 0 };
	assist_inputs_t in = inputs(1.0f, 3, 10.0f, 25.0f);

	steps(&s, &p, &in, 100); // 40 A/s for 100 ms
	CHECK_NEAR(s.phase_a, 4.0, 1e-3);
	CHECK_NEAR(s.battery_a, 4.0, 1e-3);
	steps(&s, &p, &in, 100);
	CHECK_NEAR(s.phase_a, 8.0, 1e-3);
	CHECK_NEAR(s.battery_a, 8.0, 1e-3); // reached its target
	steps(&s, &p, &in, 300);
	CHECK_NEAR(s.phase_a, 16.0, 1e-6);
	CHECK_NEAR(s.battery_a, 8.0, 1e-6);

	in.gear = 1; // down at gear 1's 20 A/s, not gear 3's 80
	steps(&s, &p, &in, 100);
	CHECK_NEAR(s.phase_a, 14.0, 1e-3);
	CHECK_NEAR(s.battery_a, 6.0, 1e-3);
	steps(&s, &p, &in, 1000);
	CHECK_NEAR(s.phase_a, 6.0, 1e-6);
	CHECK_NEAR(s.battery_a, 2.0, 1e-6);

	in.gear = 3; // up again at gear 3's 40 A/s
	steps(&s, &p, &in, 50);
	CHECK_NEAR(s.phase_a, 8.0, 1e-3);
	CHECK_NEAR(s.battery_a, 4.0, 1e-3);
}

static void test_mode_and_ride_select_tables(void) {
	params_t p = ramp_params();
	set_gear(&p, MODE_RIDE_NORMAL, MODE_ID_TORQUE, 3, 30.0f, 10.0f, 100.0f, 100.0f);
	set_gear(&p, MODE_RIDE_MOUNTAIN, MODE_ID_PAS, 3, 50.0f, 20.0f, 200.0f, 200.0f);
	assist_state_t s = { 0 };
	assist_inputs_t in = inputs(1.0f, 3, 10.0f, 25.0f);
	in.mode = MODE_ID_TORQUE;
	steps(&s, &p, &in, 1000);
	CHECK_NEAR(s.phase_a, 30.0, 1e-6);
	CHECK_NEAR(s.battery_a, 10.0, 1e-6);

	// A mode change ramps too, at the new mode's rate.
	in.mode = MODE_ID_PAS;
	in.ride = MODE_RIDE_MOUNTAIN;
	steps(&s, &p, &in, 50);
	CHECK_NEAR(s.phase_a, 40.0, 1e-3);
	CHECK_NEAR(s.battery_a, 20.0, 1e-3);

	in.ride = MODE_RIDE_COUNT; // unknown: Normal's tables
	steps(&s, &p, &in, 1000);
	CHECK_NEAR(s.phase_a, 16.0, 1e-6);
	CHECK_NEAR(s.battery_a, 8.0, 1e-6);
}

static void test_f_scales_both(void) {
	params_t p = ramp_params();
	const struct {
		float f;
		float scale;
	} cases[] = {
		{ 0.5f, 0.5f },
		{ 0.25f, 0.25f },
		{ 1.0f, 1.0f },
		{ 2.0f, 1.0f },
		{ 0.0f, 0.0f },
		{ -1.0f, 0.0f },
		{ NAN, 0.0f },
		{ INFINITY, 1.0f },
	};
	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		assist_state_t s = { 0 };
		assist_inputs_t in = inputs(cases[i].f, 3, 10.0f, 25.0f);
		steps(&s, &p, &in, 1000);
		CHECK_NEAR(s.phase_a, 16.0f * cases[i].scale, 1e-5);
		CHECK_NEAR(s.battery_a, 8.0f * cases[i].scale, 1e-5);
	}
}

static void test_fade_scales_both(void) {
	params_t p = ramp_params();
	assist_state_t s = { 0 };
	assist_inputs_t in = inputs(1.0f, 3, 24.0f, 25.0f);
	steps(&s, &p, &in, 1000);
	CHECK_NEAR(s.phase_a, 8.0, 1e-5);
	CHECK_NEAR(s.battery_a, 4.0, 1e-5);

	// Over the limit the targets ramp down, not cut.
	signal_update(&in.speed_cutoff_kph, 26.0f, in.now_ms);
	steps(&s, &p, &in, 50);
	CHECK_NEAR(s.phase_a, 4.0, 1e-3);
	CHECK_NEAR(s.battery_a, 0.0, 1e-3);
}

static void test_gear_0(void) {
	params_t p = ramp_params();
	assist_state_t s = { 0 };
	assist_inputs_t in = inputs(1.0f, 0, 10.0f, 25.0f);
	steps(&s, &p, &in, 1000);
	CHECK_NEAR(s.phase_a, 0.0, 0.0);
	CHECK_NEAR(s.battery_a, 0.0, 0.0);

	in.gear = 3;
	steps(&s, &p, &in, 1000);
	in.gear = 0; // down at gear 1's 20 A/s
	steps(&s, &p, &in, 100);
	CHECK_NEAR(s.phase_a, 14.0, 1e-3);
	CHECK_NEAR(s.battery_a, 6.0, 1e-3);
	steps(&s, &p, &in, 1000);
	CHECK_NEAR(s.phase_a, 0.0, 0.0);
	CHECK_NEAR(s.battery_a, 0.0, 0.0);
}

static void test_reset_and_cuts(void) {
	params_t p = ramp_params();
	assist_state_t s = { 0 };
	assist_inputs_t in = inputs(1.0f, 3, 10.0f, 25.0f);
	steps(&s, &p, &in, 1000);
	assist_reset(&s);
	CHECK_NEAR(s.phase_a, 0.0, 0.0);
	CHECK_NEAR(s.battery_a, 0.0, 0.0);
	steps(&s, &p, &in, 1); // and ramps up again from 0
	CHECK_NEAR(s.phase_a, 0.04, 1e-5);

	steps(&s, &p, &in, 1000);
	in.gear = ASSIST_GEAR_COUNT + 1;
	assist_step(&s, &p, &in, DT_S);
	CHECK_NEAR(s.phase_a + s.battery_a, 0.0, 0.0);

	in.gear = 3;
	steps(&s, &p, &in, 1000);
	in.mode = MODE_COUNT;
	assist_step(&s, &p, &in, DT_S);
	CHECK_NEAR(s.phase_a + s.battery_a, 0.0, 0.0);

	in.mode = MODE_ID_PAS;
	steps(&s, &p, &in, 1000);
	table(&p, MODE_RIDE_NORMAL, MODE_ID_PAS, PHASE)[2] = NAN;
	assist_step(&s, &p, &in, DT_S);
	CHECK_NEAR(s.phase_a + s.battery_a, 0.0, 0.0);

	p = ramp_params();
	s.phase_a = NAN;
	s.battery_a = 5.0f;
	assist_step(&s, &p, &in, DT_S);
	CHECK_NEAR(s.phase_a + s.battery_a, 0.0, 0.0);

	s.phase_a = 5.0f;
	assist_step(&s, 0, &in, DT_S);
	CHECK_NEAR(s.phase_a, 0.0, 0.0);
	s.phase_a = 5.0f;
	assist_step(&s, &p, 0, DT_S);
	CHECK_NEAR(s.phase_a, 0.0, 0.0);
	assist_step(0, &p, &in, DT_S);
	assist_reset(0);
}

static void test_dt(void) {
	params_t p = ramp_params();
	assist_state_t s = { 0 };
	assist_inputs_t in = inputs(1.0f, 3, 10.0f, 25.0f);
	assist_step(&s, &p, &in, 1.0f); // a stalled tick ramps at most ASSIST_DT_MAX_S
	CHECK_NEAR(s.phase_a, 40.0f * ASSIST_DT_MAX_S, 1e-5);
	steps(&s, &p, &in, 1000);
	in.f = 0.0f;
	assist_step(&s, &p, &in, 0.0f); // a zero step holds
	CHECK_NEAR(s.phase_a, 16.0, 1e-6);
	const float bad_dt_s[] = { -1.0f, NAN };
	for (unsigned i = 0; i < sizeof(bad_dt_s) / sizeof(bad_dt_s[0]); i++) {
		in.f = 1.0f;
		steps(&s, &p, &in, 1000);
		in.f = 0.0f;
		assist_step(&s, &p, &in, bad_dt_s[i]); // a caller bug cuts, never holds
		CHECK_NEAR(s.phase_a + s.battery_a, 0.0, 0.0);
	}
}

// In every table, the slowest allowed ramp-down from the highest allowed phase current stops within 5 s
// (+10 ms of float rounding).
static void test_run_on_bound(void) {
	for (uint8_t ride = 0; ride < MODE_RIDE_COUNT; ride++) {
		for (uint8_t mode = 0; mode < MODE_COUNT; mode++) {
			params_t p;
			params_defaults(&p);
			set_gear(&p, ride, mode, 5, hi(ride, mode, PHASE), hi(ride, mode, BATTERY), hi(ride, mode, UP),
					lo(ride, mode, DOWN));
			CHECK(params_validate(&p, 0));
			assist_state_t s = { 0 };
			assist_inputs_t in = inputs(1.0f, 5, 10.0f, 25.0f);
			in.mode = mode;
			in.ride = ride;
			steps(&s, &p, &in, 1000);
			CHECK_NEAR(s.phase_a, hi(ride, mode, PHASE), 1e-6);
			in.f = 0.0f;
			steps(&s, &p, &in, 5010);
			CHECK_NEAR(s.phase_a + s.battery_a, 0.0, 0.0);
		}
	}
}

void run_assist_tests(void) {
	printf("assist\n");
	RUN_TEST(test_fade_at_25_kph);
	RUN_TEST(test_fade_none_never_fades);
	RUN_TEST(test_fade_invalid_speed_or_limit);
	RUN_TEST(test_gear_tables);
	RUN_TEST(test_defaults);
	RUN_TEST(test_gear_up_and_down_ramp);
	RUN_TEST(test_mode_and_ride_select_tables);
	RUN_TEST(test_f_scales_both);
	RUN_TEST(test_fade_scales_both);
	RUN_TEST(test_gear_0);
	RUN_TEST(test_reset_and_cuts);
	RUN_TEST(test_dt);
	RUN_TEST(test_run_on_bound);
}
