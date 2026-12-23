#include "test.h"

#include "core/assist.h"
#include "core/params.h"

#define TICK_S 0.001f

static const assist_currents_t no_caps = { .phase_a = 1000.0f, .battery_a = 1000.0f };
// Phase and battery reach their targets at different times.
static const assist_gear_t gear_3 = {
	.target = { .phase_a = 16.0f, .battery_a = 8.0f }, .ramp_up_a_per_s = 40.0f, .ramp_down_a_per_s = 80.0f
};

static void steps(
		assist_currents_t *ramped, const assist_gear_t *gear, float scale, const assist_currents_t *caps, int ticks) {
	for (int i = 0; i < ticks; i++) {
		assist_step(ramped, gear, scale, caps, TICK_S);
	}
}

static void test_fade(void) {
	const struct {
		float speed_kph;
		float fade;
	} cases[] = {
		{ 0.0f, 1.0f },
		{ 23.0f, 1.0f },
		{ 24.0f, 0.5f },
		{ 25.0f, 0.0f },
		{ 26.0f, 0.0f },
		{ 300.0f, 0.0f },
	};
	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		CHECK_NEAR(assist_fade(cases[i].speed_kph, 25.0f), cases[i].fade, 1e-6);
	}
	CHECK(isnan(assist_fade(NAN, 25.0f)));
}

static void test_gear_picks_its_table(void) {
	params_t p;
	params_defaults(&p);
	float *tables[MODE_RIDE_COUNT][MODE_COUNT][4] = {
		{ { p.normal_pas_gear_phase_a, p.normal_pas_gear_battery_a, p.normal_pas_gear_ramp_up_a_per_s,
				  p.normal_pas_gear_ramp_down_a_per_s },
				{ p.normal_torque_gear_phase_a, p.normal_torque_gear_battery_a, p.normal_torque_gear_ramp_up_a_per_s,
						p.normal_torque_gear_ramp_down_a_per_s } },
		{ { p.mountain_pas_gear_phase_a, p.mountain_pas_gear_battery_a, p.mountain_pas_gear_ramp_up_a_per_s,
				  p.mountain_pas_gear_ramp_down_a_per_s },
				{ p.mountain_torque_gear_phase_a, p.mountain_torque_gear_battery_a,
						p.mountain_torque_gear_ramp_up_a_per_s, p.mountain_torque_gear_ramp_down_a_per_s } },
	};
	for (int ride = 0; ride < MODE_RIDE_COUNT; ride++) {
		for (int mode = 0; mode < MODE_COUNT; mode++) {
			for (int field = 0; field < 4; field++) {
				for (int i = 0; i < ASSIST_GEAR_COUNT; i++) {
					tables[ride][mode][field][i] = (float)(1000 * ride + 100 * mode + 10 * field + i);
				}
			}
		}
	}
	for (int ride = 0; ride < MODE_RIDE_COUNT; ride++) {
		for (int mode = 0; mode < MODE_COUNT; mode++) {
			for (int gear = 0; gear <= ASSIST_GEAR_COUNT; gear++) {
				assist_gear_t g = assist_gear(&p, (mode_id_t)mode, (mode_ride_t)ride, (uint8_t)gear);
				int row = gear == 0 ? 0 : gear - 1; // gear 0 ramps at gear 1's rates
				float base = (float)(1000 * ride + 100 * mode + row);
				CHECK(g.target.phase_a == (gear == 0 ? 0.0f : base));
				CHECK(g.target.battery_a == (gear == 0 ? 0.0f : base + 10.0f));
				CHECK(g.ramp_up_a_per_s == base + 20.0f);
				CHECK(g.ramp_down_a_per_s == base + 30.0f);
			}
		}
	}
}

static void test_default_gears_rise(void) {
	params_t p;
	params_defaults(&p);
	for (int ride = 0; ride < MODE_RIDE_COUNT; ride++) {
		for (int mode = 0; mode < MODE_COUNT; mode++) {
			float last_phase_a = 0.0f;
			for (uint8_t gear = 1; gear <= ASSIST_GEAR_COUNT; gear++) {
				assist_gear_t g = assist_gear(&p, (mode_id_t)mode, (mode_ride_t)ride, gear);
				CHECK(g.target.phase_a > last_phase_a);
				CHECK(g.target.battery_a <= g.target.phase_a);
				last_phase_a = g.target.phase_a;
			}
		}
	}
}

static void test_ramps_at_the_gears_rates(void) {
	assist_currents_t ramped = { 0 };
	steps(&ramped, &gear_3, 1.0f, &no_caps, 100);
	CHECK_NEAR(ramped.phase_a, 4.0, 1e-3);
	CHECK_NEAR(ramped.battery_a, 4.0, 1e-3);
	steps(&ramped, &gear_3, 1.0f, &no_caps, 1000);
	CHECK(ramped.phase_a == 16.0f && ramped.battery_a == 8.0f);

	// A lower gear is reached at its own rate.
	const assist_gear_t gear_1 = {
		.target = { .phase_a = 6.0f, .battery_a = 2.0f }, .ramp_up_a_per_s = 40.0f, .ramp_down_a_per_s = 20.0f
	};
	steps(&ramped, &gear_1, 1.0f, &no_caps, 100);
	CHECK_NEAR(ramped.phase_a, 14.0, 1e-3);
	CHECK_NEAR(ramped.battery_a, 6.0, 1e-3);
	steps(&ramped, &gear_1, 1.0f, &no_caps, 1000);
	CHECK(ramped.phase_a == 6.0f && ramped.battery_a == 2.0f);

	steps(&ramped, &gear_1, 0.0f, &no_caps, 1000);
	CHECK(ramped.phase_a == 0.0f && ramped.battery_a == 0.0f); // exactly: core_step() tests for it
}

static void test_scale_applies_to_both(void) {
	assist_currents_t ramped = { 0 };
	steps(&ramped, &gear_3, 0.25f, &no_caps, 1000);
	CHECK_NEAR(ramped.phase_a, 4.0, 1e-5);
	CHECK_NEAR(ramped.battery_a, 2.0, 1e-5);
}

static void test_caps_hold_the_ramp_itself(void) {
	const assist_currents_t caps = { .phase_a = 10.0f, .battery_a = 5.0f };
	assist_currents_t ramped = { .phase_a = 16.0f, .battery_a = 8.0f };
	CHECK(assist_step(&ramped, &gear_3, 1.0f, &caps, TICK_S)); // a lower cap acts at once
	CHECK(ramped.phase_a == 10.0f && ramped.battery_a == 5.0f);
	steps(&ramped, &gear_3, 1.0f, &caps, 1000);
	CHECK(assist_step(&ramped, &gear_3, 1.0f, &caps, TICK_S));  // still held below gear's 8 A
	CHECK(!assist_step(&ramped, &gear_3, 0.0f, &caps, TICK_S)); // the ramp didn't run on above the cap
	CHECK_NEAR(ramped.phase_a, 9.92, 1e-5);
	CHECK_NEAR(ramped.battery_a, 4.92, 1e-5);

	// Not reported while ramping below the cap or when the gear's target equals the cap.
	const assist_currents_t equal_cap = { .phase_a = 100.0f, .battery_a = 8.0f };
	ramped = (assist_currents_t){ 0 };
	CHECK(!assist_step(&ramped, &gear_3, 1.0f, &equal_cap, TICK_S));
	steps(&ramped, &gear_3, 1.0f, &equal_cap, 1000);
	CHECK(!assist_step(&ramped, &gear_3, 1.0f, &equal_cap, TICK_S));
}

static void test_nan_is_kept(void) {
	assist_currents_t ramped = { .phase_a = NAN, .battery_a = 1.0f };
	steps(&ramped, &gear_3, 1.0f, &no_caps, 1);
	CHECK(isnan(ramped.phase_a) && !isnan(ramped.battery_a));
	ramped = (assist_currents_t){ .phase_a = 1.0f, .battery_a = NAN };
	steps(&ramped, &gear_3, 1.0f, &no_caps, 1);
	CHECK(!isnan(ramped.phase_a) && isnan(ramped.battery_a));
	ramped = (assist_currents_t){ 0 };
	steps(&ramped, &gear_3, NAN, &no_caps, 1);
	CHECK(isnan(ramped.phase_a) && isnan(ramped.battery_a));
}

// The slowest allowed ramp-down from the highest allowed current stops within 5 s (+10 ms of float rounding).
static void test_run_on_bound(void) {
	const params_id_t ids[][3] = {
		{ PARAMS_ID_NORMAL_PAS_GEAR_PHASE_A, PARAMS_ID_NORMAL_PAS_GEAR_BATTERY_A,
				PARAMS_ID_NORMAL_PAS_GEAR_RAMP_DOWN_A_PER_S },
		{ PARAMS_ID_NORMAL_TORQUE_GEAR_PHASE_A, PARAMS_ID_NORMAL_TORQUE_GEAR_BATTERY_A,
				PARAMS_ID_NORMAL_TORQUE_GEAR_RAMP_DOWN_A_PER_S },
		{ PARAMS_ID_MOUNTAIN_PAS_GEAR_PHASE_A, PARAMS_ID_MOUNTAIN_PAS_GEAR_BATTERY_A,
				PARAMS_ID_MOUNTAIN_PAS_GEAR_RAMP_DOWN_A_PER_S },
		{ PARAMS_ID_MOUNTAIN_TORQUE_GEAR_PHASE_A, PARAMS_ID_MOUNTAIN_TORQUE_GEAR_BATTERY_A,
				PARAMS_ID_MOUNTAIN_TORQUE_GEAR_RAMP_DOWN_A_PER_S },
	};
	for (unsigned i = 0; i < sizeof(ids) / sizeof(ids[0]); i++) {
		assist_currents_t ramped = { .phase_a = params_meta[ids[i][0]].max_f32,
			.battery_a = params_meta[ids[i][1]].max_f32 };
		const assist_gear_t slowest = { .ramp_down_a_per_s = params_meta[ids[i][2]].min_f32 };
		steps(&ramped, &slowest, 0.0f, &no_caps, 5010);
		CHECK(ramped.phase_a == 0.0f && ramped.battery_a == 0.0f);
	}
}

void run_assist_tests(void) {
	RUN_TEST(test_fade);
	RUN_TEST(test_gear_picks_its_table);
	RUN_TEST(test_default_gears_rise);
	RUN_TEST(test_ramps_at_the_gears_rates);
	RUN_TEST(test_scale_applies_to_both);
	RUN_TEST(test_caps_hold_the_ramp_itself);
	RUN_TEST(test_nan_is_kept);
	RUN_TEST(test_run_on_bound);
}
