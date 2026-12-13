/* Assist current command (control.c), with walk.c and data.c real and the
 * VESC motor interface and PAS/torque sensor faked.
 *
 * Speeds reach control.c as motor ERPM (fake.erpm) and as wheel-sensor speed
 * (cycleiq_data.speed_mps); the limits use the higher of the two. */
#include "test.h"

#include "control.h"
#include "data.h"
#include "fakes.h"
#include "walk.h"

/* Gear assist: phase-current ceiling = battery-current budget / 0.25 duty. */
#define PHASE_PER_BATTERY_A 4.0f

#define WALK_TARGET_KPH 5.0f
#define WALK_CUTOFF_KPH 6.0f
#define WALK_BATTERY_A 2.0f
#define WALK_STALL_KPH 0.5f

#define MAX_SPEED_KPH 25.0f
#define SPEED_TAPER_WINDOW_KPH 2.0f

#define CURRENT_TOLERANCE_A 1e-3

#define WHEEL_DIAMETER_M 0.66f
#define WALK_FORCE_N 40.0f

static float kph_to_mps(float kph) {
	return kph / 3.6f;
}

/* ERPM / wheel RPM = poles / 2 (VESC Tool's "Motor Poles"). */
static float erpm_for_kph(float kph, unsigned poles) {
	float wheel_rpm = kph_to_mps(kph) * 60.0f / ((float)M_PI * WHEEL_DIAMETER_M);
	return wheel_rpm * (float)poles / 2.0f;
}

/* I_max = F_walk * r_wheel / (1.5 * pole pairs * flux linkage). */
static float walk_force_cap_a(unsigned poles, float flux_linkage_wb) {
	return WALK_FORCE_N * (WHEEL_DIAMETER_M / 2.0f) / (1.5f * ((float)poles / 2.0f) * flux_linkage_wb);
}

/* Rider pedalling in PAS mode, controller on, nothing commanded yet. The 0
 * duty is floored to 0.02 by control.c, so the battery budget never limits
 * the phase current; the fake's 100 A VESC limit is above every gear. */
static void setup(void) {
	fake_reset();
	cycleiq_data_init();
	cycleiq_walk_init();
	cycleiq_data_set_motor_enabled(true);
	cycleiq_control_init();
	fake.pas_pedaling = true;
}

static void tick(void) {
	cycleiq_control_loop();
}

/* Runs the 10 ms control loop until the ramped output stops changing. */
static float settle(void) {
	float previous = NAN;
	for (int i = 0; i < 5000; i++) {
		tick();
		if (fake.set_current_a == previous) {
			break;
		}
		previous = fake.set_current_a;
	}
	return fake.set_current_a;
}

/* Walk held at a fixed ERPM speed. */
static float walk_current_at(float kph) {
	setup();
	cycleiq_walk_set_enabled(true);
	fake.erpm = erpm_for_kph(kph, FAKE_MOTOR_POLES);
	return settle();
}

static float default_force_cap_a(void) {
	return walk_force_cap_a(FAKE_MOTOR_POLES, FAKE_FLUX_LINKAGE_WB);
}

static float assist_current_at(float kph) {
	setup();
	cycleiq_data.speed_mps = kph_to_mps(kph);
	return settle();
}

static void init_commands_zero(void) {
	setup();
	CHECK(fake.set_current_calls == 1u);
	CHECK(fake.set_current_a == 0.0f);
}

static void walk_zero_at_and_above_cutoff(void) {
	CHECK(walk_current_at(WALK_CUTOFF_KPH) == 0.0f);
	CHECK(walk_current_at(WALK_CUTOFF_KPH + 0.01f) == 0.0f);
	CHECK(walk_current_at(25.0f) == 0.0f);
	CHECK(walk_current_at(WALK_CUTOFF_KPH - 0.1f) == 0.0f); /* above 5 km/h the PI asks for nothing */

	/* Reversing motor: the magnitude counts. */
	setup();
	cycleiq_walk_set_enabled(true);
	fake.erpm = -erpm_for_kph(WALK_CUTOFF_KPH + 1.0f, FAKE_MOTOR_POLES);
	CHECK(settle() == 0.0f);
}

static void walk_cutoff_overrides_controller(void) {
	/* Wind the integrator up against a heavy load at 3 km/h, then jump to
	 * 6 km/h: 0 A on the very next tick, not a ramp. */
	setup();
	cycleiq_walk_set_enabled(true);
	fake.erpm = erpm_for_kph(3.0f, FAKE_MOTOR_POLES);
	for (int i = 0; i < 300; i++) {
		tick();
	}
	CHECK(fake.set_current_a > 0.0f);
	fake.erpm = erpm_for_kph(WALK_CUTOFF_KPH, FAKE_MOTOR_POLES);
	tick();
	CHECK(fake.set_current_a == 0.0f);
}

static void walk_uses_higher_of_erpm_and_wheel_speed(void) {
	/* Freewheeling geared hub: 0 ERPM, but the wheel sensor reads fast. */
	setup();
	cycleiq_walk_set_enabled(true);
	fake.erpm = 0.0f;
	cycleiq_data.speed_mps = kph_to_mps(WALK_CUTOFF_KPH + 1.0f);
	CHECK(settle() == 0.0f);

	/* Slow wheel sensor: ERPM wins. */
	setup();
	cycleiq_walk_set_enabled(true);
	fake.erpm = erpm_for_kph(WALK_CUTOFF_KPH + 1.0f, FAKE_MOTOR_POLES);
	cycleiq_data.speed_mps = kph_to_mps(1.0f);
	CHECK(settle() == 0.0f);
}

static void walk_non_finite_erpm_uses_wheel_speed(void) {
	setup();
	cycleiq_walk_set_enabled(true);
	fake.erpm = NAN;
	cycleiq_data.speed_mps = kph_to_mps(WALK_CUTOFF_KPH + 1.0f);
	CHECK(settle() == 0.0f);

	setup();
	cycleiq_walk_set_enabled(true);
	fake.erpm = INFINITY;
	cycleiq_data.speed_mps = kph_to_mps(1.0f);
	CHECK_NEAR(settle(), default_force_cap_a(), 0.01f);

	/* Neither speed is valid: 0 A. */
	setup();
	cycleiq_walk_set_enabled(true);
	fake.erpm = NAN;
	cycleiq_data.speed_mps = NAN;
	CHECK(settle() == 0.0f);
}

static float walk_cap_for(unsigned poles, float flux_linkage_wb) {
	setup();
	cycleiq_config.motor_poles_per_wheel_rev = (uint8_t)poles;
	fake.mcconf.foc_motor_flux_linkage = flux_linkage_wb;
	cycleiq_walk_set_enabled(true);
	fake.erpm = erpm_for_kph(1.0f, poles);
	float current_a = settle();
	cycleiq_config.motor_poles_per_wheel_rev = FAKE_MOTOR_POLES;
	return current_a;
}

static void walk_force_cap_follows_motor(void) {
	/* cycleiq_mini and cycleiq_75_100 board motors, and a direct-drive hub. */
	CHECK_NEAR(walk_cap_for(72u, 0.006247f), walk_force_cap_a(72u, 0.006247f), 0.01f);
	CHECK_NEAR(walk_cap_for(72u, 0.006247f), 39.13f, 0.01f);
	CHECK_NEAR(walk_cap_for(118u, 0.011736f), walk_force_cap_a(118u, 0.011736f), 0.01f);
	CHECK_NEAR(walk_cap_for(118u, 0.011736f), 12.71f, 0.01f);
	CHECK_NEAR(walk_cap_for(46u, 0.03f), walk_force_cap_a(46u, 0.03f), 0.01f);

	/* The live VESC limit still caps it. */
	setup();
	fake.mcconf.lo_current_max = 5.0f;
	cycleiq_walk_set_enabled(true);
	fake.erpm = erpm_for_kph(1.0f, FAKE_MOTOR_POLES);
	CHECK_NEAR(settle(), 5.0f, CURRENT_TOLERANCE_A);
}

static void walk_bad_flux_linkage_commands_zero(void) {
	static const float bad_wb[] = { 0.0f, -0.006f, NAN, INFINITY };
	for (unsigned i = 0; i < sizeof(bad_wb) / sizeof(bad_wb[0]); i++) {
		setup();
		fake.mcconf.foc_motor_flux_linkage = bad_wb[i];
		cycleiq_walk_set_enabled(true);
		fake.erpm = erpm_for_kph(1.0f, FAKE_MOTOR_POLES);
		CHECK(settle() == 0.0f);
	}

	/* Unusable poles setting: no torque constant, no walk. */
	setup();
	cycleiq_config.motor_poles_per_wheel_rev = 0u;
	cycleiq_walk_set_enabled(true);
	cycleiq_data.speed_mps = kph_to_mps(1.0f);
	CHECK(settle() == 0.0f);
	cycleiq_config.motor_poles_per_wheel_rev = FAKE_MOTOR_POLES;
}

static void walk_battery_cap_at_low_duty(void) {
	/* 25% duty: 2 A at the battery allows 8 A of phase current, below the
	 * force cap of both boards. No budget / 0.25 ceiling any more. */
	setup();
	cycleiq_walk_set_enabled(true);
	fake.erpm = erpm_for_kph(1.0f, FAKE_MOTOR_POLES);
	fake.duty = -0.25f;
	CHECK_NEAR(settle(), WALK_BATTERY_A / 0.25f, CURRENT_TOLERANCE_A);

	/* 10% duty: 20 A, more than the old 2 A / 0.25 = 8 A ceiling, up to the
	 * force cap. */
	setup();
	cycleiq_walk_set_enabled(true);
	fake.erpm = erpm_for_kph(1.0f, FAKE_MOTOR_POLES);
	fake.duty = 0.1f;
	float expected_a = WALK_BATTERY_A / 0.1f;
	if (default_force_cap_a() < expected_a) {
		expected_a = default_force_cap_a();
	}
	CHECK_NEAR(settle(), expected_a, 0.01f);

	/* Measured battery current above 2 A trims the phase current down. */
	float before_a = fake.set_current_a;
	cycleiq_data.battery_current_a = WALK_BATTERY_A + 1.0f;
	tick();
	CHECK(fake.set_current_a < before_a - 1.0f);
}

/* Bike pushed on the flat: 30 kg, a constant 15 N drag, duty rising with
 * speed (5% at 5 km/h), battery current = phase current * duty. */
static void walk_reaches_and_holds_target_speed(void) {
	const float mass_kg = 30.0f;
	const float load_n = 15.0f;
	const float amps_per_newton = default_force_cap_a() / 40.0f;
	float speed_mps = 0.0f;
	float max_kph = 0.0f;
	float settled_min_kph = 100.0f;
	float settled_max_kph = 0.0f;
	float max_current_a = 0.0f;
	float max_battery_a = 0.0f;

	setup();
	cycleiq_walk_set_enabled(true);
	for (int i = 0; i < 1000; i++) { /* 10 s */
		float kph = speed_mps * 3.6f;
		float duty = 0.05f * kph / WALK_TARGET_KPH;
		fake.erpm = erpm_for_kph(kph, FAKE_MOTOR_POLES);
		fake.duty = duty;
		tick();

		float current_a = fake.set_current_a;
		cycleiq_data.battery_current_a = current_a * duty;
		float force_n = current_a / amps_per_newton;
		float net_n = force_n - (speed_mps > 0.0f || force_n > load_n ? load_n : force_n);
		speed_mps += net_n / mass_kg * 0.01f;
		if (speed_mps < 0.0f) {
			speed_mps = 0.0f;
		}

		kph = speed_mps * 3.6f;
		if (kph > max_kph) {
			max_kph = kph;
		}
		if (current_a > max_current_a) {
			max_current_a = current_a;
		}
		if (cycleiq_data.battery_current_a > max_battery_a) {
			max_battery_a = cycleiq_data.battery_current_a;
		}
		if (i >= 700) {
			if (kph < settled_min_kph) {
				settled_min_kph = kph;
			}
			if (kph > settled_max_kph) {
				settled_max_kph = kph;
			}
		}
	}

	CHECK(max_kph < WALK_CUTOFF_KPH);
	CHECK(settled_min_kph > WALK_TARGET_KPH - 0.1f);
	CHECK(settled_max_kph < WALK_TARGET_KPH + 0.1f);
	CHECK(max_current_a <= default_force_cap_a() + 0.01f);
	CHECK(max_battery_a <= WALK_BATTERY_A + 0.01f);
	CHECK_NEAR(fake.set_current_a, load_n * amps_per_newton, 0.05f * load_n * amps_per_newton);
}

static void walk_stall_guard_latches_zero(void) {
	setup();
	cycleiq_walk_set_enabled(true);
	fake.erpm = erpm_for_kph(WALK_STALL_KPH - 0.1f, FAKE_MOTOR_POLES); /* wheel held */

	int ticks_to_zero = -1;
	int ticks_above_half = -1;
	for (int i = 0; i < 500; i++) {
		tick();
		if (ticks_above_half < 0 && fake.set_current_a > default_force_cap_a() * 0.5f) {
			ticks_above_half = i;
		}
		if (ticks_above_half >= 0 && fake.set_current_a == 0.0f) {
			ticks_to_zero = i;
			break;
		}
	}
	CHECK(ticks_above_half >= 0);
	/* 2 s (200 ticks) after the current passed half the cap. */
	CHECK(ticks_to_zero - ticks_above_half >= 199 && ticks_to_zero - ticks_above_half <= 201);

	/* Latched while walk stays held, even once the wheel turns again. */
	fake.erpm = erpm_for_kph(1.0f, FAKE_MOTOR_POLES);
	for (int i = 0; i < 100; i++) {
		tick();
		CHECK(fake.set_current_a == 0.0f);
	}

	/* Released and pressed again: walk pushes again. */
	cycleiq_walk_set_enabled(false);
	tick();
	cycleiq_walk_set_enabled(true);
	CHECK(settle() > 0.0f);
}

static void walk_no_stall_while_moving(void) {
	/* Full force at 1 km/h for 5 s is a hill, not a stall. */
	setup();
	cycleiq_walk_set_enabled(true);
	fake.erpm = erpm_for_kph(1.0f, FAKE_MOTOR_POLES);
	for (int i = 0; i < 500; i++) {
		tick();
	}
	CHECK_NEAR(fake.set_current_a, default_force_cap_a(), 0.01f);
}

static void walk_ignores_gear_ride_mode_and_pedaling(void) {
	setup();
	CHECK(cycleiq_data_set_ride_mode(CYCLEIQ_RIDE_MODE_MOUNTAIN));
	CHECK(cycleiq_data_set_gear(5u));
	fake.pas_pedaling = false;
	cycleiq_walk_set_enabled(true);
	fake.erpm = erpm_for_kph(1.0f, FAKE_MOTOR_POLES);
	CHECK_NEAR(settle(), default_force_cap_a(), 0.01f);
}

static void walk_off_commands_zero_next_tick(void) {
	setup();
	fake.pas_pedaling = false;
	cycleiq_walk_set_enabled(true);
	fake.erpm = erpm_for_kph(1.0f, FAKE_MOTOR_POLES);
	CHECK(settle() > 0.0f);

	cycleiq_walk_set_enabled(false);
	tick();
	CHECK(fake.set_current_a == 0.0f);
}

static void normal_full_assist_below_taper(void) {
	float full_a = 5.0f * PHASE_PER_BATTERY_A; /* normal gear 3 */
	CHECK_NEAR(assist_current_at(0.0f), full_a, CURRENT_TOLERANCE_A);
	CHECK_NEAR(assist_current_at(20.0f), full_a, CURRENT_TOLERANCE_A);
	CHECK_NEAR(assist_current_at(MAX_SPEED_KPH - SPEED_TAPER_WINDOW_KPH), full_a, CURRENT_TOLERANCE_A);
}

static void normal_tapers_to_zero_at_max_speed(void) {
	float full_a = 5.0f * PHASE_PER_BATTERY_A;
	float start_kph = MAX_SPEED_KPH - SPEED_TAPER_WINDOW_KPH;
	for (int quarter = 1; quarter <= 3; quarter++) {
		float fraction = (float)quarter / 4.0f;
		float kph = start_kph + SPEED_TAPER_WINDOW_KPH * fraction;
		CHECK_NEAR(assist_current_at(kph), full_a * (1.0f - fraction), CURRENT_TOLERANCE_A);
	}
	CHECK(assist_current_at(MAX_SPEED_KPH) == 0.0f);
	CHECK(assist_current_at(MAX_SPEED_KPH + 5.0f) == 0.0f);
}

static void normal_taper_follows_configured_max_speed(void) {
	float saved_kph = cycleiq_config.max_speed_kph;
	cycleiq_config.max_speed_kph = 32.0f;
	CHECK_NEAR(assist_current_at(31.0f), 5.0f * PHASE_PER_BATTERY_A * 0.5f, CURRENT_TOLERANCE_A);
	CHECK(assist_current_at(32.0f) == 0.0f);
	cycleiq_config.max_speed_kph = saved_kph;
}

static void mountain_bypasses_speed_taper(void) {
	setup();
	CHECK(cycleiq_data_set_ride_mode(CYCLEIQ_RIDE_MODE_MOUNTAIN));
	cycleiq_data.speed_mps = kph_to_mps(MAX_SPEED_KPH + 10.0f);
	CHECK_NEAR(settle(), 9.0f * PHASE_PER_BATTERY_A, CURRENT_TOLERANCE_A);
}

static void gear_currents_match_tables(void) {
	static const float normal_a[] = { 0.0f, 2.0f, 3.125f, 5.0f };
#ifdef CYCLEIQ_HIGH_POWER
	static const float mountain_a[] = { 0.0f, 2.5f, 5.0f, 9.0f, 15.0f, 30.0f, 40.0f };
#else
	static const float mountain_a[] = { 0.0f, 2.5f, 5.0f, 9.0f, 15.0f, 30.0f };
#endif
	const unsigned normal_gears = sizeof(normal_a) / sizeof(normal_a[0]);
	const unsigned mountain_gears = sizeof(mountain_a) / sizeof(mountain_a[0]);

	for (unsigned gear = 0; gear < normal_gears; gear++) {
		setup();
		CHECK(cycleiq_data_set_gear((uint8_t)gear));
		CHECK_NEAR(settle(), normal_a[gear] * PHASE_PER_BATTERY_A, CURRENT_TOLERANCE_A);
	}
	for (unsigned gear = 0; gear < mountain_gears; gear++) {
		setup();
		fake.mcconf.lo_current_max = 500.0f;
		CHECK(cycleiq_data_set_ride_mode(CYCLEIQ_RIDE_MODE_MOUNTAIN));
		CHECK(cycleiq_data_set_gear((uint8_t)gear));
		CHECK_NEAR(settle(), mountain_a[gear] * PHASE_PER_BATTERY_A, CURRENT_TOLERANCE_A);
	}
}

static void no_pas_no_assist(void) {
	setup();
	fake.pas_pedaling = false;
	CHECK(settle() == 0.0f);
}

static void torque_scales_gear_current(void) {
	setup();
	CHECK(cycleiq_data_set_support_mode(CYCLEIQ_SUPPORT_MODE_TORQUE));
	fake.ts_percentage = 0.5f;
	CHECK_NEAR(settle(), 5.0f * PHASE_PER_BATTERY_A * 0.5f, CURRENT_TOLERANCE_A);

	/* Demand above 100% is clamped to the gear's limit. */
	fake.ts_percentage = 1.5f;
	CHECK_NEAR(settle(), 5.0f * PHASE_PER_BATTERY_A, CURRENT_TOLERANCE_A);

	fake.ts_release_fast = true;
	CHECK(settle() == 0.0f);
}

static void controller_off_commands_zero_next_tick(void) {
	setup();
	CHECK(settle() > 0.0f);

	cycleiq_data_set_motor_enabled(false);
	tick();
	CHECK(fake.set_current_a == 0.0f);
}

static void controller_off_blocks_walk(void) {
	setup();
	cycleiq_data_set_motor_enabled(false);
	cycleiq_walk_set_enabled(true);
	CHECK(settle() == 0.0f);
}

static void output_saturates_to_vesc_limit(void) {
	setup();
	fake.mcconf.lo_current_max = 7.0f;
	CHECK_NEAR(settle(), 7.0f, CURRENT_TOLERANCE_A);

	/* lo_current_max unset: fall back to l_current_max. */
	setup();
	fake.mcconf.lo_current_max = 0.0f;
	fake.mcconf.l_current_max = 6.0f;
	CHECK_NEAR(settle(), 6.0f, CURRENT_TOLERANCE_A);

	setup();
	fake.mcconf.lo_current_max = -1.0f;
	fake.mcconf.l_current_max = -1.0f;
	CHECK(settle() == 0.0f);
}

static void high_duty_limits_by_battery_budget(void) {
	/* At 50% duty, 5 A battery allows 10 A phase, below the 20 A ceiling. */
	setup();
	fake.duty = -0.5f;
	CHECK_NEAR(settle(), 5.0f / 0.5f, CURRENT_TOLERANCE_A);
}

static float assist_current_at_erpm(float erpm) {
	setup();
	fake.erpm = erpm;
	return settle();
}

static void normal_taper_follows_erpm(void) {
	float full_a = 5.0f * PHASE_PER_BATTERY_A;
	CHECK_NEAR(assist_current_at_erpm(erpm_for_kph(20.0f, FAKE_MOTOR_POLES)), full_a, CURRENT_TOLERANCE_A);
	CHECK_NEAR(assist_current_at_erpm(erpm_for_kph(24.0f, FAKE_MOTOR_POLES)), full_a * 0.5f, 0.01f);
	/* The kph -> ERPM -> kph round trip is not exact in float. */
	CHECK_NEAR(assist_current_at_erpm(erpm_for_kph(MAX_SPEED_KPH, FAKE_MOTOR_POLES)), 0.0f, 0.01f);
	CHECK(assist_current_at_erpm(erpm_for_kph(MAX_SPEED_KPH + 0.01f, FAKE_MOTOR_POLES)) == 0.0f);
	/* Reverse rotation: the magnitude counts. */
	CHECK(assist_current_at_erpm(-erpm_for_kph(MAX_SPEED_KPH + 1.0f, FAKE_MOTOR_POLES)) == 0.0f);
}

static void taper_uses_higher_of_erpm_and_wheel_speed(void) {
	float full_a = 5.0f * PHASE_PER_BATTERY_A;
	/* Coasting geared hub: 0 ERPM, the wheel sensor still limits. */
	setup();
	fake.erpm = 0.0f;
	cycleiq_data.speed_mps = kph_to_mps(24.0f);
	CHECK_NEAR(settle(), full_a * 0.5f, 0.01f);

	/* Slow (stale) wheel sensor: ERPM limits. */
	setup();
	fake.erpm = erpm_for_kph(24.5f, FAKE_MOTOR_POLES);
	cycleiq_data.speed_mps = kph_to_mps(10.0f);
	CHECK_NEAR(settle(), full_a * 0.25f, 0.01f);
}

static void taper_non_finite_erpm_uses_wheel_speed(void) {
	float full_a = 5.0f * PHASE_PER_BATTERY_A;
	setup();
	fake.erpm = NAN;
	cycleiq_data.speed_mps = kph_to_mps(24.0f);
	CHECK_NEAR(settle(), full_a * 0.5f, 0.01f);

	setup();
	fake.erpm = -INFINITY;
	cycleiq_data.speed_mps = kph_to_mps(10.0f);
	CHECK_NEAR(settle(), full_a, CURRENT_TOLERANCE_A);

	/* Neither speed is valid: 0 A, mountain mode included. */
	setup();
	fake.erpm = NAN;
	cycleiq_data.speed_mps = NAN;
	CHECK(settle() == 0.0f);
	setup();
	CHECK(cycleiq_data_set_ride_mode(CYCLEIQ_RIDE_MODE_MOUNTAIN));
	fake.erpm = NAN;
	cycleiq_data.speed_mps = -1.0f;
	CHECK(settle() == 0.0f);
}

static void taper_follows_poles_setting(void) {
	float full_a = 5.0f * PHASE_PER_BATTERY_A;
	/* Same ERPM, twice the poles: half the speed. */
	setup();
	cycleiq_config.motor_poles_per_wheel_rev = 2u * FAKE_MOTOR_POLES <= 254u ? 2u * FAKE_MOTOR_POLES : 254u;
	fake.erpm = erpm_for_kph(24.0f, cycleiq_config.motor_poles_per_wheel_rev);
	CHECK_NEAR(settle(), full_a * 0.5f, 0.01f);
	cycleiq_config.motor_poles_per_wheel_rev = FAKE_MOTOR_POLES;

	/* Unusable poles setting: ERPM gives no speed, the wheel sensor is used. */
	setup();
	cycleiq_config.motor_poles_per_wheel_rev = 0u;
	fake.erpm = 1e6f;
	cycleiq_data.speed_mps = kph_to_mps(24.0f);
	CHECK_NEAR(settle(), full_a * 0.5f, 0.01f);
	cycleiq_config.motor_poles_per_wheel_rev = FAKE_MOTOR_POLES;
}

static void mountain_bypasses_erpm_taper(void) {
	setup();
	CHECK(cycleiq_data_set_ride_mode(CYCLEIQ_RIDE_MODE_MOUNTAIN));
	fake.erpm = erpm_for_kph(MAX_SPEED_KPH + 10.0f, FAKE_MOTOR_POLES);
	CHECK_NEAR(settle(), 9.0f * PHASE_PER_BATTERY_A, CURRENT_TOLERANCE_A);
}

static void walk_force_cap_default_motor(void) {
	setup();
	cycleiq_walk_set_enabled(true);
	fake.erpm = erpm_for_kph(1.0f, FAKE_MOTOR_POLES);
	CHECK_NEAR(settle(), walk_force_cap_a(FAKE_MOTOR_POLES, FAKE_FLUX_LINKAGE_WB), 0.01f);
}

static void ramp_up_is_40_a_per_s_in_pas(void) {
	setup();
	tick();
	CHECK_NEAR(fake.set_current_a, 40.0f * 0.01f, 1e-5);
	tick();
	CHECK_NEAR(fake.set_current_a, 2.0f * 40.0f * 0.01f, 1e-5);
}

void run_control_tests(void) {
	RUN_TEST(init_commands_zero);
	RUN_TEST(walk_force_cap_default_motor);
	RUN_TEST(walk_force_cap_follows_motor);
	RUN_TEST(walk_bad_flux_linkage_commands_zero);
	RUN_TEST(walk_zero_at_and_above_cutoff);
	RUN_TEST(walk_cutoff_overrides_controller);
	RUN_TEST(walk_uses_higher_of_erpm_and_wheel_speed);
	RUN_TEST(walk_non_finite_erpm_uses_wheel_speed);
	RUN_TEST(walk_battery_cap_at_low_duty);
	RUN_TEST(walk_reaches_and_holds_target_speed);
	RUN_TEST(walk_stall_guard_latches_zero);
	RUN_TEST(walk_no_stall_while_moving);
	RUN_TEST(walk_ignores_gear_ride_mode_and_pedaling);
	RUN_TEST(walk_off_commands_zero_next_tick);
	RUN_TEST(normal_full_assist_below_taper);
	RUN_TEST(normal_tapers_to_zero_at_max_speed);
	RUN_TEST(normal_taper_follows_configured_max_speed);
	RUN_TEST(mountain_bypasses_speed_taper);
	RUN_TEST(gear_currents_match_tables);
	RUN_TEST(no_pas_no_assist);
	RUN_TEST(torque_scales_gear_current);
	RUN_TEST(controller_off_commands_zero_next_tick);
	RUN_TEST(controller_off_blocks_walk);
	RUN_TEST(output_saturates_to_vesc_limit);
	RUN_TEST(high_duty_limits_by_battery_budget);
	RUN_TEST(ramp_up_is_40_a_per_s_in_pas);
	RUN_TEST(normal_taper_follows_erpm);
	RUN_TEST(taper_uses_higher_of_erpm_and_wheel_speed);
	RUN_TEST(taper_non_finite_erpm_uses_wheel_speed);
	RUN_TEST(taper_follows_poles_setting);
	RUN_TEST(mountain_bypasses_erpm_taper);
}
