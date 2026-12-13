/* Assist current command (control.c), with walk.c and data.c real and the
 * VESC motor interface and PAS/torque sensor faked.
 *
 * The expected values below describe what control.c does today. Where they
 * differ from WORKING.md, the code was taken as the reference. */
#include "test.h"

#include "control.h"
#include "data.h"
#include "fakes.h"
#include "walk.h"

/* Phase-current ceiling = battery-current budget / 0.25 duty. */
#define PHASE_PER_BATTERY_A 4.0f

#define WALK_BATTERY_A 3.0f
#define WALK_FULL_KPH 6.0f
#define WALK_ZERO_KPH 8.0f

#define MAX_SPEED_KPH 25.0f
#define SPEED_TAPER_WINDOW_KPH 2.0f

#define CURRENT_TOLERANCE_A 1e-3

static float kph_to_mps(float kph) { return kph / 3.6f; }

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

static void tick(void) { cycleiq_control_loop(); }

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

static float walk_current_at(float kph) {
  setup();
  cycleiq_walk_set_enabled(true);
  fake.motor_speed_mps = kph_to_mps(kph);
  return settle();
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

static void walk_full_below_full_speed(void) {
  float full_a = WALK_BATTERY_A * PHASE_PER_BATTERY_A;
  CHECK_NEAR(walk_current_at(0.0f), full_a, CURRENT_TOLERANCE_A);
  CHECK_NEAR(walk_current_at(3.0f), full_a, CURRENT_TOLERANCE_A);
  CHECK_NEAR(walk_current_at(WALK_FULL_KPH - 0.01f), full_a,
             CURRENT_TOLERANCE_A);
}

static void walk_tapers_linearly(void) {
  float full_a = WALK_BATTERY_A * PHASE_PER_BATTERY_A;
  float span_kph = WALK_ZERO_KPH - WALK_FULL_KPH;
  for (int quarter = 1; quarter <= 3; quarter++) {
    float fraction = (float)quarter / 4.0f;
    float kph = WALK_FULL_KPH + span_kph * fraction;
    CHECK_NEAR(walk_current_at(kph), full_a * (1.0f - fraction),
               CURRENT_TOLERANCE_A);
  }
}

static void walk_zero_at_and_above_limit(void) {
  CHECK_NEAR(walk_current_at(WALK_ZERO_KPH), 0.0f, CURRENT_TOLERANCE_A);
  CHECK(walk_current_at(WALK_ZERO_KPH + 0.01f) == 0.0f);
  CHECK(walk_current_at(25.0f) == 0.0f);
}

static void walk_uses_faster_of_motor_and_wheel_speed(void) {
  /* Reversing motor: the magnitude counts. */
  CHECK(walk_current_at(-(WALK_ZERO_KPH + 1.0f)) == 0.0f);

  /* Motor reads slow but the wheel sensor reads fast. */
  setup();
  cycleiq_walk_set_enabled(true);
  fake.motor_speed_mps = 0.0f;
  cycleiq_data.speed_mps = kph_to_mps(WALK_ZERO_KPH + 1.0f);
  CHECK(settle() == 0.0f);
}

static void walk_non_finite_motor_speed_fails_safe(void) {
  CHECK(walk_current_at(NAN) == 0.0f);
  CHECK(walk_current_at(INFINITY) == 0.0f);
}

static void walk_ignores_gear_ride_mode_and_pedaling(void) {
  setup();
  CHECK(cycleiq_data_set_ride_mode(CYCLEIQ_RIDE_MODE_MOUNTAIN));
  CHECK(cycleiq_data_set_gear(5u));
  fake.pas_pedaling = false;
  cycleiq_walk_set_enabled(true);
  CHECK_NEAR(settle(), WALK_BATTERY_A * PHASE_PER_BATTERY_A,
             CURRENT_TOLERANCE_A);
}

static void walk_off_commands_zero_next_tick(void) {
  setup();
  fake.pas_pedaling = false;
  cycleiq_walk_set_enabled(true);
  CHECK(settle() > 0.0f);

  cycleiq_walk_set_enabled(false);
  tick();
  CHECK(fake.set_current_a == 0.0f);
}

static void normal_full_assist_below_taper(void) {
  float full_a = 5.0f * PHASE_PER_BATTERY_A; /* normal gear 3 */
  CHECK_NEAR(assist_current_at(0.0f), full_a, CURRENT_TOLERANCE_A);
  CHECK_NEAR(assist_current_at(20.0f), full_a, CURRENT_TOLERANCE_A);
  CHECK_NEAR(assist_current_at(MAX_SPEED_KPH - SPEED_TAPER_WINDOW_KPH), full_a,
             CURRENT_TOLERANCE_A);
}

static void normal_tapers_to_zero_at_max_speed(void) {
  float full_a = 5.0f * PHASE_PER_BATTERY_A;
  float start_kph = MAX_SPEED_KPH - SPEED_TAPER_WINDOW_KPH;
  for (int quarter = 1; quarter <= 3; quarter++) {
    float fraction = (float)quarter / 4.0f;
    float kph = start_kph + SPEED_TAPER_WINDOW_KPH * fraction;
    CHECK_NEAR(assist_current_at(kph), full_a * (1.0f - fraction),
               CURRENT_TOLERANCE_A);
  }
  CHECK(assist_current_at(MAX_SPEED_KPH) == 0.0f);
  CHECK(assist_current_at(MAX_SPEED_KPH + 5.0f) == 0.0f);
}

static void normal_taper_follows_configured_max_speed(void) {
  float saved_kph = cycleiq_config.max_speed_kph;
  cycleiq_config.max_speed_kph = 32.0f;
  CHECK_NEAR(assist_current_at(31.0f), 5.0f * PHASE_PER_BATTERY_A * 0.5f,
             CURRENT_TOLERANCE_A);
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
  static const float normal_a[] = {0.0f, 2.0f, 3.125f, 5.0f};
#ifdef CYCLEIQ_HIGH_POWER
  static const float mountain_a[] = {0.0f, 2.5f, 5.0f, 9.0f, 15.0f, 30.0f,
                                     40.0f};
#else
  static const float mountain_a[] = {0.0f, 2.5f, 5.0f, 9.0f, 15.0f, 30.0f};
#endif
  const unsigned normal_gears = sizeof(normal_a) / sizeof(normal_a[0]);
  const unsigned mountain_gears = sizeof(mountain_a) / sizeof(mountain_a[0]);

  for (unsigned gear = 0; gear < normal_gears; gear++) {
    setup();
    CHECK(cycleiq_data_set_gear((uint8_t)gear));
    CHECK_NEAR(settle(), normal_a[gear] * PHASE_PER_BATTERY_A,
               CURRENT_TOLERANCE_A);
  }
  for (unsigned gear = 0; gear < mountain_gears; gear++) {
    setup();
    fake.mcconf.lo_current_max = 500.0f;
    CHECK(cycleiq_data_set_ride_mode(CYCLEIQ_RIDE_MODE_MOUNTAIN));
    CHECK(cycleiq_data_set_gear((uint8_t)gear));
    CHECK_NEAR(settle(), mountain_a[gear] * PHASE_PER_BATTERY_A,
               CURRENT_TOLERANCE_A);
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

static void ramp_up_is_40_a_per_s_in_pas(void) {
  setup();
  tick();
  CHECK_NEAR(fake.set_current_a, 40.0f * 0.01f, 1e-5);
  tick();
  CHECK_NEAR(fake.set_current_a, 2.0f * 40.0f * 0.01f, 1e-5);
}

void run_control_tests(void) {
  RUN_TEST(init_commands_zero);
  RUN_TEST(walk_full_below_full_speed);
  RUN_TEST(walk_tapers_linearly);
  RUN_TEST(walk_zero_at_and_above_limit);
  RUN_TEST(walk_uses_faster_of_motor_and_wheel_speed);
  RUN_TEST(walk_non_finite_motor_speed_fails_safe);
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
}
