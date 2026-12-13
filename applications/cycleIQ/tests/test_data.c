/* Gear and ride-mode state (data.c). */
#include "test.h"

#include "data.h"
#include "fakes.h"

#define NORMAL_MAX_GEAR 3u
#ifdef CYCLEIQ_HIGH_POWER
#define MOUNTAIN_MAX_GEAR 6u
#else
#define MOUNTAIN_MAX_GEAR 5u
#endif

static void setup(void) {
  fake_reset();
  cycleiq_data_init();
}

static void init_starts_disabled_in_normal_gear_3(void) {
  setup();
  CHECK(!cycleiq_data_is_motor_enabled());
  CHECK(cycleiq_data.ride_mode == CYCLEIQ_RIDE_MODE_NORMAL);
  CHECK(cycleiq_data.support_mode == CYCLEIQ_SUPPORT_MODE_PAS);
  CHECK(cycleiq_data.max_gear == NORMAL_MAX_GEAR);
  CHECK(cycleiq_data.current_gear == NORMAL_MAX_GEAR);
}

static void mountain_mode_raises_max_gear(void) {
  setup();
  CHECK(cycleiq_data_set_ride_mode(CYCLEIQ_RIDE_MODE_MOUNTAIN));
  CHECK(cycleiq_data.max_gear == MOUNTAIN_MAX_GEAR);
  CHECK(cycleiq_data.current_gear == NORMAL_MAX_GEAR);
  CHECK(cycleiq_data_set_gear(MOUNTAIN_MAX_GEAR));
  CHECK(cycleiq_data.current_gear == MOUNTAIN_MAX_GEAR);
}

static void set_gear_rejects_above_ride_mode_limit(void) {
  setup();
  CHECK(!cycleiq_data_set_gear(NORMAL_MAX_GEAR + 1u));
  CHECK(cycleiq_data.current_gear == NORMAL_MAX_GEAR);

  CHECK(cycleiq_data_set_ride_mode(CYCLEIQ_RIDE_MODE_MOUNTAIN));
  CHECK(!cycleiq_data_set_gear(MOUNTAIN_MAX_GEAR + 1u));
  CHECK(cycleiq_data.current_gear == NORMAL_MAX_GEAR);
}

static void leaving_mountain_clamps_gear(void) {
  setup();
  CHECK(cycleiq_data_set_ride_mode(CYCLEIQ_RIDE_MODE_MOUNTAIN));
  CHECK(cycleiq_data_set_gear(MOUNTAIN_MAX_GEAR));

  CHECK(cycleiq_data_set_ride_mode(CYCLEIQ_RIDE_MODE_NORMAL));
  CHECK(cycleiq_data.max_gear == NORMAL_MAX_GEAR);
  CHECK(cycleiq_data.current_gear == NORMAL_MAX_GEAR);
}

static void ride_mode_change_keeps_gear_within_limit(void) {
  setup();
  CHECK(cycleiq_data_set_gear(1u));
  CHECK(cycleiq_data_set_ride_mode(CYCLEIQ_RIDE_MODE_MOUNTAIN));
  CHECK(cycleiq_data.current_gear == 1u);
  CHECK(cycleiq_data_set_ride_mode(CYCLEIQ_RIDE_MODE_NORMAL));
  CHECK(cycleiq_data.current_gear == 1u);
}

static void invalid_ride_mode_is_rejected(void) {
  setup();
  CHECK(cycleiq_data_set_ride_mode(CYCLEIQ_RIDE_MODE_MOUNTAIN));
  CHECK(cycleiq_data_set_gear(MOUNTAIN_MAX_GEAR));

  CHECK(!cycleiq_data_set_ride_mode(
      (cycleiq_ride_mode_t)(CYCLEIQ_RIDE_MODE_MOUNTAIN + 1u)));
  CHECK(cycleiq_data.ride_mode == CYCLEIQ_RIDE_MODE_MOUNTAIN);
  CHECK(cycleiq_data.max_gear == MOUNTAIN_MAX_GEAR);
  CHECK(cycleiq_data.current_gear == MOUNTAIN_MAX_GEAR);
}

static void invalid_support_mode_is_rejected(void) {
  setup();
  CHECK(cycleiq_data_set_support_mode(CYCLEIQ_SUPPORT_MODE_TORQUE));
  CHECK(!cycleiq_data_set_support_mode(
      (cycleiq_support_mode_t)(CYCLEIQ_SUPPORT_MODE_TORQUE + 1u)));
  CHECK(cycleiq_data.support_mode == CYCLEIQ_SUPPORT_MODE_TORQUE);
}

static void speed_follows_wheel_rpm_and_diameter(void) {
  setup();
  /* speed_mps = rpm * wheel_diameter_m * pi / 60, default 0.66 m wheel */
  cycleiq_data_motor_sensor_update(200.0f, 30);
  CHECK_NEAR(cycleiq_data.speed_mps, 200.0 * 0.66 * M_PI / 60.0, 1e-4);
  CHECK(cycleiq_data.motor_temperature_c == 30);

  cycleiq_data_motor_sensor_update(NAN, 30);
  CHECK(cycleiq_data.speed_mps == 0.0f);
  cycleiq_data_motor_sensor_update(-10.0f, 30);
  CHECK(cycleiq_data.speed_mps == 0.0f);
}

void run_data_tests(void) {
  RUN_TEST(init_starts_disabled_in_normal_gear_3);
  RUN_TEST(mountain_mode_raises_max_gear);
  RUN_TEST(set_gear_rejects_above_ride_mode_limit);
  RUN_TEST(leaving_mountain_clamps_gear);
  RUN_TEST(ride_mode_change_keeps_gear_within_limit);
  RUN_TEST(invalid_ride_mode_is_rejected);
  RUN_TEST(invalid_support_mode_is_rejected);
  RUN_TEST(speed_follows_wheel_rpm_and_diameter);
}
