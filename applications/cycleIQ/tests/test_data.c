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

static const cycleiq_config_t default_config = {
	.max_speed_kph = 25.0f,
	.battery_internal_resistance_ohm = 0.05f,
	.wheel_diameter_m = 0.66f,
	.motor_poles_per_wheel_rev = FAKE_MOTOR_POLES,
};

static void setup(void) {
	fake_reset();
	cycleiq_config = default_config;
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

	CHECK(!cycleiq_data_set_ride_mode((cycleiq_ride_mode_t)(CYCLEIQ_RIDE_MODE_MOUNTAIN + 1u)));
	CHECK(cycleiq_data.ride_mode == CYCLEIQ_RIDE_MODE_MOUNTAIN);
	CHECK(cycleiq_data.max_gear == MOUNTAIN_MAX_GEAR);
	CHECK(cycleiq_data.current_gear == MOUNTAIN_MAX_GEAR);
}

static void invalid_support_mode_is_rejected(void) {
	setup();
	CHECK(cycleiq_data_set_support_mode(CYCLEIQ_SUPPORT_MODE_TORQUE));
	CHECK(!cycleiq_data_set_support_mode((cycleiq_support_mode_t)(CYCLEIQ_SUPPORT_MODE_TORQUE + 1u)));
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

static void config_default_poles_match_board(void) {
	setup();
	CHECK(cycleiq_config.motor_poles_per_wheel_rev == FAKE_MOTOR_POLES);
#ifdef CYCLEIQ_HIGH_POWER
	CHECK(cycleiq_config.motor_poles_per_wheel_rev == 118u);
#else
	CHECK(cycleiq_config.motor_poles_per_wheel_rev == 72u);
#endif
}

static void config_poles_validation(void) {
	CHECK(!cycleiq_config_motor_poles_valid(0u));
	CHECK(!cycleiq_config_motor_poles_valid(1u));
	CHECK(cycleiq_config_motor_poles_valid(2u));
	CHECK(!cycleiq_config_motor_poles_valid(3u));
	CHECK(cycleiq_config_motor_poles_valid(72u));
	CHECK(!cycleiq_config_motor_poles_valid(73u));
	CHECK(cycleiq_config_motor_poles_valid(118u));
	CHECK(cycleiq_config_motor_poles_valid(254u));
	CHECK(!cycleiq_config_motor_poles_valid(255u));
	CHECK(!cycleiq_config_motor_poles_valid(256u));
	CHECK(!cycleiq_config_motor_poles_valid(0x10048u)); /* 72 in the low byte */
}

static void config_save_rejects_bad_poles(void) {
	setup();
	cycleiq_config.motor_poles_per_wheel_rev = 73u;
	CHECK(!cycleiq_config_save());
	for (int address = 0; address < FAKE_EEPROM_VARS; address++) {
		CHECK(!fake.eeprom_written[address]);
	}
}

static void config_eeprom_round_trip(void) {
	setup();
	cycleiq_config.max_speed_kph = 32.0f;
	cycleiq_config.battery_internal_resistance_ohm = 0.12f;
	cycleiq_config.wheel_diameter_m = 0.7f;
	cycleiq_config.motor_poles_per_wheel_rev = 46u;
	CHECK(cycleiq_config_save());
	CHECK(fake.eeprom[125].as_u32 == 46u);

	cycleiq_config = default_config;
	cycleiq_config_load();
	CHECK_NEAR(cycleiq_config.max_speed_kph, 32.0f, 1e-4);
	CHECK_NEAR(cycleiq_config.battery_internal_resistance_ohm, 0.12f, 1e-4);
	CHECK_NEAR(cycleiq_config.wheel_diameter_m, 0.7f, 1e-4);
	CHECK(cycleiq_config.motor_poles_per_wheel_rev == 46u);
}

static void config_load_rejects_bad_stored_poles(void) {
	static const uint32_t bad_poles[] = { 0u, 1u, 73u, 255u, 256u, 0x10048u };
	for (unsigned i = 0; i < sizeof(bad_poles) / sizeof(bad_poles[0]); i++) {
		setup();
		cycleiq_config.max_speed_kph = 32.0f;
		CHECK(cycleiq_config_save());
		fake.eeprom[125].as_u32 = bad_poles[i];

		cycleiq_config = default_config;
		cycleiq_config_load();
		/* Nothing is taken from a store with an invalid value. */
		CHECK_NEAR(cycleiq_config.max_speed_kph, 25.0f, 1e-4);
		CHECK(cycleiq_config.motor_poles_per_wheel_rev == FAKE_MOTOR_POLES);
	}

	/* Version 2 store without the poles value. */
	setup();
	cycleiq_config.max_speed_kph = 32.0f;
	CHECK(cycleiq_config_save());
	fake.eeprom_written[125] = false;
	cycleiq_config = default_config;
	cycleiq_config_load();
	CHECK_NEAR(cycleiq_config.max_speed_kph, 25.0f, 1e-4);
}

static void config_loads_version_1_store(void) {
	/* A store written before the poles setting: magic, version 1 and three
	 * values. They load, and the poles keep the board default. */
	setup();
	fake.eeprom[120].as_u32 = 0x43495131u;
	fake.eeprom[121].as_u32 = 1u;
	fake.eeprom[122].as_u32 = 3200u;
	fake.eeprom[123].as_u32 = 120u;
	fake.eeprom[124].as_u32 = 700u;
	fake.eeprom[125].as_u32 = 3u; /* garbage, ignored for version 1 */
	for (int address = 120; address <= 125; address++) {
		fake.eeprom_written[address] = true;
	}

	cycleiq_config_load();
	CHECK_NEAR(cycleiq_config.max_speed_kph, 32.0f, 1e-4);
	CHECK_NEAR(cycleiq_config.battery_internal_resistance_ohm, 0.12f, 1e-4);
	CHECK_NEAR(cycleiq_config.wheel_diameter_m, 0.7f, 1e-4);
	CHECK(cycleiq_config.motor_poles_per_wheel_rev == FAKE_MOTOR_POLES);

	/* Unknown version: ignored. */
	setup();
	CHECK(cycleiq_config_save());
	fake.eeprom[121].as_u32 = 3u;
	cycleiq_config.max_speed_kph = 30.0f;
	cycleiq_config_load();
	CHECK_NEAR(cycleiq_config.max_speed_kph, 30.0f, 1e-4);
	cycleiq_config = default_config;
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
	RUN_TEST(config_default_poles_match_board);
	RUN_TEST(config_poles_validation);
	RUN_TEST(config_save_rejects_bad_poles);
	RUN_TEST(config_eeprom_round_trip);
	RUN_TEST(config_load_rejects_bad_stored_poles);
	RUN_TEST(config_loads_version_1_store);
}
