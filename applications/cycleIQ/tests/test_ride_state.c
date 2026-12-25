#include "test.h"

#include "core/ride_state.h"

#include <stdint.h>

#define BIT_PAS (1U << MODE_ID_PAS)
#define BIT_TORQUE (1U << MODE_ID_TORQUE)

static ride_permissions_t all_allowed(void) {
	return (ride_permissions_t){ .ready = true, .allow_mountain = true, .allow_normal = true };
}

static ride_state_inputs_t pas_and_torque_inputs(uint32_t now_ms) {
	ride_state_inputs_t in = {
		.now_ms = now_ms, .heartbeat = true, .torque_zero_valid = true, .torque_zero_boot_done = true
	};
	signal_update(&in.pedalling, 0.0f, now_ms);
	signal_update(&in.torque_nm, 0.0f, now_ms);
	return in;
}

static void refresh_timestamps(ride_state_inputs_t *in, uint32_t now_ms) {
	in->now_ms = now_ms;
	if (in->pedalling.status == SIGNAL_OK) {
		in->pedalling.t_ms = now_ms;
	}
	if (in->torque_nm.status == SIGNAL_OK) {
		in->torque_nm.t_ms = now_ms;
	}
	if (in->braking.status == SIGNAL_OK) {
		in->braking.t_ms = now_ms;
	}
}

static ride_result_t req(ride_state_t *rs, ride_req_type_t type, uint8_t value, ride_permissions_t perms) {
	ride_request_t r = { .type = type, .value = value };
	return ride_state_request(rs, &r, &perms);
}

static void test_result_numbers_match_protocol(void) {
	CHECK(RIDE_RESULT_NONE == 0);
	CHECK(RIDE_RESULT_APPLIED == 1);
	CHECK(RIDE_RESULT_AT_LIMIT == 2);
	CHECK(RIDE_RESULT_UNAVAILABLE == 3);
	CHECK(RIDE_RESULT_OUTSIDE_WINDOW == 4);
	CHECK(RIDE_RESULT_NOT_READY == 5);
	CHECK(RIDE_RESULT_INVALID == 6);
}

static void test_boot_state_and_regional_profiles(void) {
	ride_state_t rs;
	ride_state_init(&rs);
	CHECK(rs.ride_mode == MODE_RIDE_NORMAL);
	CHECK(rs.gear == 1);
	CHECK(rs.mountain_window == MOUNTAIN_WINDOW_WAITING);
	CHECK(!rs.mode_picked);
	CHECK(rs.modes_offered == 0);
	CHECK(!rs.has_last_mode);

	const struct {
		params_region_t region;
		float assist_kph;
		float walk_kph;
		float batt_a;
	} profiles[] = {
		{ PARAMS_REGION_EU, 25.0f, 6.0f, 10.0f },
		{ PARAMS_REGION_US_CLASS1, 32.0f, 6.0f, 15.0f },
		{ PARAMS_REGION_US_CLASS2, 32.0f, 6.0f, 15.0f },
		{ PARAMS_REGION_US_CLASS3, 45.0f, 6.0f, 15.0f },
	};
	params_t p;
	params_defaults(&p);
	p.battery_current_max_a = 20.0f;
	for (unsigned i = 0; i < sizeof(profiles) / sizeof(profiles[0]); i++) {
		ride_profile_t prof = ride_state_profile(profiles[i].region);
		CHECK(prof.assist_speed_kph == profiles[i].assist_kph);
		CHECK(prof.walk_speed_kph == profiles[i].walk_kph);
		CHECK(prof.battery_current_max_a == profiles[i].batt_a);

		p.region = profiles[i].region;
		CHECK(ride_state_speed_limit_kph(&rs, &p) == profiles[i].assist_kph);
		CHECK(ride_state_battery_current_max_a(&rs, &p) == profiles[i].batt_a);
	}

	// Pack lower than region caps Normal too.
	p.region = PARAMS_REGION_EU;
	p.battery_current_max_a = 8.0f;
	CHECK(ride_state_battery_current_max_a(&rs, &p) == 8.0f);

	// Mountain uses pack cap and mountain_speed_limit_kph (0 = no limit).
	p.battery_current_max_a = 25.0f;
	rs.ride_mode = MODE_RIDE_MOUNTAIN;
	CHECK(ride_state_speed_limit_kph(&rs, &p) == 0.0f);
	CHECK(ride_state_battery_current_max_a(&rs, &p) == 25.0f);
	p.mountain_speed_limit_kph = 42.0f;
	CHECK(ride_state_speed_limit_kph(&rs, &p) == 42.0f);
}

static void test_mountain_window_timing_and_wrap(void) {
	params_t p;
	params_defaults(&p);
	ride_permissions_t perms = all_allowed();

	// Accepted at 4.9 s and 4999 ms, rejected at 5000 ms and 5.1 s, wrap-safe after 49.7 days.
	const uint32_t starts[] = { 0, UINT32_MAX - 2500 };
	for (unsigned i = 0; i < sizeof(starts) / sizeof(starts[0]); i++) {
		ride_state_t rs;
		ride_state_init(&rs);
		uint32_t t0 = starts[i];
		ride_state_inputs_t in = pas_and_torque_inputs(t0);
		CHECK(!ride_state_step(&rs, &p, &in, 1));
		CHECK(rs.mountain_window == MOUNTAIN_WINDOW_OPEN);

		refresh_timestamps(&in, t0 + 4900);
		ride_state_step(&rs, &p, &in, 1);
		CHECK(rs.mountain_window == MOUNTAIN_WINDOW_OPEN);
		CHECK(req(&rs, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN, perms) == RIDE_RESULT_APPLIED);
		CHECK(rs.ride_mode == MODE_RIDE_MOUNTAIN);

		// A second Mountain request while open returns APPLIED.
		refresh_timestamps(&in, t0 + 4999);
		ride_state_step(&rs, &p, &in, 1);
		CHECK(rs.mountain_window == MOUNTAIN_WINDOW_OPEN);
		CHECK(req(&rs, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN, perms) == RIDE_RESULT_APPLIED);

		// At 5000 ms and 5100 ms the window latches closed.
		refresh_timestamps(&in, t0 + 5000);
		ride_state_step(&rs, &p, &in, 1);
		CHECK(rs.mountain_window == MOUNTAIN_WINDOW_CLOSED);
		CHECK(req(&rs, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN, perms) == RIDE_RESULT_OUTSIDE_WINDOW);

		refresh_timestamps(&in, t0 + 5100);
		ride_state_step(&rs, &p, &in, 1);
		CHECK(req(&rs, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN, perms) == RIDE_RESULT_OUTSIDE_WINDOW);

		// After a 49.7-day uint32_t wrap back below 5 s, the window stays closed.
		refresh_timestamps(&in, t0 + 100);
		ride_state_step(&rs, &p, &in, 1);
		CHECK(rs.mountain_window == MOUNTAIN_WINDOW_CLOSED);
		CHECK(req(&rs, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_NORMAL, perms) == RIDE_RESULT_APPLIED);
		CHECK(rs.ride_mode == MODE_RIDE_NORMAL);
		CHECK(req(&rs, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN, perms) == RIDE_RESULT_OUTSIDE_WINDOW);
		CHECK(rs.ride_mode == MODE_RIDE_NORMAL);
	}
}

// The battery can be connected long before the display is switched on.
static void test_mountain_window_opens_when_the_display_switches_on(void) {
	params_t p;
	params_defaults(&p);
	ride_permissions_t perms = all_allowed();
	ride_state_t rs;
	ride_state_init(&rs);
	ride_state_inputs_t in = pas_and_torque_inputs(0);
	in.heartbeat = false;
	for (uint32_t t = 0; t < 30000; t += 100) {
		refresh_timestamps(&in, t);
		ride_state_step(&rs, &p, &in, 1);
		CHECK(req(&rs, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN, perms) == RIDE_RESULT_OUTSIDE_WINDOW);
	}
	in.heartbeat = true;
	refresh_timestamps(&in, 30000);
	ride_state_step(&rs, &p, &in, 1);
	in.heartbeat = false;
	refresh_timestamps(&in, 34999);
	ride_state_step(&rs, &p, &in, 1);
	CHECK(req(&rs, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN, perms) == RIDE_RESULT_APPLIED);
	refresh_timestamps(&in, 35000);
	ride_state_step(&rs, &p, &in, 1);
	CHECK(req(&rs, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN, perms) == RIDE_RESULT_OUTSIDE_WINDOW);

	// A gear command closes it for good, also before the first heartbeat.
	ride_state_init(&rs);
	CHECK(req(&rs, RIDE_REQ_GEAR_UP, 0, perms) == RIDE_RESULT_APPLIED);
	in.heartbeat = true;
	ride_state_step(&rs, &p, &in, 1);
	CHECK(req(&rs, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN, perms) == RIDE_RESULT_OUTSIDE_WINDOW);
}

static void test_mountain_window_closed_by_other_commands(void) {
	params_t p;
	params_defaults(&p);
	ride_permissions_t perms = all_allowed();

	// Closed by gear up (applied and AT_LIMIT).
	ride_state_t rs;
	ride_state_init(&rs);
	ride_state_inputs_t in = pas_and_torque_inputs(100);
	ride_state_step(&rs, &p, &in, 1);
	CHECK(req(&rs, RIDE_REQ_GEAR_UP, 0, perms) == RIDE_RESULT_APPLIED);
	CHECK(rs.mountain_window == MOUNTAIN_WINDOW_CLOSED);
	CHECK(req(&rs, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN, perms) == RIDE_RESULT_OUTSIDE_WINDOW);

	ride_state_init(&rs);
	ride_state_step(&rs, &p, &in, 1);
	rs.gear = ASSIST_GEAR_COUNT;
	CHECK(req(&rs, RIDE_REQ_GEAR_UP, 0, perms) == RIDE_RESULT_AT_LIMIT);
	CHECK(rs.mountain_window == MOUNTAIN_WINDOW_CLOSED);
	CHECK(req(&rs, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN, perms) == RIDE_RESULT_OUTSIDE_WINDOW);

	// Closed by gear down (applied and AT_LIMIT).
	ride_state_init(&rs);
	ride_state_step(&rs, &p, &in, 1);
	CHECK(req(&rs, RIDE_REQ_GEAR_DOWN, 0, perms) == RIDE_RESULT_APPLIED);
	CHECK(rs.mountain_window == MOUNTAIN_WINDOW_CLOSED);

	ride_state_init(&rs);
	ride_state_step(&rs, &p, &in, 1);
	rs.gear = 0;
	CHECK(req(&rs, RIDE_REQ_GEAR_DOWN, 0, perms) == RIDE_RESULT_AT_LIMIT);
	CHECK(rs.mountain_window == MOUNTAIN_WINDOW_CLOSED);

	// Closed by set mode: applied, UNAVAILABLE, INVALID and NOT_READY.
	ride_state_init(&rs);
	ride_state_step(&rs, &p, &in, 1);
	CHECK(req(&rs, RIDE_REQ_SET_MODE, MODE_ID_TORQUE, perms) == RIDE_RESULT_APPLIED);
	CHECK(rs.mountain_window == MOUNTAIN_WINDOW_CLOSED);

	ride_state_init(&rs);
	ride_state_inputs_t pas_only = { .now_ms = 100, .heartbeat = true };
	signal_update(&pas_only.pedalling, 0.0f, 100);
	ride_state_step(&rs, &p, &pas_only, 1);
	CHECK(req(&rs, RIDE_REQ_SET_MODE, MODE_ID_TORQUE, perms) == RIDE_RESULT_UNAVAILABLE);
	CHECK(rs.mountain_window == MOUNTAIN_WINDOW_CLOSED);

	ride_state_init(&rs);
	ride_state_step(&rs, &p, &in, 1);
	CHECK(req(&rs, RIDE_REQ_SET_MODE, MODE_COUNT, perms) == RIDE_RESULT_INVALID);
	CHECK(rs.mountain_window == MOUNTAIN_WINDOW_CLOSED);

	ride_state_init(&rs);
	ride_state_step(&rs, &p, &in, 1);
	ride_permissions_t not_ready = { .ready = false, .allow_mountain = true, .allow_normal = true };
	CHECK(req(&rs, RIDE_REQ_SET_MODE, MODE_ID_PAS, not_ready) == RIDE_RESULT_NOT_READY);
	CHECK(rs.mountain_window == MOUNTAIN_WINDOW_CLOSED);

	// Closed by set_ride_mode(Normal).
	ride_state_init(&rs);
	ride_state_step(&rs, &p, &in, 1);
	CHECK(req(&rs, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_NORMAL, perms) == RIDE_RESULT_APPLIED);
	CHECK(rs.mountain_window == MOUNTAIN_WINDOW_CLOSED);
	CHECK(req(&rs, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN, perms) == RIDE_RESULT_OUTSIDE_WINDOW);
}

static void test_gear_saturation_and_mode_requests(void) {
	params_t p;
	params_defaults(&p);
	ride_permissions_t perms = all_allowed();
	ride_state_t rs;
	ride_state_init(&rs);
	ride_state_inputs_t in = pas_and_torque_inputs(0);
	ride_state_step(&rs, &p, &in, 1);
	CHECK(rs.gear == 1 && rs.mode == MODE_ID_PAS && rs.modes_offered == (BIT_PAS | BIT_TORQUE));

	// NONE request does nothing.
	CHECK(req(&rs, RIDE_REQ_NONE, 0, perms) == RIDE_RESULT_NONE);

	// Gear up to 5, then AT_LIMIT.
	for (uint8_t g = 2; g <= ASSIST_GEAR_COUNT; g++) {
		CHECK(req(&rs, RIDE_REQ_GEAR_UP, 0, perms) == RIDE_RESULT_APPLIED);
		CHECK(rs.gear == g);
	}
	CHECK(req(&rs, RIDE_REQ_GEAR_UP, 0, perms) == RIDE_RESULT_AT_LIMIT);
	CHECK(rs.gear == ASSIST_GEAR_COUNT);

	// Gear down to 0, then AT_LIMIT.
	for (int g = ASSIST_GEAR_COUNT - 1; g >= 0; g--) {
		CHECK(req(&rs, RIDE_REQ_GEAR_DOWN, 0, perms) == RIDE_RESULT_APPLIED);
		CHECK(rs.gear == (uint8_t)g);
	}
	CHECK(req(&rs, RIDE_REQ_GEAR_DOWN, 0, perms) == RIDE_RESULT_AT_LIMIT);
	CHECK(rs.gear == 0);

	// Set mode: offered, unavailable, invalid; rejected leaves state unchanged.
	CHECK(!rs.has_last_mode);
	CHECK(req(&rs, RIDE_REQ_SET_MODE, MODE_ID_TORQUE, perms) == RIDE_RESULT_APPLIED);
	CHECK(rs.mode == MODE_ID_TORQUE && rs.has_last_mode && rs.last_mode == MODE_ID_TORQUE);
	CHECK(req(&rs, RIDE_REQ_SET_MODE, MODE_COUNT, perms) == RIDE_RESULT_INVALID);
	CHECK(rs.mode == MODE_ID_TORQUE && rs.last_mode == MODE_ID_TORQUE);

	// Unknown ride mode is INVALID and leaves ride_mode unchanged.
	CHECK(req(&rs, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_COUNT, perms) == RIDE_RESULT_INVALID);
	CHECK(rs.ride_mode == MODE_RIDE_NORMAL);

	// Make PAS unavailable; set_mode(PAS) returns UNAVAILABLE and leaves mode/last_mode unchanged.
	in.pedalling.status = SIGNAL_INVALID;
	for (uint32_t t = 1; t <= p.sensor_fault_time_ms; t++) {
		refresh_timestamps(&in, t);
		ride_state_step(&rs, &p, &in, 1);
	}
	CHECK(rs.modes_offered == BIT_TORQUE);
	CHECK(req(&rs, RIDE_REQ_SET_MODE, MODE_ID_PAS, perms) == RIDE_RESULT_UNAVAILABLE);
	CHECK(rs.mode == MODE_ID_TORQUE && rs.last_mode == MODE_ID_TORQUE);
}

static void test_request_permissions(void) {
	params_t p;
	params_defaults(&p);
	ride_state_t rs;
	ride_state_init(&rs);

	// Before mode pick: ready is false -> gear & set_mode return NOT_READY; Mountain & Normal follow their hooks.
	ride_state_inputs_t in = {
		.now_ms = 0, .heartbeat = true, .torque_zero_valid = false, .torque_zero_boot_done = false
	};
	signal_update(&in.pedalling, 0.0f, 0);
	signal_set_invalid(&in.torque_nm, 0);
	ride_state_step(&rs, &p, &in, 1);
	CHECK(!rs.mode_picked);

	ride_permissions_t boot_perms = { .ready = rs.mode_picked, .allow_mountain = true, .allow_normal = true };
	CHECK(req(&rs, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN, boot_perms) == RIDE_RESULT_APPLIED);
	CHECK(rs.ride_mode == MODE_RIDE_MOUNTAIN);
	CHECK(req(&rs, RIDE_REQ_GEAR_UP, 0, boot_perms) == RIDE_RESULT_NOT_READY);
	CHECK(rs.gear == 1);
	CHECK(req(&rs, RIDE_REQ_GEAR_DOWN, 0, boot_perms) == RIDE_RESULT_NOT_READY);
	CHECK(rs.gear == 1);
	CHECK(req(&rs, RIDE_REQ_SET_MODE, MODE_ID_PAS, boot_perms) == RIDE_RESULT_NOT_READY);

	// Permission hooks denying Mountain and Normal leave ride_mode unchanged; denied Normal still closes the window.
	ride_state_init(&rs);
	ride_state_step(&rs, &p, &in, 1);
	ride_permissions_t deny_all = { .ready = false, .allow_mountain = false, .allow_normal = false };
	CHECK(req(&rs, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN, deny_all) == RIDE_RESULT_NOT_READY);
	CHECK(rs.ride_mode == MODE_RIDE_NORMAL && rs.mountain_window == MOUNTAIN_WINDOW_OPEN);
	CHECK(req(&rs, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_NORMAL, deny_all) == RIDE_RESULT_NOT_READY);
	CHECK(rs.ride_mode == MODE_RIDE_NORMAL && rs.mountain_window == MOUNTAIN_WINDOW_CLOSED);
}

static void test_offered_modes_glitch_drop_and_recovery(void) {
	params_t p;
	params_defaults(&p);
	ride_state_t rs;
	ride_state_init(&rs);
	ride_state_inputs_t in = pas_and_torque_inputs(0);
	ride_state_step(&rs, &p, &in, 1);
	CHECK(rs.modes_offered == (BIT_PAS | BIT_TORQUE));

	// One-tick glitch does not change the list.
	in.torque_nm.status = SIGNAL_INVALID;
	refresh_timestamps(&in, 1);
	ride_state_step(&rs, &p, &in, 1);
	CHECK(rs.modes_offered == (BIT_PAS | BIT_TORQUE));

	// Bad up to fault_time - 1 stays offered, drops at fault_time.
	for (uint32_t t = 2; t < p.sensor_fault_time_ms; t++) {
		refresh_timestamps(&in, t);
		ride_state_step(&rs, &p, &in, 1);
		CHECK(rs.modes_offered == (BIT_PAS | BIT_TORQUE));
	}
	refresh_timestamps(&in, p.sensor_fault_time_ms);
	ride_state_step(&rs, &p, &in, 1);
	CHECK(rs.modes_offered == BIT_PAS);

	// Rejoins as soon as it gives a good reading again.
	signal_update(&in.torque_nm, 0.0f, p.sensor_fault_time_ms + 1);
	refresh_timestamps(&in, p.sensor_fault_time_ms + 1);
	ride_state_step(&rs, &p, &in, 1);
	CHECK(rs.modes_offered == (BIT_PAS | BIT_TORQUE));

	// Active mode never switches when its sensor drops off after mode pick.
	CHECK(req(&rs, RIDE_REQ_SET_MODE, MODE_ID_TORQUE, all_allowed()) == RIDE_RESULT_APPLIED);
	in.torque_nm.status = SIGNAL_INVALID;
	for (uint32_t t = 1; t <= (uint32_t)p.sensor_fault_time_ms + 10U; t++) {
		refresh_timestamps(&in, (uint32_t)p.sensor_fault_time_ms + 1U + t);
		ride_state_step(&rs, &p, &in, 1);
	}
	CHECK(rs.modes_offered == BIT_PAS);
	CHECK(rs.mode == MODE_ID_TORQUE);
}

static void test_slow_torque_zero_still_picks_torque(void) {
	params_t p;
	params_defaults(&p);
	ride_state_t rs;
	ride_state_init(&rs);

	// PAS ready at t=0, stored_last_mode = TORQUE, torque zero settles at 500 ms (< 1000 ms).
	ride_state_inputs_t in = {
		.now_ms = 0, .has_stored_last_mode = true, .stored_last_mode = MODE_ID_TORQUE, .torque_needs_zero = true
	};
	signal_update(&in.pedalling, 0.0f, 0);
	signal_set_invalid(&in.torque_nm, 0);

	for (uint32_t t = 0; t < 500; t++) {
		refresh_timestamps(&in, t);
		CHECK(!ride_state_step(&rs, &p, &in, 1));
		CHECK(!rs.mode_picked);
	}

	in.torque_needs_zero = false;
	in.torque_zero_valid = true;
	in.torque_zero_boot_done = true;
	signal_update(&in.torque_nm, 0.0f, 500);
	refresh_timestamps(&in, 500);
	CHECK(!ride_state_step(&rs, &p, &in, 1));
	CHECK(rs.mode_picked && rs.mode == MODE_ID_TORQUE);
	CHECK(rs.modes_offered == (BIT_PAS | BIT_TORQUE));
	CHECK(rs.has_last_mode && rs.last_mode == MODE_ID_TORQUE);
}

static void test_dead_torque_falls_back_to_pas_without_overwriting_last_mode(void) {
	params_t p;
	params_defaults(&p);
	ride_state_t rs;
	ride_state_init(&rs);

	ride_state_inputs_t in = { .now_ms = 0, .has_stored_last_mode = true, .stored_last_mode = MODE_ID_TORQUE };
	signal_update(&in.pedalling, 0.0f, 0);
	signal_set_invalid(&in.torque_nm, 0);

	for (uint32_t t = 0; t < p.sensor_fault_time_ms; t++) {
		refresh_timestamps(&in, t);
		CHECK(!ride_state_step(&rs, &p, &in, 1));
		CHECK(!rs.mode_picked);
	}
	refresh_timestamps(&in, p.sensor_fault_time_ms);
	CHECK(!ride_state_step(&rs, &p, &in, 1)); // no FAULT_INPUT: PAS is offered
	CHECK(rs.mode_picked && rs.mode == MODE_ID_PAS);
	CHECK(rs.modes_offered == BIT_PAS);
	CHECK(rs.has_last_mode && rs.last_mode == MODE_ID_TORQUE); // fallback does not overwrite last_mode

	// Explicit set_mode updates last_mode.
	CHECK(req(&rs, RIDE_REQ_SET_MODE, MODE_ID_PAS, all_allowed()) == RIDE_RESULT_APPLIED);
	CHECK(rs.has_last_mode && rs.last_mode == MODE_ID_PAS);

	// Invalid stored_last_mode is ignored and picks first configured mode.
	ride_state_init(&rs);
	in = pas_and_torque_inputs(0);
	in.has_stored_last_mode = true;
	in.stored_last_mode = (mode_id_t)99;
	CHECK(!ride_state_step(&rs, &p, &in, 1));
	CHECK(rs.mode_picked && rs.mode == MODE_ID_PAS && !rs.has_last_mode);
}

static void test_input_fault_and_torque_needs_zero(void) {
	params_t p;
	params_defaults(&p);

	// 1. No sensors configured at all -> FAULT_INPUT on tick 0.
	ride_state_t rs;
	ride_state_init(&rs);
	ride_state_inputs_t none = { .now_ms = 0 };
	CHECK(ride_state_step(&rs, &p, &none, 1));
	CHECK(rs.mode_picked && rs.modes_offered == 0);
	none.now_ms = 1;
	CHECK(!ride_state_step(&rs, &p, &none, 1)); // only reported once

	// 2. Configured PAS dead from power-on -> waits fault_time, then FAULT_INPUT.
	ride_state_init(&rs);
	ride_state_inputs_t dead_pas = { .now_ms = 0 };
	signal_set_invalid(&dead_pas.pedalling, 0);
	for (uint32_t t = 0; t < p.sensor_fault_time_ms; t++) {
		dead_pas.now_ms = t;
		CHECK(!ride_state_step(&rs, &p, &dead_pas, 1));
		CHECK(!rs.mode_picked);
	}
	dead_pas.now_ms = p.sensor_fault_time_ms;
	CHECK(ride_state_step(&rs, &p, &dead_pas, 1));
	CHECK(rs.mode_picked && rs.modes_offered == 0);

	// 3. Working PAS + bad configured brake -> waits fault_time, then FAULT_INPUT.
	ride_state_init(&rs);
	ride_state_inputs_t bad_brake = { .now_ms = 0 };
	signal_update(&bad_brake.pedalling, 0.0f, 0);
	signal_set_invalid(&bad_brake.braking, 0);
	for (uint32_t t = 0; t < p.sensor_fault_time_ms; t++) {
		refresh_timestamps(&bad_brake, t);
		CHECK(!ride_state_step(&rs, &p, &bad_brake, 1));
		CHECK(!rs.mode_picked);
	}
	refresh_timestamps(&bad_brake, p.sensor_fault_time_ms);
	CHECK(ride_state_step(&rs, &p, &bad_brake, 1));
	CHECK(rs.mode_picked && rs.modes_offered == BIT_PAS);

	// 4. Held brake (SIGNAL_OK, value 1.0) at boot is not a fault.
	ride_state_init(&rs);
	ride_state_inputs_t held_brake = { .now_ms = 0 };
	signal_update(&held_brake.pedalling, 0.0f, 0);
	signal_update(&held_brake.braking, 1.0f, 0);
	CHECK(!ride_state_step(&rs, &p, &held_brake, 1));
	CHECK(rs.mode_picked && rs.mode == MODE_ID_PAS);

	// 5. Torque-only bike awaiting zero (needs_zero) -> no FAULT_INPUT, picks TORQUE, modes_offered stays 0.
	ride_state_init(&rs);
	ride_state_inputs_t needs_zero = { .now_ms = 0, .torque_needs_zero = true, .torque_zero_boot_done = true };
	signal_set_invalid(&needs_zero.torque_nm, 0);
	for (uint32_t t = 0; t < p.sensor_fault_time_ms; t++) {
		needs_zero.now_ms = t;
		CHECK(!ride_state_step(&rs, &p, &needs_zero, 1));
		CHECK(!rs.mode_picked);
	}
	needs_zero.now_ms = p.sensor_fault_time_ms;
	CHECK(!ride_state_step(&rs, &p, &needs_zero, 1));
	CHECK(rs.mode_picked && rs.mode == MODE_ID_TORQUE && rs.modes_offered == 0);

	// Once zero is measured later, TORQUE joins modes_offered.
	needs_zero.torque_needs_zero = false;
	needs_zero.torque_zero_valid = true;
	signal_update(&needs_zero.torque_nm, 0.0f, p.sensor_fault_time_ms + 1);
	needs_zero.now_ms = p.sensor_fault_time_ms + 1;
	CHECK(!ride_state_step(&rs, &p, &needs_zero, 1));
	CHECK(rs.modes_offered == BIT_TORQUE);

	// 6. One-tick glitch on needs_zero or brake on the deadline tick does not latch FAULT_INPUT.
	ride_state_init(&rs);
	ride_state_inputs_t glitch = { .now_ms = 0, .torque_needs_zero = true, .torque_zero_boot_done = true };
	signal_set_invalid(&glitch.torque_nm, 0);
	signal_update(&glitch.braking, 0.0f, 0);
	for (uint32_t t = 0; t < p.sensor_fault_time_ms; t++) {
		refresh_timestamps(&glitch, t);
		CHECK(!ride_state_step(&rs, &p, &glitch, 1));
	}
	glitch.torque_needs_zero = false;
	signal_set_invalid(&glitch.braking, p.sensor_fault_time_ms);
	glitch.now_ms = p.sensor_fault_time_ms;
	CHECK(!ride_state_step(&rs, &p, &glitch, 1));
	CHECK(rs.mode_picked && rs.mode == MODE_ID_TORQUE && rs.modes_offered == 0);

	// 7. Brake good on tick 0 then bad for the full fault_time still latches FAULT_INPUT.
	ride_state_init(&rs);
	ride_state_inputs_t dead_after_t0 = { .now_ms = 0, .torque_needs_zero = true, .torque_zero_boot_done = true };
	signal_set_invalid(&dead_after_t0.torque_nm, 0);
	signal_update(&dead_after_t0.braking, 0.0f, 0);
	CHECK(!ride_state_step(&rs, &p, &dead_after_t0, 1));
	signal_set_invalid(&dead_after_t0.braking, 1);
	for (uint32_t t = 1; t < p.sensor_fault_time_ms; t++) {
		dead_after_t0.now_ms = t;
		CHECK(!ride_state_step(&rs, &p, &dead_after_t0, 1));
	}
	dead_after_t0.now_ms = p.sensor_fault_time_ms;
	CHECK(ride_state_step(&rs, &p, &dead_after_t0, 1));
	CHECK(rs.mode_picked);
}

void run_ride_state_tests(void) {
	RUN_TEST(test_result_numbers_match_protocol);
	RUN_TEST(test_boot_state_and_regional_profiles);
	RUN_TEST(test_mountain_window_timing_and_wrap);
	RUN_TEST(test_mountain_window_opens_when_the_display_switches_on);
	RUN_TEST(test_mountain_window_closed_by_other_commands);
	RUN_TEST(test_gear_saturation_and_mode_requests);
	RUN_TEST(test_request_permissions);
	RUN_TEST(test_offered_modes_glitch_drop_and_recovery);
	RUN_TEST(test_slow_torque_zero_still_picks_torque);
	RUN_TEST(test_dead_torque_falls_back_to_pas_without_overwriting_last_mode);
	RUN_TEST(test_input_fault_and_torque_needs_zero);
}
