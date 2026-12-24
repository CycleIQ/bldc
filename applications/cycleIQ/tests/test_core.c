#include "test.h"

#include "core/core.h"
#include "scenario.h"

#include <float.h>
#include <stdint.h>
#include <string.h>

#define TEST_MAX_A 60.0f

static void test_output_check_zeroes_non_finite_negative_and_over_max(void) {
	const float bad[] = { NAN, INFINITY, -INFINITY, -3.0f, -FLT_MIN, -FLT_MAX, 60.001f, 1e30f, FLT_MAX };
	core_state_t state;
	core_init(&state);
	for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		core_outputs_t out = { .assist.command_a = bad[i], .output_fault = false };
		CHECK(core_check_output(&state, &out, TEST_MAX_A));
		CHECK(out.output_fault);
		CHECK(isfinite(out.assist.command_a));
		CHECK_NEAR(out.assist.command_a, 0.0, 0.0);
		CHECK(state.output_fault_ticks == i + 1);
	}
}

static void test_output_check_keeps_zero_up_to_max(void) {
	const float good[] = { 0.0f, -0.0f, 12.5f, TEST_MAX_A, FLT_MIN };
	core_state_t state;
	core_init(&state);
	for (unsigned i = 0; i < sizeof(good) / sizeof(good[0]); i++) {
		core_outputs_t out = { .assist.command_a = good[i], .output_fault = true };
		CHECK(!core_check_output(&state, &out, TEST_MAX_A));
		CHECK(!out.output_fault); // per tick, not latched
		CHECK(out.assist.command_a == good[i]);
	}
	CHECK(state.output_fault_ticks == 0);
}

static void test_output_fault_count_saturates(void) {
	core_state_t state;
	core_init(&state);
	state.output_fault_ticks = UINT32_MAX;
	core_outputs_t out = { .assist.command_a = NAN, .output_fault = false };
	CHECK(core_check_output(&state, &out, TEST_MAX_A));
	CHECK(state.output_fault_ticks == UINT32_MAX);
}

// A missing or broken limit makes every positive command a fault; 0 A passes.
static void test_output_check_bad_limit(void) {
	const float limits[] = { NAN, INFINITY, -INFINITY, 0.0f, -5.0f };
	for (unsigned i = 0; i < sizeof(limits) / sizeof(limits[0]); i++) {
		core_state_t state;
		core_init(&state);
		core_outputs_t out = { .assist.command_a = 1.0f, .output_fault = false };
		CHECK(core_check_output(&state, &out, limits[i]));
		CHECK_NEAR(out.assist.command_a, 0.0, 0.0);
		core_outputs_t zero = { .assist.command_a = 0.0f, .output_fault = true };
		CHECK(!core_check_output(&state, &zero, limits[i]));
	}
}

static void test_step_overwrites_outputs(void) {
	params_t p;
	params_defaults(&p);
	core_state_t state;
	core_init(&state);
	core_inputs_t in = { .params = &p, .now_ms = 0 };
	core_outputs_t out = { .phase_current_a = NAN, .assist.command_a = NAN, .output_fault = true };
	core_step(&state, &in, &out);
	CHECK(out.phase_current_a == 0.0f && out.assist.command_a == 0.0f);
	CHECK(!out.output_fault);
	CHECK(state.output_fault_ticks == 0);
}

// Scenario: two seconds across the millisecond wrap with no sensor.
// Every tick must see now_ms advance by exactly 1 and command 0 A, no fault.
typedef struct {
	uint32_t expected_now_ms;
	uint32_t bad_ticks;
} idle_ctx_t;

static void idle_set_inputs(scenario_t *sc, uint32_t elapsed_ms, void *ctx) {
	(void)elapsed_ms;
	idle_ctx_t *c = ctx;
	if (sc->inputs.now_ms != c->expected_now_ms) {
		c->bad_ticks++;
	}
	c->expected_now_ms++;
}

static void idle_check_outputs(scenario_t *sc, uint32_t elapsed_ms, void *ctx) {
	(void)elapsed_ms;
	idle_ctx_t *c = ctx;
	if (sc->outputs.phase_current_a != 0.0f || sc->outputs.output_fault) {
		c->bad_ticks++;
	}
}

static void test_scenario_idle_across_wrap(void) {
	scenario_t sc;
	idle_ctx_t ctx = { .expected_now_ms = UINT32_MAX - 999, .bad_ticks = 0 };
	params_t p;
	params_defaults(&p);
	scenario_init(&sc, UINT32_MAX - 999);
	sc.inputs.params = &p;
	scenario_run(&sc, 2000, idle_set_inputs, idle_check_outputs, &ctx);
	CHECK(ctx.bad_ticks == 0);
	CHECK(sc.ticks == 2000);
	CHECK(sc.inputs.now_ms == 999); // the last tick, after the wrap
	CHECK(sc.state.output_fault_ticks == 0);
}

static core_inputs_t armed_inputs(void) {
	core_inputs_t in = { .invalid_param = PARAMS_COUNT, .timeout_ms = CORE_TIMEOUT_MAX_MS, .overmod_factor = 1.0f };
	return in;
}

static void test_drive_gate(void) {
	core_inputs_t in = armed_inputs();
	CHECK(core_drive_allowed(&in));
	in.timeout_ms = 1;
	CHECK(core_drive_allowed(&in));

	in = armed_inputs();
	in.timeout_ms = CORE_TIMEOUT_MAX_MS + 1;
	CHECK(!core_drive_allowed(&in));
	in.timeout_ms = 0; // VESC's timeout off
	CHECK(!core_drive_allowed(&in));
	in.timeout_ms = 60000; // what detection sets
	CHECK(!core_drive_allowed(&in));

	const float brakes[] = { 0.5f, -0.5f, NAN };
	for (unsigned i = 0; i < sizeof(brakes) / sizeof(brakes[0]); i++) {
		in = armed_inputs();
		in.timeout_brake_current_a = brakes[i];
		CHECK(!core_drive_allowed(&in));
	}

	const float factors[] = { 1.0f, 1.5f, 0.99f, 1.51f, 0.0f, NAN, INFINITY };
	for (unsigned i = 0; i < sizeof(factors) / sizeof(factors[0]); i++) {
		in = armed_inputs();
		in.overmod_factor = factors[i];
		CHECK(core_drive_allowed(&in) == (i < 2));
	}

	in = armed_inputs();
	in.app_output_disabled = true;
	CHECK(!core_drive_allowed(&in));

	in = armed_inputs();
	in.invalid_param = 0; // zeroed inputs: no BOOT has validated the parameters
	CHECK(!core_drive_allowed(&in));
}

// The bike's own parameters as app_custom_start() builds them.
static params_t own_params(void) {
	params_t own;
	params_defaults(&own);
	own.hub_effective_pole_pairs = 59.0f;
	return own;
}

static bool drives_after_boot(params_t *active, const params_t *own, params_id_t *invalid) {
	core_inputs_t in = armed_inputs();
	in.params = active;
	in.invalid_param = *invalid = core_load_params(active, own);
	return core_drive_allowed(&in);
}

static void test_boot_loads_valid_params(void) {
	params_t own = own_params();
	params_t active;
	memset(&active, 0xFF, sizeof(active));
	params_id_t invalid;
	CHECK(drives_after_boot(&active, &own, &invalid));
	CHECK(invalid == PARAMS_COUNT);
	CHECK(active.hub_effective_pole_pairs == 59.0f);
}

static void check_boot_blocks(params_t own, params_id_t expected) {
	params_t active;
	memset(&active, 0xFF, sizeof(active));
	params_id_t invalid;
	// The second BOOT is an OFF/ON with nothing fixed.
	for (int boot = 0; boot < 2; boot++) {
		CHECK(!drives_after_boot(&active, &own, &invalid));
		CHECK(invalid == expected);
		CHECK(params_validate(&active, NULL));
		CHECK(active.hub_effective_pole_pairs == 36.0f); // the default, not the bike's
	}
	own = own_params();
	CHECK(drives_after_boot(&active, &own, &invalid));
	CHECK(active.hub_effective_pole_pairs == 59.0f);
}

static void test_boot_blocks_drive_on_invalid_params(void) {
	params_t own = own_params();
	own.pas_magnets = 0;
	check_boot_blocks(own, PARAMS_ID_PAS_MAGNETS);
	const float bad_pole_pairs[] = { 0.0f, -1.0f, NAN, INFINITY };
	for (unsigned i = 0; i < sizeof(bad_pole_pairs) / sizeof(bad_pole_pairs[0]); i++) {
		own = own_params();
		own.hub_effective_pole_pairs = bad_pole_pairs[i];
		check_boot_blocks(own, PARAMS_ID_HUB_EFFECTIVE_POLE_PAIRS);
	}
}

// Both voltages are in range, but the brake couldn't release above the rail band.
static void test_boot_rejects_an_unreachable_brake_release(void) {
	params_t own = own_params();
	own.brake_analog_threshold_v = 0.6f;
	own.brake_analog_hysteresis_v = 0.55f;
	CHECK(params_validate(&own, NULL));
	check_boot_blocks(own, PARAMS_ID_BRAKE_ANALOG_HYSTERESIS_V);
	own.brake_analog_hysteresis_v = 0.49f;
	params_t active;
	CHECK(core_load_params(&active, &own) == PARAMS_COUNT);
}

static void test_boot_rejects_bad_limiter_spans(void) {
	params_t own, active;

	// Motor thermal: end - start must be >= 1 C.
	const float bad_motor[][2] = { { 90.0f, 85.0f }, { 85.0f, 85.0f }, { 85.0f, 85.9f } };
	for (unsigned i = 0; i < sizeof(bad_motor) / sizeof(bad_motor[0]); i++) {
		own = own_params();
		own.motor_temp_limit_start_c = bad_motor[i][0];
		own.motor_temp_limit_end_c = bad_motor[i][1];
		CHECK(params_validate(&own, NULL));
		check_boot_blocks(own, PARAMS_ID_MOTOR_TEMP_LIMIT_END_C);
	}
	own = own_params();
	own.motor_temp_limit_start_c = 85.0f;
	own.motor_temp_limit_end_c = 86.0f;
	CHECK(core_load_params(&active, &own) == PARAMS_COUNT);

	// FET thermal: end - start must be >= 1 C.
	const float bad_fet[][2] = { { 90.0f, 80.0f }, { 80.0f, 80.0f }, { 80.0f, 80.9f } };
	for (unsigned i = 0; i < sizeof(bad_fet) / sizeof(bad_fet[0]); i++) {
		own = own_params();
		own.fet_temp_limit_start_c = bad_fet[i][0];
		own.fet_temp_limit_end_c = bad_fet[i][1];
		CHECK(params_validate(&own, NULL));
		check_boot_blocks(own, PARAMS_ID_FET_TEMP_LIMIT_END_C);
	}
	own = own_params();
	own.fet_temp_limit_start_c = 80.0f;
	own.fet_temp_limit_end_c = 81.0f;
	CHECK(core_load_params(&active, &own) == PARAMS_COUNT);

	// Low voltage: start - end must be >= 0.05 V.
	const float bad_volt[][2] = { { 3.0f, 3.4f }, { 3.2f, 3.2f }, { 3.04f, 3.0f }, { 3.049f, 3.0f } };
	for (unsigned i = 0; i < sizeof(bad_volt) / sizeof(bad_volt[0]); i++) {
		own = own_params();
		own.cell_voltage_limit_start_v = bad_volt[i][0];
		own.cell_voltage_limit_end_v = bad_volt[i][1];
		CHECK(params_validate(&own, NULL));
		check_boot_blocks(own, PARAMS_ID_CELL_VOLTAGE_LIMIT_END_V);
	}
	const float ok_volt[][2] = { { 3.05f, 3.00f }, { 3.10f, 3.05f }, { 3.40f, 3.35f } };
	for (unsigned i = 0; i < sizeof(ok_volt) / sizeof(ok_volt[0]); i++) {
		own = own_params();
		own.cell_voltage_limit_start_v = ok_volt[i][0];
		own.cell_voltage_limit_end_v = ok_volt[i][1];
		CHECK(core_load_params(&active, &own) == PARAMS_COUNT);
	}
}

void run_core_tests(void) {
	RUN_TEST(test_output_check_zeroes_non_finite_negative_and_over_max);
	RUN_TEST(test_output_check_keeps_zero_up_to_max);
	RUN_TEST(test_output_check_bad_limit);
	RUN_TEST(test_drive_gate);
	RUN_TEST(test_boot_loads_valid_params);
	RUN_TEST(test_boot_blocks_drive_on_invalid_params);
	RUN_TEST(test_boot_rejects_an_unreachable_brake_release);
	RUN_TEST(test_boot_rejects_bad_limiter_spans);
	RUN_TEST(test_output_fault_count_saturates);
	RUN_TEST(test_step_overwrites_outputs);
	RUN_TEST(test_scenario_idle_across_wrap);
}
