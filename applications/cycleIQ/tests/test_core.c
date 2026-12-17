#include "test.h"

#include "core/core.h"
#include "scenario.h"

#include <float.h>
#include <stdint.h>

#define TEST_MAX_A 60.0f

static void test_output_check_zeroes_non_finite_negative_and_over_max(void) {
	const float bad[] = { NAN, INFINITY, -INFINITY, -3.0f, -FLT_MIN, -FLT_MAX, 60.001f, 1e30f, FLT_MAX };
	core_state_t state;
	core_init(&state);
	for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		core_outputs_t out = { .phase_current_a = bad[i], .output_fault = false };
		CHECK(core_check_output(&state, &out, TEST_MAX_A));
		CHECK(out.output_fault);
		CHECK(isfinite(out.phase_current_a));
		CHECK_NEAR(out.phase_current_a, 0.0, 0.0);
		CHECK(state.output_fault_ticks == i + 1);
	}
}

static void test_output_check_keeps_zero_up_to_max(void) {
	const float good[] = { 0.0f, -0.0f, 12.5f, TEST_MAX_A, FLT_MIN };
	core_state_t state;
	core_init(&state);
	for (unsigned i = 0; i < sizeof(good) / sizeof(good[0]); i++) {
		core_outputs_t out = { .phase_current_a = good[i], .output_fault = true };
		CHECK(!core_check_output(&state, &out, TEST_MAX_A));
		CHECK(!out.output_fault); // per tick, not latched
		CHECK(out.phase_current_a == good[i]);
	}
	CHECK(state.output_fault_ticks == 0);
}

static void test_output_fault_count_saturates(void) {
	core_state_t state;
	core_init(&state);
	state.output_fault_ticks = UINT32_MAX;
	core_outputs_t out = { .phase_current_a = NAN, .output_fault = false };
	CHECK(core_check_output(&state, &out, TEST_MAX_A));
	CHECK(state.output_fault_ticks == UINT32_MAX);
}

// A missing or broken limit makes every positive command a fault; 0 A passes.
static void test_output_check_bad_limit(void) {
	const float limits[] = { NAN, INFINITY, -INFINITY, 0.0f, -5.0f };
	for (unsigned i = 0; i < sizeof(limits) / sizeof(limits[0]); i++) {
		core_state_t state;
		core_init(&state);
		core_outputs_t out = { .phase_current_a = 1.0f, .output_fault = false };
		CHECK(core_check_output(&state, &out, limits[i]));
		CHECK_NEAR(out.phase_current_a, 0.0, 0.0);
		core_outputs_t zero = { .phase_current_a = 0.0f, .output_fault = true };
		CHECK(!core_check_output(&state, &zero, limits[i]));
	}
}

static void test_step_overwrites_outputs(void) {
	core_state_t state;
	core_init(&state);
	core_inputs_t in = { .now_ms = 0 };
	core_outputs_t out = { .phase_current_a = NAN, .output_fault = true };
	core_step(&state, &in, &out);
	CHECK_NEAR(out.phase_current_a, 0.0, 0.0);
	CHECK(!out.output_fault);
	CHECK(state.output_fault_ticks == 0);
}

static void test_null_arguments(void) {
	core_state_t state;
	core_init(&state);
	core_inputs_t in = { .now_ms = 0 };
	core_outputs_t out = { .phase_current_a = 7.0f, .output_fault = false };
	core_init(NULL);
	core_step(NULL, &in, &out);
	core_step(&state, NULL, &out);
	core_step(&state, &in, NULL);
	CHECK_NEAR(out.phase_current_a, 7.0, 0.0);                 // untouched
	CHECK(core_check_output(NULL, &out, TEST_MAX_A) == false); // works without state
}

// Scenario: two seconds across the millisecond wrap with no assist module.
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
	scenario_init(&sc, UINT32_MAX - 999);
	scenario_run(&sc, 2000, idle_set_inputs, idle_check_outputs, &ctx);
	CHECK(ctx.bad_ticks == 0);
	CHECK(sc.ticks == 2000);
	CHECK(sc.inputs.now_ms == 999); // the last tick, after the wrap
	CHECK(sc.state.output_fault_ticks == 0);
}

static core_inputs_t armed_inputs(void) {
	core_inputs_t in = { .timeout_ms = CORE_TIMEOUT_MAX_MS, .timeout_brake_current_a = 0.0f };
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

	in = armed_inputs();
	in.app_output_disabled = true;
	CHECK(!core_drive_allowed(&in));
	CHECK(!core_drive_allowed(NULL));
}

void run_core_tests(void) {
	RUN_TEST(test_output_check_zeroes_non_finite_negative_and_over_max);
	RUN_TEST(test_output_check_keeps_zero_up_to_max);
	RUN_TEST(test_output_check_bad_limit);
	RUN_TEST(test_drive_gate);
	RUN_TEST(test_output_fault_count_saturates);
	RUN_TEST(test_step_overwrites_outputs);
	RUN_TEST(test_null_arguments);
	RUN_TEST(test_scenario_idle_across_wrap);
}
