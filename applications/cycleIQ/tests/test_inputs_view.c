#include "test.h"

#include "core/inputs_view.h"

#include <string.h>

static core_inputs_t tick(uint32_t sample_tick) {
	core_inputs_t in;
	memset(&in, 0, sizeof(in));
	in.sample_tick = sample_tick;
	return in;
}

static void test_edges_accumulate_and_period_follows_the_last_tick(void) {
	inputs_view_t v;
	memset(&v, 0, sizeof(v));

	core_inputs_t in = tick(1000);
	in.pins[4].role = PARAMS_PIN_ROLE_PAS_A;
	in.pins[4].pulse = (sampler_pulse_out_t){ .edge_count = 2,
		.reverse_edge_count = 1,
		.last_edge_tick = 990,
		.last_period_ticks = 140,
		.direction = 1,
		.has_edge = true };
	inputs_view_fold(&v, &in);
	CHECK(v.pins[4].role == PARAMS_PIN_ROLE_PAS_A);
	CHECK(v.pins[4].edges == 2 && v.pins[4].reverse_edges == 1);
	CHECK(v.pins[4].period_ticks == 140 && v.pins[4].has_edge && v.pins[4].edge_age_ticks == 10);

	in = tick(1010);
	in.pins[4].role = PARAMS_PIN_ROLE_PAS_A;
	in.pins[4].pulse =
			(sampler_pulse_out_t){ .edge_count = 3, .last_edge_tick = 990, .last_period_ticks = 150, .has_edge = true };
	inputs_view_fold(&v, &in);
	CHECK(v.pins[4].edges == 5 && v.pins[4].reverse_edges == 1);
	CHECK(v.pins[4].period_ticks == 150 && v.pins[4].edge_age_ticks == 20);
}

static void test_edge_age_wraps_and_is_zero_without_an_edge(void) {
	inputs_view_t v;
	memset(&v, 0, sizeof(v));
	core_inputs_t in = tick(5);
	in.pins[0].pulse = (sampler_pulse_out_t){ .last_edge_tick = UINT32_MAX - 4, .has_edge = true };
	inputs_view_fold(&v, &in);
	CHECK(v.pins[0].edge_age_ticks == 10);

	in.pins[0].pulse.has_edge = false;
	inputs_view_fold(&v, &in);
	CHECK(!v.pins[0].has_edge && v.pins[0].edge_age_ticks == 0);
}

static void test_analog_average_is_kept_through_a_tick_without_samples(void) {
	inputs_view_t v;
	memset(&v, 0, sizeof(v));
	core_inputs_t in = tick(10);
	in.pins[5].role = PARAMS_PIN_ROLE_MOTOR_NTC_WHEEL;
	in.pins[5].analog = (sampler_analog_t){ .sum = 10 * 2000 + 5, .n = 10 };
	inputs_view_fold(&v, &in);
	CHECK(v.pins[5].analog_avg == 2000 && v.pins[5].analog_n == 10);

	// A magnet over the sensor: no guarded samples this tick.
	in.pins[5].analog = (sampler_analog_t){ 0 };
	inputs_view_fold(&v, &in);
	CHECK(v.pins[5].analog_avg == 2000 && v.pins[5].analog_n == 0);
}

static void test_rejected_roles_show_with_totals_kept(void) {
	inputs_view_t v;
	memset(&v, 0, sizeof(v));
	core_inputs_t in = tick(10);
	in.pins[4].role = PARAMS_PIN_ROLE_PAS_A;
	in.pins[4].pulse.edge_count = 7;
	in.pins[6].level = SAMPLER_LEVEL_UNKNOWN;
	inputs_view_fold(&v, &in);
	CHECK(v.pins[6].level == SAMPLER_LEVEL_UNKNOWN);

	// A runtime conflict: nothing sampled, the error and pin come through.
	in = tick(20);
	in.pin_roles = (pin_roles_result_t){ PIN_ROLES_ERR_UPSTREAM, 4 };
	inputs_view_fold(&v, &in);
	CHECK(v.roles.error == PIN_ROLES_ERR_UPSTREAM && v.roles.pin == 4);
	CHECK(v.pins[4].role == PARAMS_PIN_ROLE_NONE && v.pins[4].edges == 7);
}

static void test_null_arguments(void) {
	inputs_view_t v;
	memset(&v, 0, sizeof(v));
	core_inputs_t in = tick(1);
	in.pins[0].pulse.edge_count = 1;
	inputs_view_fold(NULL, &in);
	inputs_view_fold(&v, NULL);
	CHECK(v.pins[0].edges == 0);
}

void run_inputs_view_tests(void) {
	RUN_TEST(test_edges_accumulate_and_period_follows_the_last_tick);
	RUN_TEST(test_edge_age_wraps_and_is_zero_without_an_edge);
	RUN_TEST(test_analog_average_is_kept_through_a_tick_without_samples);
	RUN_TEST(test_rejected_roles_show_with_totals_kept);
	RUN_TEST(test_null_arguments);
}
