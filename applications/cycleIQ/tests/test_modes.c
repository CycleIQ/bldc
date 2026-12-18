#include "test.h"

#include "core/modes.h"
#include "core/params.h"
#include "cycleiq_protocol.h"

#include <math.h>
#include <string.h>

static const mode_params_t torque_p = { .torque_full_nm = 40.0f, .torque_deadband_nm = 2.0f, .torque_exponent = 1.0f };

static mode_inputs_t inputs(uint32_t now_ms, float pedalling, float torque_nm) {
	mode_inputs_t in;
	memset(&in, 0, sizeof(in));
	in.now_ms = now_ms;
	signal_update(&in.pedalling, pedalling, now_ms);
	signal_update(&in.torque_nm, torque_nm, now_ms);
	return in;
}

static void test_ids_match_protocol(void) {
	CHECK((int)MODE_ID_PAS == (int)CYCLEIQ_SUPPORT_MODE_PAS);
	CHECK((int)MODE_ID_TORQUE == (int)CYCLEIQ_SUPPORT_MODE_TORQUE);
	for (uint8_t id = 0; id < MODE_COUNT; id++) {
		CHECK(modes_registry[id].id == id);
		CHECK(modes_registry[id].name != 0);
		CHECK(modes_registry[id].fn != 0);
		CHECK(modes_registry[id].required_inputs_mask != 0);
	}
}

static void test_pas_f(void) {
	mode_inputs_t in = inputs(1000, 1.0f, 0.0f);
	CHECK_NEAR(modes_f(MODE_ID_PAS, &in, &torque_p), 1.0, 0.0);
	in = inputs(1000, 0.0f, 0.0f);
	CHECK_NEAR(modes_f(MODE_ID_PAS, &in, &torque_p), 0.0, 0.0);
}

static void test_torque_f_edges_linear(void) {
	const struct {
		float torque_nm;
		float f;
	} cases[] = {
		{ -10.0f, 0.0f }, // negative (back-pedalling, zero drift)
		{ 0.0f, 0.0f },
		{ 2.0f, 0.0f },   // at the deadband
		{ 12.0f, 0.25f }, // (12 - 2) / 40
		{ 22.0f, 0.5f },
		{ 42.0f, 1.0f },  // deadband + T_full
		{ 500.0f, 1.0f }, // clamped
	};
	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		mode_inputs_t in = inputs(1000, 0.0f, cases[i].torque_nm);
		CHECK_NEAR(modes_f(MODE_ID_TORQUE, &in, &torque_p), cases[i].f, 1e-6);
	}
}

static void test_torque_f_exponent_2(void) {
	mode_params_t p = torque_p;
	p.torque_exponent = 2.0f;
	mode_inputs_t in = inputs(1000, 0.0f, 22.0f);
	CHECK_NEAR(modes_f(MODE_ID_TORQUE, &in, &p), 0.25, 1e-6);
	in = inputs(1000, 0.0f, 12.0f);
	CHECK_NEAR(modes_f(MODE_ID_TORQUE, &in, &p), 0.0625, 1e-6);
	in = inputs(1000, 0.0f, 2.0f);
	CHECK_NEAR(modes_f(MODE_ID_TORQUE, &in, &p), 0.0, 0.0);
	in = inputs(1000, 0.0f, 42.0f);
	CHECK_NEAR(modes_f(MODE_ID_TORQUE, &in, &p), 1.0, 1e-6);
}

static void test_torque_f_needs_no_cadence(void) {
	mode_inputs_t in = inputs(1000, 0.0f, 22.0f);
	signal_set_absent(&in.pedalling);
	CHECK_NEAR(modes_f(MODE_ID_TORQUE, &in, &torque_p), 0.5, 1e-6);
}

static void test_missing_torque_gives_zero(void) {
	mode_inputs_t in = inputs(1000, 1.0f, 30.0f);
	in.now_ms = 1000 + MODES_INPUT_MAX_AGE_MS;
	CHECK(modes_f(MODE_ID_TORQUE, &in, &torque_p) > 0.0f); // the boundary is fresh
	in.now_ms = 1000 + MODES_INPUT_MAX_AGE_MS + 1;
	CHECK_NEAR(modes_f(MODE_ID_TORQUE, &in, &torque_p), 0.0, 0.0); // too old

	in = inputs(1000, 1.0f, 30.0f);
	signal_set_stale(&in.torque_nm);
	CHECK_NEAR(modes_f(MODE_ID_TORQUE, &in, &torque_p), 0.0, 0.0);

	in = inputs(1000, 1.0f, NAN); // signal_update makes it invalid
	CHECK_NEAR(modes_f(MODE_ID_TORQUE, &in, &torque_p), 0.0, 0.0);

	in = inputs(1000, 1.0f, 30.0f);
	signal_set_absent(&in.torque_nm);
	CHECK_NEAR(modes_f(MODE_ID_TORQUE, &in, &torque_p), 0.0, 0.0);
}

static void test_missing_cadence_gives_zero(void) {
	mode_inputs_t in = inputs(1000, 1.0f, 0.0f);
	signal_set_stale(&in.pedalling);
	CHECK_NEAR(modes_f(MODE_ID_PAS, &in, &torque_p), 0.0, 0.0);
	in = inputs(1000, 1.0f, 0.0f);
	in.now_ms = 1000 + MODES_INPUT_MAX_AGE_MS + 1;
	CHECK_NEAR(modes_f(MODE_ID_PAS, &in, &torque_p), 0.0, 0.0);
}

static void test_out_of_range_params_give_zero(void) {
	const mode_params_t bad[] = {
		{ .torque_full_nm = 0.0f, .torque_deadband_nm = 2.0f, .torque_exponent = 1.0f },
		{ .torque_full_nm = 4.9f, .torque_deadband_nm = 2.0f, .torque_exponent = 1.0f },
		{ .torque_full_nm = 1e-6f, .torque_deadband_nm = 2.0f, .torque_exponent = 1.0f },
		{ .torque_full_nm = -40.0f, .torque_deadband_nm = 2.0f, .torque_exponent = 1.0f },
		{ .torque_full_nm = 201.0f, .torque_deadband_nm = 2.0f, .torque_exponent = 1.0f },
		{ .torque_full_nm = NAN, .torque_deadband_nm = 2.0f, .torque_exponent = 1.0f },
		{ .torque_full_nm = 40.0f, .torque_deadband_nm = -100.0f, .torque_exponent = 1.0f },
		{ .torque_full_nm = 40.0f, .torque_deadband_nm = -INFINITY, .torque_exponent = 1.0f },
		{ .torque_full_nm = 40.0f, .torque_deadband_nm = NAN, .torque_exponent = 1.0f },
		{ .torque_full_nm = 40.0f, .torque_deadband_nm = 31.0f, .torque_exponent = 1.0f },
		{ .torque_full_nm = 40.0f, .torque_deadband_nm = 2.0f, .torque_exponent = NAN },
		{ .torque_full_nm = 40.0f, .torque_deadband_nm = 2.0f, .torque_exponent = 0.0f },
		{ .torque_full_nm = 40.0f, .torque_deadband_nm = 2.0f, .torque_exponent = 1e-6f },
		{ .torque_full_nm = 40.0f, .torque_deadband_nm = 2.0f, .torque_exponent = 3.1f },
	};
	const float torques_nm[] = { -10.0f, 0.0f, 30.0f, 500.0f };
	for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		for (unsigned j = 0; j < sizeof(torques_nm) / sizeof(torques_nm[0]); j++) {
			mode_inputs_t in = inputs(1000, 1.0f, torques_nm[j]);
			CHECK_NEAR(modes_f(MODE_ID_TORQUE, &in, &bad[i]), 0.0, 0.0);
		}
	}
}

static void test_range_bounds_are_accepted(void) {
	const mode_params_t edge[] = {
		{ .torque_full_nm = 5.0f, .torque_deadband_nm = 0.0f, .torque_exponent = 0.5f },
		{ .torque_full_nm = 200.0f, .torque_deadband_nm = 30.0f, .torque_exponent = 3.0f },
	};
	mode_inputs_t in = inputs(1000, 0.0f, 500.0f);
	for (unsigned i = 0; i < sizeof(edge) / sizeof(edge[0]); i++) {
		CHECK_NEAR(modes_f(MODE_ID_TORQUE, &in, &edge[i]), 1.0, 1e-6);
	}
}

static void test_unknown_id_and_null(void) {
	mode_inputs_t in = inputs(1000, 1.0f, 30.0f);
	CHECK_NEAR(modes_f(MODE_COUNT, &in, &torque_p), 0.0, 0.0);
	CHECK_NEAR(modes_f(MODE_ID_NONE, &in, &torque_p), 0.0, 0.0);
	CHECK_NEAR(modes_f(MODE_ID_PAS, 0, &torque_p), 0.0, 0.0);
	CHECK_NEAR(modes_f(MODE_ID_PAS, &in, 0), 0.0, 0.0);
	CHECK(modes_healthy_inputs(0) == 0);
	CHECK(!modes_available(MODE_COUNT, UINT32_MAX));
}

static void test_healthy_inputs(void) {
	mode_inputs_t in = inputs(1000, 0.0f, 0.0f); // not pedalling is still healthy
	CHECK(modes_healthy_inputs(&in) == (MODE_INPUT_CADENCE | MODE_INPUT_TORQUE));
	signal_set_absent(&in.torque_nm);
	CHECK(modes_healthy_inputs(&in) == MODE_INPUT_CADENCE);
	signal_set_invalid(&in.pedalling, 1000);
	CHECK(modes_healthy_inputs(&in) == 0);

	mode_inputs_t zero;
	memset(&zero, 0, sizeof(zero));
	CHECK(modes_healthy_inputs(&zero) == 0);
}

static void test_availability_and_fallback(void) {
	const struct {
		uint32_t healthy;
		bool pas;
		bool torque;
		uint8_t first;
	} cases[] = {
		{ 0, false, false, MODE_ID_NONE },
		{ MODE_INPUT_CADENCE, true, false, MODE_ID_PAS },
		{ MODE_INPUT_TORQUE, false, true, MODE_ID_TORQUE },
		{ MODE_INPUT_CADENCE | MODE_INPUT_TORQUE, true, true, MODE_ID_PAS },
		{ 1u << 31, false, false, MODE_ID_NONE }, // an unrelated input
	};
	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		CHECK(modes_available(MODE_ID_PAS, cases[i].healthy) == cases[i].pas);
		CHECK(modes_available(MODE_ID_TORQUE, cases[i].healthy) == cases[i].torque);
		CHECK(modes_first_available(cases[i].healthy) == cases[i].first);
	}
}

static void test_params_per_ride_mode(void) {
	params_t params;
	params_defaults(&params);
	CHECK(params_validate(&params, 0));
	params.torque_full_nm[MODE_RIDE_MOUNTAIN] = 60.0f;
	params.torque_deadband_nm[MODE_RIDE_MOUNTAIN] = 4.0f;
	params.torque_exponent[MODE_RIDE_MOUNTAIN] = 2.0f;

	mode_params_t p;
	modes_params(&params, MODE_RIDE_NORMAL, &p);
	CHECK_NEAR(p.torque_full_nm, 40.0, 0.0);
	CHECK_NEAR(p.torque_deadband_nm, 2.0, 0.0);
	CHECK_NEAR(p.torque_exponent, 1.0, 0.0);

	modes_params(&params, MODE_RIDE_MOUNTAIN, &p);
	CHECK_NEAR(p.torque_full_nm, 60.0, 0.0);
	CHECK_NEAR(p.torque_deadband_nm, 4.0, 0.0);
	CHECK_NEAR(p.torque_exponent, 2.0, 0.0);

	modes_params(&params, MODE_RIDE_COUNT, &p); // unknown ride mode: Normal
	CHECK_NEAR(p.torque_full_nm, 40.0, 0.0);
}

void run_modes_tests(void) {
	RUN_TEST(test_ids_match_protocol);
	RUN_TEST(test_pas_f);
	RUN_TEST(test_torque_f_edges_linear);
	RUN_TEST(test_torque_f_exponent_2);
	RUN_TEST(test_torque_f_needs_no_cadence);
	RUN_TEST(test_missing_torque_gives_zero);
	RUN_TEST(test_missing_cadence_gives_zero);
	RUN_TEST(test_out_of_range_params_give_zero);
	RUN_TEST(test_range_bounds_are_accepted);
	RUN_TEST(test_unknown_id_and_null);
	RUN_TEST(test_healthy_inputs);
	RUN_TEST(test_availability_and_fallback);
	RUN_TEST(test_params_per_ride_mode);
}
