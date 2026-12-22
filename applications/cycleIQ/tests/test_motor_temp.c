#include "test.h"
#include "core/motor_temp.h"
#include "core/input_plan.h"
#include "core/inputs_view.h"

#define REF_V 3.3f

// n samples summing to sum ADC counts.
static analog_input_t counts(uint32_t sum, uint16_t n) {
	return (analog_input_t){ .status = SIGNAL_OK,
		.fresh = n > 0,
		.voltage_v = n > 0 ? (float)sum / (float)n / (float)INPUT_PLAN_ADC_MAX * REF_V : 0.0f,
		.ref_v = REF_V };
}

static void step(signal_f32_t *temp, const params_t *p, analog_input_t in, uint32_t now_ms) {
	motor_temp_step(temp, p, &in, now_ms);
}

static void test_ntc_reference(void) {
	// 12-bit counts from the inverse beta equation, ten samples per batch.
	static const struct {
		uint32_t sum;
		float c;
	} table[] = { { 30237, 0 }, { 20475, 25 }, { 3805, 100 }, { 1390, 150 } };
	params_t p;
	params_defaults(&p);
	for (unsigned i = 0; i < sizeof(table) / sizeof(table[0]); i++) {
		signal_f32_t temp = { 0 };
		p.ntc_pull = PARAMS_NTC_PULL_UP;
		step(&temp, &p, counts(table[i].sum, 10), 0);
		CHECK(temp.status == SIGNAL_OK);
		CHECK_NEAR(temp.value, table[i].c, 0.05f);
		p.ntc_pull = PARAMS_NTC_PULL_DOWN;
		signal_set_absent(&temp);
		step(&temp, &p, counts(40950 - table[i].sum, 10), 1);
		CHECK(temp.status == SIGNAL_OK);
		CHECK_NEAR(temp.value, table[i].c, 0.05f);
	}
}

static void test_ntc_step_response(void) {
	params_t p;
	params_defaults(&p);
	signal_f32_t temp = { 0 };
	analog_input_t hot = counts(3805, 10);
	step(&temp, &p, counts(4095, 2), 0);
	for (uint32_t ms = 1; ms <= p.ntc_filter_ms; ms++) {
		step(&temp, &p, hot, ms);
	}
	CHECK_NEAR(temp.value, 72.41f, 0.1f);
	p.ntc_filter_ms = 0;
	step(&temp, &p, hot, 501);
	CHECK_NEAR(temp.value, 100, 0.05f);
}

static void test_ntc_zero_hold(void) {
	params_t p;
	params_defaults(&p);
	p.ntc_hold_ms = 0;
	signal_f32_t temp = { 0 };
	step(&temp, &p, counts(4095, 2), 0);
	step(&temp, &p, counts(3805, 10), 1);
	CHECK_NEAR(temp.value, 25.15f, 0.01f);
	step(&temp, &p, counts(0, 0), 2);
	CHECK(temp.status == SIGNAL_STALE);
	step(&temp, &p, counts(3805, 10), 3);
	CHECK_NEAR(temp.value, 100, 0.05f);
}

static void check_invalid_ntc(const params_t *p, uint16_t adc) {
	signal_f32_t temp = { 0 };
	signal_update(&temp, 25, 0);
	step(&temp, p, counts(adc, 1), 1);
	CHECK(temp.status == SIGNAL_INVALID);
}

static void check_ntc_boundary(const params_t *p, uint16_t valid, uint16_t invalid, float expected_c) {
	signal_f32_t temp = { 0 };
	CHECK(params_validate(p, NULL));
	step(&temp, p, counts(valid, 1), 0);
	CHECK(temp.status == SIGNAL_OK);
	CHECK_NEAR(temp.value, expected_c, 0.05f);
	step(&temp, p, counts(invalid, 1), 1);
	CHECK(temp.status == SIGNAL_INVALID);
	CHECK(motor_temp_override_c(&temp, p, 1, 112) == 112);
}

static void test_ntc_hot_limits(void) {
	params_t p;
	params_defaults(&p);
	check_ntc_boundary(&p, 41, 40, 228.13f);
	p.ntc_pull = PARAMS_NTC_PULL_DOWN;
	check_ntc_boundary(&p, 4054, 4055, 228.13f);
	p.ntc_pull = PARAMS_NTC_PULL_UP;
	p.ntc_beta_k = 2000;
	check_ntc_boundary(&p, 49, 48, 598.55f);
}

static void test_ntc_bad_params(void) {
	params_t p;
	params_defaults(&p);
	check_invalid_ntc(NULL, 2048);
	p.ntc_beta_k = 0;
	check_invalid_ntc(&p, 2048);
	params_defaults(&p);
	p.ntc_r25_ohm = 0;
	check_invalid_ntc(&p, 2048);
	params_defaults(&p);
	p.ntc_divider_ohm = 0;
	check_invalid_ntc(&p, 2048);
	params_defaults(&p);
	p.ntc_pull = 2;
	check_invalid_ntc(&p, 2048);
	params_defaults(&p);
	p.ntc_r25_ohm = 200000;
	p.ntc_divider_ohm = 100;
	p.ntc_beta_k = 2000;
	CHECK(params_validate(&p, NULL));
	check_invalid_ntc(&p, 42);
}

static void test_ntc_missing_source(void) {
	params_t p;
	params_defaults(&p);
	core_inputs_t in = { .params = &p, .motor_cutoff_c = 112 };
	core_state_t state;
	core_init(&state);
	core_outputs_t out;
	signal_update(&state.motor_temp_c, 25, 0);
	CHECK(motor_temp_override_c(&state.motor_temp_c, &p, p.ntc_hold_ms + 1, 112) == 112);
	core_step(&state, &in, &out);
	CHECK(state.motor_temp_c.status == SIGNAL_ABSENT);
	CHECK(out.motor_temp_override_c == 112);
}

static void test_ntc_not_read(void) {
	params_t p;
	params_defaults(&p);
	core_inputs_t in = { .params = &p, .motor_cutoff_c = 112 };
	core_state_t state;
	core_init(&state);
	core_outputs_t out;
	in.sensors.motor_ntc = counts(4095, 2);
	core_step(&state, &in, &out);
	CHECK_NEAR(out.motor_temp_override_c, 25, 0.05f);
	in.sensors.motor_ntc.status = SIGNAL_INVALID;
	core_step(&state, &in, &out);
	CHECK(state.motor_temp_c.status == SIGNAL_INVALID);
	CHECK(out.motor_temp_override_c == 112);

	const float bad_ref[] = { 0.0f, -1.0f, NAN, INFINITY };
	for (unsigned i = 0; i < sizeof(bad_ref) / sizeof(bad_ref[0]); i++) {
		in.sensors.motor_ntc = counts(4095, 2);
		in.sensors.motor_ntc.ref_v = bad_ref[i];
		core_step(&state, &in, &out);
		CHECK(state.motor_temp_c.status == SIGNAL_INVALID);
		CHECK(out.motor_temp_override_c == 112);
	}
}

static void test_ntc_cold_limit(void) {
	params_t p;
	params_defaults(&p);
	core_inputs_t in = { .params = &p, .motor_cutoff_c = 112 };
	core_state_t state;
	core_init(&state);
	core_outputs_t out;
	analog_input_t *ntc = &in.sensors.motor_ntc;

	// Adjacent counts straddle -40 C with the boards' default divider.
	*ntc = counts(3928, 1);
	core_step(&state, &in, &out);
	CHECK(state.motor_temp_c.status == SIGNAL_OK);
	CHECK_NEAR(out.motor_temp_override_c, -39.96f, 0.01f);
	in.now_ms++;
	*ntc = counts(3929, 1);
	core_step(&state, &in, &out);
	CHECK(state.motor_temp_c.status == SIGNAL_INVALID);
	CHECK(out.motor_temp_override_c == 112);
	in.now_ms++;
	*ntc = counts(4095, 2);
	core_step(&state, &in, &out);
	CHECK_NEAR(out.motor_temp_override_c, 25, 0.05f);
}

static void test_ntc_override(void) {
	params_t p;
	params_defaults(&p);
	core_state_t state;
	core_init(&state);
	core_inputs_t in = { .params = &p, .motor_cutoff_c = 112, .now_ms = UINT32_MAX - 10 };
	core_outputs_t out;
	analog_input_t *ntc = &in.sensors.motor_ntc;
	*ntc = counts(0, 0);
	sampler_analog_t taken;
	core_step(&state, &in, &out);
	CHECK(state.motor_temp_c.status == SIGNAL_ABSENT);
	CHECK(out.motor_temp_override_c == 112);

	sampler_ntc_pulse_t ch;
	sampler_ntc_pulse_init(&ch);
	sampler_cfg_t cfg = { .threshold_adc = 200, .guard_ticks = 20, .debounce_samples = 3 };
	for (uint32_t tick = 0; tick < 10; tick++) {
		sampler_ntc_pulse_step(&ch, &cfg, 2048, tick);
	}
	sampler_analog_take(&ch.temp, &taken);
	*ntc = counts(taken.sum, taken.n);
	core_step(&state, &in, &out);
	CHECK_NEAR(out.motor_temp_override_c, 25, 0.05f);
	for (uint32_t tick = 10; tick < 20; tick++) {
		sampler_ntc_pulse_step(&ch, &cfg, 0, tick);
	}
	sampler_analog_take(&ch.temp, &taken);
	*ntc = counts(taken.sum, taken.n);
	in.now_ms += 30000;
	core_step(&state, &in, &out);
	CHECK_NEAR(out.motor_temp_override_c, 25, 0.05f);
	in.now_ms++;
	core_step(&state, &in, &out);
	CHECK(out.motor_temp_override_c == 112);
	inputs_view_t view = { 0 };
	inputs_view_fold_signals(&view, &state);
	CHECK(view.motor_temp_c.status == SIGNAL_STALE);
	CHECK_NEAR(view.motor_temp_c.value, 25, 0.05f);

	*ntc = counts(3805, 10);
	core_step(&state, &in, &out);
	CHECK_NEAR(out.motor_temp_override_c, 100, 0.05f);
	unsigned rails[] = { 0, 7, 4088, 4095 };
	for (unsigned i = 0; i < sizeof(rails) / sizeof(rails[0]); i++) {
		*ntc = counts(rails[i], 1);
		core_step(&state, &in, &out);
		CHECK(state.motor_temp_c.status == SIGNAL_INVALID);
		CHECK(out.motor_temp_override_c == 112);
		*ntc = counts(4095, 2);
		core_step(&state, &in, &out);
		CHECK_NEAR(out.motor_temp_override_c, 25, 0.05f);
	}
	ntc->status = SIGNAL_INVALID;
	core_step(&state, &in, &out);
	CHECK(state.motor_temp_c.status == SIGNAL_INVALID);
	CHECK(out.motor_temp_override_c == 112);
	const float bad_cutoffs[] = { NAN, 0, -1, 601 };
	for (unsigned i = 0; i < sizeof(bad_cutoffs) / sizeof(bad_cutoffs[0]); i++) {
		in.motor_cutoff_c = bad_cutoffs[i];
		core_step(&state, &in, &out);
		CHECK(out.motor_temp_override_c == 600);
	}
	in.motor_cutoff_c = 112;
	in.params = NULL;
	core_step(&state, &in, &out);
	CHECK(out.motor_temp_override_c == 112);
}

void run_motor_temp_tests(void) {
	RUN_TEST(test_ntc_reference);
	RUN_TEST(test_ntc_step_response);
	RUN_TEST(test_ntc_zero_hold);
	RUN_TEST(test_ntc_hot_limits);
	RUN_TEST(test_ntc_bad_params);
	RUN_TEST(test_ntc_missing_source);
	RUN_TEST(test_ntc_not_read);
	RUN_TEST(test_ntc_cold_limit);
	RUN_TEST(test_ntc_override);
}
