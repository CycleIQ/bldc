#include "test.h"
#include "core/motor_temp.h"
#include "core/inputs_view.h"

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
		motor_temp_step(&temp, &p, (sampler_analog_t){ table[i].sum, 10 }, 0);
		CHECK(temp.status == SIGNAL_OK);
		CHECK_NEAR(temp.value, table[i].c, 0.05f);
		p.ntc_pull = PARAMS_NTC_PULL_DOWN;
		signal_set_absent(&temp);
		motor_temp_step(&temp, &p, (sampler_analog_t){ 40950 - table[i].sum, 10 }, 1);
		CHECK(temp.status == SIGNAL_OK);
		CHECK_NEAR(temp.value, table[i].c, 0.05f);
	}
}

static void test_ntc_step_response(void) {
	params_t p;
	params_defaults(&p);
	signal_f32_t temp = { 0 };
	sampler_analog_t hot = { 3805, 10 };
	motor_temp_step(&temp, &p, (sampler_analog_t){ 4095, 2 }, 0);
	for (uint32_t ms = 1; ms <= p.ntc_filter_ms; ms++) {
		motor_temp_step(&temp, &p, hot, ms);
	}
	CHECK_NEAR(temp.value, 72.41f, 0.1f);
	p.ntc_filter_ms = 0;
	motor_temp_step(&temp, &p, hot, 501);
	CHECK_NEAR(temp.value, 100, 0.05f);
}

static void test_ntc_zero_hold(void) {
	params_t p;
	params_defaults(&p);
	p.ntc_hold_ms = 0;
	signal_f32_t temp = { 0 };
	motor_temp_step(&temp, &p, (sampler_analog_t){ 4095, 2 }, 0);
	motor_temp_step(&temp, &p, (sampler_analog_t){ 3805, 10 }, 1);
	CHECK_NEAR(temp.value, 25.15f, 0.01f);
	motor_temp_step(&temp, &p, (sampler_analog_t){ 0 }, 2);
	CHECK(temp.status == SIGNAL_STALE);
	motor_temp_step(&temp, &p, (sampler_analog_t){ 3805, 10 }, 3);
	CHECK_NEAR(temp.value, 100, 0.05f);
}

static void check_invalid_ntc(const params_t *p, uint16_t adc) {
	signal_f32_t temp = { 0 };
	signal_update(&temp, 25, 0);
	motor_temp_step(&temp, p, (sampler_analog_t){ adc, 1 }, 1);
	CHECK(temp.status == SIGNAL_INVALID);
}

static void check_ntc_boundary(const params_t *p, uint16_t valid, uint16_t invalid, float expected_c) {
	signal_f32_t temp = { 0 };
	CHECK(params_validate(p, NULL));
	motor_temp_step(&temp, p, (sampler_analog_t){ valid, 1 }, 0);
	CHECK(temp.status == SIGNAL_OK);
	CHECK_NEAR(temp.value, expected_c, 0.05f);
	motor_temp_step(&temp, p, (sampler_analog_t){ invalid, 1 }, 1);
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
	CHECK(motor_temp_source(&p, PIN_ROLES_OK, NULL) == SIGNAL_INVALID);
	core_inputs_t in = { .params = &p, .motor_cutoff_c = 112 };
	core_state_t state;
	core_init(&state);
	core_outputs_t out;
	signal_update(&state.motor_temp_c, 25, 0);
	CHECK(motor_temp_override_c(&state.motor_temp_c, &p, p.ntc_hold_ms + 1, 112) == 112);
	p.pin_role[5] = PARAMS_PIN_ROLE_NONE;
	core_step(&state, &in, &out);
	CHECK(state.motor_temp_c.status == SIGNAL_ABSENT);
	CHECK(out.motor_temp_override_c == 112);
}

static void test_ntc_rejected_roles(void) {
	params_t p;
	params_defaults(&p);
	core_inputs_t in = { .params = &p, .motor_cutoff_c = 112 };
	core_state_t state;
	core_init(&state);
	core_outputs_t out;
	in.pins[5].role = p.pin_role[5];
	in.pins[5].analog = (sampler_analog_t){ 4095, 2 };
	in.pin_roles.error = PIN_ROLES_ERR_BAD_VALUE;
	core_step(&state, &in, &out);
	CHECK(state.motor_temp_c.status == SIGNAL_INVALID);
	CHECK(out.motor_temp_override_c == 112);
	in.pin_roles.error = PIN_ROLES_OK;
	p.pin_role[0] = in.pins[0].role = PARAMS_PIN_ROLE_MOTOR_NTC;
	core_step(&state, &in, &out);
	CHECK(state.motor_temp_c.status == SIGNAL_INVALID);
	CHECK(out.motor_temp_override_c == 112);
}

static void test_ntc_cold_limit(void) {
	params_t p;
	params_defaults(&p);
	core_inputs_t in = { .params = &p, .motor_cutoff_c = 112 };
	core_state_t state;
	core_init(&state);
	core_outputs_t out;
	core_pin_input_t *pin = &in.pins[5];
	pin->role = p.pin_role[5];

	// Adjacent counts straddle -40 C with the boards' default divider.
	pin->analog = (sampler_analog_t){ 3928, 1 };
	core_step(&state, &in, &out);
	CHECK(state.motor_temp_c.status == SIGNAL_OK);
	CHECK_NEAR(out.motor_temp_override_c, -39.96f, 0.01f);
	in.now_ms++;
	pin->analog = (sampler_analog_t){ 3929, 1 };
	core_step(&state, &in, &out);
	CHECK(state.motor_temp_c.status == SIGNAL_INVALID);
	CHECK(out.motor_temp_override_c == 112);
	in.now_ms++;
	pin->analog = (sampler_analog_t){ 4095, 2 };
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
	core_pin_input_t *pin = &in.pins[5];
	pin->role = PARAMS_PIN_ROLE_MOTOR_NTC_WHEEL;
	core_step(&state, &in, &out);
	CHECK(state.motor_temp_c.status == SIGNAL_ABSENT);
	CHECK(out.motor_temp_override_c == 112);

	sampler_ntc_pulse_t ch;
	sampler_ntc_pulse_init(&ch);
	sampler_cfg_t cfg = { .threshold_adc = 200, .guard_ticks = 20, .debounce_samples = 3 };
	for (uint32_t tick = 0; tick < 10; tick++) {
		sampler_ntc_pulse_step(&ch, &cfg, 2048, tick);
	}
	sampler_analog_take(&ch.temp, &pin->analog);
	core_step(&state, &in, &out);
	CHECK_NEAR(out.motor_temp_override_c, 25, 0.05f);
	for (uint32_t tick = 10; tick < 20; tick++) {
		sampler_ntc_pulse_step(&ch, &cfg, 0, tick);
	}
	sampler_analog_take(&ch.temp, &pin->analog);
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

	pin->analog = (sampler_analog_t){ 3805, 10 };
	core_step(&state, &in, &out);
	CHECK_NEAR(out.motor_temp_override_c, 100, 0.05f);
	p.pin_role[5] = pin->role = PARAMS_PIN_ROLE_MOTOR_NTC;
	unsigned rails[] = { 0, 7, 4088, 4095 };
	for (unsigned i = 0; i < sizeof(rails) / sizeof(rails[0]); i++) {
		pin->analog = (sampler_analog_t){ rails[i], 1 };
		core_step(&state, &in, &out);
		CHECK(state.motor_temp_c.status == SIGNAL_INVALID);
		CHECK(out.motor_temp_override_c == 112);
		pin->analog = (sampler_analog_t){ 4095, 2 };
		core_step(&state, &in, &out);
		CHECK_NEAR(out.motor_temp_override_c, 25, 0.05f);
	}
	pin->role = PARAMS_PIN_ROLE_NONE;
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
	RUN_TEST(test_ntc_rejected_roles);
	RUN_TEST(test_ntc_cold_limit);
	RUN_TEST(test_ntc_override);
}
