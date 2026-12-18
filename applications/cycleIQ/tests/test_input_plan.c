#include "test.h"

#include "core/input_plan.h"
#include "cycleiq_pins_cycleiq_mini.h"

#include <math.h>
#include <string.h>

enum { PA5, PA6, PB6, PB10, PB11, PC4 };

static const pin_board_t *mini = &cycleiq_pins_cycleiq_mini;

static params_t no_roles(void) {
	params_t p;
	params_defaults(&p);
	memset(p.pin_role, PARAMS_PIN_ROLE_NONE, sizeof(p.pin_role));
	return p;
}

static bool build(const params_t *p, uint32_t upstream, input_ch_t ch[PIN_ROLES_MAX_PINS], pin_roles_result_t *r) {
	return input_plan_build(mini, p, upstream, 3.3f, ch, r);
}

static void test_defaults_plan_torque_pas_and_ntc_wheel(void) {
	params_t p;
	params_defaults(&p);
	input_ch_t ch[PIN_ROLES_MAX_PINS];
	pin_roles_result_t r;
	CHECK(build(&p, 0, ch, &r));
	CHECK(r.error == PIN_ROLES_OK);

	CHECK(ch[PA5].kind == INPUT_CH_ANALOG && !ch[PA5].digital && ch[PA5].role == PARAMS_PIN_ROLE_TORQUE_ANALOG);
	CHECK(ch[PB11].kind == INPUT_CH_PULSE && ch[PB11].digital && ch[PB11].pull == PARAMS_PIN_PULL_UP);
	CHECK(ch[PC4].kind == INPUT_CH_NTC_PULSE && !ch[PC4].digital);
	for (size_t i = 0; i < PIN_ROLES_MAX_PINS; i++) {
		if (i != PA5 && i != PB11 && i != PC4) {
			CHECK(ch[i].kind == INPUT_CH_NONE && ch[i].role == PARAMS_PIN_ROLE_NONE);
		}
	}
}

static void test_parameters_become_sample_and_adc_counts(void) {
	params_t p;
	params_defaults(&p);
	input_ch_t ch[PIN_ROLES_MAX_PINS];
	CHECK(build(&p, 0, ch, NULL));
	// 300 us, 0.165 V of 3.3 V, 2 ms
	CHECK(ch[PC4].cfg.debounce_samples == 3);
	CHECK(ch[PC4].cfg.threshold_adc == 205);
	CHECK(ch[PC4].cfg.guard_ticks == 20);

	p.input_debounce_us = 150; // rounds up: never shorter than asked
	p.pulse_threshold_v = 3.0f;
	p.ntc_pulse_guard_ms = 0;
	CHECK(build(&p, 0, ch, NULL));
	CHECK(ch[PC4].cfg.debounce_samples == 2);
	CHECK(ch[PC4].cfg.threshold_adc == 3723);
	CHECK(ch[PC4].cfg.guard_ticks == 0);

	p.input_debounce_us = 25000;
	CHECK(build(&p, 0, ch, NULL));
	CHECK(ch[PC4].cfg.debounce_samples == 250);
}

static void test_bad_adc_reference_never_makes_an_analog_pulse_active(void) {
	params_t p;
	params_defaults(&p);
	input_ch_t ch[PIN_ROLES_MAX_PINS];
	CHECK(input_plan_build(mini, &p, 0, 0.0f, ch, NULL));
	CHECK(ch[PC4].cfg.threshold_adc == 0);
	CHECK(input_plan_build(mini, &p, 0, NAN, ch, NULL));
	CHECK(ch[PC4].cfg.threshold_adc == 0);
	CHECK(input_plan_build(mini, &p, 0, 0.01f, ch, NULL));
	CHECK(ch[PC4].cfg.threshold_adc == INPUT_PLAN_ADC_MAX);
}

static void test_pull_sets_the_pulse_polarity(void) {
	params_t p = no_roles();
	p.pin_role[PB6] = PARAMS_PIN_ROLE_WHEEL;
	p.pin_pull[PB6] = PARAMS_PIN_PULL_UP;
	input_ch_t ch[PIN_ROLES_MAX_PINS];
	CHECK(build(&p, 0, ch, NULL));
	CHECK(!ch[PB6].cfg.active_high);

	p.pin_pull[PB6] = PARAMS_PIN_PULL_DOWN;
	CHECK(build(&p, 0, ch, NULL));
	CHECK(ch[PB6].cfg.active_high);

	// The brake hands over the pin level; its polarity is the brake module's.
	p.pin_role[PB6] = PARAMS_PIN_ROLE_BRAKE_DIGITAL;
	p.pin_pull[PB6] = PARAMS_PIN_PULL_UP;
	CHECK(build(&p, 0, ch, NULL));
	CHECK(ch[PB6].kind == INPUT_CH_LEVEL && ch[PB6].digital && ch[PB6].cfg.active_high);
}

static void test_pulse_on_an_adc_only_pin_uses_the_threshold(void) {
	params_t p = no_roles();
	p.pin_role[PC4] = PARAMS_PIN_ROLE_WHEEL;
	input_ch_t ch[PIN_ROLES_MAX_PINS];
	CHECK(build(&p, 0, ch, NULL));
	CHECK(ch[PC4].kind == INPUT_CH_PULSE && !ch[PC4].digital);
}

static void test_2_wire_pas_is_one_quadrature_channel(void) {
	params_t p;
	params_defaults(&p);
	p.pin_role[PB10] = PARAMS_PIN_ROLE_PAS_B;
	input_ch_t ch[PIN_ROLES_MAX_PINS];
	CHECK(build(&p, 0, ch, NULL));
	CHECK(ch[PB11].kind == INPUT_CH_QUAD && ch[PB11].pin_b == PB10 && ch[PB11].digital);
	CHECK(ch[PB10].kind == INPUT_CH_QUAD_B && ch[PB10].digital);

	// pas_b before pas_a in table order, on an ADC-only line.
	p = no_roles();
	p.pin_role[PB6] = PARAMS_PIN_ROLE_PAS_B;
	p.pin_role[PC4] = PARAMS_PIN_ROLE_PAS_A;
	CHECK(build(&p, 0, ch, NULL));
	CHECK(ch[PC4].kind == INPUT_CH_QUAD && ch[PC4].pin_b == PB6 && !ch[PC4].digital);
	CHECK(ch[PB6].kind == INPUT_CH_QUAD_B && ch[PB6].digital);
}

static void test_rejected_roles_plan_nothing(void) {
	params_t p;
	params_defaults(&p);
	input_ch_t ch[PIN_ROLES_MAX_PINS];
	memset(ch, 0xAB, sizeof(ch));
	pin_roles_result_t r;
	CHECK(!build(&p, PIN_UPSTREAM_I2C2, ch, &r));
	CHECK(r.error == PIN_ROLES_ERR_UPSTREAM && r.pin == PB11);
	for (size_t i = 0; i < PIN_ROLES_MAX_PINS; i++) {
		CHECK(ch[i].kind == INPUT_CH_NONE && ch[i].role == PARAMS_PIN_ROLE_NONE);
	}

	// A role the board can't read
	p = no_roles();
	p.pin_role[PB10] = PARAMS_PIN_ROLE_TORQUE_ANALOG;
	CHECK(!build(&p, 0, ch, &r));
	CHECK(r.error == PIN_ROLES_ERR_CAPABILITY && r.pin == PB10);
	CHECK(ch[PB10].kind == INPUT_CH_NONE);
}

static void test_adc_read_without_an_adc_index_is_a_bad_table(void) {
	static const pin_desc_t pins[] = {
		{ "PB1", 'B', 1, -1, PIN_CAP_DIGITAL | PIN_CAP_PULSE_DIGITAL, 0, false },
		{ "PB2", 'B', 2, -1, PIN_CAP_ANALOG | PIN_CAP_PULSE_ANALOG, 0, false },
	};
	const pin_board_t board = { "broken", pins, 2 };
	params_t p = no_roles();
	p.pin_role[0] = PARAMS_PIN_ROLE_WHEEL;
	input_ch_t ch[PIN_ROLES_MAX_PINS];
	pin_roles_result_t r;
	CHECK(input_plan_build(&board, &p, 0, 3.3f, ch, &r));
	CHECK(ch[0].kind == INPUT_CH_PULSE && ch[0].digital);

	p.pin_role[1] = PARAMS_PIN_ROLE_TORQUE_ANALOG;
	CHECK(!input_plan_build(&board, &p, 0, 3.3f, ch, &r));
	CHECK(r.error == PIN_ROLES_ERR_BAD_TABLE && r.pin == 1);
	CHECK(ch[0].kind == INPUT_CH_NONE && ch[1].kind == INPUT_CH_NONE);
}

static void test_runtime_upstream_conflict(void) {
	params_t p = no_roles();
	p.pin_role[PA6] = PARAMS_PIN_ROLE_PAS_B;
	p.pin_role[PB6] = PARAMS_PIN_ROLE_WHEEL;
	p.pin_role[PB11] = PARAMS_PIN_ROLE_PAS_A;
	input_ch_t ch[PIN_ROLES_MAX_PINS];
	CHECK(build(&p, 0, ch, NULL));

	pin_roles_result_t r = { PIN_ROLES_OK, 0 };
	uint32_t taken = 0xFFFF;
	// PB10's owner (UART3) matters only if PB10 had a role.
	CHECK(!input_plan_upstream_conflict(mini, ch, 0, &r, &taken));
	CHECK(r.error == PIN_ROLES_OK && taken == 0);

	CHECK(input_plan_upstream_conflict(mini, ch, PIN_UPSTREAM_I2C2, &r, &taken));
	CHECK(r.error == PIN_ROLES_ERR_UPSTREAM && r.pin == PB11);
	CHECK(taken == (1UL << PB11));

	// Two pins: the lowest is named. The kill switches only read their pin,
	// so it is restored, not handed over.
	CHECK(input_plan_upstream_conflict(mini, ch, PIN_UPSTREAM_I2C2 | PIN_UPSTREAM_ADC2_KILL_SW, &r, &taken));
	CHECK(r.pin == PA6 && taken == (1UL << PB11));
	CHECK(input_plan_upstream_conflict(mini, ch, PIN_UPSTREAM_PPM_KILL_SW, &r, &taken));
	CHECK(r.pin == PB6 && taken == 0);
	CHECK(input_plan_upstream_conflict(mini, ch, PIN_UPSTREAM_PPM_KILL_SW | PIN_UPSTREAM_SERVO_ICU, &r, &taken));
	CHECK(r.pin == PB6 && taken == (1UL << PB6));

	// No planned pin, no conflict.
	p = no_roles();
	CHECK(build(&p, 0, ch, NULL));
	r.error = PIN_ROLES_OK;
	CHECK(!input_plan_upstream_conflict(mini, ch, 0xFF, &r, &taken));
	CHECK(r.error == PIN_ROLES_OK && taken == 0);

	CHECK(!input_plan_upstream_conflict(NULL, ch, 0xFF, &r, &taken));
	CHECK(!input_plan_upstream_conflict(mini, NULL, 0xFF, &r, &taken));
	CHECK(taken == 0);
}

static void test_null_arguments(void) {
	params_t p;
	params_defaults(&p);
	input_ch_t ch[PIN_ROLES_MAX_PINS];
	memset(ch, 0xAB, sizeof(ch));
	pin_roles_result_t r = { PIN_ROLES_OK, 7 };
	CHECK(!input_plan_build(mini, NULL, 0, 3.3f, ch, &r));
	CHECK(r.error == PIN_ROLES_ERR_BAD_TABLE && ch[PA5].kind == INPUT_CH_NONE);
	CHECK(!input_plan_build(NULL, &p, 0, 3.3f, ch, &r));
	CHECK(r.error == PIN_ROLES_ERR_BAD_TABLE && ch[PA5].kind == INPUT_CH_NONE);
	r.error = PIN_ROLES_OK;
	CHECK(!input_plan_build(mini, &p, 0, 3.3f, NULL, &r));
	CHECK(r.error == PIN_ROLES_ERR_BAD_TABLE);
}

void run_input_plan_tests(void) {
	RUN_TEST(test_defaults_plan_torque_pas_and_ntc_wheel);
	RUN_TEST(test_parameters_become_sample_and_adc_counts);
	RUN_TEST(test_bad_adc_reference_never_makes_an_analog_pulse_active);
	RUN_TEST(test_pull_sets_the_pulse_polarity);
	RUN_TEST(test_pulse_on_an_adc_only_pin_uses_the_threshold);
	RUN_TEST(test_2_wire_pas_is_one_quadrature_channel);
	RUN_TEST(test_rejected_roles_plan_nothing);
	RUN_TEST(test_adc_read_without_an_adc_index_is_a_bad_table);
	RUN_TEST(test_runtime_upstream_conflict);
	RUN_TEST(test_null_arguments);
}
