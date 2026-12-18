#include "test.h"

#include "core/brake.h"
#include "core/core.h"
#include "core/input_plan.h"

#include <string.h>

#define REF_V 3.3f
#define DIG 2 // board pin indexes used below
#define DIG2 3
#define ANA 0

typedef struct {
	params_t p;
	brake_t brake;
	brake_input_t in;
	uint32_t now_ms;
} rig_t;

static void rig_init(rig_t *r) {
	memset(r, 0, sizeof(*r));
	params_defaults(&r->p);
	memset(r->p.pin_role, PARAMS_PIN_ROLE_NONE, sizeof(r->p.pin_role));
	brake_init(&r->brake);
	r->in.roles = PIN_ROLES_OK;
	r->in.adc_ref_v = REF_V;
	r->now_ms = 1000;
}

static void rig_role(rig_t *r, size_t pin, uint8_t role) {
	r->p.pin_role[pin] = role;
	r->in.pins[pin].role = role;
	r->in.pins[pin].level = SAMPLER_LEVEL_UNKNOWN;
}

// Ten samples at v, as one 1 ms tick of the 10 kHz sampler.
static void rig_volts(rig_t *r, float v) {
	uint32_t counts = (uint32_t)(v / REF_V * (float)INPUT_PLAN_ADC_MAX + 0.5f);
	r->in.pins[ANA].analog = (sampler_analog_t){ .sum = counts * 10, .n = 10 };
}

static void rig_step(rig_t *r) {
	r->now_ms++;
	brake_step(&r->brake, &r->p, &r->in, r->now_ms);
}

static bool braking(const rig_t *r) {
	return signal_ok(&r->brake.braking, r->now_ms, 0) && r->brake.braking.value == 1.0f;
}

static bool released(const rig_t *r) {
	return signal_ok(&r->brake.braking, r->now_ms, 0) && r->brake.braking.value == 0.0f;
}

static void test_no_brake_role_is_absent(void) {
	rig_t r;
	rig_init(&r);
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_ABSENT);

	// Other roles don't make a brake.
	rig_role(&r, 4, PARAMS_PIN_ROLE_PAS_A);
	rig_role(&r, 0, PARAMS_PIN_ROLE_TORQUE_ANALOG);
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_ABSENT);

	// Rejected roles with no brake among them: still no brake fitted.
	r.in.roles = PIN_ROLES_ERR_CAPABILITY;
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_ABSENT);
}

static void test_digital_active_low(void) {
	rig_t r;
	rig_init(&r);
	r.p.brake_digital_active = PARAMS_BRAKE_DIGITAL_ACTIVE_LOW;
	rig_role(&r, DIG, PARAMS_PIN_ROLE_BRAKE_DIGITAL);

	rig_step(&r); // the sampler hasn't settled on a level yet
	CHECK(r.brake.braking.status == SIGNAL_INVALID);

	r.in.pins[DIG].level = 1;
	rig_step(&r);
	CHECK(released(&r));
	r.in.pins[DIG].level = 0;
	rig_step(&r);
	CHECK(braking(&r));
	r.in.pins[DIG].level = 1;
	rig_step(&r);
	CHECK(released(&r));
}

static void test_digital_active_high(void) {
	rig_t r;
	rig_init(&r);
	r.p.brake_digital_active = PARAMS_BRAKE_DIGITAL_ACTIVE_HIGH;
	rig_role(&r, DIG, PARAMS_PIN_ROLE_BRAKE_DIGITAL);

	r.in.pins[DIG].level = 0;
	rig_step(&r);
	CHECK(released(&r));
	r.in.pins[DIG].level = 1;
	rig_step(&r);
	CHECK(braking(&r));
	r.in.pins[DIG].level = 0;
	rig_step(&r);
	CHECK(released(&r));
}

static void test_two_levers(void) {
	rig_t r;
	rig_init(&r);
	rig_role(&r, DIG, PARAMS_PIN_ROLE_BRAKE_DIGITAL);
	rig_role(&r, DIG2, PARAMS_PIN_ROLE_BRAKE_DIGITAL);
	r.in.pins[DIG].level = 1;
	r.in.pins[DIG2].level = 1;
	rig_step(&r);
	CHECK(released(&r));

	r.in.pins[DIG2].level = 0;
	rig_step(&r);
	CHECK(braking(&r));

	// One lever unreadable and the other released: not known to be released.
	r.in.pins[DIG2].level = SAMPLER_LEVEL_UNKNOWN;
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);

	// One lever unreadable and the other pulled: braking.
	r.in.pins[DIG].level = 0;
	rig_step(&r);
	CHECK(braking(&r));
}

static void test_analog_threshold_with_hysteresis(void) {
	rig_t r;
	rig_init(&r);
	r.p.brake_analog_threshold_v = 1.5f;
	r.p.brake_analog_hysteresis_v = 0.2f;
	rig_role(&r, ANA, PARAMS_PIN_ROLE_BRAKE_ANALOG);

	rig_step(&r); // no samples yet
	CHECK(r.brake.braking.status == SIGNAL_INVALID);

	rig_volts(&r, 0.8f);
	rig_step(&r);
	CHECK(released(&r));
	CHECK_NEAR(r.brake.analog_v, 0.8, 0.002);

	rig_volts(&r, 1.45f);
	rig_step(&r);
	CHECK(released(&r));
	rig_volts(&r, 1.51f);
	rig_step(&r);
	CHECK(braking(&r));

	// Inside the hysteresis band it stays on.
	rig_volts(&r, 1.4f);
	rig_step(&r);
	CHECK(braking(&r));
	rig_volts(&r, 1.31f);
	rig_step(&r);
	CHECK(braking(&r));
	rig_volts(&r, 1.29f);
	rig_step(&r);
	CHECK(released(&r));

	// And off, the band doesn't turn it on.
	rig_volts(&r, 1.45f);
	rig_step(&r);
	CHECK(released(&r));

	// Hysteresis 0: one threshold.
	r.p.brake_analog_hysteresis_v = 0.0f;
	rig_volts(&r, 1.502f); // 1.5 V is just under it after ADC rounding
	rig_step(&r);
	CHECK(braking(&r));
	rig_volts(&r, 1.49f);
	rig_step(&r);
	CHECK(released(&r));
}

static void test_analog_rails_are_invalid(void) {
	rig_t r;
	rig_init(&r);
	rig_role(&r, ANA, PARAMS_PIN_ROLE_BRAKE_ANALOG);

	rig_volts(&r, 0.0f); // open, with a pull to ground, or shorted to ground
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
	rig_volts(&r, 0.09f);
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
	rig_volts(&r, 0.12f);
	rig_step(&r);
	CHECK(released(&r));

	rig_volts(&r, REF_V); // shorted to the supply
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
	rig_volts(&r, REF_V - 0.09f);
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
	rig_volts(&r, REF_V - 0.12f);
	rig_step(&r);
	CHECK(braking(&r));

	// A rail while braking doesn't leave it latched on once the reading is back.
	rig_volts(&r, REF_V);
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
	rig_volts(&r, 1.4f);
	rig_step(&r);
	CHECK(released(&r));

	// Braking on a digital lever wins over an analog rail.
	rig_role(&r, DIG, PARAMS_PIN_ROLE_BRAKE_DIGITAL);
	r.in.pins[DIG].level = 0;
	rig_volts(&r, 0.0f);
	rig_step(&r);
	CHECK(braking(&r));

	// A release point inside the rail band would latch braking.
	r.in.pins[DIG].level = 1;
	r.p.brake_analog_threshold_v = 0.6f;
	r.p.brake_analog_hysteresis_v = 0.55f;
	rig_volts(&r, 1.0f);
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
	r.p.brake_analog_hysteresis_v = 0.5f - BRAKE_RAIL_MARGIN_V;
	rig_step(&r);
	CHECK(braking(&r));
	rig_volts(&r, 0.4f);
	rig_step(&r);
	CHECK(braking(&r));
	rig_volts(&r, 0.09f + BRAKE_RAIL_MARGIN_V);
	rig_step(&r);
	CHECK(released(&r));

	// A reference that can't hold the rail margins.
	r.in.pins[DIG].level = 1;
	rig_volts(&r, 1.0f);
	r.in.adc_ref_v = 0.0f;
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
	r.in.adc_ref_v = NAN;
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
}

static void test_second_analog_brake_is_invalid(void) {
	rig_t r;
	rig_init(&r);
	rig_role(&r, ANA, PARAMS_PIN_ROLE_BRAKE_ANALOG);
	rig_role(&r, 1, PARAMS_PIN_ROLE_BRAKE_ANALOG);
	rig_volts(&r, 0.8f);
	r.in.pins[1].analog = r.in.pins[ANA].analog;
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
}

static void test_analog_sample_gaps(void) {
	rig_t r;
	rig_init(&r);
	rig_role(&r, ANA, PARAMS_PIN_ROLE_BRAKE_ANALOG);
	rig_volts(&r, 2.0f);
	rig_step(&r);
	CHECK(braking(&r));

	// Ticks without samples keep the last reading for up to the gap.
	r.in.pins[ANA].analog = (sampler_analog_t){ 0 };
	for (int i = 0; i < BRAKE_ANALOG_MAX_GAP_MS; i++) {
		rig_step(&r);
		CHECK(braking(&r));
	}
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);

	rig_volts(&r, 0.8f);
	rig_step(&r);
	CHECK(released(&r));
}

static void test_unreadable_roles_are_invalid(void) {
	rig_t r;
	rig_init(&r);
	rig_role(&r, DIG, PARAMS_PIN_ROLE_BRAKE_DIGITAL);
	r.in.pins[DIG].level = 0;
	rig_step(&r);
	CHECK(braking(&r));

	r.in.roles = PIN_ROLES_ERR_UPSTREAM;
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);

	r.in.roles = PIN_ROLES_OK;
	r.in.pins[DIG].role = PARAMS_PIN_ROLE_NONE; // configured but not sampled
	rig_step(&r);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);

	r.in.pins[DIG].role = PARAMS_PIN_ROLE_BRAKE_DIGITAL;
	brake_step(&r.brake, NULL, &r.in, ++r.now_ms);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
	brake_step(&r.brake, &r.p, NULL, ++r.now_ms);
	CHECK(r.brake.braking.status == SIGNAL_INVALID);
	brake_step(NULL, &r.p, &r.in, r.now_ms);
	brake_init(NULL);
}

static void test_core_step_wiring(void) {
	params_t p;
	params_defaults(&p);
	memset(p.pin_role, PARAMS_PIN_ROLE_NONE, sizeof(p.pin_role));
	core_state_t state;
	core_init(&state);
	core_inputs_t in;
	memset(&in, 0, sizeof(in));
	core_outputs_t out;
	in.params = &p;
	in.now_ms = 5;
	core_step(&state, &in, &out);
	CHECK(state.brake.braking.status == SIGNAL_ABSENT);

	p.pin_role[0] = PARAMS_PIN_ROLE_BRAKE_ANALOG;
	in.pins[0].role = PARAMS_PIN_ROLE_BRAKE_ANALOG;
	in.adc_ref_v = REF_V;
	in.pins[0].analog = (sampler_analog_t){ .sum = 10 * 3000, .n = 10 }; // 2.42 V
	core_step(&state, &in, &out);
	CHECK(signal_ok(&state.brake.braking, 5, 0) && state.brake.braking.value == 1.0f);
	CHECK_NEAR(state.brake.analog_v, 2.418, 0.002);
	CHECK(out.phase_current_a == 0.0f);

	in.adc_ref_v = 0.0f; // the HAL didn't set the reference
	core_step(&state, &in, &out);
	CHECK(state.brake.braking.status == SIGNAL_INVALID);
}

void run_brake_tests(void) {
	RUN_TEST(test_no_brake_role_is_absent);
	RUN_TEST(test_digital_active_low);
	RUN_TEST(test_digital_active_high);
	RUN_TEST(test_two_levers);
	RUN_TEST(test_analog_threshold_with_hysteresis);
	RUN_TEST(test_analog_rails_are_invalid);
	RUN_TEST(test_second_analog_brake_is_invalid);
	RUN_TEST(test_analog_sample_gaps);
	RUN_TEST(test_unreadable_roles_are_invalid);
	RUN_TEST(test_core_step_wiring);
}
