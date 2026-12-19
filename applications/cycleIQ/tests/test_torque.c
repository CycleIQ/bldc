#include "test.h"
#include "core/core.h"
#include "core/inputs_view.h"
#include "core/torque.h"

#define REF_V 3.3f
#define PI_F 3.14159265f

typedef struct {
	torque_t t;
	params_t p;
	signal_f32_t cadence;
	torque_input_t in;
	uint32_t now_ms;
} rig_t;

static void rig_init(rig_t *r) {
	torque_init(&r->t);
	params_defaults(&r->p);
	r->cadence = (signal_f32_t){ 0 };
	r->in = (torque_input_t){ .adc_ref_v = REF_V, .stored_zero_v = r->p.torque_zero_v, .cadence_rpm = &r->cadence };
	r->now_ms = 1000;
}

static sampler_analog_t samples_at(float v) {
	// Ten samples per tick, as at 10 kHz; rounded to the nearest count sum.
	float counts = v / REF_V * 4095.0f * 10.0f;
	return (sampler_analog_t){ (uint32_t)(counts + 0.5f), 10 };
}

// One tick with the sensor at nm of true torque. A fresh cadence above 0 is
// updated with the tick, as pas does.
static void rig_step_nm(rig_t *r, float nm) {
	r->in.samples = samples_at(r->in.stored_zero_v + nm / torque_slope_nm_per_v(&r->p));
	if (r->cadence.status == SIGNAL_OK) {
		r->cadence.t_ms = r->now_ms;
	}
	torque_step(&r->t, &r->p, &r->in, r->now_ms);
	r->now_ms++;
}

static void test_torque_slope_presets(void) {
	params_t p;
	params_defaults(&p);
	CHECK(p.torque_preset == PARAMS_TORQUE_PRESET_CUSTOM);
	CHECK_NEAR(torque_slope_nm_per_v(&p), 66.67f, 0.001f); // 15 mV/Nm
	CHECK_NEAR(p.torque_zero_v, 1.5f, 1e-6f);
	p.torque_preset = PARAMS_TORQUE_PRESET_T15_T17;
	CHECK_NEAR(torque_slope_nm_per_v(&p), 68.03f, 0.01f);
	p.torque_preset = PARAMS_TORQUE_PRESET_T9;
	CHECK_NEAR(torque_slope_nm_per_v(&p), 68.65f, 0.01f);
	p.torque_preset = PARAMS_TORQUE_PRESET_T15_T17 + 1;
	CHECK(torque_slope_nm_per_v(&p) == 0.0f);
	CHECK(torque_slope_nm_per_v(NULL) == 0.0f);
	p.torque_preset = PARAMS_TORQUE_PRESET_CUSTOM;
	p.torque_slope_nm_per_v = NAN;
	CHECK(torque_slope_nm_per_v(&p) == 0.0f);
	p.torque_slope_nm_per_v = -5.0f;
	CHECK(torque_slope_nm_per_v(&p) == 0.0f);

	// The T9's 60 kgf full scale on a 175 mm crank spans 1.5 V.
	rig_t r;
	rig_init(&r);
	r.p.torque_filter_ms = 0;
	r.p.torque_preset = PARAMS_TORQUE_PRESET_T9;
	r.in.samples = samples_at(3.0f);
	torque_step(&r.t, &r.p, &r.in, r.now_ms);
	CHECK(r.t.torque_nm.status == SIGNAL_OK);
	CHECK_NEAR(r.t.torque_nm.value, 60.0f * 9.80665f * 0.175f, 0.1f);
	CHECK(r.t.method == TORQUE_METHOD_LOW_PASS);

	r.p.torque_preset = PARAMS_TORQUE_PRESET_CUSTOM;
	r.p.torque_slope_nm_per_v = 100.0f;
	torque_init(&r.t);
	r.in.stored_zero_v = 1.0f;
	r.in.samples = samples_at(1.5f);
	torque_step(&r.t, &r.p, &r.in, ++r.now_ms);
	CHECK_NEAR(r.t.torque_nm.value, 50.0f, 0.1f);
	CHECK_NEAR(r.t.voltage_v, 1.5f, 0.001f);
}

static void test_torque_negative_clamped(void) {
	rig_t r;
	rig_init(&r);
	r.p.torque_filter_ms = 0;
	r.in.samples = samples_at(1.2f);
	torque_step(&r.t, &r.p, &r.in, r.now_ms);
	CHECK(r.t.torque_nm.status == SIGNAL_OK);
	CHECK(r.t.torque_nm.value == 0.0f);
	CHECK_NEAR(r.t.raw_nm, -0.3f * 66.67f, 0.1f);
}

// Pedal strokes: ripple at twice the cadence frequency around 30 Nm.
static void check_ripple(float cadence_rpm, float max_left) {
	rig_t r;
	rig_init(&r);
	signal_update(&r.cadence, cadence_rpm, r.now_ms);
	float ripple_hz = 2.0f * cadence_rpm / 60.0f;
	float lo = 1e9f;
	float hi = -1e9f;
	for (uint32_t i = 0; i < 4000; i++) {
		rig_step_nm(&r, 30.0f + 10.0f * sinf(2.0f * PI_F * ripple_hz * (float)i / 1000.0f));
		if (i >= 2000) {
			CHECK(r.t.method == TORQUE_METHOD_HALF_REV);
			lo = fminf(lo, r.t.torque_nm.value);
			hi = fmaxf(hi, r.t.torque_nm.value);
		}
	}
	CHECK(hi - lo <= max_left * 20.0f);
	CHECK_NEAR((hi + lo) / 2.0f, 30.0f, 0.5f);
}

static void test_torque_half_rev_ripple(void) {
	check_ripple(60.0f, 0.2f);
	check_ripple(90.0f, 0.2f);
	// Below 30 rpm the window stops at TORQUE_WINDOW_MAX_MS: 2/3 of a 20 rpm stroke.
	check_ripple(20.0f, 0.45f);
}

static void test_torque_low_pass_step(void) {
	rig_t r;
	rig_init(&r);
	rig_step_nm(&r, 0.0f);
	for (int i = 0; i < 100; i++) {
		rig_step_nm(&r, 20.0f);
	}
	// One 1 ms step moves 1 / (1 + 100) of the way.
	float expected = 20.0f * (1.0f - powf(100.0f / 101.0f, 100.0f));
	CHECK_NEAR(r.t.torque_nm.value, expected, 0.1f);
	CHECK(r.t.method == TORQUE_METHOD_LOW_PASS);
	for (int i = 0; i < 1000; i++) {
		rig_step_nm(&r, 20.0f);
	}
	CHECK_NEAR(r.t.torque_nm.value, 20.0f, 0.05f);
	r.p.torque_filter_ms = 0;
	rig_step_nm(&r, 5.0f);
	CHECK_NEAR(r.t.torque_nm.value, 5.0f, 0.05f);

	// Low-pass chosen by parameter even with cadence.
	r.p.torque_filter_ms = 100;
	r.p.torque_smoothing = PARAMS_TORQUE_SMOOTHING_LOW_PASS;
	signal_update(&r.cadence, 60.0f, r.now_ms);
	rig_step_nm(&r, 5.0f);
	CHECK(r.t.method == TORQUE_METHOD_LOW_PASS);
}

static void test_torque_method_switch(void) {
	rig_t r;
	rig_init(&r);
	signal_update(&r.cadence, 60.0f, r.now_ms);
	for (uint32_t i = 0; i < 1000; i++) {
		rig_step_nm(&r, 30.0f + 10.0f * sinf(2.0f * PI_F * 2.0f * (float)i / 1000.0f));
	}
	CHECK(r.t.method == TORQUE_METHOD_HALF_REV);
	CHECK_NEAR(r.t.torque_nm.value, 30.0f, 0.5f);
	CHECK(r.t.rider_power_w.status == SIGNAL_OK);

	// Cadence goes stale: the low-pass continues from the average, without a jump.
	r.cadence.t_ms = r.now_ms - TORQUE_CADENCE_MAX_AGE_MS - 1;
	signal_f32_t before = r.t.torque_nm;
	r.in.samples = samples_at(r.in.stored_zero_v + 40.0f / torque_slope_nm_per_v(&r.p));
	torque_step(&r.t, &r.p, &r.in, r.now_ms++);
	CHECK(r.t.method == TORQUE_METHOD_LOW_PASS);
	CHECK_NEAR(r.t.torque_nm.value, before.value, 0.15f);
	CHECK(r.t.rider_power_w.status == SIGNAL_ABSENT);

	// Fresh again: back to the average.
	signal_update(&r.cadence, 60.0f, r.now_ms);
	rig_step_nm(&r, 30.0f);
	CHECK(r.t.method == TORQUE_METHOD_HALF_REV);

	// A stopped crank (cadence 0) uses the low-pass: a standing start isn't averaged.
	signal_update(&r.cadence, 0.0f, r.now_ms);
	rig_step_nm(&r, 30.0f);
	CHECK(r.t.method == TORQUE_METHOD_LOW_PASS);
	CHECK(r.t.rider_power_w.status == SIGNAL_OK);
	CHECK(r.t.rider_power_w.value == 0.0f);
}

// Standing on a pedal, letting go, then turning the crank to reposition it:
// the average must not bring back torque the low-pass already released.
static void test_torque_no_stale_torque_on_switch(void) {
	rig_t r;
	rig_init(&r);
	signal_update(&r.cadence, 0.0f, r.now_ms);
	for (int i = 0; i < 1000; i++) {
		rig_step_nm(&r, 50.0f);
	}
	CHECK_NEAR(r.t.torque_nm.value, 50.0f, 0.1f);
	for (int i = 0; i < 300; i++) {
		rig_step_nm(&r, 0.0f);
	}
	float released = r.t.torque_nm.value;
	CHECK(released < 2.6f);
	CHECK(r.t.method == TORQUE_METHOD_LOW_PASS);

	signal_update(&r.cadence, 10.0f, r.now_ms);
	float prev = released;
	for (int i = 0; i < 1100; i++) {
		rig_step_nm(&r, 0.0f);
		CHECK(r.t.method == TORQUE_METHOD_HALF_REV);
		CHECK(r.t.torque_nm.value <= prev + 1e-4f);
		prev = r.t.torque_nm.value;
	}
	CHECK(r.t.torque_nm.value < 0.05f);

	// Back to low-pass and into the average again: still continuous.
	signal_update(&r.cadence, 0.0f, r.now_ms);
	for (int i = 0; i < 500; i++) {
		rig_step_nm(&r, 20.0f);
	}
	prev = r.t.torque_nm.value;
	signal_update(&r.cadence, 60.0f, r.now_ms);
	rig_step_nm(&r, 20.0f);
	CHECK_NEAR(r.t.torque_nm.value, prev, 0.05f);
}

static void test_torque_rider_power(void) {
	rig_t r;
	rig_init(&r);
	r.p.torque_filter_ms = 0;
	rig_step_nm(&r, 40.0f);
	CHECK(r.t.rider_power_w.status == SIGNAL_ABSENT);
	signal_update(&r.cadence, 60.0f, r.now_ms);
	for (int i = 0; i < 600; i++) {
		rig_step_nm(&r, 40.0f);
	}
	CHECK_NEAR(r.t.rider_power_w.value, 40.0f * 2.0f * PI_F, 1.0f);
	signal_update(&r.cadence, 90.0f, r.now_ms);
	rig_step_nm(&r, 40.0f);
	CHECK_NEAR(r.t.rider_power_w.value, 40.0f * 3.0f * PI_F, 1.5f);
	signal_set_invalid(&r.cadence, r.now_ms);
	rig_step_nm(&r, 40.0f);
	CHECK(r.t.rider_power_w.status == SIGNAL_ABSENT);
	CHECK(r.t.torque_nm.status == SIGNAL_OK);
	r.in.cadence_rpm = NULL;
	rig_step_nm(&r, 40.0f);
	CHECK(r.t.rider_power_w.status == SIGNAL_ABSENT);
	CHECK(r.t.torque_nm.status == SIGNAL_OK);
}

static void test_torque_invalid_input(void) {
	rig_t r;
	rig_init(&r);
	// No samples yet.
	torque_step(&r.t, &r.p, &r.in, r.now_ms);
	CHECK(r.t.torque_nm.status == SIGNAL_INVALID);
	CHECK(r.t.rider_power_w.status == SIGNAL_INVALID);

	// Rails: an open or shorted wire, read as full torque at the top.
	const float rails[] = { 0.0f, 0.09f, 3.21f, 3.3f };
	for (unsigned i = 0; i < sizeof(rails) / sizeof(rails[0]); i++) {
		rig_step_nm(&r, 10.0f);
		CHECK(r.t.torque_nm.status == SIGNAL_OK);
		r.in.samples = samples_at(rails[i]);
		torque_step(&r.t, &r.p, &r.in, r.now_ms++);
		CHECK(r.t.torque_nm.status == SIGNAL_INVALID);
		CHECK(r.t.torque_nm.value == 0.0f);
		CHECK(r.t.method == TORQUE_METHOD_NONE);
	}
	CHECK_NEAR(r.t.voltage_v, 3.3f, 0.01f); // shown for the rail
	// Recovery starts the filter afresh at the new reading.
	rig_step_nm(&r, 10.0f);
	CHECK(r.t.torque_nm.status == SIGNAL_OK);
	CHECK_NEAR(r.t.torque_nm.value, 10.0f, 0.1f);

	// Ticks without samples hold the last voltage up to TORQUE_MAX_GAP_MS.
	r.in.samples = (sampler_analog_t){ 0 };
	uint32_t last_ms = r.now_ms - 1;
	for (; r.now_ms <= last_ms + TORQUE_MAX_GAP_MS; r.now_ms++) {
		torque_step(&r.t, &r.p, &r.in, r.now_ms);
		CHECK(r.t.torque_nm.status == SIGNAL_OK);
	}
	torque_step(&r.t, &r.p, &r.in, r.now_ms++);
	CHECK(r.t.torque_nm.status == SIGNAL_INVALID);

	const float bad_zero[] = { NAN, 0.05f, 3.25f };
	for (unsigned i = 0; i < sizeof(bad_zero) / sizeof(bad_zero[0]); i++) {
		rig_step_nm(&r, 10.0f);
		r.in.stored_zero_v = bad_zero[i];
		torque_step(&r.t, &r.p, &r.in, r.now_ms++);
		CHECK(r.t.torque_nm.status == SIGNAL_INVALID);
		CHECK(r.t.voltage_v == 0.0f); // not read: no stale voltage shown
		r.in.stored_zero_v = r.p.torque_zero_v;
	}
	const float bad_ref[] = { NAN, 0.2f, INFINITY };
	for (unsigned i = 0; i < sizeof(bad_ref) / sizeof(bad_ref[0]); i++) {
		rig_step_nm(&r, 10.0f);
		r.in.adc_ref_v = bad_ref[i];
		torque_step(&r.t, &r.p, &r.in, r.now_ms++);
		CHECK(r.t.torque_nm.status == SIGNAL_INVALID);
		r.in.adc_ref_v = REF_V;
	}
	rig_step_nm(&r, 10.0f);
	r.p.torque_smoothing = PARAMS_TORQUE_SMOOTHING_LOW_PASS + 1;
	torque_step(&r.t, &r.p, &r.in, r.now_ms++);
	CHECK(r.t.torque_nm.status == SIGNAL_INVALID);
	r.p.torque_smoothing = PARAMS_TORQUE_SMOOTHING_HALF_REV;
	r.p.torque_preset = 9;
	torque_step(&r.t, &r.p, &r.in, r.now_ms++);
	CHECK(r.t.torque_nm.status == SIGNAL_INVALID);
	torque_step(&r.t, NULL, &r.in, r.now_ms++);
	CHECK(r.t.torque_nm.status == SIGNAL_INVALID);
	torque_step(&r.t, &r.p, NULL, r.now_ms++);
	CHECK(r.t.torque_nm.status == SIGNAL_INVALID);
	torque_step(NULL, &r.p, &r.in, r.now_ms);
	torque_set_missing(&r.t, false, r.now_ms);
	CHECK(r.t.torque_nm.status == SIGNAL_ABSENT);
	CHECK(r.t.rider_power_w.status == SIGNAL_ABSENT);
}

static void test_torque_source(void) {
	params_t p;
	params_defaults(&p);
	uint8_t pin = 0xFF;
	CHECK(p.pin_role[0] == PARAMS_PIN_ROLE_TORQUE_ANALOG);
	CHECK(torque_source(&p, PIN_ROLES_OK, &pin) == SIGNAL_OK);
	CHECK(pin == 0);
	CHECK(torque_source(&p, PIN_ROLES_ERR_BAD_VALUE, &pin) == SIGNAL_INVALID);
	CHECK(torque_source(&p, PIN_ROLES_OK, NULL) == SIGNAL_INVALID);
	CHECK(torque_source(NULL, PIN_ROLES_OK, &pin) == SIGNAL_INVALID);
	p.pin_role[1] = PARAMS_PIN_ROLE_TORQUE_ANALOG;
	CHECK(torque_source(&p, PIN_ROLES_OK, &pin) == SIGNAL_INVALID);
	p.pin_role[0] = p.pin_role[1] = PARAMS_PIN_ROLE_NONE;
	CHECK(torque_source(&p, PIN_ROLES_OK, &pin) == SIGNAL_ABSENT);
	CHECK(torque_source(&p, PIN_ROLES_ERR_BAD_VALUE, &pin) == SIGNAL_ABSENT);
}

static void test_torque_in_core(void) {
	params_t p;
	params_defaults(&p);
	core_state_t state;
	core_init(&state);
	core_inputs_t in = { .params = &p, .stored_torque_zero_v = 1.5f, .adc_ref_v = REF_V, .now_ms = 5 };
	core_outputs_t out;
	in.pins[0].role = PARAMS_PIN_ROLE_TORQUE_ANALOG;
	in.pins[0].analog = samples_at(1.5f + 20.0f / 66.67f);
	p.torque_filter_ms = 0;
	core_step(&state, &in, &out);
	CHECK(state.torque.torque_nm.status == SIGNAL_OK);
	CHECK_NEAR(state.torque.torque_nm.value, 20.0f, 0.1f);
	CHECK(state.torque.rider_power_w.status == SIGNAL_ABSENT); // PAS not sampled: no cadence
	CHECK(out.phase_current_a == 0.0f);

	inputs_view_t view = { 0 };
	inputs_view_fold_signals(&view, &state);
	CHECK_NEAR(view.torque.torque_nm.value, 20.0f, 0.1f);
	CHECK_NEAR(view.torque.voltage_v, 1.5f + 20.0f / 66.67f, 0.001f);
	CHECK(view.torque.method == TORQUE_METHOD_LOW_PASS);

	// A nominal voltage cannot override a stored zero.
	p.torque_zero_v = 1.6f;
	in.now_ms++;
	core_step(&state, &in, &out);
	CHECK_NEAR(state.torque.torque_nm.value, 20.0f, 0.1f);

	// Configured but not sampled.
	in.pins[0].role = PARAMS_PIN_ROLE_NONE;
	in.now_ms++;
	core_step(&state, &in, &out);
	CHECK(state.torque.torque_nm.status == SIGNAL_INVALID);
	in.pins[0].role = PARAMS_PIN_ROLE_TORQUE_ANALOG;
	in.pin_roles.error = PIN_ROLES_ERR_BAD_VALUE;
	in.now_ms++;
	core_step(&state, &in, &out);
	CHECK(state.torque.torque_nm.status == SIGNAL_INVALID);
	in.pin_roles.error = PIN_ROLES_OK;
	p.pin_role[0] = PARAMS_PIN_ROLE_NONE;
	in.now_ms++;
	core_step(&state, &in, &out);
	CHECK(state.torque.torque_nm.status == SIGNAL_ABSENT);
	CHECK(state.torque.rider_power_w.status == SIGNAL_ABSENT);
	in.params = NULL;
	in.now_ms++;
	core_step(&state, &in, &out);
	CHECK(state.torque.torque_nm.status == SIGNAL_INVALID);
}

static void hold_voltage(rig_t *r, float v, unsigned ticks) {
	r->in.samples = samples_at(v);
	for (unsigned i = 0; i < ticks; i++) {
		if (r->cadence.status == SIGNAL_OK) {
			r->cadence.t_ms = r->now_ms;
		}
		torque_step(&r->t, &r->p, &r->in, r->now_ms++);
	}
}

static void test_zero_boot(void) {
	rig_t r;
	rig_init(&r);
	r.now_ms = UINT32_MAX - 100;
	torque_step(&r.t, &r.p, &r.in, r.now_ms++);
	CHECK(r.t.torque_nm.status == SIGNAL_INVALID);
	hold_voltage(&r, 1.53f, 200);
	CHECK(r.t.zero.zero_valid && !r.t.zero.measured && !r.t.zero.store);
	CHECK_NEAR(r.t.zero.zero_v, 1.5f, 0.0001f);
	hold_voltage(&r, 1.53f, 1);
	CHECK(r.t.zero.measured && r.t.zero.store);
	CHECK_NEAR(r.t.zero.zero_v, 1.53f, 0.0001f);
	CHECK_NEAR(r.t.torque_nm.value, 0.0f, 0.01f);
	signal_update(&r.cadence, 0, r.now_ms);
	for (int i = 0; i < 410; i++) {
		hold_voltage(&r, 1.53f, 1);
		CHECK(!r.t.zero.store);
	}
	// A load outside the stored tolerance must not qualify against the nominal voltage.
	rig_init(&r);
	r.in.stored_zero_v = 1.4f;
	signal_update(&r.cadence, 0, r.now_ms);
	hold_voltage(&r, 1.5f, 500);
	CHECK(!r.t.zero.measured && !r.t.zero.store);
	CHECK_NEAR(r.t.zero.zero_v, 1.4f, 0.0001f);
	hold_voltage(&r, 1.43f, 300);
	CHECK(!r.t.zero.measured);
	hold_voltage(&r, 1.41f, 201);
	CHECK(r.t.zero.store);
	CHECK_NEAR(r.t.zero.zero_v, 1.41f, 0.0001f);
}

static void test_zero_rest(void) {
	rig_t r;
	rig_init(&r);
	r.in.stored_zero_v = 0;
	hold_voltage(&r, 2.1f, 700);
	CHECK(!r.t.zero.zero_valid);
	CHECK(r.t.torque_nm.status == SIGNAL_INVALID && r.t.rider_power_w.status == SIGNAL_INVALID);
	hold_voltage(&r, 1.5f, 300);
	CHECK(!r.t.zero.zero_valid);
	signal_set_invalid(&r.cadence, r.now_ms);
	hold_voltage(&r, 1.5f, 300);
	CHECK(!r.t.zero.zero_valid);
	signal_update(&r.cadence, 60, r.now_ms);
	hold_voltage(&r, 1.5f, 300);
	CHECK(!r.t.zero.zero_valid);
	signal_update(&r.cadence, 0, r.now_ms);
	hold_voltage(&r, 1.5f, 190);
	r.cadence.t_ms = r.now_ms - TORQUE_CADENCE_MAX_AGE_MS - 1;
	torque_step(&r.t, &r.p, &r.in, r.now_ms++);
	hold_voltage(&r, 1.5f, 190);
	CHECK(!r.t.zero.zero_valid);
	hold_voltage(&r, 1.515f, 1);
	hold_voltage(&r, 1.5f, 190);
	CHECK(!r.t.zero.zero_valid);
	r.now_ms += TORQUE_MAX_GAP_MS + 1;
	hold_voltage(&r, 1.5f, 190);
	CHECK(!r.t.zero.zero_valid);
	hold_voltage(&r, 3.3f, 1);
	hold_voltage(&r, 1.5f, 200);
	CHECK(!r.t.zero.zero_valid);
	hold_voltage(&r, 1.5f, 1);
	CHECK(r.t.zero.zero_valid && r.t.zero.store);
	CHECK(r.t.torque_nm.status == SIGNAL_OK);
	r.p.torque_zero_low_v = NAN;
	hold_voltage(&r, 1.5f, 1);
	CHECK(!r.t.zero.store && r.t.torque_nm.status == SIGNAL_INVALID);
}

static void test_zero_first_boot_in_core(void) {
	params_t p;
	params_defaults(&p);
	core_state_t state;
	core_init(&state);
	core_inputs_t in = { .params = &p, .adc_ref_v = REF_V };
	core_outputs_t out;
	in.pins[0].role = PARAMS_PIN_ROLE_TORQUE_ANALOG;
	in.pins[4].role = PARAMS_PIN_ROLE_PAS_A;
	in.pins[0].analog = samples_at(1.51f);
	for (; in.now_ms < 200; in.now_ms++) {
		core_step(&state, &in, &out);
		CHECK(!state.torque.zero.zero_valid && !out.store_torque_zero);
		CHECK(state.torque.torque_nm.status == SIGNAL_INVALID);
	}
	core_step(&state, &in, &out);
	CHECK(out.store_torque_zero);
	CHECK_NEAR(out.torque_zero_v, 1.51f, 0.0001f);
	inputs_view_t view = { 0 };
	inputs_view_fold_signals(&view, &state);
	CHECK(view.torque.zero_valid && view.torque.measured);
	CHECK_NEAR(view.torque.zero_v, out.torque_zero_v, 0.0001f);
	in.now_ms++;
	in.pins[0].analog = samples_at(1.81f);
	p.torque_filter_ms = 0;
	core_step(&state, &in, &out);
	CHECK(!out.store_torque_zero);
	CHECK_NEAR(state.torque.torque_nm.value, 20.0f, 0.01f);
}

static void test_torque_moving_start_gap(void) {
	rig_t r;
	rig_init(&r);
	signal_update(&r.cadence, 60.0f, r.now_ms);
	for (int i = 0; i < 3; i++) {
		rig_step_nm(&r, 10.0f);
	}
	CHECK(r.t.torque_nm.status == SIGNAL_OK);
	r.in.samples = (sampler_analog_t){ 0 };
	for (unsigned gap = 1; gap <= TORQUE_MAX_GAP_MS; gap++) {
		torque_step(&r.t, &r.p, &r.in, r.now_ms++);
		CHECK(r.t.torque_nm.status == SIGNAL_OK);
		CHECK_NEAR(r.t.torque_nm.value, 10.0f, 0.1f);
		CHECK(r.t.rider_power_w.status == SIGNAL_OK);
	}
	torque_step(&r.t, &r.p, &r.in, r.now_ms);
	CHECK(r.t.torque_nm.status == SIGNAL_INVALID);
	CHECK(r.t.rider_power_w.status == SIGNAL_INVALID);
}

static void test_zero_boot_retry(void) {
	for (int fault = 0; fault < 4; fault++) {
		rig_t r;
		rig_init(&r);
		r.in.stored_zero_v = 0;
		r.now_ms = UINT32_MAX - 150;
		hold_voltage(&r, 1.53f, 100);
		if (fault == 0) {
			hold_voltage(&r, 1.51f, 1);
		} else if (fault == 1) {
			hold_voltage(&r, 2.1f, 1);
		} else if (fault == 2) {
			hold_voltage(&r, 3.3f, 1);
		} else {
			r.now_ms += TORQUE_MAX_GAP_MS + 1;
		}
		hold_voltage(&r, 1.53f, 200);
		CHECK(!r.t.zero.zero_valid);
		hold_voltage(&r, 1.53f, 1);
		CHECK(r.t.zero.store && r.t.zero.zero_valid);
		CHECK_NEAR(r.t.zero.zero_v, 1.53f, 0.0001f);
		hold_voltage(&r, 1.52f, 300);
		CHECK_NEAR(r.t.zero.zero_v, 1.53f, 0.0001f);
	}
}

static void test_zero_reverse_in_core(void) {
	params_t p;
	params_defaults(&p);
	p.pas_sensor = PARAMS_PAS_SENSOR_TWO_WIRE;
	p.pin_role[1] = PARAMS_PIN_ROLE_PAS_B;
	core_state_t state;
	core_init(&state);
	core_inputs_t in = { .params = &p, .adc_ref_v = REF_V, .stored_torque_zero_v = 1.5f };
	core_outputs_t out;
	in.pins[0].role = PARAMS_PIN_ROLE_TORQUE_ANALOG;
	in.pins[0].analog = samples_at(1.485f);
	in.pins[1].role = PARAMS_PIN_ROLE_PAS_B;
	in.pins[4].role = PARAMS_PIN_ROLE_PAS_A;
	sampler_pulse_out_t *pulse = &in.pins[4].pulse;
	pulse->has_edge = true;
	pulse->direction = -1;
	for (; in.now_ms <= 400U + p.pas_stop_delay_ms + p.torque_zero_window_ms; in.now_ms++) {
		in.sample_tick = in.now_ms * (1000U / SAMPLER_TICK_US);
		bool edge = in.now_ms <= 400 && in.now_ms % 100 == 0;
		pulse->edge_count = pulse->reverse_edge_count = edge;
		if (edge) {
			pulse->last_edge_tick = in.sample_tick;
		}
		core_step(&state, &in, &out);
		CHECK(state.pas.direction == PAS_DIRECTION_BACKWARD && state.pas.cadence_rpm.value == 0);
		CHECK(!out.store_torque_zero && out.torque_zero_v == 1.5f);
	}
	in.sample_tick += 1000U / SAMPLER_TICK_US;
	core_step(&state, &in, &out);
	CHECK(out.store_torque_zero);
	CHECK_NEAR(out.torque_zero_v, 1.485f, 0.0001f);
}

void run_torque_tests(void) {
	RUN_TEST(test_torque_moving_start_gap);
	RUN_TEST(test_zero_boot_retry);
	RUN_TEST(test_zero_reverse_in_core);
	RUN_TEST(test_zero_boot);
	RUN_TEST(test_zero_rest);
	RUN_TEST(test_zero_first_boot_in_core);
	RUN_TEST(test_torque_slope_presets);
	RUN_TEST(test_torque_negative_clamped);
	RUN_TEST(test_torque_half_rev_ripple);
	RUN_TEST(test_torque_low_pass_step);
	RUN_TEST(test_torque_method_switch);
	RUN_TEST(test_torque_no_stale_torque_on_switch);
	RUN_TEST(test_torque_rider_power);
	RUN_TEST(test_torque_invalid_input);
	RUN_TEST(test_torque_source);
	RUN_TEST(test_torque_in_core);
}
