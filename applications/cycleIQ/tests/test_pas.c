#include "test.h"

#include "core/core.h"
#include "core/input_map.h"
#include "core/pas.h"
#include "core/sampler.h"

#include <stdint.h>
#include <string.h>

#define MAGNETS 36
#define SAMPLES_PER_MS (1000 / SAMPLER_TICK_US)

// Drives the real sampler at 10 kHz from a crank model and steps pas once per
// millisecond, as the control tick does. 1-wire: a pulse train with optional
// jitter on every edge. 2-wire: quadrature lines from the crank position.
typedef struct {
	params_t p;
	pas_t pas;
	sampler_cfg_t cfg;
	sampler_pulse_t one;
	sampler_quad_t quad;
	bool two_wire;
	uint8_t status; // signal_status_t the sensor input gets
	input_map_t map;
	uint32_t tick;
	uint32_t now_ms;
	float rpm; // 2-wire: negative is backward
	// 1-wire pulse train
	uint32_t base_tick;
	uint32_t pulses;
	uint32_t next_edge;
	uint32_t pulse_end;
	uint32_t last_pulse;
	bool pulsed;
	int jitter;
	uint32_t seed;
	// 2-wire crank position, in pulses
	float pos;
	uint32_t edges; // forward edges pas has been given
} rig_t;

static void rig_init(rig_t *r, bool two_wire, uint32_t start_tick) {
	memset(r, 0, sizeof(*r));
	params_defaults(&r->p);
	r->p.pas_magnets = MAGNETS;
	input_map_init(&r->map, &r->p);
	pas_init(&r->pas);
	r->cfg = (sampler_cfg_t){ .debounce_samples = 3, .active_high = true };
	sampler_pulse_init(&r->one);
	sampler_quad_init(&r->quad);
	r->two_wire = two_wire;
	r->status = SIGNAL_OK;
	r->tick = start_tick;
	r->now_ms = 1000;
	r->seed = 12345;
}

static float period_samples(float rpm) {
	return 60.0f * 1e6f / (float)SAMPLER_TICK_US / (rpm * MAGNETS);
}

static int rand_jitter(rig_t *r) {
	r->seed = r->seed * 1103515245u + 12345u;
	return (int)((r->seed >> 16) % (uint32_t)(2 * r->jitter + 1)) - r->jitter;
}

static void schedule_edge(rig_t *r) {
	float at = (float)(r->pulses + 1) * period_samples(r->rpm) + 0.5;
	int j = r->jitter > 0 ? rand_jitter(r) : 0;
	r->next_edge = r->base_tick + (uint32_t)at + (uint32_t)j;
}

static void rig_set_rpm(rig_t *r, float rpm) {
	r->rpm = rpm;
	if (!r->two_wire && rpm > 0.0) {
		// The new period counts from the last pulse, as a crank changing speed would.
		bool recent = r->pulsed && (float)(r->tick - r->last_pulse) < period_samples(rpm);
		r->base_tick = recent ? r->last_pulse : r->tick;
		r->pulses = 0;
		schedule_edge(r);
		if ((int32_t)(r->next_edge - r->tick) <= 0) {
			r->base_tick = r->tick;
			schedule_edge(r);
		}
	}
}

static void rig_sample(rig_t *r) {
	uint32_t t = ++r->tick;
	if (r->two_wire) {
		r->pos += r->rpm * MAGNETS / 60.0 / (1e6f / (float)SAMPLER_TICK_US);
		// Kept in 0..1, so float precision doesn't drift over a long run.
		r->pos -= floorf(r->pos);
		float f = r->pos;
		sampler_quad_step(&r->quad, &r->cfg, f < 0.5, f >= 0.25 && f < 0.75, t);
		return;
	}
	if (r->rpm > 0.0 && t == r->next_edge) {
		r->pulse_end = t + (uint32_t)(period_samples(r->rpm) / 2.0);
		r->pulses++;
		r->last_pulse = t;
		r->pulsed = true;
		schedule_edge(r);
	}
	sampler_digital_step(&r->one, &r->cfg, (int32_t)(r->pulse_end - t) > 0, t);
}

// One control tick.
static void rig_tick(rig_t *r) {
	for (int i = 0; i < SAMPLES_PER_MS; i++) {
		rig_sample(r);
	}
	pin_samples_t samples = { .tick = r->tick };
	pin_sample_t *pin = &samples.pins[r->map.pas];
	pin->role = PARAMS_PIN_ROLE_PAS_A;
	sampler_pulse_take(r->two_wire ? &r->quad.out : &r->one.out, &pin->pulse);
	r->edges += pin->pulse.edge_count;
	sensor_inputs_t in;
	input_map_read(&r->map, &samples, 3.3f, &in);
	in.pas.status = r->status;
	pas_step(&r->pas, &r->p, &in.pas, ++r->now_ms);
}

static void rig_run(rig_t *r, uint32_t ms) {
	for (uint32_t i = 0; i < ms; i++) {
		rig_tick(r);
	}
}

static bool pedalling(const rig_t *r) {
	return signal_ok(&r->pas.pedalling, r->now_ms, 0) && r->pas.pedalling.value == 1.0f;
}

// Runs ms ticks and checks every one: OK cadence within 1% of rpm, pedalling, forward.
static void check_steady(rig_t *r, float rpm, uint32_t ms) {
	float lo = 1e9f, hi = 0.0;
	bool always = true;
	for (uint32_t i = 0; i < ms; i++) {
		rig_tick(r);
		CHECK(signal_ok(&r->pas.cadence_rpm, r->now_ms, 0));
		float c = r->pas.cadence_rpm.value;
		lo = c < lo ? c : lo;
		hi = c > hi ? c : hi;
		always = always && pedalling(r) && r->pas.direction == PAS_DIRECTION_FORWARD;
	}
	CHECK_NEAR(lo, rpm, rpm * 0.01);
	CHECK_NEAR(hi, rpm, rpm * 0.01);
	CHECK(always);
}

static void test_steady_cadence_one_wire(void) {
	const float rpms[] = { 60.0, 90.0, 120.0 };
	for (unsigned i = 0; i < 3; i++) {
		rig_t r;
		// 90 rpm also crosses the sampler tick's wrap.
		rig_init(&r, false, i == 1 ? UINT32_MAX - 20000 : 0);
		rig_set_rpm(&r, rpms[i]);
		rig_run(&r, 1000);
		check_steady(&r, rpms[i], 2000);
		CHECK(!r.pas.over_max_cadence);
	}
}

static void test_steady_cadence_two_wire(void) {
	const float rpms[] = { 60.0, 90.0, 120.0 };
	for (unsigned i = 0; i < 3; i++) {
		rig_t r;
		rig_init(&r, true, 0);
		rig_set_rpm(&r, rpms[i]);
		rig_run(&r, 1000);
		check_steady(&r, rpms[i], 2000);
	}
}

static void test_jitter_of_one_sample_on_every_edge(void) {
	const float rpms[] = { 60.0, 90.0, 120.0 };
	for (unsigned i = 0; i < 3; i++) {
		rig_t r;
		rig_init(&r, false, 0);
		r.jitter = 1;
		rig_set_rpm(&r, rpms[i]);
		rig_run(&r, 1000);
		check_steady(&r, rpms[i], 3000);
	}
}

static void test_start_threshold(void) {
	rig_t r;
	rig_init(&r, false, 0);
	r.p.pas_start_pulses = 9;
	rig_tick(&r);
	CHECK(!pedalling(&r) && r.pas.direction == PAS_DIRECTION_UNKNOWN);
	rig_set_rpm(&r, 60.0);
	bool early = false;
	while (r.edges < 9 && r.now_ms < 5000) {
		rig_tick(&r);
		early = early || (pedalling(&r) && r.edges < 9);
	}
	CHECK(!early);
	CHECK(r.edges == 9);
	CHECK(pedalling(&r));
	CHECK(r.pas.direction == PAS_DIRECTION_FORWARD);
}

// No pulse for the stop delay ends pedalling, and a restart needs the start threshold again.
static void test_stop_delay(void) {
	rig_t r;
	rig_init(&r, false, 0);
	r.p.pas_cadence_min_rpm = 0.0f; // only the stop delay can end it
	r.p.pas_stop_delay_ms = 400;
	rig_set_rpm(&r, 60.0);
	rig_run(&r, 2000);
	CHECK(pedalling(&r));

	rig_set_rpm(&r, 0.0);
	rig_tick(&r); // a pulse that had just started still debounces
	uint32_t last_edge = r.one.out.last_edge_tick;
	while (pedalling(&r) && r.now_ms < 10000) {
		rig_tick(&r);
	}
	uint32_t stopped_after_ticks = r.tick - last_edge;
	CHECK(stopped_after_ticks > 4000 && stopped_after_ticks <= 4000 + SAMPLES_PER_MS);
	CHECK_NEAR(r.pas.cadence_rpm.value, 0.0, 0.0);

	rig_run(&r, 1000);
	uint32_t edges = r.edges;
	rig_set_rpm(&r, 60.0);
	bool early = false;
	while (r.edges < edges + r.p.pas_start_pulses && r.now_ms < 20000) {
		rig_tick(&r);
		early = early || (pedalling(&r) && r.edges < edges + r.p.pas_start_pulses);
		// The gap before the restart isn't a period.
		CHECK(r.pas.cadence_rpm.value < 61.0f);
	}
	CHECK(!early);
	CHECK(pedalling(&r));
}

static void test_minimum_cadence(void) {
	rig_t r;
	rig_init(&r, false, 0);
	r.p.pas_cadence_min_rpm = 15.0f;
	r.p.pas_stop_delay_ms = 1000;

	// 10 rpm: pulses within the stop delay, but too slow to start.
	rig_set_rpm(&r, 10.0);
	bool ever = false;
	for (int i = 0; i < 5000; i++) {
		rig_tick(&r);
		ever = ever || pedalling(&r);
	}
	CHECK(!ever);
	CHECK_NEAR(r.pas.cadence_rpm.value, 10.0, 0.5);

	// Stopping the crank ends pedalling once the time since the last pulse
	// means less than 15 rpm (111 ms at 36 magnets), long before the stop delay.
	rig_set_rpm(&r, 60.0);
	rig_run(&r, 1000);
	CHECK(pedalling(&r));
	rig_set_rpm(&r, 0.0);
	rig_tick(&r); // a pulse that had just started still debounces
	uint32_t last_edge = r.one.out.last_edge_tick;
	while (pedalling(&r) && r.now_ms < 20000) {
		rig_tick(&r);
	}
	uint32_t ms = (r.tick - last_edge) / SAMPLES_PER_MS;
	CHECK(ms >= 111 && ms <= 113);
	CHECK(r.pas.cadence_rpm.value < 15.0f);
}

static void test_two_wire_backward(void) {
	rig_t r;
	rig_init(&r, true, 0);
	rig_set_rpm(&r, 60.0);
	rig_run(&r, 1000);
	CHECK(pedalling(&r) && r.pas.direction == PAS_DIRECTION_FORWARD);

	rig_set_rpm(&r, -60.0);
	// One backward cycle (27.8 ms at 60 rpm) plus the half cycle undoing the last forward one.
	rig_run(&r, 50);
	CHECK(!pedalling(&r));
	CHECK(r.pas.direction == PAS_DIRECTION_BACKWARD);
	bool ever = false;
	for (int i = 0; i < 2000; i++) {
		rig_tick(&r);
		ever = ever || pedalling(&r) || r.pas.direction != PAS_DIRECTION_BACKWARD || r.pas.cadence_rpm.value != 0.0f;
	}
	CHECK(!ever);
	CHECK(signal_ok(&r.pas.cadence_rpm, r.now_ms, 0));

	// Forward again: the start threshold counts from zero.
	rig_set_rpm(&r, 60.0);
	uint32_t edges = r.edges;
	bool early = false;
	while (r.edges < edges + r.p.pas_start_pulses && r.now_ms < 20000) {
		rig_tick(&r);
		early = early || (pedalling(&r) && r.edges < edges + r.p.pas_start_pulses);
	}
	CHECK(!early);
	rig_run(&r, 30);
	CHECK(pedalling(&r) && r.pas.direction == PAS_DIRECTION_FORWARD);
}

// A backward pulse stops pedalling even if a forward one followed in the same tick.
static void test_backward_pulse_inside_a_forward_tick(void) {
	params_t p;
	params_defaults(&p);
	pas_t pas;
	pas_init(&pas);
	pulse_input_t in = { .status = SIGNAL_OK, .forward_pulses = 20, .period_us = 27800 };
	pas_step(&pas, &p, &in, 1);
	CHECK(pas.pedalling.value == 1.0f);
	in.forward_pulses = 1;
	in.backward_pulses = 1;
	pas_step(&pas, &p, &in, 2);
	CHECK(pas.pedalling.status == SIGNAL_OK && pas.pedalling.value == 0.0f && pas.cadence_rpm.value == 0.0f);
	CHECK(pas.direction == PAS_DIRECTION_FORWARD);
}

static void test_max_cadence_cut_with_hysteresis(void) {
	rig_t r;
	rig_init(&r, false, 0);
	r.p.pas_cadence_max_rpm = 150.0f;
	r.p.pas_cadence_max_hysteresis_rpm = 10.0f;

	rig_set_rpm(&r, 145.0);
	rig_run(&r, 1000);
	CHECK(!r.pas.over_max_cadence);
	rig_set_rpm(&r, 156.0);
	rig_run(&r, 500);
	CHECK(r.pas.over_max_cadence);
	CHECK(pedalling(&r)); // the cut is the assist's job, not pedalling's
	rig_set_rpm(&r, 145.0);
	bool cleared = false;
	for (int i = 0; i < 1000; i++) {
		rig_tick(&r);
		cleared = cleared || !r.pas.over_max_cadence;
	}
	CHECK(!cleared); // between 140 and 150 it holds
	rig_set_rpm(&r, 135.0);
	rig_run(&r, 500);
	CHECK(!r.pas.over_max_cadence);

	// Stopping clears it too.
	rig_set_rpm(&r, 160.0);
	rig_run(&r, 500);
	CHECK(r.pas.over_max_cadence);
	rig_set_rpm(&r, 0.0);
	rig_run(&r, 500);
	CHECK(!r.pas.over_max_cadence);
}

static void test_absent_and_invalid(void) {
	rig_t r;
	rig_init(&r, false, 0);
	rig_set_rpm(&r, 60.0);
	rig_run(&r, 1000);
	CHECK(pedalling(&r));

	r.status = SIGNAL_INVALID;
	rig_tick(&r);
	CHECK(r.pas.cadence_rpm.status == SIGNAL_INVALID && r.pas.pedalling.status == SIGNAL_INVALID);
	CHECK(r.pas.cadence_rpm.t_ms == r.now_ms);
	CHECK(r.pas.direction == PAS_DIRECTION_UNKNOWN && !r.pas.over_max_cadence);

	r.status = SIGNAL_ABSENT;
	rig_tick(&r);
	CHECK(r.pas.cadence_rpm.status == SIGNAL_ABSENT && r.pas.pedalling.status == SIGNAL_ABSENT);

	// Back to a sensor that is read: the start threshold applies again.
	r.status = SIGNAL_OK;
	rig_tick(&r);
	CHECK(signal_ok(&r.pas.cadence_rpm, r.now_ms, 0) && !pedalling(&r));

	pulse_input_t in = { .status = 200 };
	pas_step(&r.pas, &r.p, &in, r.now_ms);
	CHECK(r.pas.pedalling.status == SIGNAL_INVALID);
	in.status = SIGNAL_OK;
	pas_step(&r.pas, NULL, &in, r.now_ms);
	CHECK(r.pas.pedalling.status == SIGNAL_INVALID);
	pas_step(&r.pas, &r.p, NULL, r.now_ms);
	CHECK(r.pas.pedalling.status == SIGNAL_INVALID);
	r.p.pas_magnets = 0;
	pas_step(&r.pas, &r.p, &in, r.now_ms);
	CHECK(r.pas.cadence_rpm.status == SIGNAL_INVALID);
	pas_step(NULL, &r.p, &in, r.now_ms);
	pas_init(NULL);
}

static void test_core_step_wiring(void) {
	params_t p;
	params_defaults(&p);
	core_state_t state;
	core_init(&state);
	CHECK(state.pas.cadence_rpm.status == SIGNAL_ABSENT);
	core_inputs_t in = { .params = &p, .now_ms = 5 };
	core_outputs_t out;
	in.sensors.pas = (pulse_input_t){ .status = SIGNAL_OK, .forward_pulses = 1, .period_us = 27800, .age_us = 1000 };
	core_step(&state, &in, &out); // 60 rpm at 36 magnets
	CHECK(signal_ok(&state.pas.cadence_rpm, 5, 0));
	CHECK_NEAR(state.pas.cadence_rpm.value, 60.0, 0.3);
	CHECK(state.pas.direction == PAS_DIRECTION_FORWARD);
	CHECK(out.phase_current_a == 0.0f);

	in.sensors.pas.status = SIGNAL_INVALID;
	core_step(&state, &in, &out);
	CHECK(state.pas.cadence_rpm.status == SIGNAL_INVALID && state.pas.pedalling.status == SIGNAL_INVALID);
	in.sensors.pas.status = SIGNAL_ABSENT;
	core_step(&state, &in, &out);
	CHECK(state.pas.cadence_rpm.status == SIGNAL_ABSENT);
	in.params = NULL;
	core_step(&state, &in, &out);
	CHECK(state.pas.cadence_rpm.status == SIGNAL_INVALID);
}

void run_pas_tests(void) {
	RUN_TEST(test_steady_cadence_one_wire);
	RUN_TEST(test_steady_cadence_two_wire);
	RUN_TEST(test_jitter_of_one_sample_on_every_edge);
	RUN_TEST(test_start_threshold);
	RUN_TEST(test_stop_delay);
	RUN_TEST(test_minimum_cadence);
	RUN_TEST(test_two_wire_backward);
	RUN_TEST(test_backward_pulse_inside_a_forward_tick);
	RUN_TEST(test_max_cadence_cut_with_hysteresis);
	RUN_TEST(test_absent_and_invalid);
	RUN_TEST(test_core_step_wiring);
}
