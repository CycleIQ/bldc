#include "test.h"

#include "core/core.h"
#include "core/input_map.h"
#include "core/sampler.h"
#include "core/wheel.h"

#include <stdint.h>
#include <string.h>

#define SAMPLES_PER_MS (1000 / SAMPLER_TICK_US)
#define NTC_THRESHOLD_ADC 200

// Drives the real sampler at 10 kHz from a turning wheel and steps wheel once
// per millisecond, as the control tick does. A magnet is over the sensor for
// the first fifth of each pulse interval. ntc: the pulse comes through the NTC
// + wheel pulse channel (the line drops to near 0 V), otherwise a digital pin.
typedef struct {
	params_t p;
	wheel_t wheel;
	sampler_cfg_t cfg;
	sampler_pulse_t digital;
	sampler_ntc_pulse_t ntc_ch;
	bool ntc;
	uint8_t status; // signal_status_t the sensor input gets
	input_map_t map;
	uint32_t tick;
	uint32_t now_ms;
	float kph;
	float pos; // in pulse intervals, kept in 0..1
} rig_t;

static void rig_init(rig_t *r, uint8_t ppr, bool ntc, uint32_t start_tick) {
	memset(r, 0, sizeof(*r));
	params_defaults(&r->p);
	r->p.wheel_pulses_per_rev = ppr;
	wheel_init(&r->wheel);
	r->cfg = (sampler_cfg_t){ .threshold_adc = NTC_THRESHOLD_ADC, .guard_ticks = 20, .debounce_samples = 3 };
	sampler_pulse_init(&r->digital);
	sampler_ntc_pulse_init(&r->ntc_ch);
	r->ntc = ntc;
	r->status = SIGNAL_OK;
	input_map_init(&r->map, &r->p);
	r->tick = start_tick;
	r->now_ms = 1000;
	r->pos = 0.5;
}

static void rig_tick(rig_t *r) {
	for (int i = 0; i < SAMPLES_PER_MS; i++) {
		uint32_t t = ++r->tick;
		float m_per_tick = r->kph / 3.6 * (float)SAMPLER_TICK_US * 1e-6;
		r->pos += m_per_tick * r->p.wheel_pulses_per_rev / ((float)r->p.wheel_circumference_mm / 1000.0);
		r->pos -= floorf(r->pos);
		bool magnet = r->pos < 0.2;
		if (r->ntc) {
			sampler_ntc_pulse_step(&r->ntc_ch, &r->cfg, magnet ? 50 : 2000, t);
		} else {
			sampler_digital_step(&r->digital, &r->cfg, magnet, t);
		}
	}
	pin_samples_t samples = { .tick = r->tick };
	pin_sample_t *pin = &samples.pins[r->map.wheel];
	pin->role = PARAMS_PIN_ROLE_MOTOR_NTC_WHEEL;
	sampler_pulse_take(r->ntc ? &r->ntc_ch.pulse.out : &r->digital.out, &pin->pulse);
	sensor_inputs_t in;
	input_map_read(&r->map, &samples, 3.3f, &in);
	in.wheel.status = r->status;
	wheel_step(&r->wheel, &r->p, &in.wheel, ++r->now_ms);
}

static void rig_run(rig_t *r, uint32_t ms) {
	for (uint32_t i = 0; i < ms; i++) {
		rig_tick(r);
	}
}

static uint32_t interval_ms(const rig_t *r, float kph) {
	return (uint32_t)((float)r->p.wheel_circumference_mm / r->p.wheel_pulses_per_rev / (kph / 3.6) + 1.0);
}

// Settles over three pulses, then checks every tick of three more: OK and within 1%.
static void check_steady(uint8_t ppr, bool ntc, float kph, uint32_t start_tick) {
	rig_t r;
	rig_init(&r, ppr, ntc, start_tick);
	r.kph = kph;
	uint32_t interval = interval_ms(&r, kph);
	rig_run(&r, 3 * interval);
	float lo = 1e9f, hi = 0.0f;
	bool ok = true;
	for (uint32_t i = 0; i < 3 * interval; i++) {
		rig_tick(&r);
		ok = ok && signal_ok(&r.wheel.speed_kph, r.now_ms, 0) && r.wheel.pulse_age_ms <= interval;
		float v = r.wheel.speed_kph.value;
		lo = v < lo ? v : lo;
		hi = v > hi ? v : hi;
	}
	CHECK(ok);
	CHECK_NEAR(lo, kph, kph * 0.01);
	CHECK_NEAR(hi, kph, kph * 0.01);
}

static void test_steady_speed_one_pulse_per_rev(void) {
	const float speeds[] = { 5.0, 10.0, 25.0, 45.0, 60.0 };
	for (size_t i = 0; i < sizeof(speeds) / sizeof(speeds[0]); i++) {
		check_steady(1, false, speeds[i], 0);
		check_steady(1, true, speeds[i], 0);
	}
}

static void test_steady_speed_six_pulses_per_rev(void) {
	const float speeds[] = { 5.0, 10.0, 25.0, 45.0, 60.0 };
	for (size_t i = 0; i < sizeof(speeds) / sizeof(speeds[0]); i++) {
		check_steady(6, false, speeds[i], 0);
		check_steady(6, true, speeds[i], 0);
	}
	check_steady(6, false, 30.0, UINT32_MAX - 20000); // crosses the sampler tick wrap
}

// The first pulse has no period, so speed starts at the second.
static void test_first_pulse_reads_zero(void) {
	rig_t r;
	rig_init(&r, 1, false, 0);
	rig_run(&r, 100);
	CHECK(signal_ok(&r.wheel.speed_kph, r.now_ms, 0) && r.wheel.speed_kph.value == 0.0f);
	CHECK(r.wheel.pulse_age_ms == WHEEL_NO_PULSE_MS);
	r.kph = 20.0;
	bool zero_until_second = true;
	uint32_t interval = interval_ms(&r, 20.0);
	for (uint32_t i = 0; i < interval; i++) { // the magnet arrives half an interval in
		rig_tick(&r);
		zero_until_second = zero_until_second && r.wheel.speed_kph.value == 0.0f;
	}
	CHECK(zero_until_second && r.wheel.pulse_age_ms < interval);
	rig_run(&r, interval);
	CHECK_NEAR(r.wheel.speed_kph.value, 20.0, 0.2);
}

// Every pulse is counted once, through stops and while the speed reads 0.
static void test_pulse_count(void) {
	rig_t r;
	rig_init(&r, 6, true, UINT32_MAX - 20000);
	CHECK(r.wheel.pulse_count == 0);
	r.kph = 20.0f;
	uint32_t interval = interval_ms(&r, 20.0f); // 66 ms
	rig_run(&r, 50 * interval);
	uint32_t moving = r.wheel.pulse_count;
	CHECK(moving >= 49 && moving <= 50);
	r.kph = 0.0f;
	rig_run(&r, 5000);
	CHECK(r.wheel.pulse_count == moving && r.wheel.speed_kph.value == 0.0f);
	r.kph = 1.0f; // below the minimum speed, still counted
	rig_run(&r, 60000);
	CHECK(r.wheel.speed_kph.value == 0.0f);
	CHECK(r.wheel.pulse_count - moving >= 45 && r.wheel.pulse_count - moving <= 46); // 60 s at 1 km/h: 45.5 pulses

	uint32_t before = r.wheel.pulse_count;
	pulse_input_t in = { .status = SIGNAL_INVALID, .forward_pulses = 3, .age_us = INPUT_NO_PULSE };
	wheel_step(&r.wheel, &r.p, &in, r.now_ms);
	in.status = SIGNAL_ABSENT;
	wheel_step(&r.wheel, &r.p, &in, r.now_ms);
	CHECK(r.wheel.pulse_count == before);
	r.wheel.pulse_count = UINT32_MAX;
	in.status = SIGNAL_OK;
	wheel_step(&r.wheel, &r.p, &in, r.now_ms);
	CHECK(r.wheel.pulse_count == 2);
}

static void test_decay_after_a_stop(void) {
	rig_t r;
	rig_init(&r, 1, false, 0);
	r.kph = 20.0;
	uint32_t interval = interval_ms(&r, 20.0); // 396 ms
	rig_run(&r, 3 * interval);
	// Stop right after a pulse: the magnet stays off the sensor.
	while (r.wheel.pulse_age_ms != 0) {
		rig_tick(&r);
	}
	r.kph = 0.0;
	r.pos = 0.5;
	float prev = r.wheel.speed_kph.value;
	bool falling = true;
	uint32_t zero_at = 0;
	for (uint32_t ms = 1; ms <= 5000; ms++) {
		rig_tick(&r);
		CHECK(r.wheel.speed_kph.status == SIGNAL_OK);
		float v = r.wheel.speed_kph.value;
		falling = falling && v <= prev;
		prev = v;
		if (ms == interval / 2) {
			CHECK_NEAR(v, 20.0, 0.2); // not yet overdue
		}
		if (ms == 2 * interval) {
			CHECK_NEAR(v, 10.0, 0.1); // as if a pulse arrived now
			CHECK(r.wheel.pulse_age_ms == ms);
		}
		if (v == 0.0f && zero_at == 0) {
			zero_at = ms;
		}
	}
	CHECK(falling);
	// 2200 mm at 2 km/h is 3960 ms.
	CHECK(zero_at >= 3958 && zero_at <= 3962);
	CHECK(r.wheel.pulse_age_ms == 5000);
}

static void test_minimum_speed(void) {
	rig_t r;
	rig_init(&r, 6, false, 0);
	r.kph = 1.5;
	rig_run(&r, 10000);
	bool zero = true;
	for (int i = 0; i < 3000; i++) {
		rig_tick(&r);
		zero = zero && signal_ok(&r.wheel.speed_kph, r.now_ms, 0) && r.wheel.speed_kph.value == 0.0f;
	}
	CHECK(zero);
	check_steady(6, false, 2.5, 0);
}

static void test_absent_and_invalid(void) {
	rig_t r;
	rig_init(&r, 1, false, 0);
	r.kph = 20.0;
	rig_run(&r, 2000);
	CHECK(signal_ok(&r.wheel.speed_kph, r.now_ms, 0) && r.wheel.speed_kph.value > 19.0f);

	r.status = SIGNAL_INVALID;
	rig_tick(&r);
	CHECK(r.wheel.speed_kph.status == SIGNAL_INVALID && r.wheel.speed_kph.t_ms == r.now_ms);
	CHECK(r.wheel.pulse_age_ms == WHEEL_NO_PULSE_MS);

	r.status = SIGNAL_ABSENT;
	rig_tick(&r);
	CHECK(r.wheel.speed_kph.status == SIGNAL_ABSENT && r.wheel.pulse_age_ms == WHEEL_NO_PULSE_MS);

	r.status = SIGNAL_OK;
	rig_tick(&r);
	CHECK(signal_ok(&r.wheel.speed_kph, r.now_ms, 0) && r.wheel.speed_kph.value > 19.0f);

	pulse_input_t in = { .status = 200 };
	wheel_step(&r.wheel, &r.p, &in, r.now_ms);
	CHECK(r.wheel.speed_kph.status == SIGNAL_INVALID);
	in.status = SIGNAL_OK;
	wheel_step(&r.wheel, NULL, &in, r.now_ms);
	CHECK(r.wheel.speed_kph.status == SIGNAL_INVALID);
	wheel_step(&r.wheel, &r.p, NULL, r.now_ms);
	CHECK(r.wheel.speed_kph.status == SIGNAL_INVALID);
	r.p.wheel_pulses_per_rev = 0;
	wheel_step(&r.wheel, &r.p, &in, r.now_ms);
	CHECK(r.wheel.speed_kph.status == SIGNAL_INVALID);
	wheel_step(NULL, &r.p, &in, r.now_ms);
	wheel_init(NULL);
}

static void test_core_step_wiring(void) {
	params_t p;
	params_defaults(&p);
	core_state_t state;
	core_init(&state);
	CHECK(state.wheel.speed_kph.status == SIGNAL_ABSENT && state.wheel.pulse_age_ms == WHEEL_NO_PULSE_MS);
	core_inputs_t in = { .params = &p, .now_ms = 5 };
	core_outputs_t out;
	in.sensors.wheel = (pulse_input_t){ .status = SIGNAL_OK, .forward_pulses = 1, .period_us = 316800, .age_us = 1000 };
	core_step(&state, &in, &out); // 25 km/h at 2200 mm, 1 pulse per revolution
	CHECK(signal_ok(&state.wheel.speed_kph, 5, 0));
	CHECK_NEAR(state.wheel.speed_kph.value, 25.0, 0.01);
	CHECK(state.wheel.pulse_age_ms == 1 && state.wheel.pulse_count == 1);
	CHECK(out.phase_current_a == 0.0f);

	in.sensors.wheel.status = SIGNAL_INVALID;
	core_step(&state, &in, &out);
	CHECK(state.wheel.speed_kph.status == SIGNAL_INVALID);
	in.sensors.wheel.status = SIGNAL_ABSENT;
	core_step(&state, &in, &out);
	CHECK(state.wheel.speed_kph.status == SIGNAL_ABSENT);
	in.params = NULL;
	core_step(&state, &in, &out);
	CHECK(state.wheel.speed_kph.status == SIGNAL_INVALID);
}

void run_wheel_tests(void) {
	RUN_TEST(test_steady_speed_one_pulse_per_rev);
	RUN_TEST(test_steady_speed_six_pulses_per_rev);
	RUN_TEST(test_first_pulse_reads_zero);
	RUN_TEST(test_pulse_count);
	RUN_TEST(test_decay_after_a_stop);
	RUN_TEST(test_minimum_speed);
	RUN_TEST(test_absent_and_invalid);
	RUN_TEST(test_core_step_wiring);
}
