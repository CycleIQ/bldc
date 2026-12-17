#include "test.h"

#include "core/sampler.h"

#include <stdint.h>
#include <string.h>

// Defaults from the architecture: 3-sample debounce, threshold about 5% of a
// 12-bit full scale, a 2 ms (20-sample) guard window.
static const sampler_cfg_t cfg = {
	.threshold_adc = 205,
	.guard_ticks = 20,
	.debounce_samples = 3,
	.active_high = false,
};

#define ADC_NTC 2000 // a warm thermistor, well above the threshold
#define ADC_PULSE 0  // the magnet pulls the line to 0 V

// Holds a digital level for n samples from *tick on.
static void digital_hold(sampler_pulse_t *ch, bool level, uint32_t n, uint32_t *tick) {
	for (uint32_t i = 0; i < n; i++) {
		sampler_digital_step(ch, &cfg, level, (*tick)++);
	}
}

static void ntc_hold(sampler_ntc_pulse_t *ch, uint16_t adc, uint32_t n, uint32_t *tick) {
	for (uint32_t i = 0; i < n; i++) {
		sampler_ntc_pulse_step(ch, &cfg, adc, (*tick)++);
	}
}

static void quad_hold(sampler_quad_t *ch, bool a, bool b, uint32_t n, uint32_t *tick) {
	for (uint32_t i = 0; i < n; i++) {
		sampler_quad_step(ch, &cfg, a, b, (*tick)++);
	}
}

// One full quadrature cycle, each state held 10 samples. Forward is A leading
// B: 00 -> 10 -> 11 -> 01 -> 00.
static void quad_cycle(sampler_quad_t *ch, bool forward, uint32_t *tick) {
	static const bool fwd[4][2] = { { 1, 0 }, { 1, 1 }, { 0, 1 }, { 0, 0 } };
	static const bool rev[4][2] = { { 0, 1 }, { 1, 1 }, { 1, 0 }, { 0, 0 } };
	for (int i = 0; i < 4; i++) {
		const bool *s = forward ? fwd[i] : rev[i];
		quad_hold(ch, s[0], s[1], 10, tick);
	}
}

static void test_first_level_is_not_an_edge(void) {
	sampler_pulse_t ch;
	sampler_pulse_init(&ch);
	uint32_t tick = 0;
	digital_hold(&ch, false, 10, &tick); // magnet over the sensor at start
	CHECK(ch.db.level == 1);
	CHECK(ch.out.edge_count == 0);
	CHECK(!ch.out.has_edge);

	digital_hold(&ch, true, 10, &tick);
	digital_hold(&ch, false, 10, &tick);
	CHECK(ch.out.edge_count == 1);
}

static void test_bounce_shorter_than_debounce_is_no_edge(void) {
	sampler_pulse_t ch;
	sampler_pulse_init(&ch);
	uint32_t tick = 0;
	digital_hold(&ch, true, 10, &tick);
	for (int i = 0; i < 5; i++) {
		digital_hold(&ch, false, 2, &tick);
		digital_hold(&ch, true, 1, &tick);
	}
	CHECK(ch.out.edge_count == 0);

	digital_hold(&ch, false, 3, &tick); // held for the debounce count
	CHECK(ch.out.edge_count == 1);
	CHECK(ch.out.last_edge_tick == tick - 1);

	// a bounce at the end of the pulse doesn't end it
	digital_hold(&ch, true, 2, &tick);
	digital_hold(&ch, false, 1, &tick);
	CHECK(ch.db.level == 1);
	CHECK(ch.out.edge_count == 1);
}

static void test_active_high_digital(void) {
	sampler_cfg_t high = cfg;
	high.active_high = true;
	sampler_pulse_t ch;
	sampler_pulse_init(&ch);
	uint32_t tick = 0;
	for (int i = 0; i < 5; i++) {
		sampler_digital_step(&ch, &high, false, tick++);
	}
	for (int i = 0; i < 5; i++) {
		sampler_digital_step(&ch, &high, true, tick++);
	}
	CHECK(ch.out.edge_count == 1);
	CHECK(ch.out.last_edge_tick == 7);
}

static void test_periods_are_exact(void) {
	sampler_pulse_t ch;
	sampler_pulse_init(&ch);
	uint32_t tick = 1000;
	digital_hold(&ch, true, 10, &tick);
	const uint32_t periods[] = { 1234, 1234, 777, 50000 };
	digital_hold(&ch, false, 6, &tick);
	CHECK(ch.out.has_edge);
	CHECK(ch.out.last_period_ticks == 0); // one edge has no period
	uint32_t first_edge = ch.out.last_edge_tick;
	for (unsigned i = 0; i < sizeof(periods) / sizeof(periods[0]); i++) {
		digital_hold(&ch, true, periods[i] - 6, &tick);
		digital_hold(&ch, false, 6, &tick);
		CHECK(ch.out.last_period_ticks == periods[i]);
		CHECK(ch.out.last_edge_tick == first_edge + periods[i]);
		first_edge = ch.out.last_edge_tick;
	}
	CHECK(ch.out.edge_count == 5);
	CHECK(ch.out.direction == 0);
}

static void test_take_clears_counts_only(void) {
	sampler_pulse_t ch;
	sampler_pulse_init(&ch);
	uint32_t tick = 0;
	digital_hold(&ch, true, 10, &tick);
	digital_hold(&ch, false, 10, &tick);
	digital_hold(&ch, true, 10, &tick);
	digital_hold(&ch, false, 10, &tick);

	sampler_pulse_out_t got;
	sampler_pulse_take(&ch.out, &got);
	CHECK(got.edge_count == 2);
	CHECK(got.has_edge);
	CHECK(got.last_period_ticks == 20);
	CHECK(ch.out.edge_count == 0);
	CHECK(ch.out.has_edge);
	CHECK(ch.out.last_edge_tick == got.last_edge_tick);
	CHECK(ch.out.last_period_ticks == 20);

	sampler_pulse_take(&ch.out, &got);
	CHECK(got.edge_count == 0);
	CHECK(got.last_period_ticks == 20);

	sampler_analog_t a, a_got;
	sampler_analog_init(&a);
	sampler_analog_step(&a, 100);
	sampler_analog_step(&a, 300);
	sampler_analog_take(&a, &a_got);
	CHECK(a_got.sum == 400 && a_got.n == 2);
	CHECK(a.sum == 0 && a.n == 0);
}

static void test_analog_sum_saturates(void) {
	sampler_analog_t a;
	sampler_analog_init(&a);
	for (uint32_t i = 0; i < 70000; i++) {
		sampler_analog_step(&a, 4095);
	}
	CHECK(a.n == UINT16_MAX);
	CHECK(a.sum == (uint32_t)UINT16_MAX * 4095);
}

static void test_analog_threshold_pulse(void) {
	sampler_pulse_t ch;
	sampler_pulse_init(&ch);
	uint32_t tick = 0;
	for (int i = 0; i < 5; i++) {
		sampler_analog_threshold_step(&ch, &cfg, 3000, tick++);
	}
	// at the threshold is not below it
	for (int i = 0; i < 5; i++) {
		sampler_analog_threshold_step(&ch, &cfg, cfg.threshold_adc, tick++);
	}
	CHECK(ch.out.edge_count == 0);
	// two samples below is a bounce
	sampler_analog_threshold_step(&ch, &cfg, 10, tick++);
	sampler_analog_threshold_step(&ch, &cfg, 10, tick++);
	sampler_analog_threshold_step(&ch, &cfg, 3000, tick++);
	CHECK(ch.out.edge_count == 0);
	for (int i = 0; i < 3; i++) {
		sampler_analog_threshold_step(&ch, &cfg, cfg.threshold_adc - 1, tick++);
	}
	CHECK(ch.out.edge_count == 1);
	CHECK(ch.db.level == 1);
	for (int i = 0; i < 3; i++) {
		sampler_analog_threshold_step(&ch, &cfg, 3000, tick++);
	}
	CHECK(ch.db.level == 0);
}

// 60 km/h on a 2.2 m wheel leaves the magnet over the sensor about 0.6 ms.
static void test_magnet_pass_at_60_kph_is_detected(void) {
	sampler_ntc_pulse_t ch;
	sampler_ntc_pulse_init(&ch);
	uint32_t tick = 0;
	ntc_hold(&ch, ADC_NTC, 100, &tick);
	for (int rev = 0; rev < 3; rev++) {
		ntc_hold(&ch, ADC_PULSE, 6, &tick);
		ntc_hold(&ch, ADC_NTC, 1314, &tick); // 1320 ticks = 132 ms per revolution
	}
	CHECK(ch.pulse.out.edge_count == 3);
	CHECK(ch.pulse.out.last_period_ticks == 1320);

	// a 2-sample dip is noise
	ntc_hold(&ch, ADC_PULSE, 2, &tick);
	ntc_hold(&ch, ADC_NTC, 50, &tick);
	CHECK(ch.pulse.out.edge_count == 3);
}

static void test_guard_window_excludes_settling_samples(void) {
	sampler_ntc_pulse_t ch;
	sampler_ntc_pulse_init(&ch);
	uint32_t tick = 0;
	ntc_hold(&ch, ADC_NTC, 3, &tick); // adopting the first level
	CHECK(ch.temp.n == 1);
	ntc_hold(&ch, ADC_NTC, 9, &tick);
	CHECK(ch.temp.n == 10);
	CHECK(ch.temp.sum == 10 * ADC_NTC);

	sampler_analog_t got;
	sampler_analog_take(&ch.temp, &got);

	// a pulse, then the line settles back through values that must not count
	ntc_hold(&ch, ADC_PULSE, 6, &tick);
	CHECK(ch.pulse.out.edge_count == 1);
	ntc_hold(&ch, 1500, 3, &tick); // the pulse ends on the third of these
	CHECK(ch.pulse.db.level == 0);
	ntc_hold(&ch, 1500, 19, &tick); // rest of the 20-tick guard
	CHECK(ch.temp.n == 0);
	ntc_hold(&ch, ADC_NTC, 10, &tick);
	CHECK(ch.temp.n == 10);
	CHECK(ch.temp.sum == 10 * ADC_NTC);

	// a below-threshold bounce is no pulse and no temperature sample either
	ntc_hold(&ch, ADC_PULSE, 2, &tick);
	CHECK(ch.temp.n == 10);
	ntc_hold(&ch, ADC_NTC, 1, &tick);
	CHECK(ch.temp.n == 11);
	CHECK(ch.pulse.out.edge_count == 1);
}

static void test_ntc_stuck_on_magnet_gives_no_temperature(void) {
	sampler_ntc_pulse_t ch;
	sampler_ntc_pulse_init(&ch);
	uint32_t tick = 0;
	ntc_hold(&ch, ADC_PULSE, 1000, &tick);
	CHECK(ch.temp.n == 0);
	CHECK(ch.pulse.out.edge_count == 0); // already low at start: not a pulse

	ntc_hold(&ch, ADC_NTC, 22, &tick); // end (3) plus the guard window
	CHECK(ch.temp.n == 0);
	ntc_hold(&ch, ADC_NTC, 1, &tick);
	CHECK(ch.temp.n == 1);
}

static void test_quadrature_forward_and_backward(void) {
	sampler_quad_t ch;
	sampler_quad_init(&ch);
	uint32_t tick = 0;
	quad_hold(&ch, 0, 0, 10, &tick);
	quad_cycle(&ch, true, &tick);
	quad_cycle(&ch, true, &tick);
	quad_cycle(&ch, true, &tick);
	CHECK(ch.out.edge_count == 3);
	CHECK(ch.out.reverse_edge_count == 0);
	CHECK(ch.out.direction == 1);
	CHECK(ch.out.last_period_ticks == 40);

	quad_cycle(&ch, false, &tick);
	CHECK(ch.out.direction == -1);
	CHECK(ch.out.reverse_edge_count == 1);
	CHECK(ch.out.last_period_ticks == 0); // the direction changed
	quad_cycle(&ch, false, &tick);
	CHECK(ch.out.reverse_edge_count == 2);
	CHECK(ch.out.last_period_ticks == 40);
	CHECK(ch.out.edge_count == 3);
}

static void test_quadrature_glitches(void) {
	sampler_quad_t ch;
	sampler_quad_init(&ch);
	uint32_t tick = 0;
	quad_hold(&ch, 0, 0, 10, &tick);
	quad_cycle(&ch, true, &tick);
	CHECK(ch.out.edge_count == 1);

	// a glitch on B shorter than the debounce is filtered
	quad_hold(&ch, 1, 0, 10, &tick);
	quad_hold(&ch, 1, 1, 2, &tick);
	quad_hold(&ch, 1, 0, 10, &tick);
	CHECK(ch.steps == 1);

	// a long glitch on B moves a quarter step and back: no edge
	quad_hold(&ch, 1, 1, 5, &tick);
	quad_hold(&ch, 1, 0, 5, &tick);
	CHECK(ch.steps == 1);

	// rocking the pedals around one position is no edge either way
	for (int i = 0; i < 10; i++) {
		quad_hold(&ch, 1, 1, 5, &tick);
		quad_hold(&ch, 0, 1, 5, &tick);
		quad_hold(&ch, 1, 1, 5, &tick);
		quad_hold(&ch, 1, 0, 5, &tick);
	}
	CHECK(ch.out.edge_count == 1);
	CHECK(ch.out.reverse_edge_count == 0);

	// both lines changing in one sample can't be ordered and moves nothing
	quad_hold(&ch, 0, 1, 10, &tick);
	CHECK(ch.steps == 1);
	CHECK(ch.out.edge_count == 1);
}

static void test_tick_wrap(void) {
	sampler_pulse_t ch;
	sampler_pulse_init(&ch);
	uint32_t tick = UINT32_MAX - 1000;
	digital_hold(&ch, true, 10, &tick);
	digital_hold(&ch, false, 10, &tick);
	uint32_t before = ch.out.last_edge_tick;
	digital_hold(&ch, true, 1490, &tick);
	digital_hold(&ch, false, 10, &tick);
	CHECK(ch.out.last_edge_tick < before); // across the wrap
	CHECK(ch.out.last_period_ticks == 1500);

	sampler_quad_t q;
	sampler_quad_init(&q);
	tick = UINT32_MAX - 45;
	quad_hold(&q, 0, 0, 10, &tick);
	quad_cycle(&q, true, &tick);
	before = q.out.last_edge_tick;
	quad_cycle(&q, true, &tick);
	CHECK(q.out.last_edge_tick < before);
	CHECK(q.out.last_period_ticks == 40);
}

static void test_old_edge_is_forgotten(void) {
	sampler_pulse_t ch;
	sampler_pulse_init(&ch);
	uint32_t tick = 0;
	digital_hold(&ch, true, 10, &tick);
	digital_hold(&ch, false, 10, &tick);
	uint32_t edge = ch.out.last_edge_tick;

	sampler_digital_step(&ch, &cfg, true, edge + SAMPLER_EDGE_MAX_AGE_TICKS);
	CHECK(ch.out.has_edge);
	sampler_digital_step(&ch, &cfg, true, edge + SAMPLER_EDGE_MAX_AGE_TICKS + 1);
	CHECK(!ch.out.has_edge);

	// the next edge has no period
	tick = edge + 1000;
	digital_hold(&ch, true, 10, &tick);
	digital_hold(&ch, false, 10, &tick);
	CHECK(ch.out.has_edge);
	CHECK(ch.out.last_period_ticks == 0);
}

static void test_zero_debounce_acts_as_one(void) {
	sampler_cfg_t c = cfg;
	c.debounce_samples = 0;
	sampler_pulse_t ch;
	sampler_pulse_init(&ch);
	sampler_digital_step(&ch, &c, true, 0);
	sampler_digital_step(&ch, &c, false, 1);
	CHECK(ch.out.edge_count == 1);
	CHECK(ch.out.last_edge_tick == 1);
}

static void test_null_arguments(void) {
	sampler_pulse_t p;
	sampler_quad_t q;
	sampler_ntc_pulse_t n;
	sampler_analog_t a;
	sampler_pulse_init(&p);
	sampler_quad_init(&q);
	sampler_ntc_pulse_init(&n);
	sampler_analog_init(&a);

	sampler_pulse_init(NULL);
	sampler_quad_init(NULL);
	sampler_analog_init(NULL);
	sampler_ntc_pulse_init(NULL);
	sampler_digital_step(NULL, &cfg, true, 0);
	sampler_digital_step(&p, NULL, true, 0);
	sampler_analog_threshold_step(NULL, &cfg, 0, 0);
	sampler_analog_threshold_step(&p, NULL, 0, 0);
	sampler_quad_step(NULL, &cfg, true, true, 0);
	sampler_quad_step(&q, NULL, true, true, 0);
	sampler_analog_step(NULL, 0);
	sampler_ntc_pulse_step(NULL, &cfg, 0, 0);
	sampler_ntc_pulse_step(&n, NULL, 0, 0);
	sampler_pulse_take(NULL, &p.out);
	sampler_pulse_take(&p.out, NULL);
	sampler_analog_take(NULL, &a);
	sampler_analog_take(&a, NULL);

	CHECK(p.db.level == SAMPLER_LEVEL_UNKNOWN && p.db.count == 0);
	CHECK(q.a.level == SAMPLER_LEVEL_UNKNOWN && q.a.count == 0);
	CHECK(n.pulse.db.count == 0 && n.temp.n == 0);
}

void run_sampler_tests(void) {
	RUN_TEST(test_first_level_is_not_an_edge);
	RUN_TEST(test_bounce_shorter_than_debounce_is_no_edge);
	RUN_TEST(test_active_high_digital);
	RUN_TEST(test_periods_are_exact);
	RUN_TEST(test_take_clears_counts_only);
	RUN_TEST(test_analog_sum_saturates);
	RUN_TEST(test_analog_threshold_pulse);
	RUN_TEST(test_magnet_pass_at_60_kph_is_detected);
	RUN_TEST(test_guard_window_excludes_settling_samples);
	RUN_TEST(test_ntc_stuck_on_magnet_gives_no_temperature);
	RUN_TEST(test_quadrature_forward_and_backward);
	RUN_TEST(test_quadrature_glitches);
	RUN_TEST(test_tick_wrap);
	RUN_TEST(test_old_edge_is_forgotten);
	RUN_TEST(test_zero_debounce_acts_as_one);
	RUN_TEST(test_null_arguments);
}
