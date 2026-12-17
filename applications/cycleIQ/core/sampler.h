/*
 * sampler: the per-sample logic of the 10 kHz TIM7 input ISR (hal_sampler).
 *
 * Integer only and constant time per call, so the ISR can run it. Time is the
 * ISR's sample counter (100 us ticks, wraps). See docs/architecture.md,
 * "Input capture"; the tests document the behaviour.
 */
#ifndef CYCLEIQ_CORE_SAMPLER_H
#define CYCLEIQ_CORE_SAMPLER_H

#include <stdbool.h>
#include <stdint.h>

#define SAMPLER_TICK_US 100
// An edge older than this is forgotten (has_edge false), so neither a
// consumer's age nor the next period can be fooled by the tick wrap.
#define SAMPLER_EDGE_MAX_AGE_TICKS (1UL << 30)

// Set at BOOT from the parameters; the ISR never converts units.
typedef struct {
	uint16_t threshold_adc;   // analog-threshold and NTC + pulse: active below this
	uint16_t guard_ticks;     // NTC + pulse: no temperature samples this long after a pulse ends
	uint8_t debounce_samples; // a level counts once held this many samples; 0 acts as 1
	bool active_high;         // digital: the active level (pulse start) is high
} sampler_cfg_t;

// What the control thread reads once per tick.
typedef struct {
	uint32_t edge_count;         // forward (or undirected) edges since the last take
	uint32_t reverse_edge_count; // quadrature: backward edges since the last take
	uint32_t last_edge_tick;     // valid only if has_edge
	uint32_t last_period_ticks;  // between the last two edges in the same direction; 0 if none
	int8_t direction;            // quadrature: +1 forward, -1 backward; 0 otherwise
	bool has_edge;
} sampler_pulse_out_t;

typedef struct {
	uint32_t sum; // ADC counts since the last take
	uint16_t n;   // samples in sum; stops growing at UINT16_MAX
} sampler_analog_t;

typedef struct {
	uint8_t level; // debounced level, or SAMPLER_LEVEL_UNKNOWN until first held
	uint8_t candidate;
	uint8_t count;
} sampler_debounce_t;

typedef struct {
	sampler_debounce_t db;
	sampler_pulse_out_t out;
} sampler_pulse_t;

typedef struct {
	sampler_debounce_t a;
	sampler_debounce_t b;
	int8_t steps; // net quarter steps since the last edge, -3..3
	sampler_pulse_out_t out;
} sampler_quad_t;

typedef struct {
	sampler_pulse_t pulse;
	sampler_analog_t temp;
	uint32_t pulse_end_tick;
	bool guarding;
} sampler_ntc_pulse_t;

#define SAMPLER_LEVEL_UNKNOWN 0xFF

void sampler_pulse_init(sampler_pulse_t *ch);
void sampler_quad_init(sampler_quad_t *ch);
void sampler_analog_init(sampler_analog_t *ch);
void sampler_ntc_pulse_init(sampler_ntc_pulse_t *ch);

// Step functions: one call per channel per sample. A NULL argument does
// nothing. The first level is only adopted once held for the debounce count,
// without an edge, so a pin that is already active at start isn't a pulse.
void sampler_digital_step(sampler_pulse_t *ch, const sampler_cfg_t *cfg, bool level, uint32_t tick);
void sampler_analog_threshold_step(sampler_pulse_t *ch, const sampler_cfg_t *cfg, uint16_t adc, uint32_t tick);
void sampler_quad_step(sampler_quad_t *ch, const sampler_cfg_t *cfg, bool a, bool b, uint32_t tick);
void sampler_analog_step(sampler_analog_t *ch, uint16_t adc);
void sampler_ntc_pulse_step(sampler_ntc_pulse_t *ch, const sampler_cfg_t *cfg, uint16_t adc, uint32_t tick);

// The hand-off. The caller holds the lock the ISR is excluded by. Copies out
// and clears the edge counts and the analog sum and n; last edge, period and
// direction are kept.
void sampler_pulse_take(sampler_pulse_out_t *src, sampler_pulse_out_t *dst);
void sampler_analog_take(sampler_analog_t *src, sampler_analog_t *dst);

#endif
