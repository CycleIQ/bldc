/*
 * Per-gear current limit. See docs/architecture.md, "Battery current".
 * Zero-initialise before use and reset on every cut that skips a step.
 */
#ifndef CYCLEIQ_CORE_BATT_LIMIT_H
#define CYCLEIQ_CORE_BATT_LIMIT_H

#include "params.h"
#include "signal.h"

typedef struct {
	float integral;
	float filtered_a;
	bool filter_ready;
} batt_limit_state_t;

typedef struct {
	uint32_t now_ms;
	float phase_target_a;
	float battery_target_a;
	signal_f32_t duty;
	signal_f32_t battery_current_a;
} batt_limit_inputs_t;

typedef enum {
	BATT_LIMIT_CUT,
	BATT_LIMIT_PHASE,
	BATT_LIMIT_BATTERY,
} batt_limit_bound_t;

typedef struct {
	float phase_a;
	batt_limit_bound_t bound;
} batt_limit_output_t;

batt_limit_output_t batt_limit_step(
		batt_limit_state_t *state, const params_t *params, const batt_limit_inputs_t *in, float dt_s);
void batt_limit_reset(batt_limit_state_t *state);

#endif
