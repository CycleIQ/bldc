/*
 * batt_limit: the battery loop. Turns the phase and battery targets into one
 * phase current (docs/architecture.md, "Battery current").
 */
#ifndef CYCLEIQ_CORE_BATT_LIMIT_H
#define CYCLEIQ_CORE_BATT_LIMIT_H

#include <stdbool.h>

#include "params.h"

// Zero-initialise to reset.
typedef struct {
	float integral;
	float filtered_a;
	bool filter_ready;
} batt_limit_state_t;

typedef struct {
	float phase_target_a;
	float battery_target_a;
	float duty;              // -1..1
	float overmod_factor;    // VESC's foc_overmod_factor
	float battery_current_a; // unfiltered
} batt_limit_inputs_t;

typedef struct {
	float phase_a;
	bool battery_bound; // the battery target set phase_a, not the phase target
} batt_limit_output_t;

// False for a duty or current that batt_limit_step() can't work with.
bool batt_limit_readings_ok(float duty, float battery_current_a);

// One tick. A NaN target or state gives a NaN, so that it reaches the output check.
batt_limit_output_t batt_limit_step(
		batt_limit_state_t *state, const params_t *params, const batt_limit_inputs_t *in, float tick_s);

#endif
