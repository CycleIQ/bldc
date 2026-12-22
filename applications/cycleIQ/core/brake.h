/*
 * brake: the lever levels and the analog brake's voltage -> braking
 * (docs/spec.md, "Inputs and pin roles"). Runs once per control tick; the
 * tests document the behaviour.
 */
#ifndef CYCLEIQ_CORE_BRAKE_H
#define CYCLEIQ_CORE_BRAKE_H

#include <stdbool.h>
#include <stdint.h>

#include "inputs.h"
#include "params.h"
#include "signal.h"

// An analog brake reading within this of either rail is open or shorted. A
// threshold minus hysteresis below it is a bad configuration: INVALID.
#define BRAKE_RAIL_MARGIN_V 0.1f
// An analog brake that gives no samples for longer than this is INVALID.
#define BRAKE_ANALOG_MAX_GAP_MS 10

typedef struct {
	signal_f32_t braking; // 1 or 0; ABSENT without a brake
	float analog_v;       // analog brake voltage of the last tick with samples; 0 without one
	// Internal.
	bool analog_on;
	bool analog_seen;
	uint32_t analog_ms;
} brake_t;

void brake_init(brake_t *brake);

// One tick. Braking on any brake is braking; otherwise any brake that can't be
// read makes the signal INVALID. A NULL brake does nothing; any other NULL is
// INVALID.
void brake_step(brake_t *brake, const params_t *p, const analog_input_t *analog, const brake_levers_input_t *levers,
		uint32_t now_ms);

#endif
