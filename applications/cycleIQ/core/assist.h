/*
 * assist: gear tables, the speed fade, the ramp and the caps (docs/spec.md,
 * "Gears" and "The command"; docs/architecture.md, "Gears, ramp and caps").
 *
 * A NaN passes through every function here, so that it reaches the output check.
 */
#ifndef CYCLEIQ_CORE_ASSIST_H
#define CYCLEIQ_CORE_ASSIST_H

#include <stdbool.h>
#include <stdint.h>

#include "modes.h"
#include "params.h"

// Gears 1..ASSIST_GEAR_COUNT; gear 0 is no assist.
#define ASSIST_GEAR_COUNT 5
#define ASSIST_FADE_KPH 2.0f

typedef struct {
	float phase_a;
	float battery_a;
} assist_currents_t;

typedef struct {
	assist_currents_t target; // at f = 1
	float ramp_up_a_per_s;
	float ramp_down_a_per_s;
} assist_gear_t;

// gear is 0..ASSIST_GEAR_COUNT. Gear 0 ramps down at gear 1's rate.
assist_gear_t assist_gear(const params_t *params, mode_id_t mode, mode_ride_t ride, uint8_t gear);

// gear with each target lowered to max's where that is lower, so it never adds current.
assist_gear_t assist_gear_at_most(assist_gear_t gear, const assist_gear_t *max);

// 1 up to ASSIST_FADE_KPH below the limit, then linear to 0 at the limit.
float assist_fade(float speed_kph, float limit_kph);

// Moves ramped one tick towards scale (0..1) times the gear's target, and holds it at the caps.
// Returns true when caps->battery_a clamped ramped->battery_a below the uncapped ramp step.
bool assist_step(
		assist_currents_t *ramped, const assist_gear_t *gear, float scale, const assist_currents_t *caps, float tick_s);

#endif
