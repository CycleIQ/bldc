/*
 * assist: gear tables, the speed fade and the ramp (docs/spec.md, "Gears" and
 * "The command"; docs/architecture.md, "Gears and ramp"). Turns f, gear, mode
 * and speed into ramped phase and battery current targets for batt_limit.
 */
#ifndef CYCLEIQ_CORE_ASSIST_H
#define CYCLEIQ_CORE_ASSIST_H

#include <stdbool.h>
#include <stdint.h>

#include "params.h"
#include "signal.h"

// Gears 1..ASSIST_GEAR_COUNT; gear 0 is no assist.
#define ASSIST_GEAR_COUNT 5
#define ASSIST_FADE_KPH 2.0f
#define ASSIST_SPEED_MAX_AGE_MS 50
// A longer step (a stalled tick) ramps only this far.
#define ASSIST_DT_MAX_S 0.01f

typedef struct {
	float phase_a;
	float battery_a;
	float ramp_up_a_per_s;
	float ramp_down_a_per_s;
} assist_gear_t;

typedef struct {
	uint32_t now_ms;
	float f;      // modes_f()
	uint8_t mode; // mode_id_t
	uint8_t ride; // mode_ride_t; an unknown ride gives Normal's tables
	uint8_t gear; // 0..ASSIST_GEAR_COUNT
	signal_f32_t speed_cutoff_kph;
	bool speed_limit_none;
	float speed_limit_kph; // ignored when speed_limit_none
} assist_inputs_t;

// The ramped targets.
typedef struct {
	float phase_a;
	float battery_a;
} assist_state_t;

// Gear gear (1..ASSIST_GEAR_COUNT) of mode and ride. False, and out zeroed, for
// an unknown mode, ride or gear or a value out of its parameter range.
bool assist_gear(const params_t *params, uint8_t mode, uint8_t ride, uint8_t gear, assist_gear_t *out);

// 1 below limit - ASSIST_FADE_KPH, linear to 0 at the limit, 0 above, on |speed|.
// 0 for a speed that fails signal_ok(), even with no limit, or for a limit
// outside (0, FLT_MAX] when there is one.
float assist_fade(const assist_inputs_t *in);

// One step of dt_s. Gear 0 ramps down at gear 1's rate. An unknown mode or
// gear, a gear table out of range, a NaN or negative dt_s or a NULL argument
// cuts to 0 (assist_reset).
void assist_step(assist_state_t *state, const params_t *params, const assist_inputs_t *in, float dt_s);

// Cuts both targets to 0 without the ramp (brake, faults, OFF).
void assist_reset(assist_state_t *state);

#endif
