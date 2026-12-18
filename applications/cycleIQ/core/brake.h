/*
 * brake: the brake pins' levels and voltages -> braking (docs/spec.md, "Inputs
 * and pin roles"). Runs once per control tick; the tests document the
 * behaviour.
 */
#ifndef CYCLEIQ_CORE_BRAKE_H
#define CYCLEIQ_CORE_BRAKE_H

#include <stdbool.h>
#include <stdint.h>

#include "params.h"
#include "pin_roles.h"
#include "sampler.h"
#include "signal.h"

// An analog brake reading within this of either rail is open or shorted. A
// threshold minus hysteresis below it is a bad configuration: INVALID.
#define BRAKE_RAIL_MARGIN_V 0.1f
// An analog brake that gives no samples for longer than this is INVALID.
#define BRAKE_ANALOG_MAX_GAP_MS 10

typedef struct {
	signal_f32_t braking; // 1 or 0; ABSENT with no brake role
	float analog_v;       // analog brake pin voltage of the last tick with samples; 0 without one
	// Internal.
	bool analog_on;
	bool analog_seen;
	uint32_t analog_ms;
} brake_t;

// One board pin as sampled this tick.
typedef struct {
	uint8_t role;            // params_pin_role_t as sampled; none when the pin isn't sampled
	uint8_t level;           // brake_digital: debounced pin level or SAMPLER_LEVEL_UNKNOWN
	sampler_analog_t analog; // brake_analog
} brake_pin_t;

typedef struct {
	pin_roles_error_t roles;
	float adc_ref_v; // pin voltage at full scale
	brake_pin_t pins[PIN_ROLES_MAX_PINS];
} brake_input_t;

void brake_init(brake_t *brake);

// One tick. Braking on any brake pin is braking; otherwise any brake pin that
// can't be read makes the signal INVALID. A NULL brake does nothing; a NULL p
// or in is INVALID.
void brake_step(brake_t *brake, const params_t *p, const brake_input_t *in, uint32_t now_ms);

#endif
