/*
 * pas: the PAS channel's pulse counts and periods -> cadence, direction and
 * pedalling (docs/spec.md, "PAS"). Runs once per control tick; the tests
 * document the behaviour.
 */
#ifndef CYCLEIQ_CORE_PAS_H
#define CYCLEIQ_CORE_PAS_H

#include <stdbool.h>
#include <stdint.h>

#include "params.h"
#include "pin_roles.h"
#include "sampler.h"
#include "signal.h"

typedef enum {
	PAS_SOURCE_NONE,     // no pas_a role
	PAS_SOURCE_INVALID,  // rejected roles, or pas_sensor doesn't match them
	PAS_SOURCE_ONE_WIRE, // pas_a alone
	PAS_SOURCE_TWO_WIRE, // pas_a with pas_b
} pas_source_t;

typedef enum {
	PAS_DIRECTION_UNKNOWN,
	PAS_DIRECTION_FORWARD,
	PAS_DIRECTION_BACKWARD,
} pas_direction_t;

typedef struct {
	signal_f32_t cadence_rpm; // crank rpm, >= 0; 0 when stopped or turning backward
	signal_f32_t pedalling;   // 1 or 0
	uint8_t direction;        // pas_direction_t; 1-wire is forward once a pulse was seen
	bool recent_edge;         // either direction, within the stop delay
	bool over_max_cadence;    // with hysteresis; false unless cadence_rpm is OK
	// Internal.
	bool active;
	uint8_t start_pulses;
	float period_ticks; // smoothed; 0 when stopped
} pas_t;

// The PAS pin's sampler output for one tick.
typedef struct {
	uint8_t source; // pas_source_t, from pas_source()
	sampler_pulse_out_t pulse;
	uint32_t sample_tick; // the sampler's clock when pulse was taken
} pas_input_t;

void pas_init(pas_t *pas);

// Which PAS the configured roles give. *pin gets the pas_a pin index when the
// result is ONE_WIRE or TWO_WIRE.
pas_source_t pas_source(const params_t *p, pin_roles_error_t roles, uint8_t *pin);

// One tick. With NULL p or in the signals are INVALID; with a NULL pas it does nothing.
void pas_step(pas_t *pas, const params_t *p, const pas_input_t *in, uint32_t now_ms);

#endif
