/*
 * pas: the crank's pulse counts and periods -> cadence, direction and
 * pedalling (docs/spec.md, "PAS"). Runs once per control tick; the tests
 * document the behaviour.
 */
#ifndef CYCLEIQ_CORE_PAS_H
#define CYCLEIQ_CORE_PAS_H

#include <stdbool.h>
#include <stdint.h>

#include "inputs.h"
#include "params.h"
#include "signal.h"

typedef enum {
	PAS_DIRECTION_UNKNOWN,
	PAS_DIRECTION_FORWARD,
	PAS_DIRECTION_BACKWARD,
} pas_direction_t;

typedef struct {
	signal_f32_t cadence_rpm; // crank rpm, >= 0; 0 when stopped or turning backward
	signal_f32_t pedalling;   // 1 or 0
	uint8_t direction;        // pas_direction_t of the last pulse
	bool recent_edge;         // either direction, within the stop delay
	bool over_max_cadence;    // with hysteresis; false unless cadence_rpm is OK
	// Internal.
	bool active;
	uint8_t start_pulses;
	float period_us; // smoothed; 0 when stopped
} pas_t;

void pas_init(pas_t *pas);

// The maximum-cadence rule with its hysteresis, for a cadence from any sensor.
bool pas_over_max_cadence(const params_t *p, bool was_over, float cadence_rpm);

// One tick.
void pas_step(pas_t *pas, const params_t *p, const pulse_input_t *in, uint32_t now_ms);

#endif
