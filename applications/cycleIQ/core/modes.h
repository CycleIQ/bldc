/*
 * modes: one function per assist mode, giving f in 0..1 (docs/spec.md,
 * "Modes"). core.c picks the mode and checks its sensor's reading first.
 */
#ifndef CYCLEIQ_CORE_MODES_H
#define CYCLEIQ_CORE_MODES_H

#include <stdbool.h>

// The protocol's support-mode values (cycleiq_support_mode_t); a test checks they match.
typedef enum {
	MODE_ID_PAS = 0,
	MODE_ID_TORQUE = 1,
	MODE_COUNT,
} mode_id_t;

// Index of the ride mode in per-ride-mode parameter arrays.
typedef enum {
	MODE_RIDE_NORMAL = 0,
	MODE_RIDE_MOUNTAIN = 1,
	MODE_RIDE_COUNT,
} mode_ride_t;

float modes_pas_f(bool pedalling);

float modes_torque_f(float torque_nm, float full_nm, float deadband_nm, float exponent);

#endif
