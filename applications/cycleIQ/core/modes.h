/*
 * modes: the assist mode registry (docs/spec.md, "Modes"; docs/architecture.md,
 * "Modes"). Each mode maps its inputs to f in 0..1. Nothing outside this
 * module switches on the mode: adding one is a descriptor, a function, its
 * parameters and a test.
 */
#ifndef CYCLEIQ_CORE_MODES_H
#define CYCLEIQ_CORE_MODES_H

#include <stdbool.h>
#include <stdint.h>

#include "params.h"
#include "signal.h"

// The protocol's support-mode values (cycleiq_support_mode_t); a test checks they match.
typedef enum {
	MODE_ID_PAS = 0,
	MODE_ID_TORQUE = 1,
	MODE_COUNT,
} mode_id_t;

#define MODE_ID_NONE 0xFF

// Index of the ride mode in per-ride-mode parameter arrays.
typedef enum {
	MODE_RIDE_NORMAL = 0,
	MODE_RIDE_MOUNTAIN = 1,
	MODE_RIDE_COUNT,
} mode_ride_t;

typedef enum {
	MODE_INPUT_CADENCE = 1 << 0,
	MODE_INPUT_TORQUE = 1 << 1,
} mode_input_t;

// Sensor modules refresh these every tick; older than this counts as missing.
#define MODES_INPUT_MAX_AGE_MS 50

typedef struct {
	uint32_t now_ms;
	signal_f32_t pedalling; // 1 while pedalling, 0 when not (pas module)
	signal_f32_t torque_nm; // calibrated and zeroed pedal torque (torque module)
} mode_inputs_t;

// The selected ride mode's values, from modes_params().
typedef struct {
	float torque_full_nm;
	float torque_deadband_nm;
	float torque_exponent;
} mode_params_t;

typedef struct {
	uint8_t id; // mode_id_t
	const char *name;
	uint32_t required_inputs_mask; // mode_input_t bits
	float (*fn)(const mode_inputs_t *in, const mode_params_t *p);
} mode_desc_t;

// Indexed by mode_id_t.
extern const mode_desc_t modes_registry[MODE_COUNT];

// Fills out with ride's values. An unknown ride gives Normal's.
void modes_params(const params_t *params, uint8_t ride, mode_params_t *out);

// mode_input_t bits of the inputs that pass signal_ok() now.
uint32_t modes_healthy_inputs(const mode_inputs_t *in);

bool modes_available(uint8_t id, uint32_t healthy_inputs_mask);

// The lowest available id, or MODE_ID_NONE.
uint8_t modes_first_available(uint32_t healthy_inputs_mask);

// f of mode id, always finite in 0..1. 0 for an unknown id, a NULL argument or
// a missing required input.
float modes_f(uint8_t id, const mode_inputs_t *in, const mode_params_t *p);

#endif
