/*
 * input_map: the sampler's per-pin output -> the named sensor inputs
 * (docs/architecture.md, "Named inputs"). The last step that knows about pins.
 */
#ifndef CYCLEIQ_CORE_INPUT_MAP_H
#define CYCLEIQ_CORE_INPUT_MAP_H

#include <stdint.h>

#include "inputs.h"
#include "params.h"
#include "pin_roles.h"
#include "sampler.h"

// One board pin's sampler output since the last tick.
typedef struct {
	uint8_t role;              // params_pin_role_t; none when the pin isn't sampled
	sampler_pulse_out_t pulse; // pulse roles; 2-wire PAS on the pas_a pin
	sampler_analog_t analog;   // analog roles; NTC + pulse: the guarded temperature samples
	uint8_t level;             // brake_digital: debounced pin level, SAMPLER_LEVEL_UNKNOWN until held
} pin_sample_t;

typedef struct {
	uint32_t tick;                         // the sampler's clock when these were taken
	pin_roles_result_t roles;              // error != PIN_ROLES_OK: rejected, at boot or since, and no pin is sampled
	pin_sample_t pins[PIN_ROLES_MAX_PINS]; // by board pin index
} pin_samples_t;

#define INPUT_MAP_NONE 0xFF

// The board pin of each configured sensor, INPUT_MAP_NONE without one.
typedef struct {
	uint8_t pas; // pas_a, or a pas_b left alone, which is always rejected
	uint8_t wheel;
	uint8_t torque;
	uint8_t brake_analog;
	uint8_t motor_ntc;
	uint8_t brake_lever_count;
	uint8_t brake_levers[PIN_ROLES_MAX_PINS];
} input_map_t;

// Once at BOOT, from the same parameters as the input plan. Needs no accepted
// plan: a configured sensor has to read as INVALID when the roles are rejected.
void input_map_init(input_map_t *map, const params_t *p);

// adc_ref_v is the pin voltage at INPUT_PLAN_ADC_MAX.
void input_map_read(const input_map_t *map, const pin_samples_t *samples, float adc_ref_v, sensor_inputs_t *out);

#endif
