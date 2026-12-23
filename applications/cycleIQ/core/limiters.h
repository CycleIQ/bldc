/*
 * limiters: motor thermal, FET thermal and low-voltage assist tapers
 * (docs/architecture.md, "Limiters and faults").
 *
 * Each limiter holds one scale in [0, 1] (1.0 = full assist) with band-shifted
 * hysteresis. A non-finite value in state propagates as NaN to core_check_output().
 */
#ifndef CYCLEIQ_CORE_LIMITERS_H
#define CYCLEIQ_CORE_LIMITERS_H

#include <stdbool.h>
#include <stdint.h>

#include "params.h"
#include "signal.h"

#define LIMITERS_TEMP_MIN_SPAN_C 1.0f
#define LIMITERS_CELL_V_MIN_SPAN_V 0.05f
#define LIMITERS_FET_TEMP_MIN_C -40.0f
#define LIMITERS_FET_TEMP_MAX_C 600.0f

// Protocol v1 assist-limited reason numbers.
typedef enum {
	LIMIT_REASON_NONE = 0,
	LIMIT_REASON_SPEED = 1,
	LIMIT_REASON_BATTERY = 2,
	LIMIT_REASON_MOTOR_THERMAL = 3,
	LIMIT_REASON_FET_THERMAL = 4,
	LIMIT_REASON_LOW_VOLTAGE = 5,
	LIMIT_REASON_COUNT,
} limit_reason_t;

typedef struct {
	float motor_scale;
	float fet_scale;
	float voltage_scale;
} limiters_t;

typedef struct {
	signal_f32_t motor_temp_c;
	uint32_t now_ms;
	float fet_temp_c;
	float battery_voltage_v;
} limiters_inputs_t;

typedef struct {
	float scale; // lowest active scale, 0..1, or NaN if any state is non-finite
	limit_reason_t reason;
} limiters_output_t;

void limiters_init(limiters_t *state);

// Zeroes any non-finite or negative scale while keeping valid held deratings.
void limiters_clear_invalid(limiters_t *state);

// False for a FET temperature or battery voltage that limiters_step() can't trust.
bool limiters_readings_ok(float fet_temp_c, float battery_voltage_v);

// One tick. Holds all limiter states when fet_temp_c or battery_voltage_v is bad,
// and holds motor_scale when motor_temp_c is not fresh.
limiters_output_t limiters_step(limiters_t *state, const params_t *params, const limiters_inputs_t *in);

#endif
