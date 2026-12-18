/*
 * wheel: the wheel sensor's pulse periods -> wheel speed (docs/spec.md,
 * "Speed"). Runs once per control tick; the tests document the behaviour.
 * Whether the sensor is lost is decided by the speed fusion, which sees eRPM.
 */
#ifndef CYCLEIQ_CORE_WHEEL_H
#define CYCLEIQ_CORE_WHEEL_H

#include <stdint.h>

#include "params.h"
#include "pin_roles.h"
#include "sampler.h"
#include "signal.h"

// Below this the speed reads 0: a stopped wheel sends no pulse to end the decay.
#define WHEEL_SPEED_MIN_KPH 2.0f
#define WHEEL_NO_PULSE_MS UINT32_MAX

typedef enum {
	WHEEL_SOURCE_NONE,    // no wheel or motor_ntc_wheel role
	WHEEL_SOURCE_INVALID, // the roles were rejected
	WHEEL_SOURCE_PULSE,
} wheel_source_t;

typedef struct {
	signal_f32_t speed_kph; // >= 0
	uint32_t pulse_age_ms;  // since the last pulse; WHEEL_NO_PULSE_MS when none or not OK
	uint32_t pulse_count;   // pulses since start, while the source is PULSE; wraps
} wheel_t;

// The wheel pin's sampler output for one tick.
typedef struct {
	uint8_t source; // wheel_source_t, from wheel_source()
	sampler_pulse_out_t pulse;
	uint32_t sample_tick; // the sampler's clock when pulse was taken
} wheel_input_t;

void wheel_init(wheel_t *wheel);

// Which wheel sensor the configured roles give. *pin gets its pin index when
// the result is PULSE.
wheel_source_t wheel_source(const params_t *p, pin_roles_error_t roles, uint8_t *pin);

// One tick. With NULL p or in the signal is INVALID; with a NULL wheel it does nothing.
void wheel_step(wheel_t *wheel, const params_t *p, const wheel_input_t *in, uint32_t now_ms);

#endif
