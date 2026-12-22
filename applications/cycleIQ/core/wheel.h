/*
 * wheel: the wheel sensor's pulse periods -> wheel speed (docs/spec.md,
 * "Speed"). Runs once per control tick; the tests document the behaviour.
 * Whether the sensor is lost is decided by the speed fusion, which sees eRPM.
 */
#ifndef CYCLEIQ_CORE_WHEEL_H
#define CYCLEIQ_CORE_WHEEL_H

#include <stdint.h>

#include "inputs.h"
#include "params.h"
#include "signal.h"

// Below this the speed reads 0: a stopped wheel sends no pulse to end the decay.
#define WHEEL_SPEED_MIN_KPH 2.0f
#define WHEEL_NO_PULSE_MS UINT32_MAX

typedef struct {
	signal_f32_t speed_kph; // >= 0
	uint32_t pulse_age_ms;  // since the last pulse; WHEEL_NO_PULSE_MS when none or not OK
	uint32_t pulse_count;   // pulses since start, while it is read; wraps
} wheel_t;

void wheel_init(wheel_t *wheel);

// One tick. With NULL p or in the signal is INVALID; with a NULL wheel it does nothing.
void wheel_step(wheel_t *wheel, const params_t *p, const pulse_input_t *in, uint32_t now_ms);

#endif
