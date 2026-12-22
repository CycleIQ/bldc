/*
 * can_sensors: a CAN torque sensor's frames -> torque voltage and cadence
 * (docs/architecture.md, "CAN torque sensors"). Runs once per control tick,
 * before torque, which turns the voltage into Nm.
 */
#ifndef CYCLEIQ_CORE_CAN_SENSORS_H
#define CYCLEIQ_CORE_CAN_SENSORS_H

#include <stdint.h>

#include "inputs.h"
#include "params.h"
#include "signal.h"

// Full scale for torque's rail check. The sensor's range ends at 3.2 V, so its
// last volts must not read as a broken wire.
#define CAN_SENSORS_TORQUE_REF_V 3.4f

typedef struct {
	// ABSENT without a configured sensor, STALE without a frame for
	// can_sensor_timeout_ms, INVALID after a malformed one.
	signal_f32_t torque_v; // unzeroed
	signal_f32_t cadence_rpm;
	uint32_t frames; // received, malformed ones included
} can_sensors_t;

// The extended ID of the configured sensor's frame, 0 for none.
uint32_t can_sensors_frame_id(const params_t *p);

void can_sensors_step(can_sensors_t *c, const params_t *p, const can_frame_input_t *frame, uint32_t now_ms);

#endif
