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

typedef struct {
	// ABSENT without a configured sensor, INVALID after a malformed frame, and
	// STALE before the first frame and can_sensor_timeout_ms after the last.
	signal_f32_t torque_v; // unzeroed
	signal_f32_t cadence_rpm;
	float torque_ref_v; // full scale of torque_v, set with the first frame
	uint32_t frames;    // received, malformed ones included
} can_torque_sensor_t;

// The extended ID of the configured sensor's frame, 0 for none.
uint32_t can_sensors_frame_id(const params_t *p);

void can_sensors_step(can_torque_sensor_t *c, const params_t *p, const can_frame_input_t *frame, uint32_t now_ms);

#endif
