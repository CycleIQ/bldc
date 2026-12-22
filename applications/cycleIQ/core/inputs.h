/*
 * inputs: the sensor inputs of one control tick, by name and in physical
 * units. input_map builds them; nothing here says which pin a value came from.
 *
 * status is SIGNAL_ABSENT for a sensor that isn't configured, SIGNAL_INVALID
 * for one that is but isn't read, otherwise SIGNAL_OK. The other fields mean
 * something only when it is SIGNAL_OK.
 */
#ifndef CYCLEIQ_CORE_INPUTS_H
#define CYCLEIQ_CORE_INPUTS_H

#include <stdbool.h>
#include <stdint.h>

#include "signal.h"

// age_us without a pulse. A pulse too old for the range stays just below it.
#define INPUT_NO_PULSE UINT32_MAX

typedef struct {
	uint8_t status;          // signal_status_t
	bool backward;           // the last pulse's direction; false from a sensor that has none
	uint32_t forward_pulses; // since the last tick
	uint32_t backward_pulses;
	uint32_t period_us; // between the last two pulses in one direction; 0 if none
	uint32_t age_us;    // since the last pulse
} pulse_input_t;

typedef struct {
	uint8_t status;  // signal_status_t
	bool fresh;      // there were samples since the last tick; voltage_v is 0 otherwise
	float voltage_v; // their mean
	float ref_v;     // the voltage the ADC reads as full scale
} analog_input_t;

typedef struct {
	pulse_input_t pas;
	pulse_input_t wheel;
	analog_input_t torque;
	analog_input_t motor_ntc;
} sensor_inputs_t;

#endif
