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
#define INPUT_BRAKE_LEVERS_MAX 12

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

typedef enum {
	INPUT_LEVEL_LOW,
	INPUT_LEVEL_HIGH,
	INPUT_LEVEL_UNKNOWN, // no level held long enough yet
} input_level_t;

typedef struct {
	uint8_t status; // signal_status_t
	uint8_t count;
	uint8_t level[INPUT_BRAKE_LEVERS_MAX]; // input_level_t, one per lever
} brake_levers_input_t;

// The configured CAN sensor's last frame. No status: only can_sensors knows
// whether a sensor is configured.
typedef struct {
	bool fresh; // received since the last tick; the other fields mean something only then
	uint8_t len;
	uint8_t data[8];
	uint32_t age_ms; // since it was received
} can_frame_input_t;

typedef struct {
	pulse_input_t pas;
	pulse_input_t wheel;
	analog_input_t torque;
	analog_input_t brake_analog;
	brake_levers_input_t brake_digital;
	analog_input_t motor_ntc;
	can_frame_input_t can_torque;
} sensor_inputs_t;

#endif
