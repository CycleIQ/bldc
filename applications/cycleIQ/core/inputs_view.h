/*
 * inputs_view: what cycleiq_inputs shows, folded from each tick's pin samples
 * and core_state_t by the control thread. Totals run since the view was zeroed.
 */
#ifndef CYCLEIQ_CORE_INPUTS_VIEW_H
#define CYCLEIQ_CORE_INPUTS_VIEW_H

#include "core.h"
#include "input_map.h"

typedef struct {
	uint8_t role;
	bool has_edge;
	uint8_t level;
	uint32_t edges;
	uint32_t reverse_edges;
	uint32_t period_ticks;
	uint32_t edge_age_ticks; // valid only if has_edge
	uint16_t analog_avg;     // of the last tick that had samples
	uint16_t analog_n;       // samples in the last tick
} pin_view_t;

typedef struct {
	signal_f32_t cadence_rpm;
	signal_f32_t pedalling;
	uint8_t direction; // pas_direction_t
	bool over_max_cadence;
} pas_view_t;

typedef struct {
	signal_f32_t speed_kph;
	uint32_t pulse_age_ms; // WHEEL_NO_PULSE_MS when none
	uint32_t pulse_count;
} wheel_view_t;

typedef struct {
	signal_f32_t torque_nm;
	signal_f32_t rider_power_w;
	float voltage_v;
	float raw_nm;
	float zero_v;
	bool zero_valid;
	bool measured;
	uint8_t method; // torque_method_t
} torque_view_t;

typedef struct {
	signal_f32_t torque_v;
	signal_f32_t cadence_rpm;
	uint32_t frames;
} can_view_t;

typedef struct {
	signal_f32_t braking;
	float analog_v;
} brake_view_t;

typedef struct {
	pin_roles_result_t roles;
	pin_view_t pins[PIN_ROLES_MAX_PINS];
	pas_view_t pas;
	can_view_t can;
	torque_view_t torque;
	wheel_view_t wheel;
	signal_f32_t speed_cutoff_kph;
	signal_f32_t speed_display_kph;
	bool wheel_sensor_lost;
	signal_f32_t motor_temp_c;
	brake_view_t brake;
} inputs_view_t;

// A NULL argument does nothing.
void inputs_view_fold(inputs_view_t *view, const pin_samples_t *samples);

// The sensor signals core_step() derived; call after it. A NULL argument does nothing.
void inputs_view_fold_signals(inputs_view_t *view, const core_state_t *state);

#endif
