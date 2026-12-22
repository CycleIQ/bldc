#include "inputs_view.h"

#include <stddef.h>

void inputs_view_fold(inputs_view_t *view, const pin_samples_t *samples) {
	if (view == NULL || samples == NULL) {
		return;
	}
	view->roles = samples->roles;
	for (size_t i = 0; i < PIN_ROLES_MAX_PINS; i++) {
		const pin_sample_t *src = &samples->pins[i];
		pin_view_t *v = &view->pins[i];
		v->role = src->role;
		v->level = src->level;
		v->has_edge = src->pulse.has_edge;
		v->edges += src->pulse.edge_count;
		v->reverse_edges += src->pulse.reverse_edge_count;
		v->period_ticks = src->pulse.last_period_ticks;
		v->edge_age_ticks = src->pulse.has_edge ? samples->tick - src->pulse.last_edge_tick : 0;
		if (src->analog.n > 0) {
			v->analog_avg = (uint16_t)(src->analog.sum / src->analog.n);
		}
		v->analog_n = src->analog.n;
	}
}

void inputs_view_fold_signals(inputs_view_t *view, const core_state_t *state) {
	if (view == NULL || state == NULL) {
		return;
	}
	view->pas = (pas_view_t){ .cadence_rpm = state->pas.cadence_rpm,
		.pedalling = state->pas.pedalling,
		.direction = state->pas.direction,
		.over_max_cadence = state->pas.over_max_cadence };
	view->can = (can_view_t){
		.torque_v = state->can.torque_v, .cadence_rpm = state->can.cadence_rpm, .frames = state->can.frames
	};
	view->torque = (torque_view_t){ .torque_nm = state->torque.torque_nm,
		.rider_power_w = state->torque.rider_power_w,
		.voltage_v = state->torque.voltage_v,
		.raw_nm = state->torque.raw_nm,
		.zero_v = state->torque.zero.zero_v,
		.zero_valid = state->torque.zero.zero_valid,
		.measured = state->torque.zero.measured,
		.method = state->torque.method };
	view->motor_temp_c = state->motor_temp_c;
	view->speed_cutoff_kph = state->speed.speed_cutoff_kph;
	view->speed_display_kph = state->speed.speed_display_kph;
	view->wheel_sensor_lost = state->speed.wheel_sensor_lost;
	view->wheel = (wheel_view_t){ .speed_kph = state->wheel.speed_kph,
		.pulse_age_ms = state->wheel.pulse_age_ms,
		.pulse_count = state->wheel.pulse_count };
	view->brake = (brake_view_t){ .braking = state->brake.braking, .analog_v = state->brake.analog_v };
}
