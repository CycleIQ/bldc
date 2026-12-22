#include "core.h"
#include "motor_temp.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

void core_init(core_state_t *state) {
	if (state == 0) {
		return;
	}
	memset(state, 0, sizeof(*state));
	pas_init(&state->pas);
	torque_init(&state->torque);
	wheel_init(&state->wheel);
	brake_init(&state->brake);
}

// A configured CAN sensor is the only torque source: if it fails, torque is
// invalid even with a torque_analog pin.
static torque_input_t torque_source(const core_state_t *state, const core_inputs_t *in) {
	torque_input_t torque = { .sensor = in->sensors.torque,
		.stored_zero_v = in->stored_torque_zero_v,
		.recent_pas_edge = state->pas.recent_edge,
		.cadence_rpm = &state->pas.cadence_rpm };
	const signal_f32_t *can_v = &state->can.torque_v;
	if (can_v->status != SIGNAL_ABSENT) {
		// can_sensors already applied the timeout, so a held value counts as a sample.
		bool ok = can_v->status == SIGNAL_OK;
		torque.sensor = (analog_input_t){ .status = ok ? SIGNAL_OK : SIGNAL_INVALID,
			.fresh = ok,
			.voltage_v = can_v->value,
			.ref_v = CAN_SENSORS_TORQUE_REF_V };
		torque.cadence_rpm = &state->can.cadence_rpm;
	}
	return torque;
}

static void sensors_step(core_state_t *state, const core_inputs_t *in) {
	const sensor_inputs_t *s = &in->sensors;
	pas_step(&state->pas, in->params, &s->pas, in->now_ms);
	if (in->params != NULL) {
		can_sensors_step(&state->can, in->params, &s->can_torque, in->now_ms);
	}
	torque_input_t torque = torque_source(state, in);
	torque_step(&state->torque, in->params, &torque, in->now_ms);
	wheel_step(&state->wheel, in->params, &s->wheel, in->now_ms);
	brake_step(&state->brake, in->params, &s->brake_analog, &s->brake_digital, in->now_ms);
	motor_temp_step(&state->motor_temp_c, in->params, &s->motor_ntc, in->now_ms);
}

void core_step(core_state_t *state, const core_inputs_t *inputs, core_outputs_t *outputs) {
	if (state == 0 || inputs == 0 || outputs == 0) {
		return;
	}

	memset(outputs, 0, sizeof(*outputs));

	// Step 2: signals only until assist is wired in.
	sensors_step(state, inputs);
	speed_step(&state->speed, inputs->params, inputs->erpm, &state->wheel, inputs->now_ms);
	outputs->store_torque_zero = state->torque.zero.store;
	outputs->torque_zero_v = state->torque.zero.zero_v;

	outputs->motor_temp_override_c =
			motor_temp_override_c(&state->motor_temp_c, inputs->params, inputs->now_ms, inputs->motor_cutoff_c);

	// The assist pipeline (docs/architecture.md, "Data flow in one tick",
	// steps 1-10) goes here as its modules land. Until then the command is 0.
	outputs->phase_current_a = 0.0f;

	// Step 9 cut.
	if (!core_drive_allowed(inputs)) {
		outputs->phase_current_a = 0.0f;
	}

	// Step 11: always last.
	core_check_output(state, outputs, inputs->motor_current_max_a);
}

bool core_drive_allowed(const core_inputs_t *inputs) {
	return inputs != 0 && !inputs->app_output_disabled && inputs->timeout_ms > 0 &&
			inputs->timeout_ms <= CORE_TIMEOUT_MAX_MS && inputs->timeout_brake_current_a == 0.0f;
}

bool core_check_output(core_state_t *state, core_outputs_t *outputs, float max_current_a) {
	if (outputs == 0) {
		return true;
	}

	// Written so a NaN command or limit fails. 0 passes whatever the limit.
	float current_a = outputs->phase_current_a;
	bool ok = isfinite(current_a) && current_a >= 0.0f &&
			(current_a == 0.0f || (isfinite(max_current_a) && current_a <= max_current_a));
	outputs->output_fault = !ok;
	if (outputs->output_fault) {
		outputs->phase_current_a = 0.0f;
		if (state != 0 && state->output_fault_ticks < UINT32_MAX) {
			state->output_fault_ticks++;
		}
	}
	return outputs->output_fault;
}
