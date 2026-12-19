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

static void sensors_step(core_state_t *state, const core_inputs_t *in) {
	uint8_t pin = 0;
	pas_input_t pas = { .source = pas_source(in->params, in->pin_roles.error, &pin), .sample_tick = in->sample_tick };
	if (pas.source == PAS_SOURCE_ONE_WIRE || pas.source == PAS_SOURCE_TWO_WIRE) {
		if (in->pins[pin].role == PARAMS_PIN_ROLE_PAS_A) {
			pas.pulse = in->pins[pin].pulse;
		} else {
			pas.source = PAS_SOURCE_INVALID;
		}
	}
	pas_step(&state->pas, in->params, &pas, in->now_ms);

	signal_status_t source = torque_source(in->params, in->pin_roles.error, &pin);
	if (source == SIGNAL_OK && in->pins[pin].role == PARAMS_PIN_ROLE_TORQUE_ANALOG) {
		torque_input_t torque = { .samples = in->pins[pin].analog,
			.adc_ref_v = in->adc_ref_v,
			.stored_zero_v = in->stored_torque_zero_v,
			.recent_pas_edge = state->pas.recent_edge,
			.cadence_rpm = &state->pas.cadence_rpm };
		torque_step(&state->torque, in->params, &torque, in->now_ms);
	} else {
		torque_set_missing(&state->torque, source != SIGNAL_ABSENT, in->now_ms);
	}

	wheel_input_t wheel = { .source = wheel_source(in->params, in->pin_roles.error, &pin),
		.sample_tick = in->sample_tick };
	if (wheel.source == WHEEL_SOURCE_PULSE) {
		if (in->pins[pin].role == in->params->pin_role[pin]) {
			wheel.pulse = in->pins[pin].pulse;
		} else {
			wheel.source = WHEEL_SOURCE_INVALID;
		}
	}
	wheel_step(&state->wheel, in->params, &wheel, in->now_ms);
	brake_input_t brake = { .roles = in->pin_roles.error, .adc_ref_v = in->adc_ref_v };
	for (size_t i = 0; i < PIN_ROLES_MAX_PINS; i++) {
		brake.pins[i] =
				(brake_pin_t){ .role = in->pins[i].role, .level = in->pins[i].level, .analog = in->pins[i].analog };
	}
	brake_step(&state->brake, in->params, &brake, in->now_ms);

	source = motor_temp_source(in->params, in->pin_roles.error, &pin);
	if (source == SIGNAL_ABSENT) {
		signal_set_absent(&state->motor_temp_c);
	} else if (source == SIGNAL_OK && in->pins[pin].role == in->params->pin_role[pin]) {
		motor_temp_step(&state->motor_temp_c, in->params, in->pins[pin].analog, in->now_ms);
	} else {
		signal_set_invalid(&state->motor_temp_c, in->now_ms);
	}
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
