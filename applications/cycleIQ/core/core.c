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
	wheel_init(&state->wheel);
	brake_init(&state->brake);
}

static void read_motor_temp(signal_f32_t *temp_c, const core_inputs_t *in) {
	const params_t *p = in->params;
	if (!p || in->pin_roles.error != PIN_ROLES_OK) {
		signal_set_invalid(temp_c, in->now_ms);
		return;
	}
	const core_pin_input_t *source = NULL;
	for (size_t i = 0; i < PIN_ROLES_MAX_PINS; i++) {
		uint8_t role = p->pin_role[i];
		if (role == PARAMS_PIN_ROLE_MOTOR_NTC || role == PARAMS_PIN_ROLE_MOTOR_NTC_WHEEL) {
			if (source || in->pins[i].role != role) {
				signal_set_invalid(temp_c, in->now_ms);
				return;
			}
			source = &in->pins[i];
		}
	}
	if (source) {
		motor_temp_step(temp_c, p, source->analog, in->now_ms);
	} else {
		signal_set_absent(temp_c);
	}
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
	read_motor_temp(&state->motor_temp_c, in);
}

void core_step(core_state_t *state, const core_inputs_t *inputs, core_outputs_t *outputs) {
	if (state == 0 || inputs == 0 || outputs == 0) {
		return;
	}

	memset(outputs, 0, sizeof(*outputs));

	// Step 2: signals only until assist is wired in.
	sensors_step(state, inputs);

	outputs->motor_temp_override_c =
			inputs->params && signal_ok(&state->motor_temp_c, inputs->now_ms, inputs->params->ntc_hold_ms)
			? state->motor_temp_c.value
			: (inputs->motor_cutoff_c > 0.0f && inputs->motor_cutoff_c <= 600.0f ? inputs->motor_cutoff_c : 600.0f);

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
