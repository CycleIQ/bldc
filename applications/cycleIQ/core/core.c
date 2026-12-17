#include "core.h"

#include <math.h>
#include <string.h>

void core_init(core_state_t *state) {
	if (state == 0) {
		return;
	}
	memset(state, 0, sizeof(*state));
}

void core_step(core_state_t *state, const core_inputs_t *inputs, core_outputs_t *outputs) {
	if (state == 0 || inputs == 0 || outputs == 0) {
		return;
	}

	memset(outputs, 0, sizeof(*outputs));

	// The assist pipeline (docs/architecture.md, "Data flow in one tick",
	// steps 1-10) goes here as its modules land. Until then the command is 0.
	outputs->phase_current_a = 0.0f;

	// Step 11: always last.
	core_check_output(state, outputs);
}

bool core_check_output(core_state_t *state, core_outputs_t *outputs) {
	if (outputs == 0) {
		return true;
	}

	// Written so that NaN fails too; -0.0f >= 0 holds and passes.
	outputs->output_fault = !(isfinite(outputs->phase_current_a) && outputs->phase_current_a >= 0.0f);
	if (outputs->output_fault) {
		outputs->phase_current_a = 0.0f;
		if (state != 0 && state->output_fault_ticks < UINT32_MAX) {
			state->output_fault_ticks++;
		}
	}
	return outputs->output_fault;
}
