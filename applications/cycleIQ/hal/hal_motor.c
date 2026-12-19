#include "hal_motor.h"

#include "mc_interface.h"
#include "timeout.h"

#include <math.h>
#include <stdbool.h>

// False after init, so the first tick releases.
static bool released;

void hal_motor_init(void) {
	released = false;
}

bool hal_motor_apply(const core_outputs_t *outputs) {
	mc_interface_override_temp_motor(outputs->motor_temp_override_c);
	float current_a = outputs->phase_current_a;
	if (!outputs->output_fault && isfinite(current_a) && current_a > 0.0f) {
		mc_interface_set_current(current_a);
		released = false;
		return true;
	}
	if (!released) {
		mc_interface_release_motor();
		released = true;
	}
	return false;
}

void hal_motor_feed_timeout(void) {
	timeout_reset();
}

void hal_motor_release(void) {
	mc_interface_release_motor();
	released = true;
}
