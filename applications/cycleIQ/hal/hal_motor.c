#include "hal_motor.h"

#include "mc_interface.h"
#include "timeout.h"

#include <math.h>

void hal_motor_apply(const core_outputs_t *outputs) {
	float current_a = outputs->phase_current_a;
	if (!outputs->output_fault && isfinite(current_a) && current_a > 0.0f) {
		mc_interface_set_current(current_a);
	} else {
		mc_interface_release_motor();
	}
}

void hal_motor_feed_timeout(void) {
	timeout_reset();
}

void hal_motor_release(void) {
	mc_interface_release_motor();
}
