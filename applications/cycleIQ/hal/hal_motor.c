#include "hal_motor.h"

#include "mc_interface.h"
#include "timeout.h"

#include <math.h>
#include <stdbool.h>

// False after init, so the first tick releases.
static bool released;
// Last written; NaN after init, so the first tick writes.
static float battery_current_max_a;

void hal_motor_init(void) {
	released = false;
	battery_current_max_a = NAN;
}

// Writes the live field, as COMM_SET_MCCONF_TEMP does: mc_interface_set_configuration() can stop the motor.
static void apply_battery_limit(float max_a) {
	if (max_a != battery_current_max_a) {
		volatile mc_configuration *conf = (volatile mc_configuration *)mc_interface_get_configuration();
		conf->l_in_current_max = max_a;
		battery_current_max_a = max_a;
	}
}

bool hal_motor_apply(const core_outputs_t *outputs) {
	mc_interface_override_temp_motor(outputs->motor_temp_override_c);
	apply_battery_limit(outputs->battery_current_max_a);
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
