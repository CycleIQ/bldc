#include "modes.h"

#include <math.h>

float modes_pas_f(bool pedalling) {
	return pedalling ? 1.0f : 0.0f;
}

float modes_torque_f(float torque_nm, float full_nm, float deadband_nm, float exponent) {
	float x = (torque_nm - deadband_nm) / full_nm;
	if (x <= 0.0f) {
		return 0.0f;
	}
	return x >= 1.0f ? 1.0f : powf(x, exponent);
}
