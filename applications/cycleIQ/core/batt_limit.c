#include "batt_limit.h"

#include <math.h>

#define FILTER_TAU_S 0.01f
#define TRIM_RANGE 0.2f
#define SQRT3_BY_2 0.8660254f
#define MODULATION_MIN 0.05f

bool batt_limit_readings_ok(float duty, float battery_current_a) {
	return fabsf(duty) <= 1.0f && isfinite(battery_current_a);
}

// fminf() and fmaxf() would turn a NaN into a limit.
static float clamp_trim(float trim) {
	if (trim > TRIM_RANGE) {
		return TRIM_RANGE;
	}
	return trim < -TRIM_RANGE ? -TRIM_RANGE : trim;
}

batt_limit_output_t batt_limit_step(
		batt_limit_state_t *state, const params_t *params, const batt_limit_inputs_t *in, float tick_s) {
	// Seed from the first FOC sample so a restart under load doesn't look like zero draw.
	if (!state->filter_ready) {
		state->filtered_a = in->battery_current_a;
		state->filter_ready = true;
	} else {
		state->filtered_a += tick_s / (FILTER_TAU_S + tick_s) * (in->battery_current_a - state->filtered_a);
	}

	// VESC's battery current is modulation x phase current, and its duty is the modulation divided by this factor.
	float modulation = SQRT3_BY_2 * in->overmod_factor * fabsf(in->duty);
	float feed_forward_a = in->battery_target_a / fmaxf(modulation, MODULATION_MIN);
	// Avoid amplifying current noise near the ends of the ramp.
	float error = (in->battery_target_a - state->filtered_a) / fmaxf(in->battery_target_a, 1.0f);
	float trim = params->batt_limit_kp * error + state->integral;
	float phase_from_battery_a = feed_forward_a * (1.0f + clamp_trim(trim));

	if (isunordered(phase_from_battery_a, in->phase_target_a)) {
		return (batt_limit_output_t){ .phase_a = NAN };
	}
	if (phase_from_battery_a >= in->phase_target_a) {
		return (batt_limit_output_t){ .phase_a = in->phase_target_a };
	}

	// At a trim stop only allow integration back towards the usable range.
	if ((error > 0.0f && trim < TRIM_RANGE) || (error < 0.0f && trim > -TRIM_RANGE)) {
		state->integral = clamp_trim(state->integral + params->batt_limit_ki_per_s * tick_s * error);
	}
	return (batt_limit_output_t){ .phase_a = phase_from_battery_a, .battery_bound = true };
}
