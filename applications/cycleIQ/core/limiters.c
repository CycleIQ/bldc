#include "limiters.h"

#include <math.h>

void limiters_init(limiters_t *state) {
	state->motor_scale = 1.0f;
	state->fet_scale = 1.0f;
	state->voltage_scale = 1.0f;
}

static void clear_if_invalid(float *scale) {
	if (!isfinite(*scale) || *scale < 0.0f) {
		*scale = 0.0f;
	}
}

void limiters_clear_invalid(limiters_t *state) {
	clear_if_invalid(&state->motor_scale);
	clear_if_invalid(&state->fet_scale);
	clear_if_invalid(&state->voltage_scale);
}

bool limiters_readings_ok(float fet_temp_c, float battery_voltage_v) {
	return fet_temp_c >= LIMITERS_FET_TEMP_MIN_C && fet_temp_c <= LIMITERS_FET_TEMP_MAX_C &&
			isfinite(battery_voltage_v) && battery_voltage_v > 0.0f;
}

// fminf() and fmaxf() would hide a NaN behind a bound. <= 0 avoids -0.0f.
static float clamp01(float x) {
	if (x <= 0.0f) {
		return 0.0f;
	}
	return x > 1.0f ? 1.0f : x;
}

// Band-shifted linear taper for rising (start < end) and falling (start > end)
// limits. Shifting value before dividing avoids rounding just below 1.0 at
// start +/- hyst. A NaN in *scale fails both comparisons and stays NaN.
static void taper_step(float *scale, float value, float start, float end, float hyst) {
	float span = end - start;
	float shift = span > 0.0f ? hyst : -hyst;
	float worsen = clamp01((end - value) / span);
	float recover = clamp01((end - (value + shift)) / span);
	if (worsen < *scale) {
		*scale = worsen;
	} else if (recover > *scale) {
		*scale = recover;
	}
}

limiters_output_t limiters_step(limiters_t *state, const params_t *params, const limiters_inputs_t *in) {
	if (limiters_readings_ok(in->fet_temp_c, in->battery_voltage_v)) {
		if (signal_ok(&in->motor_temp_c, in->now_ms, params->ntc_hold_ms)) {
			taper_step(&state->motor_scale, in->motor_temp_c.value, params->motor_temp_limit_start_c,
					params->motor_temp_limit_end_c, params->motor_temp_limit_hysteresis_c);
		}
		taper_step(&state->fet_scale, in->fet_temp_c, params->fet_temp_limit_start_c, params->fet_temp_limit_end_c,
				params->fet_temp_limit_hysteresis_c);
		float cell_v = in->battery_voltage_v / (float)params->battery_cells;
		taper_step(&state->voltage_scale, cell_v, params->cell_voltage_limit_start_v, params->cell_voltage_limit_end_v,
				params->cell_voltage_limit_hysteresis_v);
	}

	if (!isfinite(state->motor_scale) || !isfinite(state->fet_scale) || !isfinite(state->voltage_scale)) {
		return (limiters_output_t){ .scale = NAN, .reason = LIMIT_REASON_NONE };
	}

	limiters_output_t out = { .scale = 1.0f, .reason = LIMIT_REASON_NONE };
	if (state->motor_scale < out.scale) {
		out.scale = state->motor_scale;
		out.reason = LIMIT_REASON_MOTOR_THERMAL;
	}
	if (state->fet_scale < out.scale) {
		out.scale = state->fet_scale;
		out.reason = LIMIT_REASON_FET_THERMAL;
	}
	if (state->voltage_scale < out.scale) {
		out.scale = state->voltage_scale;
		out.reason = LIMIT_REASON_LOW_VOLTAGE;
	}
	return out;
}
