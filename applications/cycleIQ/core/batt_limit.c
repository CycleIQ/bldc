#include "batt_limit.h"

#include <math.h>

#define SAMPLE_MAX_AGE_MS 2
#define STEP_MAX_S 0.01f
#define FILTER_TAU_S 0.01f
#define TRIM_RANGE 0.5f

void batt_limit_reset(batt_limit_state_t *state) {
	if (state) {
		*state = (batt_limit_state_t){ 0 };
	}
}

static bool valid_gain(float value, params_id_t id) {
	return value >= params_meta[id].min_f32 && value <= params_meta[id].max_f32;
}

static bool valid_inputs(const batt_limit_inputs_t *in, const params_t *params) {
	return in && params && in->phase_target_a > 0.0f && isfinite(in->phase_target_a) && in->battery_target_a > 0.0f &&
			isfinite(in->battery_target_a) && signal_ok(&in->duty, in->now_ms, SAMPLE_MAX_AGE_MS) &&
			fabsf(in->duty.value) <= 1.0f && signal_ok(&in->battery_current_a, in->now_ms, SAMPLE_MAX_AGE_MS) &&
			isfinite(in->battery_current_a.value) && valid_gain(params->batt_limit_kp, PARAMS_ID_BATT_LIMIT_KP) &&
			valid_gain(params->batt_limit_ki_per_s, PARAMS_ID_BATT_LIMIT_KI_PER_S);
}

static float clamp_trim(float offset) {
	return fminf(TRIM_RANGE, fmaxf(-TRIM_RANGE, offset));
}

batt_limit_output_t batt_limit_step(
		batt_limit_state_t *state, const params_t *params, const batt_limit_inputs_t *in, float dt_s) {
	if (!state || !valid_inputs(in, params) || !(dt_s > 0.0f && dt_s <= STEP_MAX_S) ||
			!(fabsf(state->integral) <= TRIM_RANGE) || !isfinite(state->filtered_a)) {
		batt_limit_reset(state);
		return (batt_limit_output_t){ 0 };
	}

	// Seed from the first FOC sample so a restart under load doesn't look like zero draw.
	float sample_a = in->battery_current_a.value;
	if (!state->filter_ready) {
		state->filtered_a = sample_a;
		state->filter_ready = true;
	} else {
		state->filtered_a += dt_s / (FILTER_TAU_S + dt_s) * (sample_a - state->filtered_a);
	}

	float feed_forward_a = in->battery_target_a / fmaxf(fabsf(in->duty.value), 0.05f);
	// Avoid amplifying current noise near the ends of the ramp.
	float error = (in->battery_target_a - state->filtered_a) / fmaxf(in->battery_target_a, 1.0f);
	if (!isfinite(feed_forward_a) || !isfinite(error)) {
		batt_limit_reset(state);
		return (batt_limit_output_t){ 0 };
	}
	float offset = params->batt_limit_kp * error + state->integral;
	float phase_a = feed_forward_a * (1.0f + clamp_trim(offset));
	if (phase_a >= in->phase_target_a) {
		return (batt_limit_output_t){ in->phase_target_a, BATT_LIMIT_PHASE };
	}

	// At a trim stop only allow integration back towards the usable range.
	if ((error > 0.0f && offset < TRIM_RANGE) || (error < 0.0f && offset > -TRIM_RANGE)) {
		state->integral = clamp_trim(state->integral + params->batt_limit_ki_per_s * dt_s * error);
	}
	return (batt_limit_output_t){ phase_a, BATT_LIMIT_BATTERY };
}
