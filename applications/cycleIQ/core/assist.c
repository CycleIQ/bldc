#include "assist.h"

#include "modes.h"

#include <float.h>

#define GEAR_TABLE_LEN (MODE_RIDE_COUNT * MODE_COUNT * ASSIST_GEAR_COUNT)
#define TABLE_LEN(field) (sizeof(((params_t *)0)->field) / sizeof(((params_t *)0)->field[0]))
_Static_assert(TABLE_LEN(gear_phase_a) == GEAR_TABLE_LEN, "gear_phase_a doesn't match rides x modes x gears");
_Static_assert(TABLE_LEN(gear_battery_a) == GEAR_TABLE_LEN, "gear_battery_a doesn't match rides x modes x gears");
_Static_assert(TABLE_LEN(gear_ramp_up_a_per_s) == GEAR_TABLE_LEN, "gear_ramp_up_a_per_s doesn't match");
_Static_assert(TABLE_LEN(gear_ramp_down_a_per_s) == GEAR_TABLE_LEN, "gear_ramp_down_a_per_s doesn't match");

static bool in_range(float v, params_id_t id) {
	return v >= params_meta[id].min_f32 && v <= params_meta[id].max_f32;
}

bool assist_gear(const params_t *params, uint8_t mode, uint8_t ride, uint8_t gear, assist_gear_t *out) {
	if (out == 0) {
		return false;
	}
	out->phase_a = 0.0f;
	out->battery_a = 0.0f;
	out->ramp_up_a_per_s = 0.0f;
	out->ramp_down_a_per_s = 0.0f;
	if (params == 0 || mode >= MODE_COUNT || ride >= MODE_RIDE_COUNT || gear < 1 || gear > ASSIST_GEAR_COUNT) {
		return false;
	}
	unsigned i = ((unsigned)ride * MODE_COUNT + mode) * ASSIST_GEAR_COUNT + (gear - 1u);
	assist_gear_t g = {
		.phase_a = params->gear_phase_a[i],
		.battery_a = params->gear_battery_a[i],
		.ramp_up_a_per_s = params->gear_ramp_up_a_per_s[i],
		.ramp_down_a_per_s = params->gear_ramp_down_a_per_s[i],
	};
	if (!in_range(g.phase_a, PARAMS_ID_GEAR_PHASE_A) || !in_range(g.battery_a, PARAMS_ID_GEAR_BATTERY_A) ||
			!in_range(g.ramp_up_a_per_s, PARAMS_ID_GEAR_RAMP_UP_A_PER_S) ||
			!in_range(g.ramp_down_a_per_s, PARAMS_ID_GEAR_RAMP_DOWN_A_PER_S)) {
		return false;
	}
	*out = g;
	return true;
}

float assist_fade(const assist_inputs_t *in) {
	if (in == 0 || !signal_ok(&in->speed_cutoff_kph, in->now_ms, ASSIST_SPEED_MAX_AGE_MS)) {
		return 0.0f;
	}
	if (in->speed_limit_none) {
		return 1.0f;
	}
	float limit_kph = in->speed_limit_kph;
	float speed_kph = in->speed_cutoff_kph.value;
	if (!(limit_kph > 0.0f && limit_kph <= FLT_MAX) || !(speed_kph < limit_kph)) {
		return 0.0f;
	}
	float fade = (limit_kph - speed_kph) / ASSIST_FADE_KPH;
	return fade > 1.0f ? 1.0f : fade;
}

static float ramp(float out, float target, float up_a_per_s, float down_a_per_s, float dt_s) {
	if (target > out) {
		out += up_a_per_s * dt_s;
		return out > target ? target : out;
	}
	out -= down_a_per_s * dt_s;
	return out < target ? target : out;
}

static bool finite_nonneg(float v) {
	return v >= 0.0f && v <= FLT_MAX;
}

void assist_step(assist_state_t *state, const params_t *params, const assist_inputs_t *in, float dt_s) {
	if (state == 0) {
		return;
	}
	if (params == 0 || in == 0 || in->mode >= MODE_COUNT || in->gear > ASSIST_GEAR_COUNT ||
			!finite_nonneg(state->phase_a) || !finite_nonneg(state->battery_a)) {
		assist_reset(state);
		return;
	}
	uint8_t ride = in->ride < MODE_RIDE_COUNT ? in->ride : MODE_RIDE_NORMAL;
	assist_gear_t g;
	if (!assist_gear(params, in->mode, ride, in->gear > 0 ? in->gear : 1, &g)) {
		assist_reset(state);
		return;
	}
	float scale = in->f;
	if (!(scale > 0.0f) || in->gear == 0) {
		scale = 0.0f;
	} else if (scale > 1.0f) {
		scale = 1.0f;
	}
	scale *= assist_fade(in);
	if (!(dt_s > 0.0f)) {
		dt_s = 0.0f;
	} else if (dt_s > ASSIST_DT_MAX_S) {
		dt_s = ASSIST_DT_MAX_S;
	}
	state->phase_a = ramp(state->phase_a, scale * g.phase_a, g.ramp_up_a_per_s, g.ramp_down_a_per_s, dt_s);
	state->battery_a = ramp(state->battery_a, scale * g.battery_a, g.ramp_up_a_per_s, g.ramp_down_a_per_s, dt_s);
}

void assist_reset(assist_state_t *state) {
	if (state == 0) {
		return;
	}
	state->phase_a = 0.0f;
	state->battery_a = 0.0f;
}
