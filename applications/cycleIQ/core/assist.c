#include "assist.h"

#include "modes.h"

#include <float.h>
#include <math.h>
#include <stddef.h>

typedef struct {
	size_t offset;
	params_id_t id;
} gear_field_t;

typedef struct {
	gear_field_t phase_a, battery_a, ramp_up_a_per_s, ramp_down_a_per_s;
} gear_table_t;

#define GEAR_FIELD(lo, UP, f, F) { offsetof(params_t, lo##_gear_##f), PARAMS_ID_##UP##_GEAR_##F }
#define GEAR_TABLE(lo, UP)                                                                                             \
	{ GEAR_FIELD(lo, UP, phase_a, PHASE_A), GEAR_FIELD(lo, UP, battery_a, BATTERY_A),                                  \
		GEAR_FIELD(lo, UP, ramp_up_a_per_s, RAMP_UP_A_PER_S),                                                          \
		GEAR_FIELD(lo, UP, ramp_down_a_per_s, RAMP_DOWN_A_PER_S) }

// Sized by their initializers, so a mode or ride mode without its tables fails the build.
static const gear_table_t normal_tables[] = {
	[MODE_ID_PAS] = GEAR_TABLE(normal_pas, NORMAL_PAS),
	[MODE_ID_TORQUE] = GEAR_TABLE(normal_torque, NORMAL_TORQUE),
};
static const gear_table_t mountain_tables[] = {
	[MODE_ID_PAS] = GEAR_TABLE(mountain_pas, MOUNTAIN_PAS),
	[MODE_ID_TORQUE] = GEAR_TABLE(mountain_torque, MOUNTAIN_TORQUE),
};
static const gear_table_t *const gear_tables[] = {
	[MODE_RIDE_NORMAL] = normal_tables,
	[MODE_RIDE_MOUNTAIN] = mountain_tables,
};
_Static_assert(sizeof(normal_tables) / sizeof(normal_tables[0]) == MODE_COUNT, "normal_tables needs every mode");
_Static_assert(sizeof(mountain_tables) / sizeof(mountain_tables[0]) == MODE_COUNT, "mountain_tables needs every mode");
_Static_assert(sizeof(gear_tables) / sizeof(gear_tables[0]) == MODE_RIDE_COUNT, "gear_tables needs every ride mode");

// Out-of-range values would mean more assist or a ramp that never ends.
static bool gear_value(const params_t *params, gear_field_t f, uint8_t gear, float *out) {
	if (params_meta[f.id].count != ASSIST_GEAR_COUNT) {
		return false;
	}
	float v = ((const float *)((const char *)params + f.offset))[gear - 1u];
	*out = v;
	return v >= params_meta[f.id].min_f32 && v <= params_meta[f.id].max_f32;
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
	const gear_table_t *t = &gear_tables[ride][mode];
	assist_gear_t g;
	if (!gear_value(params, t->phase_a, gear, &g.phase_a) || !gear_value(params, t->battery_a, gear, &g.battery_a) ||
			!gear_value(params, t->ramp_up_a_per_s, gear, &g.ramp_up_a_per_s) ||
			!gear_value(params, t->ramp_down_a_per_s, gear, &g.ramp_down_a_per_s)) {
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
	float speed_kph = fabsf(in->speed_cutoff_kph.value);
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
	if (params == 0 || in == 0 || !(dt_s >= 0.0f) || in->mode >= MODE_COUNT || in->gear > ASSIST_GEAR_COUNT ||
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
	if (dt_s > ASSIST_DT_MAX_S) {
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
