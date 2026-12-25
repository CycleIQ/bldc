#include "assist.h"

#include <stdbool.h>

#define GEAR(table, i)                                                                                                 \
	(assist_gear_t) {                                                                                                  \
		.target = { .phase_a = params->table##_gear_phase_a[i], .battery_a = params->table##_gear_battery_a[i] },      \
		.ramp_up_a_per_s = params->table##_gear_ramp_up_a_per_s[i],                                                    \
		.ramp_down_a_per_s = params->table##_gear_ramp_down_a_per_s[i],                                                \
	}

static assist_gear_t table_gear(const params_t *params, mode_id_t mode, mode_ride_t ride, uint8_t i) {
	bool mountain = ride == MODE_RIDE_MOUNTAIN;
	switch (mode) {
	case MODE_ID_PAS: return mountain ? GEAR(mountain_pas, i) : GEAR(normal_pas, i);
	case MODE_ID_TORQUE: return mountain ? GEAR(mountain_torque, i) : GEAR(normal_torque, i);
	default: return (assist_gear_t){ 0 };
	}
}

assist_gear_t assist_gear(const params_t *params, mode_id_t mode, mode_ride_t ride, uint8_t gear) {
	if (gear == 0) {
		assist_gear_t off = table_gear(params, mode, ride, 0);
		off.target = (assist_currents_t){ 0 };
		return off;
	}
	return table_gear(params, mode, ride, gear - 1);
}

// fminf() would return the cap for a NaN.
static float cap(float current_a, float max_a) {
	return current_a > max_a ? max_a : current_a;
}

assist_gear_t assist_gear_at_most(assist_gear_t gear, const assist_gear_t *max) {
	gear.target.phase_a = cap(gear.target.phase_a, max->target.phase_a);
	gear.target.battery_a = cap(gear.target.battery_a, max->target.battery_a);
	return gear;
}

float assist_fade(float speed_kph, float limit_kph) {
	float fade = (limit_kph - speed_kph) / ASSIST_FADE_KPH;
	if (fade < 0.0f) {
		return 0.0f;
	}
	return fade > 1.0f ? 1.0f : fade;
}

static float ramp(float now_a, float target_a, float max_up_a, float max_down_a) {
	float step_a = target_a - now_a;
	if (step_a > max_up_a) {
		step_a = max_up_a;
	} else if (step_a < -max_down_a) {
		step_a = -max_down_a;
	}
	return now_a + step_a;
}

bool assist_step(assist_currents_t *ramped, const assist_gear_t *gear, float scale, const assist_currents_t *caps,
		float tick_s) {
	float up_a = gear->ramp_up_a_per_s * tick_s;
	float down_a = gear->ramp_down_a_per_s * tick_s;
	ramped->phase_a = cap(ramp(ramped->phase_a, scale * gear->target.phase_a, up_a, down_a), caps->phase_a);
	float battery_a = ramp(ramped->battery_a, scale * gear->target.battery_a, up_a, down_a);
	ramped->battery_a = cap(battery_a, caps->battery_a);
	return battery_a > caps->battery_a;
}
