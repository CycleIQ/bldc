#include "modes.h"

#include <math.h>

static bool input_ok(const signal_f32_t *s, uint32_t now_ms) {
	return signal_ok(s, now_ms, MODES_INPUT_MAX_AGE_MS);
}

static float pas_f(const mode_inputs_t *in, const mode_params_t *p) {
	(void)p;
	return in->pedalling.value > 0.5f ? 1.0f : 0.0f;
}

static bool in_range(float v, params_id_t id) {
	return v >= params_meta[id].min_f32 && v <= params_meta[id].max_f32;
}

static float torque_f(const mode_inputs_t *in, const mode_params_t *p) {
	// Out-of-range params (a negative deadband, a tiny T_full or exponent) would mean more assist.
	if (!in_range(p->torque_full_nm, PARAMS_ID_TORQUE_FULL_NM) ||
			!in_range(p->torque_deadband_nm, PARAMS_ID_TORQUE_DEADBAND_NM) ||
			!in_range(p->torque_exponent, PARAMS_ID_TORQUE_EXPONENT)) {
		return 0.0f;
	}
	float x = (in->torque_nm.value - p->torque_deadband_nm) / p->torque_full_nm;
	if (!(x > 0.0f)) {
		return 0.0f;
	}
	if (x > 1.0f) {
		x = 1.0f;
	}
	return powf(x, p->torque_exponent);
}

const mode_desc_t modes_registry[MODE_COUNT] = {
	[MODE_ID_PAS] = { MODE_ID_PAS, "PAS", MODE_INPUT_CADENCE, pas_f },
	[MODE_ID_TORQUE] = { MODE_ID_TORQUE, "TORQUE", MODE_INPUT_TORQUE, torque_f },
};

void modes_params(const params_t *params, uint8_t ride, mode_params_t *out) {
	if (params == 0 || out == 0) {
		return;
	}
	if (ride >= MODE_RIDE_COUNT) {
		ride = MODE_RIDE_NORMAL;
	}
	out->torque_full_nm = params->torque_full_nm[ride];
	out->torque_deadband_nm = params->torque_deadband_nm[ride];
	out->torque_exponent = params->torque_exponent[ride];
}

uint32_t modes_healthy_inputs(const mode_inputs_t *in) {
	uint32_t mask = 0;
	if (in == 0) {
		return 0;
	}
	if (input_ok(&in->pedalling, in->now_ms)) {
		mask |= MODE_INPUT_CADENCE;
	}
	if (input_ok(&in->torque_nm, in->now_ms)) {
		mask |= MODE_INPUT_TORQUE;
	}
	return mask;
}

bool modes_available(uint8_t id, uint32_t healthy_inputs_mask) {
	if (id >= MODE_COUNT) {
		return false;
	}
	uint32_t required = modes_registry[id].required_inputs_mask;
	return (required & healthy_inputs_mask) == required;
}

uint8_t modes_first_available(uint32_t healthy_inputs_mask) {
	for (uint8_t id = 0; id < MODE_COUNT; id++) {
		if (modes_available(id, healthy_inputs_mask)) {
			return id;
		}
	}
	return MODE_ID_NONE;
}

float modes_f(uint8_t id, const mode_inputs_t *in, const mode_params_t *p) {
	if (in == 0 || p == 0 || !modes_available(id, modes_healthy_inputs(in))) {
		return 0.0f;
	}
	float f = modes_registry[id].fn(in, p);
	if (!(f > 0.0f)) {
		return 0.0f;
	}
	return f > 1.0f ? 1.0f : f;
}
