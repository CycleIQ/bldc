#include "brake.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "input_plan.h"

typedef enum {
	READ_RELEASED,
	READ_BRAKING,
	READ_INVALID,
} brake_read_t;

void brake_init(brake_t *brake) {
	if (brake == NULL) {
		return;
	}
	memset(brake, 0, sizeof(*brake));
}

static brake_read_t read_digital(const params_t *p, const brake_pin_t *pin) {
	if (pin->level == SAMPLER_LEVEL_UNKNOWN) {
		return READ_INVALID;
	}
	bool active_high = p->brake_digital_active == PARAMS_BRAKE_DIGITAL_ACTIVE_HIGH;
	return (pin->level != 0) == active_high ? READ_BRAKING : READ_RELEASED;
}

static brake_read_t read_analog(
		brake_t *brake, const params_t *p, const brake_input_t *in, const brake_pin_t *pin, uint32_t now_ms) {
	float ref_v = in->adc_ref_v;
	// A release point inside the rail band would never be reached: braking would latch.
	if (!isfinite(ref_v) || ref_v <= 2.0f * BRAKE_RAIL_MARGIN_V ||
			!(p->brake_analog_threshold_v - p->brake_analog_hysteresis_v >= BRAKE_RAIL_MARGIN_V)) {
		brake->analog_on = false;
		return READ_INVALID;
	}
	// A short tick can end before the sampler's next sample: keep the last reading.
	if (pin->analog.n > 0) {
		brake->analog_v = (float)pin->analog.sum / (float)pin->analog.n / (float)INPUT_PLAN_ADC_MAX * ref_v;
		brake->analog_ms = now_ms;
		brake->analog_seen = true;
	}
	if (!brake->analog_seen || now_ms - brake->analog_ms > BRAKE_ANALOG_MAX_GAP_MS) {
		return READ_INVALID;
	}
	float v = brake->analog_v;
	if (v < BRAKE_RAIL_MARGIN_V || v > ref_v - BRAKE_RAIL_MARGIN_V) {
		brake->analog_on = false;
		return READ_INVALID;
	}
	if (v >= p->brake_analog_threshold_v) {
		brake->analog_on = true;
	} else if (v < p->brake_analog_threshold_v - p->brake_analog_hysteresis_v) {
		brake->analog_on = false;
	}
	return brake->analog_on ? READ_BRAKING : READ_RELEASED;
}

static void reset_analog(brake_t *brake) {
	brake->analog_v = 0.0f;
	brake->analog_on = false;
	brake->analog_seen = false;
}

void brake_step(brake_t *brake, const params_t *p, const brake_input_t *in, uint32_t now_ms) {
	if (brake == NULL) {
		return;
	}
	if (p == NULL || in == NULL) {
		reset_analog(brake);
		signal_set_invalid(&brake->braking, now_ms);
		return;
	}

	bool any = false;
	bool analog = false;
	bool braking = false;
	bool invalid = in->roles != PIN_ROLES_OK;
	for (size_t i = 0; i < PIN_ROLES_MAX_PINS; i++) {
		uint8_t role = p->pin_role[i];
		if (role != PARAMS_PIN_ROLE_BRAKE_DIGITAL && role != PARAMS_PIN_ROLE_BRAKE_ANALOG) {
			continue;
		}
		any = true;
		if (in->roles != PIN_ROLES_OK || in->pins[i].role != role) {
			invalid = true;
			continue;
		}
		brake_read_t r;
		if (role == PARAMS_PIN_ROLE_BRAKE_DIGITAL) {
			r = read_digital(p, &in->pins[i]);
		} else if (!analog) {
			analog = true;
			r = read_analog(brake, p, in, &in->pins[i], now_ms);
		} else {
			r = READ_INVALID; // pin_roles allows one analog brake
		}
		braking |= r == READ_BRAKING;
		invalid |= r == READ_INVALID;
	}
	if (!analog) {
		reset_analog(brake);
	}

	if (!any) {
		signal_set_absent(&brake->braking);
	} else if (braking) {
		signal_update(&brake->braking, 1.0f, now_ms);
	} else if (invalid) {
		signal_set_invalid(&brake->braking, now_ms);
	} else {
		signal_update(&brake->braking, 0.0f, now_ms);
	}
}
