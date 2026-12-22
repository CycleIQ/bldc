#include "brake.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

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

static brake_read_t read_lever(const params_t *p, uint8_t level) {
	if (level == INPUT_LEVEL_UNKNOWN) {
		return READ_INVALID;
	}
	bool active_high = p->brake_digital_active == PARAMS_BRAKE_DIGITAL_ACTIVE_HIGH;
	return (level == INPUT_LEVEL_HIGH) == active_high ? READ_BRAKING : READ_RELEASED;
}

static brake_read_t read_analog(brake_t *brake, const params_t *p, const analog_input_t *in, uint32_t now_ms) {
	float ref_v = in->ref_v;
	// A release point inside the rail band would never be reached: braking would latch.
	if (!isfinite(ref_v) || ref_v <= 2.0f * BRAKE_RAIL_MARGIN_V ||
			!(p->brake_analog_threshold_v - p->brake_analog_hysteresis_v >= BRAKE_RAIL_MARGIN_V)) {
		brake->analog_on = false;
		return READ_INVALID;
	}
	// A short tick can end before the sampler's next sample: keep the last reading.
	if (in->fresh) {
		brake->analog_v = in->voltage_v;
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

void brake_step(brake_t *brake, const params_t *p, const analog_input_t *analog, const brake_levers_input_t *levers,
		uint32_t now_ms) {
	if (brake == NULL) {
		return;
	}
	if (p == NULL || analog == NULL || levers == NULL) {
		reset_analog(brake);
		signal_set_invalid(&brake->braking, now_ms);
		return;
	}

	bool braking = false;
	bool invalid = false;
	if (analog->status == SIGNAL_OK) {
		brake_read_t r = read_analog(brake, p, analog, now_ms);
		braking |= r == READ_BRAKING;
		invalid |= r == READ_INVALID;
	} else {
		reset_analog(brake);
		invalid |= analog->status != SIGNAL_ABSENT;
	}
	if (levers->status == SIGNAL_OK) {
		for (size_t i = 0; i < levers->count; i++) {
			brake_read_t r = read_lever(p, levers->level[i]);
			braking |= r == READ_BRAKING;
			invalid |= r == READ_INVALID;
		}
	} else {
		invalid |= levers->status != SIGNAL_ABSENT;
	}

	if (analog->status == SIGNAL_ABSENT && levers->status == SIGNAL_ABSENT) {
		signal_set_absent(&brake->braking);
	} else if (braking) {
		signal_update(&brake->braking, 1.0f, now_ms);
	} else if (invalid) {
		signal_set_invalid(&brake->braking, now_ms);
	} else {
		signal_update(&brake->braking, 0.0f, now_ms);
	}
}
