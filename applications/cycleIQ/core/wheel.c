#include "wheel.h"

#include <stddef.h>

// km/h = circumference_mm * WHEEL_KPH_MM_TICKS / (pulses_per_rev * period_ticks)
#define WHEEL_KPH_MM_TICKS (3600.0f / (float)SAMPLER_TICK_US)
#define WHEEL_TICKS_PER_MS (1000U / SAMPLER_TICK_US)

void wheel_init(wheel_t *wheel) {
	if (wheel == NULL) {
		return;
	}
	signal_set_absent(&wheel->speed_kph);
	wheel->pulse_age_ms = WHEEL_NO_PULSE_MS;
	wheel->pulse_count = 0;
}

wheel_source_t wheel_source(const params_t *p, pin_roles_error_t roles, uint8_t *pin) {
	if (p == NULL) {
		return WHEEL_SOURCE_INVALID;
	}
	for (size_t i = 0; i < PIN_ROLES_MAX_PINS; i++) {
		if (p->pin_role[i] == PARAMS_PIN_ROLE_WHEEL || p->pin_role[i] == PARAMS_PIN_ROLE_MOTOR_NTC_WHEEL) {
			if (roles != PIN_ROLES_OK) {
				return WHEEL_SOURCE_INVALID;
			}
			if (pin != NULL) {
				*pin = (uint8_t)i;
			}
			return WHEEL_SOURCE_PULSE;
		}
	}
	return WHEEL_SOURCE_NONE;
}

void wheel_step(wheel_t *wheel, const params_t *p, const wheel_input_t *in, uint32_t now_ms) {
	if (wheel == NULL) {
		return;
	}
	wheel->pulse_age_ms = WHEEL_NO_PULSE_MS;
	if (p == NULL || in == NULL || p->wheel_pulses_per_rev == 0 || p->wheel_circumference_mm == 0 ||
			(in->source != WHEEL_SOURCE_NONE && in->source != WHEEL_SOURCE_PULSE)) {
		signal_set_invalid(&wheel->speed_kph, now_ms);
		return;
	}
	if (in->source == WHEEL_SOURCE_NONE) {
		signal_set_absent(&wheel->speed_kph);
		return;
	}

	const sampler_pulse_out_t *o = &in->pulse;
	wheel->pulse_count += o->edge_count;
	float speed_kph = 0.0f;
	if (o->has_edge) {
		uint32_t age_ticks = in->sample_tick - o->last_edge_tick;
		wheel->pulse_age_ms = age_ticks / WHEEL_TICKS_PER_MS;
		if (o->last_period_ticks > 0) {
			// Once the next pulse is overdue, decay as if it had just arrived.
			uint32_t period = age_ticks > o->last_period_ticks ? age_ticks : o->last_period_ticks;
			speed_kph = (float)p->wheel_circumference_mm * WHEEL_KPH_MM_TICKS /
					((float)p->wheel_pulses_per_rev * (float)period);
		}
	}
	if (speed_kph < WHEEL_SPEED_MIN_KPH) {
		speed_kph = 0.0f;
	}
	signal_update(&wheel->speed_kph, speed_kph, now_ms);
}
