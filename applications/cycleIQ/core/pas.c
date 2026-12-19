#include "pas.h"

#include <stddef.h>
#include <string.h>

// rpm = 60 s / (period * magnets), with the period in sampler ticks.
#define PAS_RPM_TICKS (60.0f * 1000000.0f / (float)SAMPLER_TICK_US)
// Weight of each new period in the smoothed one. One sample of jitter is 0.7%
// of a 120 rpm, 36-magnet period; smoothing keeps cadence well inside 1%.
#define PAS_PERIOD_ALPHA 0.25f
// Once the next pulse is this late, the time since the last one bounds the
// cadence, so a slowing crank reaches the minimum before its next pulse.
#define PAS_LATE_FACTOR 1.25f

void pas_init(pas_t *pas) {
	if (pas == NULL) {
		return;
	}
	memset(pas, 0, sizeof(*pas));
}

pas_source_t pas_source(const params_t *p, pin_roles_error_t roles, uint8_t *pin) {
	if (p == NULL) {
		return PAS_SOURCE_INVALID;
	}
	size_t a = PIN_ROLES_MAX_PINS;
	size_t b = PIN_ROLES_MAX_PINS;
	for (size_t i = 0; i < PIN_ROLES_MAX_PINS; i++) {
		if (p->pin_role[i] == PARAMS_PIN_ROLE_PAS_A && a == PIN_ROLES_MAX_PINS) {
			a = i;
		} else if (p->pin_role[i] == PARAMS_PIN_ROLE_PAS_B && b == PIN_ROLES_MAX_PINS) {
			b = i;
		}
	}
	if (a == PIN_ROLES_MAX_PINS && b == PIN_ROLES_MAX_PINS) {
		return PAS_SOURCE_NONE;
	}
	bool two_wire = b < PIN_ROLES_MAX_PINS;
	if (roles != PIN_ROLES_OK || a == PIN_ROLES_MAX_PINS || two_wire != (p->pas_sensor == PARAMS_PAS_SENSOR_TWO_WIRE)) {
		return PAS_SOURCE_INVALID;
	}
	if (pin != NULL) {
		*pin = (uint8_t)a;
	}
	return two_wire ? PAS_SOURCE_TWO_WIRE : PAS_SOURCE_ONE_WIRE;
}

static void stop(pas_t *pas) {
	pas->active = false;
	pas->start_pulses = 0;
	pas->period_ticks = 0.0f;
}

static void set_missing(pas_t *pas, bool invalid, uint32_t now_ms) {
	if (invalid) {
		signal_set_invalid(&pas->cadence_rpm, now_ms);
		signal_set_invalid(&pas->pedalling, now_ms);
	} else {
		signal_set_absent(&pas->cadence_rpm);
		signal_set_absent(&pas->pedalling);
	}
	pas->recent_edge = false;
	pas->direction = PAS_DIRECTION_UNKNOWN;
	pas->over_max_cadence = false;
	stop(pas);
}

static uint8_t direction_of(const sampler_pulse_out_t *o, bool two_wire) {
	if (!o->has_edge) {
		return PAS_DIRECTION_UNKNOWN;
	}
	if (!two_wire || o->direction > 0) {
		return PAS_DIRECTION_FORWARD;
	}
	return o->direction < 0 ? PAS_DIRECTION_BACKWARD : PAS_DIRECTION_UNKNOWN;
}

void pas_step(pas_t *pas, const params_t *p, const pas_input_t *in, uint32_t now_ms) {
	if (pas == NULL) {
		return;
	}
	if (p == NULL || in == NULL || p->pas_magnets == 0 ||
			(in->source != PAS_SOURCE_NONE && in->source != PAS_SOURCE_ONE_WIRE && in->source != PAS_SOURCE_TWO_WIRE)) {
		set_missing(pas, true, now_ms);
		return;
	}
	if (in->source == PAS_SOURCE_NONE) {
		set_missing(pas, false, now_ms);
		return;
	}

	const sampler_pulse_out_t *o = &in->pulse;
	bool two_wire = in->source == PAS_SOURCE_TWO_WIRE;
	uint32_t stop_ticks = (uint32_t)p->pas_stop_delay_ms * 1000U / SAMPLER_TICK_US;
	uint32_t age_ticks = o->has_edge ? in->sample_tick - o->last_edge_tick : UINT32_MAX;
	pas->recent_edge = age_ticks <= stop_ticks;
	pas->direction = direction_of(o, two_wire);
	bool backward = two_wire && (o->reverse_edge_count > 0 || pas->direction != PAS_DIRECTION_FORWARD);

	if (backward || age_ticks > stop_ticks) {
		stop(pas);
	} else if (o->edge_count > 0) {
		uint32_t period = o->last_period_ticks;
		// A period longer than the stop delay spans a stop: it isn't a cadence.
		if (period > 0 && period <= stop_ticks) {
			if (pas->period_ticks <= 0.0f) {
				pas->period_ticks = (float)period;
			} else {
				pas->period_ticks += PAS_PERIOD_ALPHA * ((float)period - pas->period_ticks);
			}
		}
		uint32_t pulses = pas->start_pulses + o->edge_count;
		pas->start_pulses = (uint8_t)(pulses > UINT8_MAX ? UINT8_MAX : pulses);
	}

	float cadence_rpm = 0.0f;
	if (pas->period_ticks > 0.0f) {
		float period = pas->period_ticks;
		if ((float)age_ticks > period * PAS_LATE_FACTOR) {
			period = (float)age_ticks;
		}
		cadence_rpm = PAS_RPM_TICKS / (period * (float)p->pas_magnets);
	}

	if (pas->active && cadence_rpm < p->pas_cadence_min_rpm) {
		stop(pas);
	} else if (!pas->active && !backward && pas->start_pulses >= p->pas_start_pulses &&
			cadence_rpm >= p->pas_cadence_min_rpm) {
		pas->active = true;
	}

	if (cadence_rpm > p->pas_cadence_max_rpm) {
		pas->over_max_cadence = true;
	} else if (cadence_rpm <= p->pas_cadence_max_rpm - p->pas_cadence_max_hysteresis_rpm) {
		pas->over_max_cadence = false;
	}

	signal_update(&pas->cadence_rpm, cadence_rpm, now_ms);
	signal_update(&pas->pedalling, pas->active ? 1.0f : 0.0f, now_ms);
}
