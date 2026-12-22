#include "pas.h"

#include <stddef.h>
#include <string.h>

#define US_PER_MIN 60000000.0f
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

static void stop(pas_t *pas) {
	pas->active = false;
	pas->start_pulses = 0;
	pas->period_us = 0.0f;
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

void pas_step(pas_t *pas, const params_t *p, const pulse_input_t *in, uint32_t now_ms) {
	if (pas == NULL) {
		return;
	}
	if (p != NULL && in != NULL && in->status == SIGNAL_ABSENT) {
		set_missing(pas, false, now_ms);
		return;
	}
	if (p == NULL || in == NULL || in->status != SIGNAL_OK || p->pas_magnets == 0) {
		set_missing(pas, true, now_ms);
		return;
	}

	uint32_t stop_us = (uint32_t)p->pas_stop_delay_ms * 1000U;
	bool backward = in->backward || in->backward_pulses > 0;
	pas->recent_edge = in->age_us <= stop_us;
	if (in->age_us == INPUT_NO_PULSE) {
		pas->direction = PAS_DIRECTION_UNKNOWN;
	} else {
		pas->direction = in->backward ? PAS_DIRECTION_BACKWARD : PAS_DIRECTION_FORWARD;
	}

	if (backward || !pas->recent_edge) {
		stop(pas);
	} else if (in->forward_pulses > 0) {
		// A period longer than the stop delay spans a stop: it isn't a cadence.
		if (in->period_us > 0 && in->period_us <= stop_us) {
			if (pas->period_us <= 0.0f) {
				pas->period_us = (float)in->period_us;
			} else {
				pas->period_us += PAS_PERIOD_ALPHA * ((float)in->period_us - pas->period_us);
			}
		}
		uint32_t pulses = pas->start_pulses + in->forward_pulses;
		pas->start_pulses = (uint8_t)(pulses > UINT8_MAX ? UINT8_MAX : pulses);
	}

	float cadence_rpm = 0.0f;
	if (pas->period_us > 0.0f) {
		float period_us = pas->period_us;
		if ((float)in->age_us > period_us * PAS_LATE_FACTOR) {
			period_us = (float)in->age_us;
		}
		cadence_rpm = US_PER_MIN / (period_us * (float)p->pas_magnets);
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
