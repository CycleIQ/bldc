#include "wheel.h"

#include <stddef.h>

#define KPH_PER_MM_PER_US 3600.0f

void wheel_init(wheel_t *wheel) {
	if (wheel == NULL) {
		return;
	}
	signal_set_absent(&wheel->speed_kph);
	wheel->pulse_age_ms = WHEEL_NO_PULSE_MS;
	wheel->pulse_count = 0;
}

void wheel_step(wheel_t *wheel, const params_t *p, const pulse_input_t *in, uint32_t now_ms) {
	if (wheel == NULL) {
		return;
	}
	wheel->pulse_age_ms = WHEEL_NO_PULSE_MS;
	if (p != NULL && in != NULL && in->status == SIGNAL_ABSENT) {
		signal_set_absent(&wheel->speed_kph);
		return;
	}
	if (p == NULL || in == NULL || in->status != SIGNAL_OK || p->wheel_pulses_per_rev == 0 ||
			p->wheel_circumference_mm == 0) {
		signal_set_invalid(&wheel->speed_kph, now_ms);
		return;
	}

	wheel->pulse_count += in->forward_pulses;
	float speed_kph = 0.0f;
	if (in->age_us != INPUT_NO_PULSE) {
		wheel->pulse_age_ms = in->age_us / 1000U;
		if (in->period_us > 0) {
			// Once the next pulse is overdue, decay as if it had just arrived.
			uint32_t period_us = in->age_us > in->period_us ? in->age_us : in->period_us;
			speed_kph = (float)p->wheel_circumference_mm * KPH_PER_MM_PER_US /
					((float)p->wheel_pulses_per_rev * (float)period_us);
		}
	}
	if (speed_kph < WHEEL_SPEED_MIN_KPH) {
		speed_kph = 0.0f;
	}
	signal_update(&wheel->speed_kph, speed_kph, now_ms);
}
