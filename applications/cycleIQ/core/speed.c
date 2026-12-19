#include "speed.h"

#include <math.h>

// At 2 km/h a 3 m wheel with one pulse per turn takes 5400 ms between pulses.
#define WHEEL_SENSOR_LOST_MS 6000U

static void check_loss(speed_t *s, const wheel_t *wheel, bool fresh, bool moving, uint32_t now_ms) {
	if (fresh && wheel->pulse_count != s->pulse_count && wheel->pulse_age_ms < WHEEL_SENSOR_LOST_MS) {
		s->wheel_sensor_lost = false;
		if (s->timing) {
			s->loss_start_ms = now_ms - wheel->pulse_age_ms;
		}
	}
	if (fresh) {
		s->pulse_count = wheel->pulse_count;
	}

	if (!moving) {
		s->timing = false;
	} else if (!s->timing) {
		s->loss_start_ms = now_ms;
		s->timing = true;
	} else if (now_ms - s->loss_start_ms >= WHEEL_SENSOR_LOST_MS &&
			(!fresh || wheel->pulse_age_ms >= WHEEL_SENSOR_LOST_MS)) {
		s->wheel_sensor_lost = true;
	}
}

void speed_step(speed_t *s, const params_t *p, float erpm, const wheel_t *wheel, uint32_t now_ms) {
	if (!s) {
		return;
	}
	signal_set_invalid(&s->speed_cutoff_kph, now_ms);
	signal_set_invalid(&s->speed_display_kph, now_ms);
	if (!p || (p->drive_type != PARAMS_DRIVE_TYPE_HUB && p->drive_type != PARAMS_DRIVE_TYPE_MID)) {
		s->timing = false;
		return;
	}
	bool hub = p->drive_type == PARAMS_DRIVE_TYPE_HUB;
	float motor_kph = NAN;
	float pp = p->hub_effective_pole_pairs;
	if (hub && isfinite(erpm) && isfinite(pp) && pp > 0 && p->wheel_circumference_mm > 0) {
		motor_kph = fabsf(erpm) * 0.00006f * (float)p->wheel_circumference_mm / pp;
	}
	bool motor_ok = isfinite(motor_kph);
	bool wheel_ok = wheel && signal_ok(&wheel->speed_kph, now_ms, 0) && isfinite(wheel->speed_kph.value) &&
			wheel->speed_kph.value >= 0;
	if (hub && wheel_source(p, PIN_ROLES_OK, 0) != WHEEL_SOURCE_NONE) {
		check_loss(s, wheel, wheel_ok, motor_ok && motor_kph >= WHEEL_SPEED_MIN_KPH, now_ms);
	} else {
		s->timing = false;
		s->wheel_sensor_lost = false;
	}
	if (motor_ok) {
		signal_update(&s->speed_cutoff_kph, motor_kph, now_ms);
		s->speed_display_kph = s->speed_cutoff_kph;
	}
	if (wheel_ok && !s->wheel_sensor_lost) {
		s->speed_display_kph = wheel->speed_kph;
		if (!motor_ok || wheel->speed_kph.value > motor_kph) {
			s->speed_cutoff_kph = wheel->speed_kph;
		}
	}
}
