#include "signal.h"

#include <math.h>

bool signal_ok(const signal_f32_t *s, uint32_t now_ms, uint32_t max_age_ms) {
	if (s == 0 || s->status != SIGNAL_OK) {
		return false;
	}
	return (uint32_t)(now_ms - s->t_ms) <= max_age_ms;
}

uint32_t signal_age_ms(const signal_f32_t *s, uint32_t now_ms) {
	if (s == 0) {
		return UINT32_MAX;
	}
	return (uint32_t)(now_ms - s->t_ms);
}

void signal_update(signal_f32_t *s, float value, uint32_t now_ms) {
	if (s == 0) {
		return;
	}
	if (!isfinite(value)) {
		signal_set_invalid(s, now_ms);
		return;
	}
	s->value = value;
	s->t_ms = now_ms;
	s->status = SIGNAL_OK;
}

void signal_set_invalid(signal_f32_t *s, uint32_t now_ms) {
	if (s == 0) {
		return;
	}
	s->value = 0.0f;
	s->t_ms = now_ms;
	s->status = SIGNAL_INVALID;
}

void signal_set_stale(signal_f32_t *s) {
	if (s == 0) {
		return;
	}
	s->status = SIGNAL_STALE;
}

void signal_set_absent(signal_f32_t *s) {
	if (s == 0) {
		return;
	}
	s->value = 0.0f;
	s->t_ms = 0;
	s->status = SIGNAL_ABSENT;
}
