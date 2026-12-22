#include "motor_temp.h"

#include <math.h>
#include <stddef.h>

#define VESC_TEMP_MAX_C 600.0f
#define RAIL_MARGIN 0.01f // of the reference

float motor_temp_override_c(const signal_f32_t *temp_c, const params_t *p, uint32_t now_ms, float cutoff_c) {
	if (p && signal_ok(temp_c, now_ms, p->ntc_hold_ms)) {
		return temp_c->value;
	}
	return cutoff_c > 0.0f && cutoff_c <= VESC_TEMP_MAX_C ? cutoff_c : VESC_TEMP_MAX_C;
}

void motor_temp_step(signal_f32_t *temp_c, const params_t *p, const analog_input_t *ntc, uint32_t now_ms) {
	if (!temp_c) {
		return;
	}
	if (p && ntc->status == SIGNAL_ABSENT) {
		signal_set_absent(temp_c);
		return;
	}
	if (!p || ntc->status != SIGNAL_OK || !p->ntc_beta_k || !p->ntc_r25_ohm || !p->ntc_divider_ohm ||
			p->ntc_pull > PARAMS_NTC_PULL_DOWN) {
		signal_set_invalid(temp_c, now_ms);
		return;
	}
	if (!ntc->fresh) {
		if (temp_c->status == SIGNAL_OK && !signal_ok(temp_c, now_ms, p->ntc_hold_ms)) {
			signal_set_stale(temp_c);
		}
		return;
	}
	float ratio = ntc->voltage_v / ntc->ref_v;
	// Allow for ADC noise on an open or shorted input. A zero or non-finite reference fails too.
	if (!(ratio > RAIL_MARGIN && ratio < 1.0f - RAIL_MARGIN)) {
		signal_set_invalid(temp_c, now_ms);
		return;
	}
	if (p->ntc_pull == PARAMS_NTC_PULL_DOWN) {
		ratio = 1.0f - ratio;
	}
	float resistance_ohm = (float)p->ntc_divider_ohm * ratio / (1.0f - ratio);
	float reading_c = 1.0f / (1.0f / 298.15f + logf(resistance_ohm / p->ntc_r25_ohm) / p->ntc_beta_k) - 273.15f;
	// A high-resistance fault can look colder than -40 C even inside the rails.
	// Above 600 C VESC would substitute -100 C.
	if (!(reading_c >= -40.0f && reading_c <= VESC_TEMP_MAX_C)) {
		signal_set_invalid(temp_c, now_ms);
		return;
	}
	// Zero hold expires on the first tick without samples, but adjacent ticks still filter.
	uint32_t filter_age_ms = p->ntc_hold_ms ? p->ntc_hold_ms : 1;
	if (p->ntc_filter_ms && signal_ok(temp_c, now_ms, filter_age_ms)) {
		float dt_ms = (float)signal_age_ms(temp_c, now_ms);
		reading_c = temp_c->value + dt_ms / (p->ntc_filter_ms + dt_ms) * (reading_c - temp_c->value);
	}
	signal_update(temp_c, reading_c, now_ms);
}
