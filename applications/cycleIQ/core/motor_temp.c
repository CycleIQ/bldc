#include "motor_temp.h"
#include "input_plan.h"

#include <math.h>

void motor_temp_step(signal_f32_t *temp_c, const params_t *p, sampler_analog_t samples, uint32_t now_ms) {
	if (!temp_c) {
		return;
	}
	if (!p || !p->ntc_beta_k || !p->ntc_r25_ohm || !p->ntc_divider_ohm || p->ntc_pull > PARAMS_NTC_PULL_DOWN) {
		signal_set_invalid(temp_c, now_ms);
		return;
	}
	if (!samples.n) {
		if (temp_c->status == SIGNAL_OK && !signal_ok(temp_c, now_ms, p->ntc_hold_ms)) {
			signal_set_stale(temp_c);
		}
		return;
	}
	float adc = (float)samples.sum / samples.n;
	// Allow for ADC noise on an open or shorted input.
	const float rail_margin = 0.01f * INPUT_PLAN_ADC_MAX;
	if (adc <= rail_margin || adc >= INPUT_PLAN_ADC_MAX - rail_margin) {
		signal_set_invalid(temp_c, now_ms);
		return;
	}
	if (p->ntc_pull == PARAMS_NTC_PULL_DOWN) {
		adc = INPUT_PLAN_ADC_MAX - adc;
	}
	float resistance_ohm = (float)p->ntc_divider_ohm * adc / (INPUT_PLAN_ADC_MAX - adc);
	float reading_c = 1.0f / (1.0f / 298.15f + logf(resistance_ohm / p->ntc_r25_ohm) / p->ntc_beta_k) - 273.15f;
	// A high-resistance fault can look colder than -40 C even inside the rails.
	// Above 600 C VESC would substitute -100 C.
	if (!(reading_c >= -40.0f && reading_c <= 600.0f)) {
		signal_set_invalid(temp_c, now_ms);
		return;
	}
	// Zero hold expires on the first empty batch, but adjacent ticks still filter.
	uint32_t filter_age_ms = p->ntc_hold_ms ? p->ntc_hold_ms : 1;
	if (p->ntc_filter_ms && signal_ok(temp_c, now_ms, filter_age_ms)) {
		float dt_ms = (float)signal_age_ms(temp_c, now_ms);
		reading_c = temp_c->value + dt_ms / (p->ntc_filter_ms + dt_ms) * (reading_c - temp_c->value);
	}
	signal_update(temp_c, reading_c, now_ms);
}
