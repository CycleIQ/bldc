#include "input_plan.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static sampler_cfg_t base_cfg(const params_t *p, float adc_ref_v) {
	sampler_cfg_t cfg;
	memset(&cfg, 0, sizeof(cfg));

	uint32_t debounce = ((uint32_t)p->input_debounce_us + SAMPLER_TICK_US - 1) / SAMPLER_TICK_US;
	cfg.debounce_samples = (uint8_t)(debounce > UINT8_MAX ? UINT8_MAX : debounce);

	// A bad reference gives threshold 0: an analog pulse is then never active.
	float counts = p->pulse_threshold_v / adc_ref_v * (float)INPUT_PLAN_ADC_MAX;
	if (isfinite(counts) && adc_ref_v > 0.0f && counts > 0.0f) {
		cfg.threshold_adc = counts >= (float)INPUT_PLAN_ADC_MAX ? INPUT_PLAN_ADC_MAX : (uint16_t)(counts + 0.5f);
	}

	uint32_t guard = (uint32_t)p->ntc_pulse_guard_ms * (1000 / SAMPLER_TICK_US);
	cfg.guard_ticks = (uint16_t)(guard > UINT16_MAX ? UINT16_MAX : guard);
	return cfg;
}

static size_t find_role(const params_t *p, uint8_t role) {
	for (size_t i = 0; i < PIN_ROLES_MAX_PINS; i++) {
		if (p->pin_role[i] == role) {
			return i;
		}
	}
	return PIN_ROLES_MAX_PINS;
}

bool input_plan_build(const pin_board_t *board, const params_t *p, uint32_t enabled_upstream, float adc_ref_v,
		input_ch_t ch[PIN_ROLES_MAX_PINS], pin_roles_result_t *result) {
	if (ch != NULL) {
		memset(ch, 0, sizeof(input_ch_t) * PIN_ROLES_MAX_PINS);
	}
	if (ch == NULL || p == NULL) {
		if (result) {
			result->error = PIN_ROLES_ERR_BAD_TABLE;
			result->pin = 0;
		}
		return false;
	}
	if (!pin_roles_validate(board, p->pin_role, p->pin_pull, enabled_upstream, result)) {
		return false;
	}

	size_t pas_b = find_role(p, PARAMS_PIN_ROLE_PAS_B);
	for (size_t i = 0; i < board->count; i++) {
		uint8_t role = p->pin_role[i];
		input_ch_t *c = &ch[i];
		c->role = role;
		c->pull = p->pin_pull[i];
		c->cfg = base_cfg(p, adc_ref_v);
		c->cfg.active_high = c->pull == PARAMS_PIN_PULL_DOWN;
		c->digital = (board->pins[i].caps & PIN_CAP_PULSE_DIGITAL) != 0;

		switch (role) {
		case PARAMS_PIN_ROLE_PAS_A:
			c->kind = pas_b < PIN_ROLES_MAX_PINS ? INPUT_CH_QUAD : INPUT_CH_PULSE;
			c->pin_b = (uint8_t)pas_b;
			break;
		case PARAMS_PIN_ROLE_PAS_B: c->kind = INPUT_CH_QUAD_B; break;
		case PARAMS_PIN_ROLE_WHEEL: c->kind = INPUT_CH_PULSE; break;
		case PARAMS_PIN_ROLE_BRAKE_DIGITAL:
			c->kind = INPUT_CH_LEVEL;
			c->digital = true;
			c->cfg.active_high = true;
			break;
		case PARAMS_PIN_ROLE_BRAKE_ANALOG:
		case PARAMS_PIN_ROLE_TORQUE_ANALOG:
		case PARAMS_PIN_ROLE_MOTOR_NTC:
			c->kind = INPUT_CH_ANALOG;
			c->digital = false;
			break;
		case PARAMS_PIN_ROLE_MOTOR_NTC_WHEEL:
			c->kind = INPUT_CH_NTC_PULSE;
			c->digital = false;
			break;
		default: memset(c, 0, sizeof(*c)); break;
		}
		if (c->kind != INPUT_CH_NONE && !c->digital && board->pins[i].adc_index < 0) {
			memset(ch, 0, sizeof(input_ch_t) * PIN_ROLES_MAX_PINS);
			if (result) {
				result->error = PIN_ROLES_ERR_BAD_TABLE;
				result->pin = (uint8_t)i;
			}
			return false;
		}
	}
	return true;
}

bool input_plan_upstream_conflict(const pin_board_t *board, const input_ch_t ch[PIN_ROLES_MAX_PINS],
		uint32_t enabled_upstream, pin_roles_result_t *result, uint32_t *taken) {
	if (taken) {
		*taken = 0;
	}
	if (board == NULL || ch == NULL || board->count > PIN_ROLES_MAX_PINS) {
		return false;
	}
	bool conflict = false;
	for (size_t i = board->count; i-- > 0;) {
		uint32_t owners = board->pins[i].upstream & enabled_upstream;
		if (ch[i].kind == INPUT_CH_NONE || owners == 0) {
			continue;
		}
		conflict = true;
		if (result) {
			result->error = PIN_ROLES_ERR_UPSTREAM;
			result->pin = (uint8_t)i;
		}
		if (taken && (owners & ~(uint32_t)PIN_UPSTREAM_READ_ONLY) != 0) {
			*taken |= 1UL << i;
		}
	}
	return conflict;
}
