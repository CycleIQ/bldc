#include "input_map.h"

#include <string.h>

void input_map_init(input_map_t *map, const params_t *p) {
	memset(map, INPUT_MAP_NONE, sizeof(*map));
	for (uint8_t i = 0; i < PIN_ROLES_MAX_PINS; i++) {
		switch (p->pin_role[i]) {
		case PARAMS_PIN_ROLE_PAS_A: map->pas = i; break;
		case PARAMS_PIN_ROLE_PAS_B:
			if (map->pas == INPUT_MAP_NONE) {
				map->pas = i;
			}
			break;
		case PARAMS_PIN_ROLE_WHEEL:
		case PARAMS_PIN_ROLE_MOTOR_NTC_WHEEL: map->wheel = i; break;
		default: break;
		}
	}
}

static uint8_t pin_status(const pin_samples_t *s, uint8_t pin) {
	if (pin == INPUT_MAP_NONE) {
		return SIGNAL_ABSENT;
	}
	bool sampled = s->roles.error == PIN_ROLES_OK && s->pins[pin].role != PARAMS_PIN_ROLE_NONE;
	return sampled ? SIGNAL_OK : SIGNAL_INVALID;
}

// The sampler keeps an edge for about 30 h, microseconds reach 71 minutes.
static uint32_t ticks_to_us(uint32_t ticks) {
	const uint32_t max_us = INPUT_NO_PULSE - 1;
	return ticks > max_us / SAMPLER_TICK_US ? max_us : ticks * SAMPLER_TICK_US;
}

static pulse_input_t read_pulse(const pin_samples_t *s, uint8_t pin) {
	pulse_input_t in = { .status = pin_status(s, pin), .age_us = INPUT_NO_PULSE };
	if (in.status == SIGNAL_OK) {
		const sampler_pulse_out_t *o = &s->pins[pin].pulse;
		in.forward_pulses = o->edge_count;
		in.backward_pulses = o->reverse_edge_count;
		if (o->has_edge) {
			in.backward = o->direction < 0;
			in.period_us = ticks_to_us(o->last_period_ticks);
			in.age_us = ticks_to_us(s->tick - o->last_edge_tick);
		}
	}
	return in;
}

void input_map_read(const input_map_t *map, const pin_samples_t *samples, sensor_inputs_t *out) {
	*out = (sensor_inputs_t){ .pas = read_pulse(samples, map->pas), .wheel = read_pulse(samples, map->wheel) };
}
