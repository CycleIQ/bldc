#include "input_map.h"

#include <string.h>

#include "input_plan.h"

_Static_assert(INPUT_BRAKE_LEVERS_MAX >= PIN_ROLES_MAX_PINS, "every pin can be a brake lever");

void input_map_init(input_map_t *map, const params_t *p) {
	memset(map, INPUT_MAP_NONE, sizeof(*map));
	map->brake_lever_count = 0;
	for (uint8_t i = 0; i < PIN_ROLES_MAX_PINS; i++) {
		switch (p->pin_role[i]) {
		case PARAMS_PIN_ROLE_PAS_A: map->pas = i; break;
		case PARAMS_PIN_ROLE_PAS_B:
			if (map->pas == INPUT_MAP_NONE) {
				map->pas = i;
			}
			break;
		case PARAMS_PIN_ROLE_WHEEL: map->wheel = i; break;
		case PARAMS_PIN_ROLE_TORQUE_ANALOG: map->torque = i; break;
		case PARAMS_PIN_ROLE_BRAKE_ANALOG: map->brake_analog = i; break;
		case PARAMS_PIN_ROLE_BRAKE_DIGITAL: map->brake_levers[map->brake_lever_count++] = i; break;
		case PARAMS_PIN_ROLE_MOTOR_NTC: map->motor_ntc = i; break;
		case PARAMS_PIN_ROLE_MOTOR_NTC_WHEEL: map->motor_ntc = map->wheel = i; break;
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

static analog_input_t read_analog(const pin_samples_t *s, uint8_t pin, float ref_v) {
	analog_input_t in = { .status = pin_status(s, pin), .ref_v = ref_v };
	if (in.status == SIGNAL_OK && s->pins[pin].analog.n > 0) {
		const sampler_analog_t *a = &s->pins[pin].analog;
		in.fresh = true;
		in.voltage_v = (float)a->sum / (float)a->n / (float)INPUT_PLAN_ADC_MAX * ref_v;
	}
	return in;
}

static brake_levers_input_t read_brake_levers(const pin_samples_t *s, const input_map_t *map) {
	brake_levers_input_t in = { .status = SIGNAL_ABSENT, .count = map->brake_lever_count };
	for (uint8_t i = 0; i < map->brake_lever_count; i++) {
		uint8_t pin = map->brake_levers[i];
		if (in.status != SIGNAL_INVALID) {
			in.status = pin_status(s, pin);
		}
		uint8_t level = s->pins[pin].level;
		in.level[i] = level == SAMPLER_LEVEL_UNKNOWN ? INPUT_LEVEL_UNKNOWN : level ? INPUT_LEVEL_HIGH : INPUT_LEVEL_LOW;
	}
	return in;
}

void input_map_read(const input_map_t *map, const pin_samples_t *samples, float adc_ref_v, sensor_inputs_t *out) {
	*out = (sensor_inputs_t){ .pas = read_pulse(samples, map->pas),
		.wheel = read_pulse(samples, map->wheel),
		.torque = read_analog(samples, map->torque, adc_ref_v),
		.brake_analog = read_analog(samples, map->brake_analog, adc_ref_v),
		.brake_digital = read_brake_levers(samples, map),
		.motor_ntc = read_analog(samples, map->motor_ntc, adc_ref_v) };
}
