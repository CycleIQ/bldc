#include "sampler.h"

#include <stddef.h>
#include <string.h>

// Quadrature steps [old][new], state = (a << 1) | b. Forward is A leading B:
// 00 -> 10 -> 11 -> 01 -> 00. Both lines changing in one sample can't be
// ordered, so it moves nothing.
static const int8_t quad_step_table[4][4] = {
	{ 0, -1, 1, 0 },
	{ 1, 0, 0, -1 },
	{ -1, 0, 0, 1 },
	{ 0, 1, -1, 0 },
};

static void debounce_init(sampler_debounce_t *d) {
	d->level = SAMPLER_LEVEL_UNKNOWN;
	d->candidate = SAMPLER_LEVEL_UNKNOWN;
	d->count = 0;
}

// True when a known level flips. Adopting the first level is not a flip.
static bool debounce_step(sampler_debounce_t *d, uint8_t raw, uint8_t n) {
	if (raw == d->level) {
		d->count = 0;
		return false;
	}
	if (raw != d->candidate || d->count == 0) {
		d->candidate = raw;
		d->count = 0;
	}
	d->count++;
	if (d->count < n) {
		return false;
	}
	bool flipped = d->level != SAMPLER_LEVEL_UNKNOWN;
	d->level = raw;
	d->count = 0;
	return flipped;
}

static void pulse_edge(sampler_pulse_out_t *o, int8_t direction, uint32_t tick) {
	if (o->has_edge && o->direction == direction) {
		o->last_period_ticks = tick - o->last_edge_tick;
	} else {
		o->last_period_ticks = 0;
	}
	o->has_edge = true;
	o->last_edge_tick = tick;
	o->direction = direction;
	if (direction < 0) {
		o->reverse_edge_count++;
	} else {
		o->edge_count++;
	}
}

static void pulse_expire(sampler_pulse_out_t *o, uint32_t tick) {
	if (o->has_edge && (uint32_t)(tick - o->last_edge_tick) > SAMPLER_EDGE_MAX_AGE_TICKS) {
		o->has_edge = false;
		o->last_period_ticks = 0;
	}
}

// Returns the debounced active state.
static bool pulse_step(sampler_pulse_t *ch, const sampler_cfg_t *cfg, bool active, uint32_t tick) {
	if (debounce_step(&ch->db, active, cfg->debounce_samples) && active) {
		pulse_edge(&ch->out, 0, tick);
	}
	pulse_expire(&ch->out, tick);
	return ch->db.level == 1;
}

void sampler_pulse_init(sampler_pulse_t *ch) {
	if (ch == NULL) {
		return;
	}
	memset(ch, 0, sizeof(*ch));
	debounce_init(&ch->db);
}

void sampler_quad_init(sampler_quad_t *ch) {
	if (ch == NULL) {
		return;
	}
	memset(ch, 0, sizeof(*ch));
	debounce_init(&ch->a);
	debounce_init(&ch->b);
}

void sampler_analog_init(sampler_analog_t *ch) {
	if (ch == NULL) {
		return;
	}
	memset(ch, 0, sizeof(*ch));
}

void sampler_ntc_pulse_init(sampler_ntc_pulse_t *ch) {
	if (ch == NULL) {
		return;
	}
	memset(ch, 0, sizeof(*ch));
	sampler_pulse_init(&ch->pulse);
}

void sampler_digital_step(sampler_pulse_t *ch, const sampler_cfg_t *cfg, bool level, uint32_t tick) {
	if (ch == NULL || cfg == NULL) {
		return;
	}
	pulse_step(ch, cfg, level == cfg->active_high, tick);
}

void sampler_analog_threshold_step(sampler_pulse_t *ch, const sampler_cfg_t *cfg, uint16_t adc, uint32_t tick) {
	if (ch == NULL || cfg == NULL) {
		return;
	}
	pulse_step(ch, cfg, adc < cfg->threshold_adc, tick);
}

// An edge needs a full cycle (4 net quarter steps) since the last one, so
// rocking the pedals or a debounced glitch inside one cycle is no edge.
void sampler_quad_step(sampler_quad_t *ch, const sampler_cfg_t *cfg, bool a, bool b, uint32_t tick) {
	if (ch == NULL || cfg == NULL) {
		return;
	}
	uint8_t old_a = ch->a.level;
	uint8_t old_b = ch->b.level;
	bool flipped_a = debounce_step(&ch->a, a, cfg->debounce_samples);
	bool flipped_b = debounce_step(&ch->b, b, cfg->debounce_samples);
	if (flipped_a || flipped_b) {
		if (old_a != SAMPLER_LEVEL_UNKNOWN && old_b != SAMPLER_LEVEL_UNKNOWN) {
			unsigned from = (unsigned)((old_a << 1) | old_b);
			unsigned to = (unsigned)((ch->a.level << 1) | ch->b.level);
			ch->steps = (int8_t)(ch->steps + quad_step_table[from][to]);
		}
		if (ch->steps >= 4) {
			ch->steps = 0;
			pulse_edge(&ch->out, 1, tick);
		} else if (ch->steps <= -4) {
			ch->steps = 0;
			pulse_edge(&ch->out, -1, tick);
		}
	}
	pulse_expire(&ch->out, tick);
}

void sampler_analog_step(sampler_analog_t *ch, uint16_t adc) {
	if (ch == NULL || ch->n == UINT16_MAX) {
		return;
	}
	ch->sum += adc;
	ch->n++;
}

// Temperature only from samples above the threshold, outside a pulse and
// past the guard window after one, while the line settles back.
void sampler_ntc_pulse_step(sampler_ntc_pulse_t *ch, const sampler_cfg_t *cfg, uint16_t adc, uint32_t tick) {
	if (ch == NULL || cfg == NULL) {
		return;
	}
	bool below = adc < cfg->threshold_adc;
	uint8_t was = ch->pulse.db.level;
	bool in_pulse = pulse_step(&ch->pulse, cfg, below, tick);
	if (was == 1 && !in_pulse) {
		ch->guarding = true;
		ch->pulse_end_tick = tick;
	}
	if (ch->guarding && (uint32_t)(tick - ch->pulse_end_tick) >= cfg->guard_ticks) {
		ch->guarding = false;
	}
	if (ch->pulse.db.level == 0 && !below && !ch->guarding) {
		sampler_analog_step(&ch->temp, adc);
	}
}

void sampler_pulse_take(sampler_pulse_out_t *src, sampler_pulse_out_t *dst) {
	if (src == NULL || dst == NULL) {
		return;
	}
	*dst = *src;
	src->edge_count = 0;
	src->reverse_edge_count = 0;
}

void sampler_analog_take(sampler_analog_t *src, sampler_analog_t *dst) {
	if (src == NULL || dst == NULL) {
		return;
	}
	*dst = *src;
	src->sum = 0;
	src->n = 0;
}
