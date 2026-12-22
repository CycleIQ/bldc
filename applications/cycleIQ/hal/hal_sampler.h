/*
 * hal_sampler: the 10 kHz TIM7 input ISR and its pin setup (docs/architecture.md,
 * "One sampling ISR"). start and stop run from thread context with the control
 * thread stopped; take runs once per tick from the control thread.
 */
#ifndef CYCLEIQ_HAL_SAMPLER_H
#define CYCLEIQ_HAL_SAMPLER_H

#include "core/input_map.h"
#include "core/params.h"

#include <stdint.h>

typedef struct {
	uint32_t max_cycles; // longest ISR body, wall time in core clock cycles, FOC preemption included
	uint64_t samples;
	uint64_t total_cycles;
} hal_sampler_stats_t;

void hal_sampler_start(const params_t *p);
void hal_sampler_stop(void);
// Copies and clears the hand-off into samples. Stops sampling, as an input
// fault, if an upstream peripheral was enabled on a pin with a role.
void hal_sampler_take(pin_samples_t *samples);
void hal_sampler_get_stats(hal_sampler_stats_t *stats);
// pin_upstream_t bits of the peripherals the live app and motor config enable.
uint32_t hal_sampler_enabled_upstream(void);

#endif
