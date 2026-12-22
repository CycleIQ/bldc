/*
 * hal_inputs: builds the core_inputs_t snapshot, from the control thread only.
 *
 * now_ms accumulates ChibiOS ticks instead of converting the system time,
 * which wraps after about 5 days at 10 kHz; core/signal.h needs a clock that
 * wraps only at 2^32 ms.
 */
#ifndef CYCLEIQ_HAL_INPUTS_H
#define CYCLEIQ_HAL_INPUTS_H

#include "core/core.h"
#include "core/input_map.h"

// p: the parameters hal_sampler_start() got.
void hal_inputs_init(const params_t *p);
// samples gets the per-pin data the sensor inputs were built from, for cycleiq_inputs.
void hal_inputs_read(core_inputs_t *inputs, pin_samples_t *samples);

#endif
