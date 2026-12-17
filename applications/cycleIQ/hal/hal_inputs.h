/*
 * hal_inputs: builds the core_inputs_t snapshot once per control tick.
 *
 * Called only from the control thread. hal_inputs_init() restarts the core
 * millisecond clock at 0; hal_inputs_read() then fills every field of the
 * snapshot from the ChibiOS system time and VESC's getters (mc_interface).
 *
 * now_ms is derived from the ChibiOS system time (10 kHz, wraps after about
 * 5 days) by accumulating the elapsed ticks, so it counts real milliseconds
 * since hal_inputs_init() and wraps only at 2^32 ms, as core/signal.h expects.
 * hal_inputs_read() must run at least every 2^31 system ticks (about 2.5
 * days); at 1 kHz it always does.
 *
 * The amp-hour and watt-hour counters are VESC's, read without reset: they
 * count from VESC start, not from app start.
 */
#ifndef CYCLEIQ_HAL_INPUTS_H
#define CYCLEIQ_HAL_INPUTS_H

#include "core/core.h"

void hal_inputs_init(void);
void hal_inputs_read(core_inputs_t *inputs);

#endif
