/*
 * hal_motor: applies the core's command and battery current limit; never brakes
 * (v1 has no regen).
 * Control thread only. To stop the motor, core's command goes to 0; a
 * release from elsewhere would be overridden by the next tick.
 *
 * Release is applied once, when driving stops, not every tick: from this
 * thread (above NORMALPRIO) a per-tick release can preempt motor detection
 * between mc_interface_lock_override_once() and its command and use up the
 * override.
 *
 * The VESC timeout is shared with VESC Tool and CAN, so while they send, a
 * stalled tick doesn't trip it (architecture.md, "Backstops").
 */
#ifndef CYCLEIQ_HAL_MOTOR_H
#define CYCLEIQ_HAL_MOTOR_H

#include "core/core.h"

#include <stdbool.h>

void hal_motor_init(void);
// Drives (returns true) only for a finite command > 0 with output_fault clear;
// anything else releases once and returns false.
bool hal_motor_apply(const core_outputs_t *outputs);
// The app's only timeout_reset(): last in a tick, and only if apply drove.
void hal_motor_feed_timeout(void);
// For app stop, after the control thread has exited.
void hal_motor_release(void);

#endif
