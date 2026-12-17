/*
 * hal_motor: applies the core's command; never brakes (v1 has no regen).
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
// Returns true when this tick drove the motor.
bool hal_motor_apply(const core_outputs_t *outputs);
void hal_motor_feed_timeout(void);
void hal_motor_release(void);

#endif
