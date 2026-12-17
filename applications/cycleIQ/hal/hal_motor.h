/*
 * hal_motor: applies the core's motor command and feeds the VESC timeout.
 *
 * hal_motor_apply() runs once per tick in the control thread, after
 * core_step(). A command above 0 A (and output_fault clear) is passed to
 * mc_interface_set_current(); anything else, 0 A, a negative or non-finite
 * value or output_fault, releases the motor with
 * mc_interface_release_motor(). The app never brakes: v1 has no regen.
 * VESC still clamps the command to its own current limits.
 *
 * hal_motor_feed_timeout() calls timeout_reset(). The control thread calls
 * it last in a tick, only after core_step() and hal_motor_apply() completed,
 * so a stalled tick lets VESC's timeout (about 50 ms, 0 A brake current in
 * the cycleIQ boards' appconf) stop the motor.
 *
 * hal_motor_release() releases the motor, for app stop.
 */
#ifndef CYCLEIQ_HAL_MOTOR_H
#define CYCLEIQ_HAL_MOTOR_H

#include "core/core.h"

void hal_motor_apply(const core_outputs_t *outputs);
void hal_motor_feed_timeout(void);
void hal_motor_release(void);

#endif
