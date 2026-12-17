/*
 * hal_motor: applies the core's motor command and feeds the VESC timeout.
 *
 * hal_motor_apply() runs once per tick in the control thread, after
 * core_step(). A command above 0 A (and output_fault clear) is passed to
 * mc_interface_set_current() every tick, and hal_motor_apply() returns true
 * (driving). Anything else, 0 A, a negative or
 * non-finite value or output_fault, means released: the app never brakes
 * (v1 has no regen), and it returns false. VESC still clamps the command to
 * its own limits.
 *
 * Released is applied with mc_interface_release_motor() once, on the first
 * tick after hal_motor_init() and on each change from driving to released.
 * While released the app makes no mc_interface call. Calling it every tick
 * from this thread (above VESC's NORMALPRIO threads) could preempt motor
 * detection between mc_interface_lock_override_once() and its command and
 * use up the override, so detection's command would be ignored. It also
 * leaves VESC Tool's manual controls working while the app is idle.
 *
 * hal_motor_feed_timeout() calls timeout_reset(). The control thread calls
 * it last in a tick, only after core_step() and hal_motor_apply() completed,
 * and only when that tick drove the motor (as upstream app_pas does). So a
 * stalled tick lets VESC's timeout (about 50 ms, 0 A brake current in the
 * cycleIQ boards' appconf) stop the motor. While the app is idle it doesn't
 * feed the timeout, so a command from another source (VESC Tool's realtime
 * controls, VESC CAN, LispBM) still times out when that source goes silent. The timeout is shared: VESC
 * Tool's keep-alive and VESC CAN or COMM_SET_* commands reset it too, and
 * while they arrive a stalled tick does not trip it (architecture.md,
 * "Backstops").
 *
 * hal_motor_release() releases the motor unconditionally, for app stop.
 */
#ifndef CYCLEIQ_HAL_MOTOR_H
#define CYCLEIQ_HAL_MOTOR_H

#include "core/core.h"

#include <stdbool.h>

void hal_motor_init(void);
bool hal_motor_apply(const core_outputs_t *outputs);
void hal_motor_feed_timeout(void);
void hal_motor_release(void);

#endif
