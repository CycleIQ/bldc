/*
 * hal_can: the configured CAN sensor's latest frame, from VESC's CAN thread to
 * the control thread through a one-slot mailbox. start and stop run with the
 * control thread stopped; take runs once per tick from it.
 */
#ifndef CYCLEIQ_HAL_CAN_H
#define CYCLEIQ_HAL_CAN_H

#include "core/inputs.h"
#include "core/params.h"

void hal_can_start(const params_t *p);
void hal_can_stop(void);
void hal_can_take(can_frame_input_t *frame);

#endif
