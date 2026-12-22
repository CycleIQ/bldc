/*
 * bafang_pa232: the CAN frame of Bafang's SR PA232 bottom bracket and its
 * siblings (docs/architecture.md, "CAN torque sensors").
 */
#ifndef CYCLEIQ_CORE_BAFANG_PA232_H
#define CYCLEIQ_CORE_BAFANG_PA232_H

#include <stdbool.h>

#include "inputs.h"

#define BAFANG_PA232_FRAME_ID 0x01F83100U
// Full scale for torque's rail check. The sensor's range ends at 3.2 V, so its
// last volts must not read as a broken wire.
#define BAFANG_PA232_TORQUE_REF_V 3.4f

// False for a malformed frame, which leaves the outputs alone.
bool bafang_pa232_decode(const can_frame_input_t *frame, float *torque_v, float *cadence_rpm);

#endif
