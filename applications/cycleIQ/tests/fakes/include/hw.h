/* Host-test stand-in for the VESC/ChibiOS header of the same name: the
 * cycleIQ defaults the board headers (hwconf/cycleIQ/<target>/hw_<target>.h)
 * set. */
#ifndef CYCLEIQ_FAKE_HW_H
#define CYCLEIQ_FAKE_HW_H

#include "fakes.h"

#define CYCLEIQ_MOTOR_POLES_PER_WHEEL_REV_DEFAULT FAKE_MOTOR_POLES

#endif
