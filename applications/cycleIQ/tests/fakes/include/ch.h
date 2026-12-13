/* Host-test stand-in for ChibiOS ch.h: only what the cycleIQ modules under
 * test use. Values match bldc's chconf.h (32-bit ticks at 10 kHz). */
#ifndef CYCLEIQ_FAKE_CH_H
#define CYCLEIQ_FAKE_CH_H

#include <stdbool.h>
#include <stdint.h>

#define CH_CFG_ST_FREQUENCY 10000

typedef uint32_t systime_t;

/* Same rounding as ChibiOS 3.0 chvt.h. */
#define MS2ST(msec)                                                           \
  ((systime_t)(((((uint32_t)(msec)) * ((uint32_t)CH_CFG_ST_FREQUENCY)) +     \
                999UL) /                                                      \
               1000UL))

systime_t chVTGetSystemTimeX(void);
void chSysLock(void);
void chSysUnlock(void);

#endif
