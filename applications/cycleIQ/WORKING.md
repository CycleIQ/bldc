# cycleIQ Current Working State

This document describes what the cycleIQ app currently does in firmware. It is
based on `applications/app_cycleiq.c` and the modules in this directory.

The app runs on upstream VESC firmware 7.00 (`release_7_00`; see
[`UPSTREAM.md`](../../UPSTREAM.md)).

## Status: starter only

The app is being rewritten from scratch (CycleIQ/bldc#19). Today it gives **no
assist**: don't ride on this firmware. The last working app, with PAS, torque
sensing, assist control, walk mode and the CAN link to the display, is in the
tag `v1.0.0` and in `archive/master-2026-12-14`. Read it for hardware lessons,
not as a pattern for new code.

## Startup and shutdown

The cycleIQ boards select the custom app (`APPCONF_APP_TO_USE 8`), and
`APP_CUSTOM_TO_USE` in `hw_<target>.h` points VESC at `app_cycleiq.c`.

- `app_custom_start()` starts one thread, `CYCLEIQ`, at `NORMALPRIO` with a
  1024-byte stack. It wakes every 10 ms and does nothing else.
- `app_custom_stop()` asks the thread to exit and waits until it has.
- `app_custom_configure()` ignores the VESC app configuration.

## Motor and safety

The app never sets a motor current, duty cycle or speed, and never calls
`timeout_reset()`. VESC's own timeout and limits apply unchanged, so the motor
stays off unless something outside the app (VESC Tool, CAN, LispBM) commands
it.

## CAN and the display

The app sends no telemetry and handles no commands. The `cycleiq-protocol`
library is still built in (`cycleIQ.mk`), so the display gets no answer from
the ESC.

## EEPROM

The app reads and writes no custom EEPROM variables. Values the old app stored
there (speed limit, wheel diameter, motor poles, battery resistance) are left
in place and ignored.

## Hardware variants

| Target | PAS input | Torque sensor input |
| --- | --- | --- |
| `cycleiq_mini` | 1-wire on PB11 (`CYCLEIQ_HAS_1_WIRE_PAS`) | `ADC_IND_EXT` (`TS_INDEX`) |
| `cycleiq_75_100` | 2-wire on PB11 and PB10 (`CYCLEIQ_HAS_2_WIRE_PAS`) | `ADC_IND_EXT2` (`TS_INDEX`) |

The app reads neither input yet.
