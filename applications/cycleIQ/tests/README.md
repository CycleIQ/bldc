# cycleIQ host tests

Unit tests that build the cycleIQ app logic for the host (Linux or macOS) and
run it without a controller. They are a safety net for changes to the assist
logic, such as the move to upstream VESC 7.00 and protocol v1.

```sh
make -C applications/cycleIQ/tests run
```

Needs a C compiler (`cc`, gcc or clang) and `make`. The protocol submodule must
be checked out (`git submodule update --init external/cycleiq-protocol`) for
`cycleiq_protocol.h`.

Each run builds two binaries and runs both:

| Binary | Matches target | Defines |
| --- | --- | --- |
| `build/standard/cycleiq_tests` | `cycleiq_mini` | none |
| `build/high_power/cycleiq_tests` | `cycleiq_75_100` | `CYCLEIQ_HIGH_POWER` |

The flags follow the firmware build (`make/fw.mk`): `-std=gnu99`, the same
warnings, all as errors. With gcc, unsuffixed float constants are single
precision as on the STM32. To match CI:

```sh
make -C applications/cycleIQ/tests clean run CC=gcc
make -C applications/cycleIQ/tests clean run CC=clang
make -C applications/cycleIQ/tests clean run \
  EXTRA_CFLAGS="-fsanitize=address,undefined -fno-sanitize-recover=all"
```

Use `clean` when switching compiler or flags.

## How it works

The production files are compiled unchanged. `fakes/include/` comes first on
the include path, so the VESC and ChibiOS headers they include (`ch.h`,
`mc_interface.h`, `conf_general.h`, `hal.h`, ...) resolve to small stand-ins.
`fakes/fakes.c` implements those APIs on a global `fake` struct: tests set
inputs (time, motor ERPM, duty, VESC current limits, flux linkage, PAS and
torque state) and read outputs (the last `mc_interface_set_current()` value). The real
`util/utils_math.h` is used as is.

| File | Covers |
| --- | --- |
| `test_walk.c` | `walk.c`: Walk Mode heartbeat timeout and refresh |
| `test_data.c` | `data.c`: gear limits per ride mode, gear clamping, mode validation, wheel speed, the motor poles setting (validation, EEPROM round trip, version 1 stores) |
| `test_control.c` | `control.c` with real `data.c` and `walk.c`: limit speed from ERPM and the wheel sensor, Walk Mode speed controller (force cap, 6 km/h stop, 2 A battery cap, stall guard, holding 5 km/h against a simulated load), normal-mode speed taper, mountain bypass, gear current tables, torque scaling, controller off, VESC limit saturation, ramp rate |

The test framework is `test.h`: `CHECK`, `CHECK_NEAR` and `RUN_TEST`, no
dependencies. A test is a `static void` function in one of the `test_*.c`
files, listed in that file's `run_*_tests()`.

Expected values describe what the code does now. Where `WORKING.md` disagrees,
the test follows the code and the difference is flagged for a separate fix.

## Adding a test

1. Add a `static void` function to the matching `test_*.c` file and call it
   from that file's `run_*_tests()` with `RUN_TEST`.
2. Start from the file's `setup()` so the fakes and module state are reset.
3. If the code under test calls a VESC or ChibiOS function the fakes don't
   provide yet, add its prototype (copied from the real header) to the header
   in `fakes/include/` and an implementation to `fakes/fakes.c`.

To test another module, add it to `APP_SRCS` in the `Makefile`.

## Not covered

These modules don't build for the host without changes to production code, so
they are left for the protocol v1 rewrite (Track 3):

- `pas.c`: the PAS decoder and torque filter are static functions mixed with
  TIM7 and ADC access and ISR state.
- `sensors.c`: wheel pulse and NTC handling are static, driven by the TIM6 ISR
  and a ChibiOS thread.
- `service.c`: the ChibiOS thread that calls the other modules; glue only.

`comm.c` could be tested as is, through the callback it registers with a faked
`comm_can_set_eid_rx_callback()` and a faked `comm_can_transmit_eid()`; it is
not covered yet.
