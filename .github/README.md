# CycleIQ ESC firmware

Firmware for the CycleIQ e-bike ESC: a fork of the VESC firmware with the
**cycleIQ** assist application, which talks to the
[Peak](https://github.com/CycleIQ/peak) handlebar display over CAN through
[`cycleiq-protocol`](https://github.com/CycleIQ/cycleiq-protocol). The default
branch is `master`.

> **The app is being rewritten.** `master` runs the app's control loop but
> gives no assist yet; don't ride on it. The last working firmware is release `v1.0.0`.

- Upstream base (VESC 7.00, `release_7_00`), fork edits to upstream files and
  how to update: [`UPSTREAM.md`](../UPSTREAM.md)
- The upstream VESC README: [`README.md`](../README.md)
- Rules for contributors and agents: [`AGENTS.md`](../AGENTS.md)
- The AI PR reviewer ([Diffinitely](https://github.com/dkomeza/diffinitely)),
  what it checks: [`diffinitely/guide.md`](diffinitely/guide.md), settings:
  [`diffinitely.yml`](diffinitely.yml)
- Org workflow, plan and decisions: [`CycleIQ/.github`](https://github.com/CycleIQ/.github)

## Hardware variants

Each variant is a build target with its board files in `hwconf/cycleIQ/<target>/`
(`hw_<target>.h`, `mcconf_<target>.h`, `appconf_<target>.h`).

| Target | `HW_NAME` | PAS | cycleIQ defines |
| --- | --- | --- | --- |
| `cycleiq_mini` | `CYCLEIQ_MINI` | 1-wire | `CYCLEIQ_HAS_1_WIRE_PAS` |
| `cycleiq_75_100` | `CYCLEIQ_75_100` | 2-wire (quadrature) | `CYCLEIQ_HAS_2_WIRE_PAS` |

Voltage and current limits are in each target's headers.

## Build

Needs `git`, `make` and `wget`. From the repo root:

```sh
git submodule update --init external/cycleiq-protocol
make arm_sdk_install        # once: ARM GCC 7-2018-q2-update into tools/
make cycleiq_mini           # -> build/cycleiq_mini/cycleiq_mini.bin
make cycleiq_75_100         # -> build/cycleiq_75_100/cycleiq_75_100.bin
```

Host unit tests and the format check (both run in CI):

```sh
make -C applications/cycleIQ/tests run    # core purity check, then the tests
applications/cycleIQ/format.sh --check    # clang-format 21.1.8
```

CI builds both targets on every pull request and keeps the `.bin` files as
workflow artifacts. Publishing a GitHub release builds both and attaches
`cycleiq_<target>-<tag>.bin` to it.

## Flash

- **VESC Tool over USB** (normal case, VESC Tool 7.00 or newer): connect, open Firmware → Custom file,
  pick `build/<target>/<target>.bin` (or a release asset) and upload. Don't
  disconnect power until VESC Tool says the upload is done and the controller
  has rebooted (see the upstream notes below).
- **SWD** (a new or bricked board): flash the
  [VESC bootloader](https://github.com/vedderb/bldc-bootloader) first, then
  `make cycleiq_mini_flash` or `make cycleiq_75_100_flash` (OpenOCD with an
  ST-Link).

Flashing the wrong target's `.bin` mismatches the hardware; check `HW_NAME`
in VESC Tool before uploading.

## On the controller

- **CAN bus.** Both boards default to 250 kbit/s (`CAN_BAUD_250K`), shared by
  the display and any CAN torque sensor. VESC stores the bit rate in its app
  configuration and backup data, so a board that was already configured keeps
  500 kbit/s after flashing; set it to 250K once in VESC Tool.
- **Threads.** The app runs a control thread at 1 kHz (`NORMALPRIO + 2`) that
  reads VESC, runs the app logic and applies the motor command, and a
  low-priority service thread for blocking work. Design:
  [`architecture.md`](../applications/cycleIQ/docs/architecture.md#threads-and-timing).
- **VESC timeout as backstop.** Both boards' `appconf` set the app timeout
  to 50 ms with 0 A brake current. The control thread resets it only at the
  end of a completed tick that drove the motor, so a stalled app stops the
  motor without braking. While the app is idle it doesn't reset it, so a
  command from VESC Tool or VESC CAN still times out when its source goes
  silent.
  VESC Tool's keep-alive and VESC CAN commands reset the same timeout, so the
  backstop only holds while neither is active
  ([Backstops](../applications/cycleIQ/docs/architecture.md#backstops)).
  The app gives no assist unless the live timeout is 1–50 ms with 0 A brake
  current and VESC's overmodulation factor is 1.0–1.5, and none while VESC has
  disabled app output (detection, VESC Tool) or if one of the bike's own parameters was invalid at start.
- **`cycleiq_status`** (VESC Tool terminal) prints the tick statistics: ticks
  and ticks per second since start, the longest tick in µs, overruns, the live
  timeout settings, whether the parameters are valid, the ride mode, gear,
  active mode (or waiting for mode pick) and offered modes, the power state,
  boot id and whether the display has been heard, the limiter scale
  and assist-limited reason, motor and FET temperatures, battery voltage per
  cell, the latched faults with when they happened, and the assist command with
  what set it and whether it is applied. Expect about 1000 ticks/s, 0
  overruns and valid parameters; an invalid one is named and blocks drive.
- **VESC's battery current limit** (`l_in_current_max`) is set by the app to
  the active battery cap (`min(battery_current_max_a, region cap)` in Normal,
  10 A by default in EU; `battery_current_max_a` in Mountain) at start and
  whenever the cap or ride mode changes. A value set in VESC Tool lasts until
  then. The app's value stays when VESC switches to another app, until VESC
  restarts or its motor configuration is written.
- The app restarts (and its statistics reset) only when VESC starts it again:
  at boot, or when the app configuration switches to another app and back.
