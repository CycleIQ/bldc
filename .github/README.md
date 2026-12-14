# CycleIQ ESC firmware

Firmware for the CycleIQ e-bike ESC: a fork of the VESC firmware with the
**cycleIQ** assist application, which talks to the
[Peak](https://github.com/CycleIQ/peak) handlebar display over CAN through
[`cycleiq-protocol`](https://github.com/CycleIQ/cycleiq-protocol). The default
branch is `master`.

> **The app is being rewritten.** `master` runs a starter app that gives no
> assist; don't ride on it. The last working firmware is release `v1.0.0`.

- What the firmware does today: [`applications/cycleIQ/WORKING.md`](../applications/cycleIQ/WORKING.md)
  (updated with every behaviour change)
- Upstream base (VESC 7.00, `release_7_00`), fork edits to upstream files and
  how to update: [`UPSTREAM.md`](../UPSTREAM.md)
- The upstream VESC README: [`README.md`](../README.md)
- Rules for contributors and agents: [`AGENTS.md`](../AGENTS.md)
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
make -C applications/cycleIQ/tests run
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
