# AGENTS.md

Rules for agents working in `bldc`. `CLAUDE.md` is a symlink to this file. The
org-wide workflow (issues, labels, PRs, approvals, the agent environment) is in
[`CycleIQ/.github` CONTRIBUTING.md](https://github.com/CycleIQ/.github/blob/main/CONTRIBUTING.md);
this file adds what is specific to this repo.

## What this repo is

Firmware for the CycleIQ ESC: a fork of the [VESC firmware](https://github.com/vedderb/bldc)
(STM32F4, ChibiOS) with an e-bike assist application, **cycleIQ**. The ESC
talks to the Peak handlebar display
([`CycleIQ/peak`](https://github.com/CycleIQ/peak)) over CAN, using the
[`cycleiq-protocol`](https://github.com/CycleIQ/cycleiq-protocol) library.

The default branch is **`master`** (every other CycleIQ repo uses `main`).

Almost all work belongs in the cycleIQ app:

- `applications/app_cycleiq.c`: the VESC custom-app entry points
  (`app_custom_start/stop/configure`)
- `applications/cycleIQ/`: the app modules

Everything else is upstream VESC code (see
[Working with upstream VESC code](#working-with-upstream-vesc-code)).

## Layout

```
AGENTS.md, CLAUDE.md          this file (CLAUDE.md is a symlink)
UPSTREAM.md                   upstream VESC base, the paths the fork owns, how to update
.ignore                       keeps lispBM/lispBM/test_reports/ out of searches
applications/app_cycleiq.c    custom-app entry points (APP_CUSTOM_TO_USE in hw_<target>.h)
applications/cycleIQ/
  WORKING.md                  what the firmware does today (keep it accurate)
  service.c                   10 ms CYCLEIQ thread: sensors, telemetry, current command
  control.c                   assist control: modes, gears, current targets, limits
  walk.c                      walk mode
  pas.c, sensors.c            PAS / torque sensor, motor speed and temperature
  comm.c                      CAN commands in, telemetry out (through cycleiq-protocol)
  data.c                      runtime data, counters, EEPROM config
  cycleIQ.mk                  adds the app sources to the firmware build
  .clang-format, format.sh    formatting for cycleIQ code only
  tests/                      host unit tests (plain C, fakes for ChibiOS/VESC)
hwconf/cycleIQ/<target>/      board headers; mcconf/appconf defaults, included from hw_<target>.h
external/cycleiq-protocol/    git submodule: CycleIQ/cycleiq-protocol, pinned to a tag
.github/README.md             the fork README (GitHub shows it; README.md is upstream's)
.github/workflows/            ci.yml (builds, host tests, format), firmware.yml
                              (release assets), pr-title.yml, add-to-project.yml
scripts/update-upstream.sh    merges an upstream release; --check finds upstream edits
scripts/upstream-base         the upstream branch and commit the fork is on
scripts/gen_compile_commands.py  build/compile_commands.json for clangd
```

## Build and test

Run from the repo root. The protocol submodule must be checked out, and the ARM
toolchain installed once (`make arm_sdk_install` puts it in `tools/`; the cloud
environment's setup script already did both).

```sh
git submodule update --init external/cycleiq-protocol
make arm_sdk_install                # once, if tools/ has no gcc-arm-none-eabi
make cycleiq_mini                   # -> build/cycleiq_mini/cycleiq_mini.bin
make cycleiq_75_100                 # -> build/cycleiq_75_100/cycleiq_75_100.bin
```

CI builds both targets on every PR. Build both whenever you touch shared code;
they differ in PAS wiring and `CYCLEIQ_HIGH_POWER` (see `.github/README.md`).

Host unit tests for the app logic (`control.c`, `data.c`, `walk.c`), also in
CI with gcc and clang, plain and under ASan/UBSan:

```sh
make -C applications/cycleIQ/tests run
```

Any change to those files keeps the tests passing, and new behaviour gets a
test. How they work, how to match CI and how to add one is in
[`applications/cycleIQ/tests/README.md`](applications/cycleIQ/tests/README.md).
`pas.c` and `sensors.c` are not host-testable yet.

Formatting check (CI job `Format (cycleIQ)`):

```sh
applications/cycleIQ/format.sh --check
```

Anything that needs the controller (flashing, the motor, PAS, CAN with the
display) is a HW test for Dawid; agents can't flash or ride.

## Code style

cycleIQ code (`applications/cycleIQ/**` and `applications/app_cycleiq.c`) uses
the **same style as the upstream VESC code** in this repo, enforced by
`applications/cycleIQ/.clang-format`: tabs for indents, braces on the same
line, `case` at the `switch` level, 120 columns. Use clang-format 21.1.8
(`pip install clang-format==21.1.8`), the version CI pins.

```sh
applications/cycleIQ/format.sh           # reformat cycleIQ code in place
applications/cycleIQ/format.sh --check   # what CI runs
```

Never run clang-format on upstream VESC files (anything else in the repo):
they stay as upstream wrote them, so upstream merges stay clean. The script
only touches the cycleIQ paths above; there is deliberately no root
`.clang-format`.

Other conventions:

- C (gnu99, as `make/fw.mk` builds it). The ESC stays C; the C++20 rewrite
  (ADR-0004) is for the display only.
- Units in names or comments: amps, volts, RPM/ERPM, km/h, meters, ms, ticks.
- Follow existing VESC patterns for threads, timeouts and configuration.

## Embedded and realtime constraints

This code runs on motor-controller hardware, so correctness, timing and safety
matter more than cleverness. Prefer simple, explicit state and well-bounded
modules over dense abstractions.

- Do not block in control loops, ISR paths, or timing-critical threads.
- Keep ISR work minimal; defer processing to thread context when possible.
- Avoid dynamic allocation in realtime paths unless the surrounding firmware
  already proves it is acceptable there.
- Preserve watchdog and timeout behavior unless intentionally changing the
  safety model.
- Clamp and validate values before they can affect motor current, duty cycle,
  speed limits, thermal behavior, or battery behavior.
- Treat units explicitly. Prefer names or comments that make amps, volts, RPM,
  meters, kilometers, milliseconds, and ticks unambiguous.
- Document hardware assumptions, units, ranges, and timing assumptions close
  to the code that depends on them.

**Fail safe.** If sensor or display data is missing, stale, invalid, or
contradictory, reduce assist and current rather than continuing with stale
assumptions. Less assist, never more.

## Safety

Anything that can change how the motor behaves for the rider is
safety-related and needs Dawid's approval before code, through an issue
labelled `safety`:

- motor (phase) or battery current limits
- speed limits and the assist taper
- walk mode
- PAS and torque thresholds, assist levels, mountain mode
- watchdogs, timeouts and fault handling

Keep safety changes small and explain every behaviour change in the PR. Mountain
mode is unlocked only by the display's boot combo, never persists across power
cycles, and the ESC is the side that enforces it (ADR-0009); check the code for
how much of that is in place before relying on it.

## WORKING.md

[`applications/cycleIQ/WORKING.md`](applications/cycleIQ/WORKING.md) describes
what the cycleIQ firmware does today: startup, the service loop, runtime data,
assist control, PAS and torque sensing. It is the reference Dawid and the
display side read.

- **Any PR that changes ESC behaviour updates `WORKING.md` in the same PR.**
- It describes current behaviour, not plans. Plans go in issues.
- When `WORKING.md` disagrees with the code, the code is what runs: trust it,
  and flag the mismatch in an issue or a note instead of silently "fixing"
  either side.

## Protocol

The CAN frames come from `external/cycleiq-protocol`, a git submodule
(`include`d through `cycleiq_protocol.mk` from `cycleIQ.mk`).

- Don't edit the submodule here. A wire change (new frame or field, changed
  ID, length, scale, range, enum value or byte order) starts as a
  `protocol-change` issue in `cycleiq-protocol`, approved by Dawid. It is
  changed there, tagged, and only then bumped here in its own issue and PR.
- The submodule points only at **tagged** protocol versions
  (`vMAJOR.MINOR.PATCH`), over HTTPS. Check with `git submodule status`.
- After a bump, update `docs/compatibility.md` in `cycleiq-protocol`.
- Both ends of the protocol are ours, so redesigning messages is fine when it
  makes the system cleaner or safer; it just goes through the steps above.
  Protocol v1 (a DBC file with generated codecs, ADR-0003) is planned; don't
  start it until its issue is `ready`.

## Working with upstream VESC code

Treat upstream VESC code as a stable platform. Before changing a shared file,
ask whether cycleIQ can use an existing API instead. A shared-layer change is
appropriate when cycleIQ needs a capability that naturally belongs to the
platform, when fixing it inside cycleIQ would duplicate logic or bypass
existing safety mechanisms, or when the issue asks for build or CI wiring.

- **The fork edits no upstream file**, except one line appended to
  `applications/applications.mk`. Everything cycleIQ goes in the paths
  [`UPSTREAM.md`](UPSTREAM.md) lists (`applications/cycleIQ/`,
  `hwconf/cycleIQ/`, `scripts/`, `.github/` ...). An upstream update takes
  upstream's version of every other file, so an edit there would be silently
  lost; `scripts/update-upstream.sh --check` (run it before a PR that touches
  anything outside those paths) lists such edits. An unavoidable upstream edit
  needs Dawid's approval and support in the script.
- The fork runs on an upstream **release branch** (currently VESC 7.00,
  `release_7_00`, recorded in `scripts/upstream-base`).
- The upstream VESC version is `FW_VERSION_MAJOR`/`FW_VERSION_MINOR` in
  `conf_general.h`.
- Update upstream with `scripts/update-upstream.sh release_X_YY`, as
  `UPSTREAM.md` describes. That PR lands as a **merge commit**, not a squash,
  or the upstream parent is lost. Never merge upstream `master` (unreleased).

## Workflow

The full version is in CONTRIBUTING.md; in short:

1. Work only from an issue labelled `ready` (Context, Goal, Acceptance,
   Verify, Out of scope and HW test all filled). If a field is missing,
   propose it instead of guessing.
2. Read the issue, the [plan and ADRs](https://github.com/CycleIQ/.github/tree/main/docs),
   this file and `WORKING.md`. When a doc disagrees with the code, trust the
   code and flag the doc.
3. Branch from `master`. One issue, one PR, squash-merged, so the
   conventional-commit PR title (`feat:`, `fix:`, `docs:`...) becomes the
   commit.
4. If the issue has a HW test, write the checklist in the PR, use `Refs`
   instead of `Fixes`, and add `needs-hw-test` to the issue.
5. Only Dawid merges. Tags, releases, settings, wire-protocol changes,
   safety changes and upstream-file changes need his approval first.

## Rules

- Stay inside the issue. Anything else you notice becomes a note or a draft
  issue, not a drive-by fix.
- The cycleIQ architecture isn't sacred: a rewrite or refactor that makes the
  app safer, clearer or easier to test is welcome, but it gets its own issue
  first. When refactoring, keep behaviour intentional, explain any change, and
  separate control policy, sensor interpretation, communication and persistent
  data where practical. Avoid hidden coupling through globals unless it
  matches VESC patterns or realtime needs.
- No Wi-Fi or BLE work here; the display owns BLE (ADR-0005).
- The ESC sends raw running counters (distance, Wh/Ah, boot ID); the display
  owns trips, the odometer and range (ADR-0008).

## Done means

- The PR follows the org workflow: conventional-commit title, `Fixes` (or
  `Refs` plus `needs-hw-test` when the issue has a HW test), a Verify section
  with real output, a HW test section.
- `make cycleiq_mini`, `make cycleiq_75_100`, the host tests and
  `format.sh --check` pass, and their output (or the green CI run) is in the
  PR. CI must be green: both builds, host tests (gcc, clang), format, PR title.
- Timing-sensitive paths were reviewed for blocking calls and excess work;
  safety-relevant values for bounds, stale data and fail-safe behaviour.
- `WORKING.md`, `.github/README.md` and this file are still accurate. Update
  this file in any PR that changes layout, commands or rules.

## Communication style

Be direct about uncertainty. Where embedded or realtime tradeoffs are
involved, explain the risk and choose the safer design unless Dawid asks
otherwise. Recommend architecture improvements when they have concrete
benefits for the ESC and display system, through an issue.
