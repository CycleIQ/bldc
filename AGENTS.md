# AGENTS.md

Rules for agents in `bldc`. `CLAUDE.md` is a symlink to this file. The org
workflow (issues, labels, PRs, approvals) is in
[`CycleIQ/.github` CONTRIBUTING.md](https://github.com/CycleIQ/.github/blob/main/CONTRIBUTING.md),
and the plan and ADRs in its [`docs/`](https://github.com/CycleIQ/.github/tree/main/docs);
this file adds what is specific to this repo.

## What this is

Firmware for the CycleIQ ESC: upstream VESC firmware (STM32F4, ChibiOS) plus
**cycleIQ**, the e-bike assist app, which talks to the Peak display over CAN
through [`cycleiq-protocol`](https://github.com/CycleIQ/cycleiq-protocol). The
default branch is `master`.

The app starts from scratch: `applications/app_cycleiq.c` runs the 1 kHz
control tick, which works out an assist command, shows it in `cycleiq_status` and
applies it only in a power state that allows assist. That takes a display
heartbeat, which doesn't arrive over CAN yet, so the motor stays off. Build it up as [App design](#app-design) describes; the
previous app (tag `v1.0.0`) is history, not a template.

## Where code goes

Our code lives only in the fork's own paths, listed in
[`UPSTREAM.md`](UPSTREAM.md): the app in `applications/cycleIQ/` and
`applications/app_cycleiq.c`, the boards in `hwconf/cycleIQ/`. Every other file
is upstream VESC, byte for byte, apart from one line appended to
`applications/applications.mk`. An upstream update replaces all upstream files,
so treat them as read-only and reach VESC through its APIs (`mc_interface_*`,
`comm_can_*`, the app configuration, terminal commands).

- `scripts/update-upstream.sh --check` lists edits to upstream files; run it
  before a PR that touches anything outside our paths.
- Upstream updates go through `scripts/update-upstream.sh release_X_YY`, as
  `UPSTREAM.md` describes, and land as a merge commit.

## App design

What the app must do (modes, gears, limits, faults, battery, config) is in
[`applications/cycleIQ/docs/spec.md`](applications/cycleIQ/docs/spec.md).
How it is built (modules in `core/` and `hal/`, threads, data flow, input
capture, configuration) is in
[`applications/cycleIQ/docs/architecture.md`](applications/cycleIQ/docs/architecture.md).

- **Layout.** `applications/cycleIQ/core/` holds the pure modules and
  `core_step()`, one control tick; `applications/cycleIQ/hal/` holds the
  glue. `cycleIQ.mk` builds every `.c` in both into the firmware; the host
  tests build every `core/*.c` and never `hal/`. Objects share one flat
  directory in the firmware build, so every `.c` name must be unique in the
  whole firmware.
- **Pure modules.** Logic lives in plain C modules in `core/` that include no
  ChibiOS, VESC or STM32 header and take their inputs (time, speeds, sensor
  values) as arguments, so host tests cover them. `core/` has no file-level
  variable that isn't `const`: state lives in structs the caller passes in.
  `tests/check_core.py` enforces both, and who may know about pins (below). It
  runs first in `make -C applications/cycleIQ/tests run`, so CI fails on a
  violation. The glue to hardware and VESC stays thin.
- **Isolated modules.** A module takes only the values it needs, in physical
  units, and doesn't know where they come from. Only `core.c` connects
  modules; only the input layer (`pin_roles`, `input_plan`, `sampler`,
  `input_map`, the diagnostic `inputs_view` and the glue) knows pins, roles and
  the sampler. Sensor modules get named inputs (`core/inputs.h`). Use plain
  structs and functions: no abstraction before its second user, and no code
  without a caller in the firmware. New work extends the path from pedal to
  motor. The command reaches the motor only through `power`'s gate in
  `core_step()`.
- **Validate once, at the boundary.** Parameters are validated as a whole
  before use, and a failure blocks drive. Inside `core/` modules trust them:
  no parameter range checks, and no NULL checks on pointers our own code
  always passes. Still checked: sensor and bus data (range, finite, missing,
  stale), divisors derived from it, the drive gate and the final output check.
  [Not everything complies yet](applications/cycleIQ/docs/architecture.md#not-there-yet).
- **Signals.** Sensor values reach consumers as `signal_f32_t`
  (`core/signal.h`), gated by `signal_ok()` with a maximum age.
- **Comments are minimal.** Only the non-obvious why: a race, a safety
  reason, a surprising API. No comment that restates the code. Behaviour
  is documented by the tests and `docs/`; a header comment is a few lines
  that point there. What the display relies on (frames, rates, timeouts) is
  documented in `cycleiq-protocol`.
- **Fail safe.** Missing, stale, invalid or contradictory sensor or bus data
  means less assist, down to zero.
- **Realtime.** ISRs capture data and return; the work runs in a thread.
  Threads and ISRs share state through an explicit hand-off (a lock or a
  queue). Memory is static after start. Values are clamped before they reach
  motor current, duty cycle or speed.
- **Threads.** The control thread (`app_cycleiq.c`, `NORMALPRIO + 2`, 1 ms
  on `chThdSleepUntilWindowed()`) owns all app state: `hal_inputs_read()` →
  `core_step()` → `hal_motor_apply()` → `hal_motor_feed_timeout()`, which is
  the only place `timeout_reset()` is called, always last and only on a tick
  that drove the motor (an idle app must not keep other sources' commands
  alive). Never block in it;
  post blocking work by value to the service thread (`hal/hal_service.h`). Add
  no other thread without an issue that asks for it.
- **Units in names:** `current_a`, `voltage_v`, `speed_kph`, `rpm`/`erpm`,
  `period_ms`.

## Build and test

From the repo root. The cloud environment has the submodule and the ARM
toolchain ready.

```sh
git submodule update --init external/cycleiq-protocol
make arm_sdk_install                     # once, if tools/ has no gcc-arm-none-eabi
make cycleiq_mini                        # -> build/cycleiq_mini/cycleiq_mini.bin
make cycleiq_75_100                      # -> build/cycleiq_75_100/cycleiq_75_100.bin
make -C applications/cycleIQ/tests run   # core purity check, params --check + host tests
applications/cycleIQ/format.sh --check   # format check; without --check it formats
python3 applications/cycleIQ/params/gen_params.py   # regenerate core/params.{h,c}
```

- Build both targets; they differ in PAS wiring (see `.github/README.md`).
- Format with clang-format 21.1.8 (`pip install clang-format==21.1.8`), the
  version CI pins. `format.sh` formats only our code.
- Parameters are declared once in `applications/cycleIQ/params/params.toml`;
  `core/params.{h,c}` are generated from it and committed. After changing the
  table, run `gen_params.py` (above) and commit all three; CI runs it with
  `--check`. Adding a parameter:
  [`applications/cycleIQ/params/README.md`](applications/cycleIQ/params/README.md).
- Adding a module or a test, and matching CI's compilers and sanitizers:
  [`applications/cycleIQ/tests/README.md`](applications/cycleIQ/tests/README.md).
- Agents can't flash or ride. For deferred checks, create one
  `needs-hw-test` sub-issue in `bldc` per PR under each applicable tracker
  before review ([bench](https://github.com/CycleIQ/.github/issues/26) or
  [ride](https://github.com/CycleIQ/.github/issues/27)).
  Link the sub-issues in the PR and use `Resolves CycleIQ/bldc#<n>`
  for the implementation issue only. Follow the shared
  [handoff instructions](https://github.com/CycleIQ/.github/blob/main/CONTRIBUTING.md#hardware-and-ride-checks).

## AI review

Every ready-for-review PR gets a review from an AI reviewer,
[Diffinitely](https://github.com/dkomeza/diffinitely) (a GitHub App running
Claude), whose approval counts towards the two `master` requires.
Mark a PR ready only when it is done: the first review covers the whole PR,
and each push gets a follow-up review of the new commits. Fix all findings
of a round in one push, and don't push for nits alone. Reply in its threads
when you fix, disagree with or defer a finding; it re-checks, and resolves
the thread and approves if you're right. Don't resolve its threads yourself:
it treats a thread someone else resolved as still open. `@diffinitely
review` in a PR comment asks for a full review again. What it checks is
[`.github/diffinitely/guide.md`](.github/diffinitely/guide.md) (plus
[`safety.md`](.github/diffinitely/safety.md) on `safety` PRs), and its
settings are [`.github/diffinitely.yml`](.github/diffinitely.yml); both are
read from `master`.

## Issues and PR size

- App work is grouped under epics in this repo:
  [skeleton](https://github.com/CycleIQ/bldc/issues/23),
  [inputs and sensors](https://github.com/CycleIQ/bldc/issues/24),
  [assist pipeline and safety](https://github.com/CycleIQ/bldc/issues/25),
  [battery, storage and configuration](https://github.com/CycleIQ/bldc/issues/26),
  [display link on protocol v1](https://github.com/CycleIQ/bldc/issues/27).
  Group app implementation issues under these epics. Set GitHub "blocked by"
  relations for dependencies (CONTRIBUTING has the REST calls).
- **One issue, one PR, about 400 lines of feature code at most.** Feature code
  is our C in `applications/cycleIQ/`, `applications/app_cycleiq.c` and
  `hwconf/cycleIQ/`. Tests, generated files, tooling (scripts, generators,
  Makefiles, CI) and docs don't count.
- Each issue states its expected size. If the work heads past 400 lines, stop
  and propose a split in the issue before going on.

## Needs Dawid's approval first

On top of CONTRIBUTING's list:

- **Safety** (issue labelled `safety`): anything that changes how the motor
  behaves for the rider: current and speed limits, assist levels and
  thresholds, walk mode, timeouts and fault handling. Keep these changes small
  and explain each behaviour change in the PR.
- **Wire changes**: the frames come from the `external/cycleiq-protocol`
  submodule, which is changed only in its own repo (a `protocol-change` issue
  there), tagged, and then bumped here in its own PR. The submodule points at
  tagged versions over HTTPS.
- **Edits to upstream files**, as above.

## Done means

- Both builds, the host tests and the format check pass, with their output (or
  the green CI run) in the PR.
- The PR stays within about 400 lines of feature code, or the issue records
  the split Dawid agreed to.
- New or changed modules have tests that cover what they do, including
  missing, stale and invalid sensor or bus data where it enters. NULL
  arguments and out-of-range parameters need no tests in new code.
- This file and `.github/README.md` still match the code; update them when
  commands, paths or rules change.
