# bldc review guide

What the AI reviewer ([Diffinitely](https://github.com/dkomeza/diffinitely))
checks on every pull request in `CycleIQ/bldc`. It reads this file and
`.github/diffinitely.yml` from `master`, so a change here takes effect once
it is merged. On a PR labelled `safety`, [`safety.md`](safety.md) is added to it.

This guide says where to look. It is not the truth about the code: verify
every claim against the source in the checkout (`hwconf/`, `motor/`,
`ChibiOS_3.0.5/`, `applications/cycleIQ/docs/`) before you raise it.

## Ground rules

- Read `AGENTS.md`, `UPSTREAM.md`, and for app code
  `applications/cycleIQ/docs/spec.md` and `architecture.md`. The PR must
  follow them; where the code and a doc disagree, say which is wrong.
- Review the change, not the whole repo. Code the PR doesn't touch is out of
  scope unless the change makes it wrong (a caller, a shared global, a
  priority or a pin it now conflicts with).
- Every finding names the line, what goes wrong, when it goes wrong and what
  to do instead. No style opinions that `clang-format` already decides.
- If you are not sure, say so and mark the finding uncertain. A wrong
  "blocking" finding costs a round trip; a missed motor bug costs much more.
- Review what the PR runs today, in firmware or in host tests. A risk that
  depends on how a later PR might use this code (for example a drive path
  while the command is always 0 A) goes in the agent notes, not in a
  finding.
- Code this PR adds that nothing in the firmware calls is itself a
  `should-fix`: wire it in (the command stays 0 A until the safety chain is
  complete, `architecture.md` "Principles") or leave it out. A real defect in it (fail safe,
  clamping, NaN, units) is still a finding.
- Don't ask for checks the architecture leaves out: parameter range checks
  inside `core/`, or NULL checks on pointers our own code always passes
  (`architecture.md` "Principles"). Existing parameter checks stay until boot
  validation blocks drive; a PR that removes one before that is a finding.
- Converge. Every round costs Dawid a CI run and a review. Raise everything
  in the first review; later rounds check the fixes and the new commits,
  and never re-raise or upgrade a settled point.

## Severity

| Severity | Means | Examples |
| --- | --- | --- |
| `blocking` | a defect in what this PR runs, must change before merge | UB, a race on shared state, blocking in an ISR, a pin or timer conflict, more assist on bad input, an edit to an upstream file, a missing test for new behaviour |
| `should-fix` | a real code problem in this PR, not dangerous today | a missing check on sensor or bus data, coupling or an abstraction the change doesn't need, code without a caller, avoidable per-tick work, a wrong unit in a name, a test that misses an edge of new behaviour |
| `nit` | small, optional | comments, docs and wording, a tidier expression |

On a PR labelled `safety`, `should-fix` findings also block, so keep that
severity for code. Comments, header comments, docs and PR text are never
more than `nit`, in any mode, with one exception: on a `safety` PR, a
behaviour change the PR body doesn't explain is a `should-fix`
([`safety.md`](safety.md)). Only the first three nits of a full review are
posted, and a follow-up review posts none.

Categories: `bug`, `safety`, `quality`, `perf`.

## C correctness

- Undefined behaviour: signed overflow, shifts by ≥ width or of negative
  values, out-of-bounds indexing, unaligned or type-punned access (use
  `memcpy` or a union), reading uninitialised locals, missing `return`.
- Integer promotion and sign mixing: `uint16_t` arithmetic promotes to `int`;
  `int` compared with `unsigned`; subtraction of unsigned counters that can
  wrap (tick counters must wrap safely: compare differences, not values).
- Float to int casts of out-of-range or NaN values are UB. Clamp first, and
  check `isfinite()` on anything derived from a sensor or a division.
- Division by values that can be zero (periods, speeds, counts).
- `volatile` is for hardware registers and ISR-written flags; it is not a
  lock. Anything wider than 32 bits, or a read-modify-write, shared between
  an ISR and a thread needs a critical section.
- Array sizes, `sizeof` on pointers vs arrays, string termination, `memcpy`
  lengths, sensor or bus data used as an index without a range check.
- Comments are minimal (AGENTS.md "Comments are minimal"): only the
  non-obvious why, such as a race, a safety reason or a surprising API.
  Never ask for a comment that restates the code; flag one that does as a
  nit. A comment that is wrong about behaviour is a nit too; the code is
  what you review.

## ChibiOS (3.0.5 RT)

- API classes: `I`-class calls (`...I()`) only inside `chSysLockFromISR()` /
  `chSysLock()`; `S`-class only from thread context with the lock held;
  normal calls never with the lock held. No blocking call (`chThdSleep*`,
  `chMtxLock`, `chSemWait`, `chEvtWaitAny`, EEPROM or flash writes,
  `commands_printf`) from an ISR, a callback that runs in an ISR or in VESC's
  CAN thread, or the 1 kHz control loop.
- ISRs: `CH_IRQ_PROLOGUE()` / `CH_IRQ_EPILOGUE()` around handlers that call
  the kernel. An IRQ whose priority is numerically below
  `CORTEX_MAX_KERNEL_PRIORITY` (a fast interrupt) must not call any kernel
  API at all.
- Critical sections short and bounded: copy and clear, nothing else. No
  `chSysLock` around floating-point loops or I/O.
- Threads: `THD_WORKING_AREA` size fits the deepest call (printf-like calls
  and float formatting need a lot), priority relative to `NORMALPRIO` and
  VESC's own threads matches `architecture.md`, periodic loops use
  `chThdSleepUntilWindowed` so they don't drift.
- Mutex vs critical section: a mutex where the holder can block, a critical
  section for a few loads and stores shared with an ISR.
- Time: `systime_t` wraps; use `chVTTimeElapsedSinceX` or differences, and
  `MS2ST`/`ST2MS` with attention to overflow.

## VESC

- Upstream files are read-only (UPSTREAM.md). Any diff outside the fork paths
  except the one `applications.mk` line is `blocking`. Check `files.txt`
  against the fork paths in `UPSTREAM.md` (the copy from `master` is in the
  context directory under `repo/`).
- Reach VESC through its APIs: `mc_interface_*`, `comm_can_*`, `app_*`
  configuration, terminal commands. Calls that are only safe from a given
  thread (most `mc_interface_set_*` from one control thread, config writes
  from a thread that can block) are used from that thread.
- `timeout_reset()` only at the end of a completed control tick, so a stalled
  app stops the motor (architecture.md "Backstops").
- Units: ERPM is electrical; speed comes from ERPM via pole pairs, gearing and
  wheel size. Speed limits are enforced from motor ERPM, not the wheel
  sensor. Walk's limit is battery current. Phase vs battery current mixed up
  is `blocking`.
- When new code goes through a risky VESC path (an upstream function with side
  effects, internal state, a lock it takes, a thread it assumes), and a
  cycleIQ-side way gives the same behaviour, say so and show the alternative.
- VESC's configuration (`app_configuration` / `mc_configuration`) can be
  changed at runtime by VESC Tool and our parameter validation doesn't cover
  it: read it once per tick or copy it, and check it where it is used (the
  drive gate and the output check do).

## STM32F4

- Pins: every pin the PR uses exists on the board in `hwconf/cycleIQ/<board>/`
  and isn't already used there or by upstream for that board (hall/encoder
  inputs, ADC channels, CAN, UART, SPI, I2C, servo/ICU, LEDs). Check the
  alternate function number against the pin and peripheral. Both targets
  build; a pin valid on one board may not exist on the other.
- Timers and DMA: the resource list at the top of `main.c` is the starting
  point: TIM1 and TIM8 (PWM), TIM2 (FOC sampling), TIM5 (`driver/timer.c`
  time base), TIM3 (servo, encoder), TIM4 (LEDs, encoder), and DMA2 stream 4
  for the ADC. Check `motor/`, `hwconf/mcuconf.h`, the board file and
  `irq_handlers.c` before taking any timer, DMA stream or IRQ handler. The app uses TIM7 for
  sampling (architecture.md "Input capture"). EXTI lines 5–9 belong to
  upstream's encoder ISR.
- IRQ priorities: below the FOC interrupts, and inside the kernel's range if
  the handler calls ChibiOS.
- Cortex-M4F has a single-precision FPU: `double` maths (a missing `f`
  suffix, `sin` instead of `sinf`, `fabs` instead of `fabsf`, printf `%f`
  promotion aside) runs in software and is slow. Flag it in anything periodic.
- Flash and EEPROM writes stall the CPU; never while current flows.

## cycleIQ project rules

- `core/` modules include no ChibiOS, VESC or STM32 header, keep state in
  structs passed by pointer (no file-level statics), and take time and inputs
  as arguments. `hal/` has no decisions beyond I/O.
- Modules are isolated: each takes only the values it needs, in physical units.
  Only `core.c` connects them, and only the input layer knows pins, roles and
  the sampler. Prefer less code, plain structs and plain functions.
- Fail safe: missing, stale, invalid or contradictory sensor or bus data gives
  less assist, down to zero, on the default code path. A path that can give
  more assist on bad data is `blocking` and `safety`.
- Parameters are validated as a whole before use, and a failure must block
  drive: the output check catches only an invalid or over-limit command, not a
  wrong but plausible one.
- Values are clamped before they reach motor current, duty cycle or speed. A
  NaN or infinite command must give zero.
- Static memory only; no heap.
- New or changed modules have host tests in `applications/cycleIQ/tests/`
  that cover the behaviour, including missing, stale and invalid sensor or bus
  data where it enters (not NULLs or out-of-range parameters).
- Style is upstream VESC style (tabs, same-line braces, 120 columns), enforced
  by `format.sh`; don't comment on what the formatter decides.
- Units in names: `current_a`, `voltage_v`, `speed_kph`, `erpm`, `period_ms`.
- A change that alters how the motor behaves for the rider (limits, assist,
  walk, timeouts, faults) without the `safety` label is a `blocking`
  `safety` finding: it needs the label and a safety review.

## Performance

- Work per tick at 1 kHz and per sample at 10 kHz: no division or `sqrtf`
  that can be precomputed, no float in the sampling ISR, no loops over
  configuration tables every tick, no `double`.
- Avoid repeated VESC getters that take locks inside one tick; read once into
  the snapshot.
- Stack use of new code in threads with small working areas.

## Learnings

General rules learned from past reviews. Added only when Dawid asks for
it; each comes through its own PR.

<!-- New learnings are appended below this line. -->
