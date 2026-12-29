# cycleIQ ESC: app architecture

How the cycleIQ app is built to meet [`spec.md`](spec.md): the modules, the
threads, how data flows from a pin to the motor command, and the decisions
behind them. Agreed with Dawid on 2026-12-14.

This file gives the shape. The host tests are the detailed truth about
behaviour; when they and this file disagree, the code wins
and this file gets fixed.

## Principles

- **Functional core, imperative shell.** All behaviour lives in pure C modules
  under `core/`. They include no ChibiOS, VESC or STM32 header and take time
  and every input as arguments. The glue under `hal/` only moves data in and
  out: it reads hardware and VESC into an `inputs` snapshot, calls
  `core_step()`, and applies the `outputs`. Glue has no decisions beyond I/O.
- **Small, isolated modules.** Each module is one `.c`/`.h` pair with its
  own host test. It takes only the values it needs, in physical units, and
  doesn't know where they come from. Only `core.c` connects modules, by calling
  them in order; its own logic is loading the parameters at BOOT, the cuts (the
  drive gate among them) and the output check. Only the input layer (`pin_roles`, `input_plan`,
  `sampler`, `input_map`, the diagnostic `inputs_view` and the glue) knows pins,
  roles and the sampler; `tests/check_core.py` enforces that. A file that grows
  past about 600 lines gets an issue to split it.
- **Nothing ahead of its use.** Code lands with its caller in the firmware, and
  an abstraction with its second user. New work extends the path from pedal to
  motor. Wired in doesn't mean driving: `core_step()` applies the command only
  while the [power state](#top-level-state-machine-power) allows it, which takes
  a display heartbeat.
- **Validate once, at the boundary.** Parameters are validated as a whole
  before use, and a failure blocks drive. Modules then trust them: `core/` has
  no parameter range checks, and no NULL checks on pointers our own code always
  passes. Blocking drive matters because the output check catches only an
  invalid or over-limit command, not a wrong but plausible one.
- **No hidden state.** Module state lives in structs passed by pointer, never
  in file-level statics in `core/`, so a test can create fresh instances and
  run several side by side.
- **Fail safe by default.** Missing, stale, invalid or contradictory sensor or
  bus data means less assist, down to zero. The default code path of every
  consumer is the safe one. Range, finite and age checks on that data, checks
  on divisors derived from it, the drive gate and the output check always stay.
- **C, gnu99, floats.** As the firmware builds (ADR 0004 keeps the ESC in C).
  Single-precision `float` with SI units in names (`current_a`, `speed_kph`,
  `torque_nm`) and `f`-suffixed constants. Fixed-point only at the protocol
  boundary (`speed_ckph`), converted in `link`.
- **Static memory.** Everything is allocated at start. No heap.

### Not there yet

New code follows the principles above. These parts don't yet:

- The bike's own parameters aren't stored yet. BOOT builds them from the
  defaults, with `hub_effective_pole_pairs` and `battery_cells` set from the
  board's motor settings (CycleIQ/bldc#57).
- The display's heartbeat and OFF don't arrive over CAN yet, so the ESC never
  leaves DEGRADED for READY and the motor stays off (CycleIQ/bldc#62). In OFF,
  the gate driver stays on, the control thread stays at 1 kHz, and only an app
  restart gets out of it.
- The boot id starts again at 1 after a power loss (CycleIQ/bldc#54).
- Stall and traction limiting don't exist yet (CycleIQ/bldc#51).
- The fault log is lost at BOOT (CycleIQ/bldc#56).
- Display requests don't arrive over CAN yet (CycleIQ/bldc#60) and the last mode
  isn't stored yet (CycleIQ/bldc#54).
- The input layer checks its pointers for NULL.

## Layout

```
applications/app_cycleiq.c       VESC entry points (app_custom_start/stop/configure)
applications/cycleIQ/
  core/                          pure logic, host-tested
  hal/                           thin glue to VESC, ChibiOS and the STM32
  params/                        parameter table source and its generator
  docs/                          spec.md, architecture.md
  tests/                         unit and scenario tests
hwconf/cycleIQ/<board>/          board files, including the pin capability table
```

### Core modules (`core/`)

| Module | Does |
| --- | --- |
| `core` | `core_step(&state, &inputs, &outputs)`: calls the modules below in order; loading the parameters at BOOT, the cuts (step 9, including the TORQUE unload interlock) and the output check (step 11). |
| `signal` | `signal_f32_t` and the freshness helpers (see [Signals](#signals)) |
| `params` | the generated parameter struct, defaults and validation |
| `pin_roles` | validates role assignments against the board capability table |
| `sampler` | the per-sample step of each input channel kind for the TIM7 ISR, and the hand-off struct (see [Input capture](#input-capture)) |
| `input_plan` | validated pin roles → one sampler channel per pin, with the parameters as integer sample and ADC counts |
| `input_map` | the sampler's per-pin output → the [named inputs](#named-inputs) |
| `inputs` | the types of the named inputs |
| `inputs_view` | folds each tick's pin samples and sensor signals into what `cycleiq_inputs` shows |
| `pas` | crank pulse counts and periods → cadence, direction, pedalling |
| `brake` | lever levels and the analog brake's voltage → braking; an analog brake at a rail is invalid |
| `torque` | raw torque → Nm: slope, zero offset, smoothing; rider watts |
| `wheel` | wheel pulses → wheel speed |
| `motor_temp` | NTC voltage → motor °C, staleness |
| `can_sensors` | the configured CAN torque sensor: picks its frame ID and decoder, freshness → torque voltage and cadence |
| `bafang_pa232` | the Bafang SR PA232 CAN frame |
| `speed` | cut-off and display speeds, wheel sensor loss |
| `modes` | the mode functions (PAS, TORQUE) |
| `assist` | gear tables, speed fade, ramp, caps |
| `batt_limit` | the battery loop: feed-forward plus a PI trim |
| `limiters` | thermal (motor, FET), low voltage, stall, traction |
| `faults` | latched faults (including continuous Hall sanity) and the fault-log entries they produce |
| `soc` | state of charge |
| `ride_state` | gear, mode and ride mode; startup mode pick; the regional profiles |
| `walk` | walk mode: a speed PI loop |
| `link` | display protocol: commands in, telemetry schedule out |
| `power` | the top-level state machine |

### Glue (`hal/`)

| Module | Does |
| --- | --- |
| `app_cycleiq.c` | start/stop, the control thread and its 1 kHz tick, `cycleiq_status` |
| `hal_service` | the low-priority service thread and its queue of work items, posted by value |
| `hal_inputs` | builds the `inputs` snapshot: VESC getters, the sampler's buffers, the CAN mailboxes |
| `hal_sampler` | the TIM7 sampling ISR and its pin setup; calls `sampler` per pin (see [Input capture](#input-capture)) |
| `hal_can` | CAN rx callback into mailboxes, frame transmit |
| `hal_motor` | applies the current command (released only once, when driving stops), `timeout_reset()`, motor-temperature override, VESC's battery current limit |
| `hal_store` | EEPROM vars, custom config callbacks, the config double buffer |

## Threads and timing

| Context | Rate | Priority | Does |
| --- | --- | --- | --- |
| VESC FOC ISRs | f_sw | highest | untouched; motor control |
| `hal_sampler` (TIM7 ISR) | 10 kHz | NVIC 7: below FOC (5, 6), masked by `chSysLock` | pin sampling, integer only |
| CAN rx callback | per frame | VESC's CAN thread | copy into a mailbox, return |
| **Control thread** | 1 kHz | above `NORMALPRIO` | the tick: snapshot → `core_step` → apply |
| Service thread | on request | low | blocking work: EEPROM writes, fault-log writes |

- The control thread owns all app state. It runs on `chThdSleepUntilWindowed`
  so the period doesn't drift.
- One tick: drain the CAN mailboxes, build `inputs`, run `core_step`, apply
  the current command, send the telemetry frames that are due (at most two per
  tick; `link` spreads them), hand persistence requests to the service thread,
  and finally `timeout_reset()`, only on ticks that drove the motor.
- The service thread only works from a copied snapshot of what to store. It
  never writes while current flows: writes happen at OFF and when a fault
  latches (fault log).
- In OFF the control thread drops to about 10 Hz and only watches CAN.

## Data flow in one tick

```
pins ──TIM7──▶ sampler ──▶ input_map ─┐
VESC getters ─────────────────────────┼─▶ inputs ─▶ core_step ─▶ outputs ─▶ hal_motor
CAN mailboxes ────────────────────────┘                │                   ─▶ hal_can (telemetry)
                                                       │                   ─▶ service thread (persist)
                                                    state (owned by the control thread)
```

Inside `core_step`, in order:

1. `link`: decode the [display's frames](#display-link-link), validated by
   `cycleiq-protocol`'s readers. In OFF, a heartbeat resets the whole state here
   (BOOT), before anything else runs.
2. Sensors to signals: `can_sensors`, `pas`, `torque`, `wheel`,
   `brake`, `motor_temp`.
3. `speed`: compute cut-off and display speeds and detect wheel sensor loss.
4. `power`: state machine transitions (`SELFTEST` ends once `ride_state` picks
   the mode and, when Hall sensors are configured, Hall sanity has passed or
   latched `FAULT_HALL`).
5. `faults`: detection and latching (including continuous Hall sanity).
6. Assist (in every power state; step 11 decides whether it is applied):
   `modes` gives `f`, then `assist` applies gear targets, in DEGRADED limited to
   the limp-home gear's, and the speed fade and ramps them. When walk is active, `walk` gives the targets instead. The caps apply
   to both.
7. `limiters`: scale the ramped targets; the lowest is the assist-limited
   reason.
8. `batt_limit`: turns the limited phase and battery targets into one phase
   current.
9. Cuts: brake, maximum cadence, faults, waiting for startup mode pick
   (`CORE_BOUND_NOT_READY`), TORQUE waiting for the pedal to unload once since
   BOOT (`CORE_BOUND_TORQUE_UNLOAD`) and the drive gate force 0 without
   the ramp, and reset the ramp and the loop. They are checked before steps 6
   and 8, so a tick with a cut skips them; `limiters` (step 7) still runs on
   every tick (including cuts and at rest) without resetting, so hysteresis
   does not freeze while braking or drive-gated. A bad brake reading counts as
   braking.
   Maximum cadence is checked on the PAS and on a CAN torque sensor. An
   unreadable CAN cadence doesn't cut by itself, but its hysteresis carries over
   to the next good frame, so a bad frame can't end the cut early. The drive
   gate needs valid parameters, app output that VESC hasn't disabled, an armed
   timeout (1–50 ms with 0 A brake) and a `foc_overmod_factor` from 1.0 to 1.5.
   A bad reading from a sensor the mode needs also forces 0, but
   [without the reset](#limiters-and-faults).
10. `soc`, then `link` again: telemetry due this tick, from the final state.
11. Output check: a NaN, infinite or negative command, or one above VESC's
    configured motor current, is a fault. It gives 0, resets the ramp and the
    loop, and zeroes any non-finite or negative limiter scale while preserving
    finite held deratings, so a NaN can't persist and a fault never moves
    towards more assist. `modes`, `assist`, `limiters` and `batt_limit` pass a
    NaN on instead of clamping it, so that it gets here. The checked command is
    applied only while the power state allows assist, otherwise 0. The bench can
    so see the command without a display. When assist becomes allowed, the ramp
    and the loop restart from 0.

## Signals

Every sensor value reaches its consumers as a signal:

```c
typedef struct {
  float value;
  uint32_t t_ms;   /* when value was last updated */
  uint8_t status;  /* OK, STALE, INVALID, ABSENT */
} signal_f32_t;
```

- Only the sensor modules write signals. Consumers never read raw values.
- `signal_ok(&s, now_ms, max_age_ms)` is the gate every consumer uses; a stale
  signal counts as missing.
- A mode is offered while the sensor it needs is configured and hasn't been bad
  for the fault time (about 1 s); TORQUE also needs a zero. The current
  reading still decides `f` on every tick.

## Assist pipeline

```
f       = mode_fn(inputs)                                 // 0..1
target  = f × speed_fade × gear[g].{phase_a, battery_a}   // two targets
ramped  = min(ramp(target, gear[g].ramp_up, gear[g].ramp_down), caps)
limited = ramped × min(limiters)
cmd     = batt_limit(limited.phase_a, limited.battery_a, duty, i_in)
```

The order matters. `batt_limit` closes a loop on battery current, so anything
that scales its output looks like an error to it, and the trim wins it back. In
a simulation of the old order (limiters last), a limiter asking for 8 A of a
10 A gear still got 10 A. Scaling its targets makes it regulate to the limited
value.

`core_step()` is one 1 ms tick, and the ramp and the loop use that fixed step.
After an overrun the tick runs late, not longer, so the ramps move a little
slower in real time.

### Modes

- One plain function per mode returns `f`; a `switch` on the mode picks it.
  Adding a mode means an id, a function, its gear tables in the parameter table
  (`<ride>_<mode>_gear_*`, one element per gear), their lookup in `assist`, and
  a test.
- `ride_state` picks the mode once, when the [self-test](#self-test) ends: the
  stored last mode, or the first one offered. A fallback isn't stored. The ESC
  advertises the offered modes to the display.
- v1 has PAS and TORQUE. HYBRID is post-v1.

### Gears, ramp and caps

- Gear tables per mode, separately for Normal and Mountain: phase current,
  battery current, ramp up, ramp down (A/s). Gear 0 is no assist.
- Both targets ramp together, so gear and mode changes ramp too. Each target
  moves at the selected gear's rate in A/s; gear 0 ramps down at gear 1's rate.
- The caps hold the ramped values themselves, so a lower cap acts at once and
  the ramp never runs on above it:
  - phase: VESC's `l_current_max`. Without it, Mountain gear 5 (60 A) on the
    Mini (50 A) would trip the output check;
  - battery: `battery_current_max_a` and, in Normal, the region's maximum. This
    bounds the target; [VESC bounds the current](#battery-current-batt_limit).
- The speed limit is an input: Normal's region cap, Mountain's own limit, or
  none. A speed that isn't fresh gives zero assist even with no limit.

### Battery current (`batt_limit`)

**The hard limit is VESC's.** The app sets `l_in_current_max` to the battery cap:
the pack's cap or, in Normal, the region's if that is lower. `core` outputs the
cap, and `hal_motor` writes it at BOOT and whenever it changes, straight into
VESC's live configuration, because `mc_interface_set_configuration()` can stop
the motor. A limit changed in VESC Tool stays until the next BOOT or cap change;
that is accepted. VESC applies the limit on every FOC cycle, so the loop below
can overshoot a gear's target, but not the cap.

Per-gear battery current is the app's job:

- **Feed-forward:** `phase_from_batt = battery_target / max(k × |duty|, 0.05)`,
  with `k = √3/2 × foc_overmod_factor`. VESC's battery current follows the
  modulation, and its duty is the modulation divided by `k`. The app reads
  `foc_overmod_factor` (1.0 by default, up to 1.5) from VESC, so the trim
  doesn't have to learn `k` after every start.
- **PI trim:** a multiplier from 0.8 to 1.2 on the feed-forward, acting on
  VESC's input current, low-passed in `core` (on FOC, VESC's "filtered" getter
  returns one unfiltered per-cycle sample). It corrects what `k` can't know.
- **What it corrects today is small.** Our boards have no battery current
  sensor: VESC calculates the input current from the same modulation and phase
  current. The loop starts to matter with field weakening (d-axis current adds
  to the battery current) or a board that measures battery current.
- **Anti-windup:** the integrator runs only while the battery target is the
  binding constraint, and resets on cuts. If VESC's own limits hold the current
  down, the trim climbs to its stop, and the current overshoots the gear's
  target by up to 20% for about 0.1 s when they let go, up to the cap (32% if
  the feed-forward is also 10% off). That is why the range is narrow. While a mode's sensor reads bad, the loop pauses and
  keeps its state.
- Output: `min(phase_target, phase_from_batt)`. Which one bound is reported.
- Duty, bus current, FET temperature and battery voltage are read every tick
  and must be valid (finite, duty in [−1, 1], FET temperature in [−40, 600] °C,
  voltage > 0 V). Otherwise the command is 0, the loop resets and the ramp runs
  down, so assist doesn't come back in one step (bad FET temperature or battery
  voltage also holds the limiter states). Zero targets give 0 and reset the
  loop.
- The first sample seeds a 10 ms low-pass filter. The PI error is the battery
  target minus filtered current, divided by the target with a 1 A floor to
  limit noise near zero. The default gains, 0.25 proportional and 10/s
  integral, are tuner parameters.
- The scenario tests (`test_core_assist.c`) close the loop with VESC's own
  current equation, noise and lag, with the thermal and low-voltage limiters in
  front of the loop. CycleIQ/bldc#51 adds stall and traction.

### Speed

- **Hub drives:** `hub_effective_pole_pairs` is a positive, finite float
  set by the tuner at boot (motor pole pairs × motor turns per wheel turn).
  Board defaults give 36 for Mini and 59 for 75/100. The app uses the build-time
  motor settings only to initialise this parameter. An invalid value blocks
  drive at BOOT.
  With fresh eRPM, compute
  `speed_kph = abs(erpm) * wheel_circumference_mm * 0.00006 / hub_effective_pole_pairs`.
- **Hub cut-off and display:** when both sources are fresh, use the higher
  speed for the cut-off and the wheel for the display. With one fresh source,
  use it for both. With neither, both are `INVALID`.
- **Hub sensor loss:** if a configured wheel sensor sends no pulses for
  6 s while motor speed stays at or above the wheel module's
  2 km/h floor, flag `wheel_sensor_lost` and use motor speed until pulses
  return. At 2 km/h a 3000 mm wheel with one pulse per turn takes 5400 ms
  between pulses. An unconfigured sensor never raises this flag.
- **Mid-drive (later):** ignore the hub parameter and use only fresh wheel
  speed for both outputs. Otherwise both are `INVALID` and assist is zero.

### Limiters and faults

- **Limiters** each return a scale from 0 to 1, with their own hysteresis
  state. They taper smoothly and recover on their own. The lowest scale wins,
  its reason is reported, and it scales both ramped targets before
  `batt_limit`. v1: motor thermal, controller (FET) thermal, low voltage, stall
  and traction.
- **The app owns the thermal and low-voltage tapers.** VESC tapers its maximum
  current, not the gear's: with 50 A allowed and a 10 A gear, nothing happens
  until its taper is 80% done. The app scales the gear's own current (defaults:
  motor 85 → 105 °C, FET 80 → 95 °C, cell voltage 3.40 → 3.00 V). VESC's tapers
  start no earlier than the app's end, as a hard floor: on both boards motor
  110 → 120 °C, FET 100 → 110 °C (`l_temp_accel_dec` 0), and battery
  39.0 → 36.4 V (3.0 → 2.8 V per cell on 13 cells).
- **Lowest-gear limit:** with the wheel sensor lost, each target is the lower of
  gear 1's and the selected gear's, so it never adds current, and gear 0 still
  gives none. It applies before the ramp, which smooths the change. Its reason is
  reported while it lowers a target and no limiter is active. Unknown motor
  temperature is to get the same limit in CycleIQ/bldc#52, which first has to
  change the [cutoff override](#motor-temperature-ownership) that stops the
  motor today.
- **Faults** are a latched bitmask. Any set bit forces 0 without the ramp.
  Faults clear only at BOOT (OFF/ON or an app restart). Each bit latches once and
  adds one entry to the fault log.
- **VESC's faults** cut without the ramp while they are active, because VESC
  ignores commands for a while afterwards and assist would come back in one step.
  They also latch, except these:
  - Motor and FET overtemperature clear themselves. A cool motor raises one too,
    while its temperature can't be read
    ([cutoff override](#motor-temperature-ownership)).
  - The watchdog-reset notice also appears after a firmware update or a reset
    command.
- **Hall failure:** VESC has no fault for it and keeps driving on an estimated
  angle, so `faults` checks the Halls continuously whenever the motor is
  configured for Hall sensors (FOC `FOC_SENSOR_MODE_HALL` or BLDC
  sensored/hybrid). Following VESC's own Hall-detection rules, it requires
  `SENSOR_PORT_MODE_HALL`, a Hall table with exactly 6 distinct valid slots and
  2 invalid slots (FOC: `0..200` and `201..255`; BLDC: a permutation of `1..6`
  and `-1`), and a Hall state (`0..7`) whose slot is valid. On 120° Hall motors
  slots 0 and 7 are invalid, so unplugged (`7`) and shorted (`0`) latch
  `FAULT_HALL`. On 60° Hall motors states 0 and 7 are valid, so an unplugged or
  shorted connector reads as a valid state and cannot be detected by this check
  (below `foc_sl_erpm`, VESC drives on that single fixed Hall angle). Failing
  for 20 ms latches `FAULT_HALL`; sharing the short debounce also guards against
  a torn `mc_configuration` write from VESC's comm thread. Skipped when the
  motor isn't configured for Hall sensors.
- **Stuck torque** (TORQUE only) is high torque, 10 Nm by default, for 5 s of
  assist while nobody pedals:
  - Nobody pedals while cadence is 0 or can't be read. Without a cadence sensor,
    it is torque that stays within 2 Nm, because a pedal stroke swings by far
    more.
  - It looks at unsmoothed torque behind its own fixed 50 ms filter. With a long
    `torque_filter_ms`, the smoothed torque would hide the strokes and stay high
    after the rider stops.
  - The time restarts when the rider pedals or torque drops. It only pauses while
    no current is applied, so waiting at the lights doesn't count and tapping the brake
    doesn't hide a stuck sensor.
- **A bad sensor reading isn't a fault yet.** After startup mode pick, it
  latches `FAULT_SENSOR` after 1 s (default) without a good reading (suppressed
  while `FAULT_INPUT` is latched). A torque sensor that reads well but has no
  zero yet gives no assist, but isn't bad. An unknown speed never latches. Until then:
  - A sensor the mode needs, or an unknown speed: the command is 0 and `f` is 0,
    so the ramp runs down underneath. A one-tick glitch costs one tick, and a longer one ramps
    up from lower down.
  - A configured brake: it counts as braking, so the command is 0 and the ramp
    resets. Nothing else would run the ramp down, and assist would come back in
    one step.
  - A sensor the mode doesn't need: no cut and no fault, also after 1 s. It only
    takes its modes off the list.

### Walk mode (`walk`)

- Active while the display repeats its walk frame with a changing counter;
  dropped 300 ms after the last one.
- A speed PI loop with its own phase-current cap and ramp, bypassing the gear
  tables. The speed cap is clamped by region (6 km/h in EU), also in Mountain.
- Cancels on brake, pedalling (a PAS pulse or torque above the deadband), a
  fault, or display silence. Limiters still apply.

## Top-level state machine (`power`)

```
BOOT → SELFTEST → READY ⇄ HOLD → DEGRADED → OFF
                    ▲                         │
                    └───── next heartbeat ────┘ (via BOOT)
SELFTEST ends in READY, HOLD or DEGRADED, by how long the display has been silent
display heartbeat back in HOLD or DEGRADED: READY, same gear and mode
OFF command: from any state, also with a fault latched
```

| State | Assist | Notes |
| --- | --- | --- |
| BOOT | 0 | new boot ID; Normal, gear 1; structural parameters applied |
| SELFTEST | 0 | torque zero, first sensor reading, Hall sanity; the mode is picked when it ends (see [Self-test](#self-test)) |
| READY | yes | the only state that accepts gear and mode commands |
| HOLD | yes | heartbeat stale (300 ms) for up to the hold time (default 3 s); gear and mode frozen, walk already dropped |
| DEGRADED | 0 or limp-home | display still silent; OFF 60 s (default) after the last heartbeat, or after BOOT |
| OFF | 0 | gate driver off, no telemetry, state saved; quiet, not MCU STOP mode |

- **FAULT isn't a state.** A latched fault forces 0 whatever the state, and the
  display is told FAULT while any fault bit is set. The state machine keeps
  running underneath, so a fault with a silent display still reaches OFF.
- **No heartbeat since BOOT:** the self-test leads to DEGRADED, with no assist
  even with limp-home on, then OFF.
- **Limp-home** (`limp_home_gear`, off by default) never adds current: each
  target is the lower of that gear's and the selected gear's, so gear 0 stays 0.
  Without it, DEGRADED cuts at once, without the ramp.
- The **OFF command** from the display reaches OFF from any state, whatever the
  display's protocol version. It cuts without the ramp and saves state.
- **Only a heartbeat leaves OFF.** A repeated OFF or any other frame doesn't.
- An **app restart** by VESC (`app_custom_stop`/`start`) counts as BOOT, after
  saving state as at OFF.
- **Mountain** is accepted only in the first 5 s after the display switches on
  and before any other ride or gear command (ADR 0009). Switching on is the
  first heartbeat since BOOT, because the battery can be connected long before.
  A display that comes back after a silence doesn't reopen the window. Mountain
  never persists and clears at OFF.
- The table is pure and every transition has a scenario test.
- True MCU low power (STOP mode, wake on CAN) is a later issue, once the
  board's standby current is measured. It would likely need upstream edits.

### Self-test

- It ends once the torque zero has settled, the sensor that the preferred mode
  needs has given a good reading, and any configured brake has given a good
  reading (surviving a brief glitch), or after the fault time (about 1 s) at
  the latest, and — when the motor is configured for Hall sensors — Hall sanity
  has read good with no active debounce (or latched `FAULT_HALL`). A sensor with no good reading by then counts as failed, so its
  modes aren't offered when the mode is picked; a failed configured brake or no
  offered mode (except torque-only awaiting a zero) latches `FAULT_INPUT`.
  Otherwise a dead sensor would still be offered, get picked, and latch a fault
  moments later on every power-on.
- **TORQUE stays at 0 until unsmoothed torque has read at or below the deadband
  once since BOOT.**
  With a stored zero, a pedal held through power-on, or a sensor stuck at a
  plausible value, would otherwise drive the motor as soon as READY is reached.
  Unlocking reseeds the torque smoothing filter to the raw torque so lifting a
  held foot never lurches from a decaying filter tail.

### Torque zero at boot

- The measured zero is accepted if it is steady for 200 ms and within a
  tolerance of the stored zero.
- Otherwise the stored zero is used, and the zero is re-measured whenever
  cadence is 0 and the reading is steady and low; a better zero then replaces
  it.
- A foot on the pedal at boot isn't a fault. The self-test ends with the stored
  zero, or without one.
- With no stored zero (first boot), TORQUE is unavailable until a good zero is
  measured.

The boot window starts with the first ADC batch. By default the readings
must span at most 10 mV and stay within 50 mV of the stored zero (or
`torque_zero_v` on first boot). A missing PAS is allowed during boot.
Voltage spikes, rail readings and sample gaps over 10 ms discard the
current window. Boot retries are allowed for three window durations
(600 ms by default) from the first batch. A successful measurement, any
PAS edge, nonzero cadence or stale or invalid cadence ends boot early.
Refinement requires fresh 0 rpm and no PAS edge in either direction
within the PAS stop delay. This excludes reverse motion even when PAS
reports 0 rpm. Readings must stay within 20 mV of the active zero (or the expected voltage
while uncalibrated). The original 50 mV bound still applies. These limits
and the window duration are tuner settings applied at boot.

The window mean becomes the zero. Changes smaller than 1 mV are
ignored. A new zero resets smoothing and raises `store_torque_zero` for one
tick. Until #54 supplies the stored value, each startup is a first boot.
`cycleiq_inputs` shows whether the zero is unavailable, stored or measured.

## Input capture

### One sampling ISR (`hal_sampler`)

All pin inputs are sampled by one TIM7 interrupt at 10 kHz. There are no pin
interrupts:

- Upstream owns `EXTI9_5_IRQHandler` (the encoder ISR in `irq_handlers.c`), so
  pins on EXTI lines 5–9 (PA5, PA6, PB6) can't have an app interrupt without
  editing upstream.
- Sampling works on any pin, debounces for free, and can't be flooded by a
  noisy wire.
- The cost is 100 µs timestamp resolution: about 0.7% cadence jitter on a
  36-magnet PAS at 120 rpm, negligible for the wheel.

The ISR:

- reads digital pins from GPIO `IDR` and analog pins from VESC's DMA
  `ADC_Value[]` (refreshed at the FOC rate, faster than 10 kHz);
- runs at a priority below the FOC interrupts, so the motor is never delayed,
  and does integer work only (about 1% CPU);
- uses its sample counter as the time base (100 µs ticks);
- gets thresholds and debounce counts as precomputed integers (ADC counts,
  sample counts) set at BOOT from the pin roles, and never reads floats or the
  parameter table.

### What it hands the control thread

No rings, only counters and sums, copied and cleared by `hal_sampler_take()`
under a brief `chSysLock` once per tick:

| Channel | Fields |
| --- | --- |
| pulse | `edge_count`, `reverse_edge_count` (quadrature), `last_edge_tick`, `has_edge`, `last_period_ticks`, `direction` (quadrature) |
| analog | `sum`, `n` since the last read: about 10 samples averaged per tick, which also anti-aliases |

A read clears the edge counts and `sum` and `n`; the last edge, period and
direction stay. A period spans two edges in the same direction (0 until there
are two). An edge older than 2^30 ticks (about 30 h) is dropped (`has_edge`
false), so the 100 µs tick wrapping after about 5 days can't fake a fresh edge
or a period.

### Named inputs

`input_map` turns that per-pin data into one input per sensor
(`core/inputs.h`): pulse counts, period and age in µs, voltages with their
reference, brake lever levels. It finds each sensor's pin once at BOOT, from
the role parameters. Everything after it is free of pins, roles and ADC counts.

- A sensor without a role is `ABSENT`, also when the roles were rejected. One
  with a role that was rejected, at BOOT or by an upstream conflict since, or
  whose pin isn't sampled, is `INVALID`.
- A sensor without direction (1-wire PAS, wheel) counts its pulses as forward.
- An age or period stops at the top of the µs range (about 71 minutes), just
  below the value that means no pulse.

### Pulse detection

- **Digital pulse:** a level held for the debounce count.
- **Analog-threshold pulse:** the ADC value below a threshold for the debounce
  count. Allowed for any pulse sensor on an ADC pin, and used for the NTC +
  wheel pulse pin.
- **2-wire PAS:** quadrature decoded in the ISR from the two debounced lines;
  backwards pedalling stops assist. An edge is a full cycle (4 net quarter
  steps) since the last one, forward or backward, so rocking the pedals or a
  glitch on one line is no edge, and both lines changing in the same sample
  moves nothing.
- The first level after start is adopted without an edge, so a sensor that is
  already active isn't a pulse.

### NTC + wheel pulse pin

- A pulse starts after the value is below the threshold (default about 5% of
  full scale) for 3 samples (300 µs). A magnet passes in about 0.6 ms at
  60 km/h, so this leaves margin. It ends after 3 samples above.
- Temperature accumulates only from samples above the threshold and outside a
  guard window (about 2 ms after a pulse ends, for settling).
- When guarded samples stop, the last good reading is held for 30 s by
  default. Once stale, the override uses the cutoff described below.
- Threshold, debounce and guard window are tuner parameters.

### Motor temperature ownership

The app always owns motor temperature, plain NTC or NTC + pulse. `motor_temp`
filters it, the thermal limiter derates on it, and `hal_motor` feeds it to VESC
with `mc_interface_override_temp_motor()`, so VESC's motor limit stays as a
hard floor on the app's clean reading.

Both boards default to VESC sensor type `TEMP_SENSOR_DISABLED`, which selects
the override. VESC filters it again before applying its motor limits. The
app averages each batch before conversion, rejects the outer 1% at either
ADC rail and checks the converted temperature before filtering. A high-resistance
fault can read below −40 °C even within the ADC margins. Readings below −40 °C
or above VESC's 600 °C ceiling are invalid and bypass the hold. The first
valid reading after startup or recovery seeds the filter directly (500 ms
time constant by default).

An empty batch holds a good reading through the configured age (30 s by
default). While absent, invalid or stale, the app sends VESC's configured
motor cutoff every tick. This can cause an overtemperature fault, including
at startup with the magnet over the sensor. On the shared wire a continuous
low is indistinguishable from a pulse, so it produces empty batches. The
lowest-gear policy for unknown temperature is separate future work (#52).

### Pin roles

- Each board has a `const` capability table in
  `hwconf/cycleIQ/<board>/cycleiq_pins_<board>.c`. Per pin: analog, digital,
  pulse (digital), pulse (analog threshold), and the upstream peripheral that
  can also own it (UART3 and I2C2 on PB10/PB11, SPI on PA5/PA6, the servo or
  ICU on PB6, the kill switches on PA6 (ADC2) and PB6 (PPM)).
- The parameters `pin_role` and `pin_pull` hold one element per pin, in the
  table's order, for up to 12 pins; elements past the board's pins stay
  `none`. The defaults are 1-wire PAS on PB11, torque on PA5 (`ADC_IND_EXT`)
  and NTC + wheel pulse on the motor-temperature pin, on both boards (a
  75_100 harness with torque on PA6 and 2-wire PAS is set in VESC Tool).
- `pin_roles` (pure, host-tested) rejects assignments the hardware can't do:
  a missing capability, two roles on one pin, a single-instance role used
  twice (all but the digital brake; NTC + pulse counts as both the wheel and
  the NTC), NTC + pulse anywhere but the motor-temperature pin, 2-wire PAS
  (`pas_b`) without `pas_a`, or a pin whose upstream owner is enabled in the
  VESC configuration. It names the first rejected pin and applies nothing:
  every sensor with a pin role then counts as failed, and the modes that need
  one aren't offered. The app never silently takes a pin.
- A `pas_b` role is all that makes the PAS 2-wire.
- Pull-up or pull-down is part of the role. The default is the internal
  pull-up, for open-collector Hall sensors. Pins read through the ADC ignore it.
- Roles apply at BOOT.

### CAN torque sensors

- The CAN rx callback matches the configured sensor's ID and copies the raw
  payload, with a timestamp, into a one-slot mailbox.
- `can_torque_sensor` picks the model, and with it the frame ID and decoder.
  `none`, the default, matches no frame.
- `can_sensors` picks the configured sensor's decoder, which turns the payload
  into torque voltage and cadence signals. A new sensor is a module like
  `bafang_pa232`, a `can_torque_sensor` value and a case in `can_sensors`.
- The signals are INVALID after a malformed frame, until the next good one or
  the timeout. They are STALE before the first frame and once
  `can_sensor_timeout_ms` passes without one.
- `torque` treats the voltage like an analog sensor's: same slope, zero,
  smoothing and rail check, against the full scale the sensor's module gives
  (3.4 V for Bafang) instead of the board's ADC reference.
- A configured CAN sensor is the only torque source, and torque uses its
  cadence. If it goes silent, torque is INVALID; the app never falls back to a
  `torque_analog` pin. PAS mode still reads only the PAS pins.

**Bafang** (`bafang`, module `bafang_pa232`): the CAN version of the SR PA232
and its siblings. The CAN dealer manual lists the family as SR PA2x1.32.ST.C.

| | |
| --- | --- |
| Bus | 250 kbit/s, extended ID `0x01F83100`, every 10 ms, 4 bytes |
| Bytes 0-1 | torque in mV, little-endian; about 750 unloaded |
| Byte 2 | cadence in rpm |
| Byte 3 | unknown; `0x01` in every known capture |
| Wiring | 5 V orange, GND black, CAN H green, CAN L white |

- Bafang doesn't publish the frame. It comes from
  [M500/M600 captures](https://github.com/OpenSourceEBike/Bafang_M500_M600/tree/main/CANBUS)
  and open-source tools that agree with them, and is not yet confirmed on a
  bottom bracket. The wiring and the 0.75-3.2 V range are from the
  [dealer manual](https://www.bafang-e.com/uploaded/manual/BF-DM-C-SR%20PA2XX.32.ST.C-EN.pdf).
- Set `torque_zero_v` to 0.75 and `torque_slope_nm_per_v` to 28.57 with the
  `custom` preset. The slope is the analog SR PA2x2's 35 mV/Nm; the CAN manual
  gives none, and its range (80 Nm over 2.45 V) suggests 32.65. Check it with a
  known weight.
- The sensor and the display share the ESC's one CAN bus, which defaults to
  250 kbit/s on both boards
  ([decision](https://github.com/CycleIQ/cycleiq-protocol/issues/29)).

## Configuration

### One parameter table

- The source of truth is a table in `params/` (name, type, unit, min, max,
  default, access level, apply time, fixed-size arrays allowed).
- A Python generator produces:
  - the C struct and defaults (X-macros, no runtime parsing),
  - range validation,
  - the VESC Tool custom-config XML, compressed as `conf_custom` expects,
  - the index of rider parameters for the display's config channel.
- The generated files are committed. CI checks they are current (as ADR 0003
  does for the protocol).
- Access levels: **rider** (display), **tuner** (VESC Tool), **locked**.
- **Locked legal caps** aren't individual parameters. They come from `region`
  (EU, US class 1, 2 or 3). `region` changes only at standstill, applies at
  the next OFF/ON, and the change is logged.

### Applying changes

- VESC Tool's `set_cfg` callback runs in VESC's comm thread. It validates into
  a staging copy, rejecting the whole write if any value is out of range or a
  locked value changed, and raises a flag.
- Every BOOT runs the same validation on the bike's own parameters
  (`core_load_params()`). A failure blocks drive until a BOOT where they pass,
  and `cycleiq_status` names the parameter. Meanwhile the defaults are loaded,
  only so the modules never see an invalid value: the bike never drives on them
  in place of its own settings.
- The validation covers each parameter's range and the relations between pairs:
  the analog brake's release point (threshold minus hysteresis) must not lie in
  the band that reads as a broken wire, and each limiter taper must have a
  positive span (at least 1 °C for motor and FET temperature, and 0.05 V for
  cell voltage).
- The control thread swaps the staging copy in at a tick boundary.
- **Tuning parameters** apply on the next tick, smoothed by the ramps.
- **Structural parameters** (pin roles, sensor types, `drive_type`, `region`,
  motor parameters) are copied into the active structural set only at BOOT.

### Persistent runtime state

- Stored in VESC's custom EEPROM vars, separate from configuration. Holds:
  last mode, SoC and the time of OFF, the torque zero, and the fault log.
- Starts with a layout magic and version, so the old v1.0.0 app's leftover
  vars are detected and ignored.
- **Fault log:** a ring of 16 entries `{code, boot_id, uptime_s, speed_kph,
  current_a}`, 2 vars each. VESC Tool reads it with the terminal command
  `cycleiq_faults`.

## Battery (`soc`)

- Integrates deltas of VESC's amp-hour counters (`mc_interface_get_amp_hours`
  and `_charged`), which VESC integrates in its ISR.
- Resyncs from the rested voltage at OFF→ON after enough rest (the time of OFF
  is stored), through the chemistry's open-circuit voltage table. At or above
  the full threshold, SoC is 100%.
- The low-voltage foldback is a [limiter](#limiters-and-faults) that reads
  loaded cell voltage. VESC's battery cut-off stays below it as the hard floor.

## Display link (`link`)

`link` is the ESC's side of protocol v1, running on the 250 kbit/s CAN bus
(both boards' default). The
[protocol spec](https://github.com/CycleIQ/cycleiq-protocol/blob/main/docs/spec.md)
fixes the frames and the timing; this section says only what the ESC does with
them.

**Frames in:**

- **[Heartbeat](https://github.com/CycleIQ/cycleiq-protocol/blob/main/docs/spec.md#heartbeat):**
  counts only with the ESC's protocol major and a changed `seq`, and is stale
  300 ms after the last one that counted. It drives the
  [power state](#top-level-state-machine-power). The hold time and the OFF time
  are tuner parameters.
- **[OFF](https://github.com/CycleIQ/cycleiq-protocol/blob/main/docs/spec.md#off):**
  accepted in any state and from any display version.
- **[Command](https://github.com/CycleIQ/cycleiq-protocol/blob/main/docs/spec.md#ride-commands):**
  gear up, gear down, mode, ride mode or sync, with a sequence number. A number
  that repeats is a resend and isn't applied again. The state frame echoes the
  last command's number and its result.
- **[Walk](https://github.com/CycleIQ/cycleiq-protocol/blob/main/docs/spec.md#walk):**
  repeated with a changing counter while the button is held.
- **[Config request](https://github.com/CycleIQ/cycleiq-protocol/blob/main/docs/spec.md#config-channel):**
  reads, writes or describes a rider parameter. Answered in any state but OFF,
  and only while the heartbeat is alive.

**Frames out:** what is sent, and when, is in
[telemetry and freshness](https://github.com/CycleIQ/cycleiq-protocol/blob/main/docs/spec.md#telemetry-and-freshness)
and [info](https://github.com/CycleIQ/cycleiq-protocol/blob/main/docs/spec.md#info).
The scheduler is the ESC's own: it sends at most two frames per tick, tuning log
included, and the tuning log never delays the regular frames past their periods.
Nothing is sent in OFF.

**Library helpers.** The rules both sides must agree on come from
[`cycleiq-protocol`](https://github.com/CycleIQ/cycleiq-protocol/blob/main/docs/architecture.md),
so `link` doesn't repeat them:

| Helper | Tells `link` |
| --- | --- |
| `cycleiq_alive_t` | whether the heartbeat is stale, whether walk is requested, and when a boot-id mismatch calls for info again |
| `cycleiq_cmd_rx_t` | whether a command is new or a resend, and the number and result for the state frame |
| `cycleiq_cfg_server_t` | whether a config request is new or a resend, and the answer frames to send |

## Backstops

- **VESC timeout** of about 50 ms. `timeout_reset()` is called only at the end
  of a completed tick that drove the motor, so a stalled or crashed control
  thread stops the motor. An idle app doesn't call it, so a command from
  another source still times out when that source goes silent.
  **Limit:** VESC keeps one shared timestamp, and other command sources reset
  it too: VESC Tool's keep-alive (`COMM_ALIVE`, sent while it is connected
  over USB or BLE), every `COMM_SET_*` command, and VESC CAN `SET_*` frames.
  While any of those keep arriving, a stalled control thread doesn't
  trip the timeout and its last command stays applied. The backstop holds
  only with no VESC Tool connection and no VESC CAN commands on the bus.
  Whether assist needs an app-side check for this is open.
- **VESC's own limits** (FET temperature, motor temperature on the app's
  reading, battery cut-off, `l_in_current_max` at the battery cap, current limits)
  stay configured beneath the app's softer limiters.
- **Output check:** a NaN, infinite or negative command (v1 has no regen),
  or one above VESC's configured motor current (`l_current_max`), is a fault
  and gives 0.

## Testing

| Layer | What | Where |
| --- | --- | --- |
| Unit | each `core/` module | `tests/test_<module>.c` |
| Scenario | `core_step` with scripted input timelines and asserts on outputs and reasons ("pedal at 60 rpm, brake at 3 s, display silent at 5 s") | `tests/` |
| Replay (later) | `core_step` over logged rides, from the tuning log | `tests/` |
| HW | `hal/` and anything on the controller | [bench](https://github.com/CycleIQ/.github/issues/26) and [ride](https://github.com/CycleIQ/.github/issues/27) test sub-issues as applicable |

## Needs other repos

These come from this design. Each goes through its own issue in its own repo.

- **`cycleiq-protocol`**: protocol v1
  ([CycleIQ/cycleiq-protocol#11](https://github.com/CycleIQ/cycleiq-protocol/issues/11))
  has the heartbeat, OFF, info, the config channel, the tuning log and the new
  assist-limited reasons. The pin capability table and role config come later;
  v1 reserves message numbers `0x70`–`0x7F` for them.
- **`peak`**: the first display to speak v1 is the Track 4 rewrite
  ([ADR 0012](https://github.com/CycleIQ/.github/blob/main/docs/adr/0012-protocol-v1-design.md)).
  Today's display firmware stays on v0.1.0 and can't drive this app.
- **`CycleIQ/.github`**: [ADR 0011](https://github.com/CycleIQ/.github/blob/main/docs/adr/0011-esc-display-liveness-handshake-and-power.md)
  records what the display relies on (heartbeat, info frame, OFF, the
  Mountain window) and amends ADR 0008: the ESC owns SoC.

## Later

- HYBRID mode: grid, breakpoints, interpolation and editing are still open.
- MCU STOP mode in OFF, after the standby-current measurement.
- More CAN torque-sensor models.
- Ride replay tests, once there are logs.
