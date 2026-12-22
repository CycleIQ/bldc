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
  them in order; its own logic is the drive gate and the output check. Only the
  input layer (`pin_roles`, `input_plan`, `sampler`, `input_map`, the diagnostic
  `inputs_view` and the glue) knows pins, roles and the sampler;
  `tests/check_core.py` enforces that. A file that grows past about 600 lines
  gets an issue to split it.
- **Nothing ahead of its use.** Code lands with its caller in the firmware, and
  an abstraction with its second user. New work extends the path from pedal to
  motor. Wired in doesn't mean driving: `core_step()` keeps commanding 0 A until
  the cuts, faults, limiters and the display heartbeat are in place.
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

- Nothing calls `params_validate()` in the firmware. It runs on the defaults,
  with `hub_effective_pole_pairs` overridden from the board's motor settings.
  Until boot validation blocks drive, the parameter checks in the modules stay.
- `modes`, `assist` and `batt_limit` have no caller but their tests.
- Most modules check their pointers for NULL.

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
| `core` | `core_step(&state, &inputs, &outputs)`: calls the modules below in order; the drive gate (step 9) and the output check (step 11). |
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
| `modes` | the mode registry and the mode functions (PAS, TORQUE) |
| `assist` | gear tables, speed fade, ramp |
| `batt_limit` | per-gear battery current: feed-forward plus a PI trim |
| `limiters` | thermal (motor, FET), low voltage, stall, traction, and others |
| `faults` | latched faults and the fault-log entries they produce |
| `selftest` | the BOOT self-test |
| `soc` | state of charge |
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
| `hal_motor` | applies the current command (released only once, when driving stops), `timeout_reset()`, motor-temperature override |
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

1. `link`: decode display commands (gear, mode, walk, ride mode, OFF,
   heartbeat), validated by `cycleiq-protocol`'s readers.
2. Sensors to signals: `can_sensors`, `pas`, `torque`, `wheel`,
   `brake`, `motor_temp`.
3. `speed`: compute cut-off and display speeds and detect wheel sensor loss.
4. `power`: state machine transitions; `selftest` while in SELFTEST.
5. `faults`: detection and latching.
6. Assist (only in READY): `modes` gives `f`, then `assist` applies gear
   targets and the speed fade and ramps them; `walk` instead when walk is
   active.
7. `batt_limit`: turns the ramped phase and battery targets into one phase
   current.
8. `limiters`: scale the result; the lowest is the assist-limited reason.
9. Cuts: brake, faults, OFF, VESC's app-output disable and a timeout that
   isn't armed (not 1–50 ms with 0 A brake) force 0 without the ramp and
   reset it.
10. `soc`, then `link` again: telemetry due this tick, from the final state.
11. Output check: a NaN, infinite or negative command, or one above VESC's
    configured motor current, is a fault and gives 0.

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
- The healthy-inputs mask, built from the signals and the BOOT input checks,
  decides which modes are available.

## Assist pipeline

```
f      = mode_fn(inputs)                                 // 0..1
target = f × speed_fade × gear[g].{phase_a, battery_a}   // two targets
ramped = ramp(target, gear[g].ramp_up, gear[g].ramp_down)
cmd    = batt_limit(ramped.phase_a, ramped.battery_a, duty, i_in)
cmd    = cmd × min(limiters)
```

### Modes

- A `const` registry of descriptors:
  `{ id, name, required_inputs_mask, fn(const mode_inputs *, const mode_params *) → f }`.
- A mode is available when `required_inputs_mask ⊆ healthy_inputs_mask`. The
  ESC advertises the available modes to the display.
- Adding a mode means one descriptor, one function, its gear tables in the
  parameter table (`<ride>_<mode>_gear_*`, one element per gear) and their row
  in `core/assist.c`, and a test. Nothing else switches on the mode.
- v1 has PAS and TORQUE. HYBRID is post-v1.

### Gears and ramp

- Gear tables per mode, separately for Normal and Mountain: phase current,
  battery current, ramp up, ramp down (A/s). Gear 0 is no assist.
- Both targets ramp together, so gear and mode changes ramp too. Each target
  moves at the selected gear's rate in A/s; gear 0 ramps down at gear 1's rate.
- The speed limit is an input: Normal's region cap, Mountain's own limit, or
  none. A speed that isn't fresh gives zero assist even with no limit.

### Battery current (`batt_limit`)

VESC enforces one battery limit (`l_in_current_max`), which the app sets once
to the global pack cap as the hard floor. Per-gear battery current and the
battery-side limiters are the app's job:

- **Feed-forward:** `phase_from_batt = battery_target / max(|duty|, 0.05)`,
  capped by the phase target.
- **PI trim:** a multiplier from 0.5 to 1.5 on the feed-forward, acting on
  VESC's input current, low-passed in `core` (on FOC, VESC's "filtered"
  getter returns one unfiltered per-cycle sample). It corrects the small errors of the
  `I_batt = I_phase × duty` model.
- **Anti-windup:** the integrator runs only while the battery limit is the
  binding constraint, and resets on cuts.
- Output: `min(phase_target, phase_from_batt)`. Which one bound is reported.
- Gains are tuner parameters. The module is tested against a plant model with
  noise and lag.

The limiter requires finite positive targets, gains in their tuner ranges
and a step in (0, 10] ms. Duty and bus current must be valid, finite and
at most 2 ms old, with duty in [−1, 1]. Missing arguments or any violation
return `BATT_LIMIT_CUT` with zero output and reset any supplied state.
The same applies if the integral is outside [−0.5, 0.5] or the integral,
filtered current, feed-forward or error is non-finite.

The first sample seeds a 10 ms low-pass filter. The PI error is the battery
target minus filtered current, divided by the target with a 1 A floor to
limit noise near zero.
The default gains are 0.25 proportional and 10/s integral. The phase cap
applies after trim and wins ties.

The per-gear battery target is a soft limit. If downstream limits suppress
current, the integral can reach its upper stop. When those limits lift, the
command can reach 1.5 times the feed-forward value, subject to the phase
cap. Pack and regional hard limits need independent enforcement.

### Speed

- **Hub drives:** `hub_effective_pole_pairs` is a positive, finite float
  set by the tuner at boot (motor pole pairs × motor turns per wheel turn).
  Board defaults give 36 for Mini and 59 for 75/100. The app uses the build-time
  motor settings only to initialise this parameter. An invalid value makes motor speed unavailable.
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

- **Limiters** are an ordered array of `{ reason_id, fn → scale 0..1 }`, each
  with its own hysteresis state, applied after the ramp. They taper smoothly
  and recover on their own. The lowest scale wins and its reason is reported.
  v1: motor thermal, controller (FET) thermal, low voltage, stall, traction,
  wheel sensor lost, motor temperature unknown.
- **Faults** are a latched bitmask. Any set bit forces 0 without the ramp.
  Faults clear only at OFF/ON. Each latch appends a fault-log entry.

### Walk mode (`walk`)

- Active while the display repeats its walk frame; dropped 300 ms after the
  last one.
- A speed PI loop with its own phase-current cap and ramp, bypassing the gear
  tables. The speed cap is clamped by region (6 km/h in EU), also in Mountain.
- Cancels on brake, pedalling (a PAS pulse or torque above the deadband), a
  fault, or display silence. Limiters still apply.

## Top-level state machine (`power`)

```
BOOT → SELFTEST → READY ⇄ HOLD → DEGRADED → OFF
                    ▲                         │
                    └──── next display frame ─┘ (via BOOT)
FAULT: from any state; zero assist, telemetry runs
OFF command: from any state, FAULT included
```

| State | Assist | Notes |
| --- | --- | --- |
| BOOT | 0 | new boot ID; Normal, last mode, gear 1; structural parameters applied |
| SELFTEST | 0 | torque zero, stuck torque and brake, Hall sanity |
| READY | yes | the only state with assist (and walk) |
| HOLD | held | display silent up to the hold time (default 3 s) |
| DEGRADED | 0 or limp-home | display still silent; OFF after about 60 s |
| OFF | 0 | gate driver off, no telemetry, state saved; quiet, not MCU STOP mode |
| FAULT | 0 | latched; only OFF/ON clears it |

- The **OFF command** from the display reaches OFF from any state. It cuts
  without the ramp and saves state.
- An **app restart** by VESC (`app_custom_stop`/`start`) counts as BOOT, after
  saving state as at OFF.
- **Mountain** is accepted only in the first 5 s after BOOT and before any
  other ride or gear command (ADR 0009). It never persists and clears at OFF.
- The table is pure and every transition has a scenario test.
- True MCU low power (STOP mode, wake on CAN) is a later issue, once the
  board's standby current is measured. It would likely need upstream edits.

### Torque zero at boot

- The measured zero is accepted if it is steady for 200 ms and within a
  tolerance of the stored zero.
- Otherwise the stored zero is used, and the zero is re-measured whenever
  cadence is 0 and the reading is steady and low; a better zero then replaces
  it.
- "Stuck torque" is a fault only if the reading stays implausible for the
  self-test timeout.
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
  VESC configuration. It names the first rejected pin and applies nothing. A
  rejected role is an input fault, and the modes that need it are disabled.
  The app never silently takes a pin.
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
- The sensor and the display share the ESC's one CAN bus, so all of it has to
  run at 250 kbit/s
  ([decision](https://github.com/CycleIQ/cycleiq-protocol/issues/29)). Until
  CycleIQ/bldc#121 changes the boards' default from 500, set it in VESC Tool.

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
- BOOT runs the same validation on the active parameters; a failure blocks
  drive ([not built yet](#not-there-yet)).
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
- The low-voltage foldback is a limiter that reads loaded cell voltage. VESC's
  battery cut-off stays below it as the hard floor.

## Display link (`link`)

- **Commands in:** gear, mode, ride mode (Mountain within the window), walk
  (repeated while held), OFF, sync request, heartbeat.
- **Heartbeat:** a periodic display frame at about 10 Hz with a sequence
  counter and the display's view of the boot ID. It feeds HOLD, DEGRADED and
  OFF. Hold time and OFF time are tuner parameters.
- **Telemetry out:**

| Frame | Rate |
| --- | --- |
| live (speed, power, current) | 20 Hz |
| state (gear, mode, ride mode, assist-limited reason, faults) | on change, plus 2 Hz |
| battery, thermals | 1 Hz |
| counters (ADR 0008) | as that ADR defines |
| info (versions, available modes, gear count) | after BOOT and on a sync request |
| tuning log (opt-in) | about 50 Hz |

- No telemetry in OFF.

## Backstops

- **VESC timeout** of about 50 ms. `timeout_reset()` is called only at the end
  of a completed tick that drove the motor, so a stalled or crashed control
  thread stops the motor. An idle app doesn't call it, so a command from
  another source still times out when that source goes silent.
  **Limit:** VESC keeps one shared timestamp, and other command sources reset
  it too: VESC Tool's keep-alive (`COMM_ALIVE`, sent while it is connected
  over USB or BLE), every `COMM_SET_*` command, VESC CAN `SET_*` frames, and
  LispBM. While any of those keep arriving, a stalled control thread doesn't
  trip the timeout and its last command stays applied. The backstop holds
  only with no VESC Tool connection and no VESC CAN commands on the bus.
  Whether assist needs an app-side check for this is open.
- **VESC's own limits** (FET temperature, motor temperature on the app's
  reading, battery cut-off, `l_in_current_max` at the pack cap, current limits)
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

- **`cycleiq-protocol`** (`protocol-change` issues): the display heartbeat
  frame, the OFF command, the info frame (app, protocol and parameter-layout
  versions, available modes, gear count), the tuning log stream, the pin
  capability table and role config, and the new assist-limited reasons (motor
  temperature unknown, wheel sensor lost).
- **`peak`**: send the heartbeat, repeat the walk frame while held, and send
  the Mountain request in the boot window.
- **`CycleIQ/.github`**: [ADR 0011](https://github.com/CycleIQ/.github/blob/main/docs/adr/0011-esc-display-liveness-handshake-and-power.md)
  records what the display relies on (heartbeat, info frame, OFF, the
  Mountain window) and amends ADR 0008: the ESC owns SoC.

## Later

- HYBRID mode: grid, breakpoints, interpolation and editing are still open.
- MCU STOP mode in OFF, after the standby-current measurement.
- More CAN torque-sensor models.
- Ride replay tests, once there are logs.
