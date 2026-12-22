# cycleIQ ESC: v1 feature spec

What the CycleIQ ESC does, agreed with Dawid on 2026-12-14 before the app
architecture is designed. It is the requirement the app is built against; the
host tests document how each part works once it exists. When this file and the code disagree, the code wins and this file gets
fixed.

The ESC drives the motor of an e-bike built mainly for mountain biking. Assist
comes from a cadence sensor (PAS), a torque sensor, or both. v1 supports hub
motors of any kind (direct drive or geared with a freewheel), with no regen.
Mid-drive motors come later.

## Legal profiles: Normal and Mountain

- **Normal** follows a regional profile: EU (25 km/h, the default) or US
  class 1, 2 or 3. The profile locks:
  - the assist speed cap,
  - the walk-mode speed cap,
  - a maximum battery current (firmware can't enforce "250 W rated", so this
    stands in for it).

  Locked values change only through an explicit unlock, and never while the
  bike is moving.
- **Mountain** has its own gear tables and its own speed limit, which can be
  "none". It is unlocked only by the display's boot combo, is enforced by the
  ESC, and never persists ([ADR 0009](https://github.com/CycleIQ/.github/blob/main/docs/adr/0009-mountain-mode-boot-combo-only.md)).
- Thermal, battery and hardware limits apply in both.
- Coasting above the speed limit is always allowed; the limit only removes
  assist.

## Assist

### Modes

Each mode is a function that returns a value `f` from 0 to 1:

| Mode | `f` | Needs |
| --- | --- | --- |
| PAS | 0 when not pedalling, 1 when pedalling | cadence |
| TORQUE | `clamp((T − deadband) / T_full, 0, 1) ^ exponent` | torque |
| HYBRID (post-v1) | a 2D map `M(torque, cadence)` | torque and cadence |

- v1 ships PAS and TORQUE. HYBRID comes after v1.
- The ESC works out which modes the bike offers from the configured inputs and
  advertises them; the display offers only those. A bike with both sensors
  can switch between all three on the display.
- If a config change removes the current mode, the ESC falls back to the first
  available mode at the next OFF/ON.
- The mode list is open-ended: adding a mode is not a protocol break.

### Gears

- Gears 1 to 5, plus gear 0 (no assist; telemetry still runs). The count is
  fixed at 5 for now.
- Each gear holds: phase current, battery current, ramp-up rate, ramp-down
  rate.
- There is a separate gear table per mode, and separate sets for Normal and
  Mountain.
- The ESC owns the gear and mode state. The display requests changes and shows
  what the ESC reports.
- At power-on: Normal, the last mode used (stored in the ESC), gear 1.

### The command

```
f      = mode_fn(inputs)                         // 0..1
target = f × speed_fade × gear[g].{phase, battery}
out    = ramp(target, gear[g].ramp_up, gear[g].ramp_down)
out    = min(out, global caps, thermal, low voltage, stall, traction)
```

- Both currents scale with `f`.
- The ramp applies to the final current, so gear and mode changes ramp too.
- Limiters apply after the ramp and taper smoothly. The lowest active limiter
  is reported as the **assist-limited reason**.
- Brake, faults and OFF cut straight to 0 without the ramp.

### PAS

- 1-wire sensors report forward pulses only (no direction). 2-wire
  (quadrature) sensors report direction; pedalling backwards stops assist.
- Start threshold, stop delay and minimum cadence are all configurable (from
  the display or VESC Tool) until riding gives a baseline.
- A maximum-cadence cut stops assist when spinning out on descents.

### TORQUE

- Torque is calibrated in Nm: a volts-to-Nm slope from config (with presets)
  and a zero offset measured at boot with the pedals unloaded.
  - Presets from the datasheets: T9 68.65 Nm/V (0.025 V/kgf on a 175 mm
    crank), T15/T17 68.03 Nm/V (14.7 mV/Nm). The custom default is 66.67 Nm/V
    (15 mV/Nm) with an expected unloaded voltage of 1.5 V. This helps
    reject pedal load on first boot. TORQUE needs a measured or stored zero.
  - Negative torque reads 0. A reading within 0.1 V of either ADC rail (a
    broken wire or a short) is invalid, as is no sample for 10 ms.
- `T_full`, the deadband and the exponent (default 1) are per mode, for Normal
  and Mountain.
- Smoothing: averaged over half a crank revolution when cadence is known (this
  removes per-stroke pulsing without heavy lag), a time-based low-pass
  otherwise. Both stay switchable during development.
  - The average needs fresh cadence above 0. The window stops at 1 s, so
    below 30 rpm it is shorter than half a revolution.
  - A stopped crank uses the low-pass (100 ms by default), so a standing start
    isn't held back by a long window. Neither switch jumps: the low-pass
    continues from the last output, and the average starts from it too, so
    torque the rider has let go of never comes back when the crank turns.
  - Rider watts are torque × cadence, only with fresh cadence.
- Torque gives full assist from standstill: it doesn't wait for a cadence
  pulse. This matters most on steep climbs.
- Supported torque sensors: analog and CAN
  ([Bafang](architecture.md#can-torque-sensors)). A torque sensor is expected to
  report cadence too; without cadence it still works, but with the low-pass
  only and no rider watts.

### HYBRID (post-v1)

- `f = M(torque_Nm, cadence_rpm)`, a 2D map, one for Normal and one for
  Mountain. v1 ships a default map.
- **Open:** grid size, breakpoints, interpolation and how the map is edited.

## Speed

- **Hub drives:** the tuner sets `hub_effective_pole_pairs` to the number of
  electrical revolutions per driven wheel revolution. For direct drive this
  is the motor pole-pair count. For a geared hub multiply that count by the
  reduction (motor turns per wheel turn). The result can be fractional.
- **Speed sources:** the hub uses motor eRPM immediately, even before the
  first wheel pulse. A geared hub can read 0 eRPM while freewheeling. With
  an optional wheel sensor, the cut-off uses the higher fresh speed and the
  display prefers the wheel. Both use the sole fresh source if only one
  is available. With neither, speed is unknown.
- **Speed limit:** assist fades out linearly over the last 2 km/h before the
  limit.
- **Hub wheel sensor lost:** if a configured wheel sensor stops sending pulses
  for 6 s while motor speed stays at or above 2 km/h, the ESC falls back to
  eRPM, sets an assist-limited reason and caps assist at the lowest gear.
- **Speed sensor on the motor temperature wire:** some geared hubs put the
  wheel pulse on the motor NTC line. The line drops to 0 V on a pulse and sits
  at the thermistor voltage otherwise.
  - This is a pin role ("motor NTC + wheel pulse") offered only on the
    motor-temperature pin.
  - With that role, VESC's own motor-temperature sensing is off: the app
    samples the pin itself, detects pulses on a threshold with debounce, reads
    temperature from the filtered samples between pulses, and applies its own
    thermal derating.
  - Pulses per revolution are configurable (default 1).
  - If the wheel stops with the magnet over the sensor, the temperature can't
    be read. The ESC holds the last valid reading for 30 s by default.
    Once stale, it sends VESC's motor cutoff even at zero current. This can
    trigger an overtemperature fault. The lowest-gear fallback for unknown
    temperature is planned in #52.
  - With the default pull-up, a hot NTC can also pull the line below the
    pulse threshold. Keep the motor cutoff below the temperature where
    pulses and heat become indistinguishable. With the default divider,
    thermistor and 0.165 V threshold, this happens near 130 °C. Both boards
    default to a 100 °C cutoff. Recheck this margin after tuning.

## Inputs and pin roles

- Every sensor is optional: cadence (1-wire or 2-wire), torque (analog or
  CAN), wheel sensor, brake (digital or analog).
- The ESC advertises each free pin and what it can do (analog, digital, pulse
  counting). The user assigns each pin a role: from VESC Tool in v1, from the
  companion app later.
- The ESC rejects assignments the hardware can't do. For example, a pin whose
  upstream peripheral (UART, SPI, servo) is enabled in the VESC configuration
  can't take a role ([architecture](architecture.md#pin-roles)).
- Role changes take effect at the next OFF/ON.
- An input that reads out of range at boot (for example, an analog brake
  sitting at a rail) raises a fault for that input, and the modes that depend
  on it are disabled.
- No thumb throttle in v1.

## Walk mode

- Requested by the display with a heartbeat. It is allowed from any gear,
  including 0.
- A speed PI loop with its own phase-current cap, not a fixed current.
- Walk speed is configurable and clamped to 6 km/h in Normal EU. It behaves the
  same in Mountain.

## Power: OFF and a lost display

The ESC and the display share only CAN; there is no key line, so the ESC never
loses power on its own.

- **OFF from the display** counts as a power cycle:
  - assist goes to 0, Mountain resets to Normal, the gear resets, and the last
    mode is saved;
  - the gate driver is disabled, telemetry stops, and the MCU enters low
    power (it wakes on CAN or polls slowly);
  - the next display frame is a fresh boot: Normal, last mode, gear 1, a new
    boot ID, and the startup self-test.
- **Display silent:**
  - For 2–5 s, the current state is held (this covers a display reboot).
  - Then assist goes to zero. A configurable limp-home level (default off) can
    hold a fixed gear instead.
  - After about 60 s of silence, the ESC enters OFF.

## Safety, faults and limiters

- **Startup self-test:** torque zero offset; refusing assist if the torque or
  brake reading is stuck; a Hall sanity check.
- **While riding:**
  - stuck torque (high torque with zero cadence for more than N s);
  - stall protection: current is limited after a few seconds near zero speed,
    so a hub stuck on a rock doesn't overheat;
  - the maximum-cadence cut (see PAS);
  - traction control: wheel acceleration above what a bike can physically do,
    from eRPM and cross-checked with the wheel sensor when it's fresh. Assist
    cuts to about 30% and ramps back over about 300 ms. Thresholds are
    configurable; it's on by default in both modes and can be disabled.
- **Sensor and Hall faults** latch until OFF/ON and give zero assist. If the
  torque sensor fails in TORQUE or HYBRID, the ESC does **not** switch to PAS
  on its own: that could mean more assist. The display tells the rider to
  switch mode.
- **Limiters** (thermal, low voltage, stall, traction) recover on their own,
  with hysteresis.
- **Hall failure** is a fault; there's no sensorless fallback.
- **Fault log:** the last N faults with timestamps, readable from VESC Tool.

## Battery

The ESC owns state of charge. It is the only part that measures current, and
the low-voltage foldback needs the SoC.

- **Configured:** chemistry preset (an open-circuit voltage table), cell
  count, capacity in Ah. Learning the capacity is later.
- **SoC:** coulomb counting, resynced from rested voltage at OFF→ON after
  enough rest. A rested voltage at or above the full threshold sets 100%.
- **Low-voltage foldback** works on loaded cell voltage and tapers current
  before the cut-off. VESC's own battery cut-off stays as the hard floor below
  it.
- **Global caps:** a battery-current cap above all gears, set from the pack's
  rating.
- The ESC still sends the raw counters of ADR 0008 (distance, Wh and Ah drawn
  and regenerated, boot ID); the display still owns trips and range.

## Configuration

- **One parameter table**, stored in the ESC. Each parameter has an access
  level:
  - **rider:** editable on the display,
  - **tuner:** VESC Tool, through VESC's custom config,
  - **locked:** the Normal legal caps (see above).
- **When changes apply:**
  - Tuning parameters (ramps, PAS timings, `T_full`, ...) apply live and are
    smoothed by the ramps. That's how parameters get tuned while riding.
  - Structural parameters (pin roles, sensor types, `hub_effective_pole_pairs`,
    `drive_type`) take effect at the next OFF/ON.
- Until stored tuner settings are available, the app initialises
  `hub_effective_pole_pairs` from the board's build-time motor defaults.
  Changing the pole count or gear ratio in VESC Tool's motor configuration
  does not change the app's speed calculation.

## Mid-drive

- `drive_type` (hub or mid) exists from v1; v1 accepts only hub.
- Gearing changes the relationship between motor and wheel speed. Ignore
  `hub_effective_pole_pairs` and use the required wheel sensor alone for
  both cut-off and display. Unknown wheel speed means no assist.
- Everything else specific to mid-drive gets its own issue.

## Later, or never

| Feature | When |
| --- | --- |
| Regen and e-braking on direct-drive hubs | later |
| Shift detection (mid-drive; needs a sensor) | later |
| Field weakening for top speed in Mountain | later |
| Motor thermal model (v1 uses the NTC) | later |
| BMS over CAN | later; keep CAN IDs clear of it |
| PIN lock / immobilizer enforced in the ESC | later (after v1.0) |
| Thumb throttle (US class 2) | later |
| Boost button | later or never |
| Hill hold / anti-rollback | never |
| Dual motor | never |

## Follow-ups outside this repo

- **ADR 0008 amendment** (`CycleIQ/.github`): the ESC owns SoC; the display
  keeps trips and range.
- **Protocol** (`protocol-change` issues in `cycleiq-protocol`): OFF command;
  display heartbeat; info frame (versions, advertised modes, gear count);
  tuning log stream; pin capability table and role config; new
  assist-limited reasons (motor temperature unknown, wheel sensor lost). See
  [architecture](architecture.md#needs-other-repos).
- **Hardware** (ESC board): measure the ESC's standby current with the
  pack connected and the display off. If it's more than a few mA, a future
  revision needs a CAN-wake power latch.
