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

- **Normal** follows a regional profile: EU (the default) or US class 1, 2 or
  3. The profile locks the assist speed cap, the walk-mode speed cap, and a
  maximum battery current (firmware can't enforce "250 W rated", so this stands
  in for it):

  | `region` | Assist cap | Walk cap | Max battery current |
  | --- | --- | --- | --- |
  | `eu` | 25.0 km/h | 6.0 km/h | 10.0 A |
  | `us_class1` | 32.0 km/h | 6.0 km/h | 15.0 A |
  | `us_class2` | 32.0 km/h | 6.0 km/h | 15.0 A |
  | `us_class3` | 45.0 km/h | 6.0 km/h | 15.0 A |

  Locked values change only through an explicit unlock, and never while the
  bike is moving.
- **Mountain** has its own gear tables and its own speed limit, which can be
  "none". It is unlocked only by the display's boot combo, within 5 s of the
  display switching on, is enforced by the ESC, and never persists ([ADR 0009](https://github.com/CycleIQ/.github/blob/main/docs/adr/0009-mountain-mode-boot-combo-only.md)).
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
- The ESC offers a mode while its sensor is configured and working (torque also
  needs a zero) and advertises the list; the display offers only those. A bike
  with both sensors can switch between all three on the display. A sensor counts
  as failed after about 1 s of bad readings, so a glitch doesn't change the list.
- The mode at power-on is picked when the self-test ends: the last mode the
  rider picked, or the first one offered if that one isn't. A fallback isn't
  saved as the last mode. From then on only the rider changes the mode.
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
f       = mode_fn(inputs)                         // 0..1
target  = f × speed_fade × gear[g].{phase, battery}
ramped  = min(ramp(target, gear[g].ramp_up, gear[g].ramp_down), caps)
limited = ramped × min(thermal, low voltage, stall, traction)
out     = battery_loop(limited.phase, limited.battery)
```

- Both currents scale with `f`.
- Both are ramped, so gear and mode changes ramp too.
- **Caps:** the phase current never exceeds VESC's motor current limit, and the
  battery current never exceeds the pack's cap or, in Normal, the region's. A
  gear set higher than a cap gives the cap. VESC enforces the same battery cap
  as its own limit, so a brief overshoot of the battery loop stops there too.
- Limiters apply after the ramp and taper smoothly. The lowest active limiter
  is reported as the **assist-limited reason**.
- The battery loop holds the measured battery current at the limited value. It
  comes last, so it can't win back what a limiter took away.
- Brake, the maximum-cadence cut, faults and OFF cut straight to 0 without the
  ramp, and assist ramps up from 0 again.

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
    default to a 120 °C cutoff. Recheck this margin after tuning.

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
- An input with no good reading by the end of the self-test counts as failed,
  and the modes that depend on it aren't offered. The other modes still work. It
  is a fault if no mode is left, or if the input is a brake (for example, an
  analog one sitting at a rail).
- No thumb throttle in v1.

## Walk mode

- The display asks for walk by repeating a [walk frame](https://github.com/CycleIQ/cycleiq-protocol/blob/main/docs/spec.md#walk)
  while the button is held. The frame carries a counter that has to change, and
  the ESC drops walk 300 ms after the last one. It is allowed from any gear,
  including 0.
- The display shows walk only while the ESC reports it (`walk_active` in the
  state frame), not while the button is held.
- A speed PI loop with its own phase-current cap, not a fixed current.
- Walk speed is configurable and clamped to 6 km/h in Normal EU. It behaves the
  same in Mountain.

## Power: OFF and a lost display

The ESC and the display share only CAN; there is no key line, so the ESC never
loses power on its own.

- **OFF from the display** counts as a power cycle. The ESC accepts it in any
  state, also with a fault latched, and from any display, whatever its protocol
  version ([protocol: OFF](https://github.com/CycleIQ/cycleiq-protocol/blob/main/docs/spec.md#off)):
  - assist goes to 0, Mountain resets to Normal, the gear resets, and the last
    mode is saved;
  - the gate driver is disabled, telemetry stops, and the app only watches CAN
    at a slow rate. The MCU keeps running; its STOP mode comes later;
  - only a heartbeat wakes the ESC, not a repeated OFF or any other frame. It is
    a fresh boot: Normal, last mode, gear 1, a new boot ID, and the startup
    self-test.
- **Display silent:**
  - For 2–5 s assist works as normal with the gear and mode frozen (this covers
    a display reboot). The brake, stopping pedalling, limiters and faults act as
    always.
  - Then assist goes to zero. A configurable limp-home gear (default off) can
    keep assist on instead, never with more current than the selected gear.
  - If the display comes back before OFF, assist ramps up again in the same gear
    and mode.
  - After about 60 s of silence, the ESC enters OFF, also with a fault latched.

## Safety, faults and limiters

- **Startup self-test:** torque zero offset; a good reading from the last mode's
  sensor, waiting up to about 1 s; a Hall sanity check. Holding the brake or a
  pedal through it isn't a fault. The brake cuts assist anyway, and TORQUE gives
  none until the pedal has been unloaded once since power-on. That also covers a
  torque sensor stuck at a high value.
- **While riding:**
  - stuck torque (high torque with zero cadence for more than N s). Without a
    cadence sensor, high torque that stays almost still counts instead. The time
    counts only while assist is on, so waiting at the lights with the brake held
    and a foot on the pedal isn't a fault;
  - stall protection: current is limited after a few seconds near zero speed,
    so a hub stuck on a rock doesn't overheat;
  - the maximum-cadence cut (see PAS);
  - traction control: wheel acceleration above what a bike can physically do,
    from eRPM and cross-checked with the wheel sensor when it's fresh. Assist
    cuts to about 30% and ramps back over about 300 ms. Thresholds are
    configurable; it's on by default in both modes and can be disabled.
- **Bad sensor readings** cut assist at once, for a sensor the current mode
  needs or a configured brake. They latch a fault only after about 1 s without
  a good reading, so one bad frame costs a moment of assist, not the ride. A bad
  brake reading counts as braking, so assist ramps up from 0 afterwards.
- **Sensor and Hall faults** latch until OFF/ON and give zero assist. If the
  torque sensor fails in TORQUE or HYBRID, the ESC does **not** switch to PAS
  while running: that could mean more assist. After OFF/ON, TORQUE is no longer
  offered if the sensor is still bad, and the bike starts in PAS, gear 1.
- **Limiters** (thermal, low voltage, stall, traction) recover on their own,
  with hysteresis.
- **The app does the thermal and low-voltage tapers itself**, with its own
  parameters. VESC's tapers start only where the app's end, as a hard floor:
  they scale the motor's maximum current, not the gear's, so in a low gear they
  act late.
- **Hall failure** is a fault; there's no sensorless fallback.
- **VESC's own faults** cut assist and latch too, except overtemperature, which
  recovers on its own, and the notice after a watchdog reset.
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
  rating. In Normal the region's maximum battery current applies too.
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
  `hub_effective_pole_pairs` and `battery_cells` from the board's build-time
  motor defaults. Changing the pole count, gear ratio or battery cell count in
  VESC Tool's motor configuration does not change the app's speed calculation,
  cell voltage or low-voltage taper.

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
- **Protocol:** the frames this spec needs are in protocol v1
  ([CycleIQ/cycleiq-protocol#11](https://github.com/CycleIQ/cycleiq-protocol/issues/11)),
  except the pin capability table and role config, which come later. See
  [architecture](architecture.md#needs-other-repos).
- **Hardware** (ESC board): measure the ESC's standby current with the
  pack connected and the display off. If it's more than a few mA, a future
  revision needs a CAN-wake power latch.
