/*
 * core: one control tick of the cycleIQ app.
 *
 * The control thread (hal/) fills a core_inputs_t snapshot, calls core_step()
 * once per tick (1 kHz) and applies the core_outputs_t it gets back. Nothing
 * here touches hardware, VESC or ChibiOS; all state lives in core_state_t.
 *
 * Output check: a command above motor_current_max_a is a fault, not clamped,
 * because it can only come from a bug (e.g. a near-zero divisor). Negative is
 * a fault too: v1 has no regen. output_fault is per tick; latching belongs to
 * the faults module.
 *
 * Drive gate: no current unless VESC's timeout is armed as the backstop
 * (1..CORE_TIMEOUT_MAX_MS, no brake current) and VESC hasn't disabled app
 * output (detection, VESC Tool). A config check at start alone goes unseen.
 */
#ifndef CYCLEIQ_CORE_CORE_H
#define CYCLEIQ_CORE_CORE_H

#include <stdbool.h>
#include <stdint.h>

#include "brake.h"
#include "params.h"
#include "pas.h"
#include "pin_roles.h"
#include "sampler.h"
#include "speed.h"
#include "torque.h"
#include "wheel.h"

#define CORE_TIMEOUT_MAX_MS 50

// One board pin's sampler output since the last tick.
typedef struct {
	uint8_t role;              // params_pin_role_t; none when the pin isn't sampled
	sampler_pulse_out_t pulse; // pulse roles; 2-wire PAS on the pas_a pin
	sampler_analog_t analog;   // analog roles; NTC + pulse: the guarded temperature samples
	uint8_t level;             // brake_digital: debounced pin level, SAMPLER_LEVEL_UNKNOWN until held
} pin_sample_t;

typedef struct {
	uint32_t tick;                         // the sampler's clock when these were taken
	pin_roles_result_t roles;              // error != PIN_ROLES_OK: rejected, at boot or since, and no pin is sampled
	pin_sample_t pins[PIN_ROLES_MAX_PINS]; // by board pin index
} pin_samples_t;

// Raw VESC values, not validated: consumers check what they use. Signed
// values are positive when driving forward.
typedef struct {
	const params_t *params;    // the active parameters; NULL makes every sensor signal INVALID
	uint32_t now_ms;           // core millisecond clock, wraps (see signal.h)
	float erpm;                // motor electrical rpm, signed
	float duty;                // duty cycle now, -1..1
	float battery_current_a;   // bus current, one unfiltered FOC-cycle sample (despite VESC's getter name)
	float motor_current_a;     // filtered motor (phase) current, signed
	float battery_voltage_v;   // filtered input voltage
	float motor_cutoff_c;      // VESC l_temp_motor_end
	float fet_temp_c;          // filtered FET temperature
	float drawn_ah;            // amp-hours drawn since VESC start
	float charged_ah;          // amp-hours charged (regen) since VESC start
	float drawn_wh;            // watt-hours drawn since VESC start
	float charged_wh;          // watt-hours charged since VESC start
	uint8_t vesc_fault;        // VESC's mc_fault_code now; 0 means no fault
	float motor_current_max_a; // VESC's configured motor current limit (l_current_max)
	uint32_t timeout_ms;       // VESC's live timeout; 0 means off
	float timeout_brake_current_a;
	bool app_output_disabled;   // app_is_output_disabled()
	uint32_t sample_tick;       // the sampler's clock now (SAMPLER_TICK_US ticks, wraps), for edge ages
	float stored_torque_zero_v; // boot snapshot, 0 until storage (#54)
	float adc_ref_v;            // pin voltage at full ADC scale
	// error != PIN_ROLES_OK is an input fault: the roles were rejected and no pin is sampled.
	pin_roles_result_t pin_roles;
	pin_sample_t pins[PIN_ROLES_MAX_PINS]; // by board pin index
} core_inputs_t;

typedef struct {
	bool store_torque_zero;
	float torque_zero_v;
	float motor_temp_override_c;
	float phase_current_a; // motor phase current command; always finite and >= 0
	bool output_fault;     // this tick's command failed the output check and became 0
} core_outputs_t;

typedef struct {
	uint32_t output_fault_ticks; // ticks the output check tripped, saturating
	pas_t pas;                   // step 2 sensor signals
	torque_t torque;
	wheel_t wheel;
	speed_t speed;
	signal_f32_t motor_temp_c;
	brake_t brake;
} core_state_t;

// Resets state to its start-up value. Call before the first core_step().
void core_init(core_state_t *state);

// One tick: reads inputs, updates state, overwrites every field of outputs.
// With any NULL argument it does nothing.
void core_step(core_state_t *state, const core_inputs_t *inputs, core_outputs_t *outputs);

// True when the drive gate (above) lets the app command current.
bool core_drive_allowed(const core_inputs_t *inputs);

// Returns outputs->output_fault.
bool core_check_output(core_state_t *state, core_outputs_t *outputs, float max_current_a);

#endif
