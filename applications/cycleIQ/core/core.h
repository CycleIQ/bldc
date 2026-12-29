/*
 * core: one control tick of the cycleIQ app.
 *
 * The control thread (hal/) fills a core_inputs_t snapshot, calls core_step()
 * once per tick (1 kHz) and applies the core_outputs_t it gets back. Nothing
 * here touches hardware, VESC or ChibiOS; all state lives in core_state_t.
 *
 * The assist command is worked out, checked and reported on every tick, but
 * applied (phase_current_a) only while power allows it, so the bench can see it
 * without a display. Stall and traction limiting don't exist yet
 * (CycleIQ/bldc#51).
 *
 * Output check: a command above motor_current_max_a is a fault, not clamped,
 * because the caps already hold it there, so it can only come from a bug.
 * Negative is a fault too: v1 has no regen. output_fault is per tick; faults
 * latches it.
 *
 * Drive gate: no current unless the bike's own parameters passed validation at
 * BOOT, VESC's timeout is armed as the backstop (1..CORE_TIMEOUT_MAX_MS, no
 * brake current), its overmodulation factor is one the battery loop can use and
 * VESC hasn't disabled app output (detection, VESC Tool). A check of VESC's
 * settings at start alone would miss later changes.
 */
#ifndef CYCLEIQ_CORE_CORE_H
#define CYCLEIQ_CORE_CORE_H

#include <stdbool.h>
#include <stdint.h>

#include "assist.h"
#include "batt_limit.h"
#include "brake.h"
#include "can_sensors.h"
#include "faults.h"
#include "inputs.h"
#include "limiters.h"
#include "params.h"
#include "pas.h"
#include "power.h"
#include "ride_state.h"
#include "speed.h"
#include "torque.h"
#include "wheel.h"

#define CORE_TICK_MS 1
#define CORE_TIMEOUT_MAX_MS 50
#define CORE_OVERMOD_FACTOR_MIN 1.0f
#define CORE_OVERMOD_FACTOR_MAX 1.5f

// Raw VESC values, not validated: consumers check what they use. Signed
// values are positive when driving forward.
typedef struct {
	const params_t *params;    // the active parameters
	params_id_t invalid_param; // from core_load_params(); anything but PARAMS_COUNT blocks drive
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
	float overmod_factor;      // VESC's foc_overmod_factor
	uint32_t timeout_ms;       // VESC's live timeout; 0 means off
	float timeout_brake_current_a;
	bool app_output_disabled;   // app_is_output_disabled()
	float stored_torque_zero_v; // boot snapshot, 0 until storage (#54)
	bool has_stored_last_mode;  // boot snapshot, false until storage (#54)
	mode_id_t stored_last_mode;
	ride_request_t ride_request; // display command this tick (zero-init = none, #60)
	bool display_heartbeat;      // a valid heartbeat arrived this tick (#62)
	bool display_off;            // an OFF arrived this tick (#62)
	uint16_t previous_boot_id;   // the last BOOT's before this start; 0 if unknown
	hall_input_t hall;
	sensor_inputs_t sensors;
} core_inputs_t;

// What set the assist command.
typedef enum {
	CORE_BOUND_NONE, // no assist asked for, faded out at the speed limit, or held to 0 by a limiter
	CORE_BOUND_PHASE,
	CORE_BOUND_BATTERY,
	// Cuts: the command is 0, and the ramp and the battery loop reset.
	CORE_BOUND_FAULT,      // latched
	CORE_BOUND_VESC_FAULT, // active, one that doesn't latch
	CORE_BOUND_DRIVE_GATE,
	CORE_BOUND_NOT_READY,     // waiting for startup mode pick
	CORE_BOUND_TORQUE_UNLOAD, // TORQUE: waiting for the pedal to unload once since BOOT
	CORE_BOUND_BRAKE,
	CORE_BOUND_MAX_CADENCE,
	CORE_BOUND_OUTPUT_FAULT,
	// Bad readings: the command is 0 while they last, and the ramp runs down underneath.
	CORE_BOUND_VESC_READING,
	CORE_BOUND_MODE_SENSOR,
	CORE_BOUND_SPEED,
	CORE_BOUND_COUNT,
} core_bound_t;

typedef struct {
	float f;                  // the mode's, before the speed fade; 0 on a cut or a bad reading
	assist_currents_t target; // ramped, capped and limited
	float limiter_scale;      // lowest thermal/voltage limiter scale, 0..1
	limit_reason_t reason;    // assist-limited reason (protocol v1 numbers)
	float command_a;          // phase current after the output check; always finite and >= 0
	core_bound_t bound;
} core_assist_t;

typedef struct {
	bool store_torque_zero;
	float torque_zero_v;
	float motor_temp_override_c;
	float battery_current_max_a; // for VESC's l_in_current_max
	ride_result_t ride_result;   // result of inputs->ride_request
	core_assist_t assist;
	power_state_t power_state;
	bool save_state;       // entered OFF this tick
	float phase_current_a; // motor phase current to apply: assist.command_a, or 0 while power allows no assist
	bool output_fault;     // this tick's command failed the output check and became 0
} core_outputs_t;

typedef struct {
	faults_t faults;
	ride_state_t ride;
	power_t power;
	bool assist_allowed;          // by power, on the last tick
	bool assisting;               // the last tick applied current
	uint8_t torque_unloaded_mask; // bit (1 << mode_ride_t): raw torque read <= that ride mode's deadband since BOOT
	bool torque_unlocked_last;    // active ride mode was unlocked on the last tick
	can_torque_sensor_t can;      // step 2 sensor signals
	pas_t pas;
	torque_t torque;
	wheel_t wheel;
	speed_t speed;
	signal_f32_t motor_temp_c;
	brake_t brake;
	bool can_over_max_cadence; // at the CAN sensor's last good cadence
	assist_currents_t ramped;
	limiters_t limiters;
	batt_limit_state_t batt_limit;
} core_state_t;

// Every BOOT: copies the bike's own parameters to active and returns
// PARAMS_COUNT. If one is invalid, returns it and loads the defaults, so that
// no module sees an invalid value. own must not be active: validating those
// defaults at the next BOOT would unblock drive.
params_id_t core_load_params(params_t *active, const params_t *own);

// Resets state to its start-up value. Call before the first core_step().
void core_init(core_state_t *state);

// One tick: reads inputs, updates state, overwrites every field of outputs.
void core_step(core_state_t *state, const core_inputs_t *inputs, core_outputs_t *outputs);

// True when the drive gate (above) lets the app command current.
bool core_drive_allowed(const core_inputs_t *inputs);

// Checks outputs->assist.command_a. A failure makes it 0, resets the ramp and
// the battery loop, and zeroes any invalid limiter scale so a NaN can't persist
// without discarding held deratings. Returns outputs->output_fault.
bool core_check_output(core_state_t *state, core_outputs_t *outputs, float max_current_a);

#endif
