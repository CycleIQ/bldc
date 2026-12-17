/*
 * core: one control tick of the cycleIQ app.
 *
 * The control thread (hal/) fills a core_inputs_t snapshot, calls core_step()
 * once per tick (1 kHz, so now_ms advances by about 1 per call) and applies
 * the core_outputs_t it gets back. core_step() calls the core/ modules in the
 * order docs/architecture.md gives ("Data flow in one tick") and has no logic
 * of its own beyond the final output check. Nothing here touches hardware,
 * VESC or ChibiOS; all state lives in core_state_t, owned by the caller.
 *
 * Today no assist module exists, so the command is always 0 A and only the
 * output check runs.
 *
 * Output check (core_check_output(), the last step of every tick): a NaN,
 * infinite or negative phase current command is replaced by 0 A and
 * output_fault is set for that tick. v1 has no regen (spec.md), so a negative
 * command is a contradictory output, not a brake request. A finite command
 * of 0 A or more (-0.0f counts as 0) passes unchanged. output_fault is not
 * latched here; latching and logging belong to the faults module.
 */
#ifndef CYCLEIQ_CORE_CORE_H
#define CYCLEIQ_CORE_CORE_H

#include <stdbool.h>
#include <stdint.h>

// One tick's snapshot of time and VESC state, filled by hal/hal_inputs.c just
// before core_step(). Signed values are positive when driving forward. VESC
// keeps every value finite; consumers still treat a NaN as invalid.
typedef struct {
	uint32_t now_ms;         // core millisecond clock, wraps (see signal.h)
	float erpm;              // motor electrical rpm, signed
	float duty;              // duty cycle now, -1..1
	float battery_current_a; // filtered input (battery) current, negative when charging
	float motor_current_a;   // filtered motor (phase) current, signed
	float battery_voltage_v; // filtered input voltage
	float fet_temp_c;        // filtered FET temperature
	float drawn_ah;          // amp-hours drawn since VESC start
	float charged_ah;        // amp-hours charged (regen) since VESC start
	float drawn_wh;          // watt-hours drawn since VESC start
	float charged_wh;        // watt-hours charged since VESC start
	uint8_t vesc_fault;      // VESC's mc_fault_code now; 0 means no fault
} core_inputs_t;

typedef struct {
	float phase_current_a; // motor phase current command; always finite and >= 0
	bool output_fault;     // this tick's command was NaN, infinite or negative and became 0
} core_outputs_t;

typedef struct {
	uint32_t output_fault_ticks; // ticks the output check tripped, saturating
} core_state_t;

// Resets state to its start-up value. Call before the first core_step().
void core_init(core_state_t *state);

// One tick: reads inputs, updates state, overwrites every field of outputs.
// With any NULL argument it does nothing.
void core_step(core_state_t *state, const core_inputs_t *inputs, core_outputs_t *outputs);

// The output check: a non-finite or negative outputs->phase_current_a becomes
// 0 and sets outputs->output_fault (and counts in state); a finite one of 0 or
// more is kept and output_fault is cleared. Returns outputs->output_fault.
bool core_check_output(core_state_t *state, core_outputs_t *outputs);

#endif
