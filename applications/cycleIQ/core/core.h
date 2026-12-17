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
 */
#ifndef CYCLEIQ_CORE_CORE_H
#define CYCLEIQ_CORE_CORE_H

#include <stdbool.h>
#include <stdint.h>

// Signed values are positive when driving forward.
typedef struct {
	uint32_t now_ms;           // core millisecond clock, wraps (see signal.h)
	float erpm;                // motor electrical rpm, signed
	float duty;                // duty cycle now, -1..1
	float battery_current_a;   // filtered input (battery) current, negative when charging
	float motor_current_a;     // filtered motor (phase) current, signed
	float battery_voltage_v;   // filtered input voltage
	float fet_temp_c;          // filtered FET temperature
	float drawn_ah;            // amp-hours drawn since VESC start
	float charged_ah;          // amp-hours charged (regen) since VESC start
	float drawn_wh;            // watt-hours drawn since VESC start
	float charged_wh;          // watt-hours charged since VESC start
	uint8_t vesc_fault;        // VESC's mc_fault_code now; 0 means no fault
	float motor_current_max_a; // VESC's configured motor current limit (l_current_max)
} core_inputs_t;

typedef struct {
	float phase_current_a; // motor phase current command; always finite and >= 0
	bool output_fault;     // this tick's command failed the output check and became 0
} core_outputs_t;

typedef struct {
	uint32_t output_fault_ticks; // ticks the output check tripped, saturating
} core_state_t;

// Resets state to its start-up value. Call before the first core_step().
void core_init(core_state_t *state);

// One tick: reads inputs, updates state, overwrites every field of outputs.
// With any NULL argument it does nothing.
void core_step(core_state_t *state, const core_inputs_t *inputs, core_outputs_t *outputs);

// Returns outputs->output_fault.
bool core_check_output(core_state_t *state, core_outputs_t *outputs, float max_current_a);

#endif
