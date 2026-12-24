/*
 * faults: latched faults and their log entries (docs/architecture.md,
 * "Limiters and faults"). Any latched fault forces the command to 0, and only
 * BOOT, which zeroes faults_t, clears it. core.c latches FAULT_OUTPUT and
 * FAULT_INPUT; faults_step() finds the others.
 */
#ifndef CYCLEIQ_CORE_FAULTS_H
#define CYCLEIQ_CORE_FAULTS_H

#include <stdbool.h>
#include <stdint.h>

#include "modes.h"
#include "params.h"
#include "signal.h"

// Bit numbers of the protocol's `faults` field.
typedef enum {
	FAULT_OUTPUT = 0,
	FAULT_INPUT = 1, // latched by core.c when startup mode pick fails
	FAULT_SENSOR = 2,
	FAULT_STUCK_TORQUE = 3,
	FAULT_HALL = 4, // VESC reports none; latched by the Hall check (CycleIQ/bldc#49)
	FAULT_VESC = 5,
	FAULT_COUNT,
} fault_id_t;

// The mc_fault_code values that only cut assist while active. hal_inputs.c checks them against VESC's.
#define FAULTS_VESC_OVER_TEMP_FET 5
#define FAULTS_VESC_OVER_TEMP_MOTOR 6
#define FAULTS_VESC_WATCHDOG_RESET 10

typedef struct {
	uint32_t uptime_s;
	float speed_kph;    // NaN when unknown
	float current_a;    // measured motor current
	uint8_t vesc_fault; // VESC's mc_fault_code; 0 means no fault
} fault_snapshot_t;

typedef struct {
	fault_id_t fault;
	fault_snapshot_t at;
} fault_entry_t;

typedef struct {
	uint16_t bits; // 1 << fault_id_t
	uint8_t log_count;
	fault_entry_t log[FAULT_COUNT]; // in latch order, one per bit
	// Internal.
	uint32_t pas_bad_ms;
	uint32_t torque_bad_ms;
	uint32_t brake_bad_ms;
	uint32_t stuck_torque_ms;
	float pedal_nm;     // torque behind the check's own filter
	float stuck_min_nm; // its range while stuck_torque_ms runs
	float stuck_max_nm;
} faults_t;

typedef struct {
	fault_snapshot_t snapshot;
	uint32_t now_ms;
	mode_id_t mode;
	bool check_sensors; // false before startup mode pick completes
	bool assisting;     // the last tick's command was above 0
	signal_f32_t pedalling;
	signal_f32_t torque_nm;
	float raw_torque_nm;      // unsmoothed; good when torque_nm is
	bool torque_needs_zero;   // torque_nm is INVALID only for lack of a zero
	signal_f32_t cadence_rpm; // the torque sensor's or the PAS's
	signal_f32_t braking;
} faults_inputs_t;

// Sets the bit and adds a log entry, unless it is already latched.
void faults_latch(faults_t *faults, fault_id_t fault, const fault_snapshot_t *snapshot);

// One tick. Run it before the command is worked out, so that a latch cuts in the same tick.
void faults_step(faults_t *faults, const params_t *params, const faults_inputs_t *in, uint32_t tick_ms);

#endif
