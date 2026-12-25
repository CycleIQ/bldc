/*
 * power: the top-level state machine, driven by the display's heartbeat and OFF
 * (docs/architecture.md, "Top-level state machine"). It decides whether the
 * assist command may reach the motor.
 */
#ifndef CYCLEIQ_CORE_POWER_H
#define CYCLEIQ_CORE_POWER_H

#include <stdbool.h>
#include <stdint.h>

#include "params.h"

// Protocol v1: a heartbeat is stale this long after the last valid one.
#define POWER_HEARTBEAT_STALE_MS 300U

// Protocol v1 power state numbers, plus OFF, which is never sent.
typedef enum {
	POWER_BOOT = 0,
	POWER_SELFTEST = 1,
	POWER_READY = 2,
	POWER_HOLD = 3,
	POWER_DEGRADED = 4,
	POWER_FAULT = 5, // only from power_reported_state(); power_t is never in it
	POWER_OFF = 6,
	POWER_STATE_COUNT,
} power_state_t;

// All zero is the start-up value.
typedef struct {
	power_state_t state;
	uint16_t boot_id;         // 1..65535; 0 until the first step
	bool display_seen;        // a heartbeat since BOOT
	bool booted;              // the first step since BOOT has run
	uint32_t silent_since_ms; // the last heartbeat, or BOOT
} power_t;

typedef struct {
	uint32_t now_ms;
	bool heartbeat; // a valid one arrived this tick
	bool off;       // an OFF arrived this tick
	bool selftest_done;
	uint16_t previous_boot_id; // used when power has none of its own; 0 if unknown
} power_inputs_t;

// True in OFF when a heartbeat arrives without an OFF. The caller then resets its state (BOOT).
bool power_wakes(const power_t *power, bool heartbeat, bool off);

// One tick. Returns true on the tick that enters OFF.
bool power_step(power_t *power, const params_t *params, const power_inputs_t *in);

// True in DEGRADED when the limp-home gear limits assist instead of the display's silence stopping it.
bool power_limp_home(const power_t *power, const params_t *params);

bool power_allows_assist(const power_t *power, const params_t *params);

// What the display and hal/ are told.
power_state_t power_reported_state(const power_t *power, bool fault_latched);

#endif
