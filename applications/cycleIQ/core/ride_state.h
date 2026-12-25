/*
 * ride_state: gear, mode, ride mode and offered modes, the Mountain window,
 * startup mode pick and regional legal caps (docs/spec.md, "Legal profiles:
 * Normal and Mountain", "Modes" and "Gears").
 */
#ifndef CYCLEIQ_CORE_RIDE_STATE_H
#define CYCLEIQ_CORE_RIDE_STATE_H

#include <stdbool.h>
#include <stdint.h>

#include "assist.h"
#include "modes.h"
#include "params.h"
#include "signal.h"

#define RIDE_MOUNTAIN_WINDOW_MS 5000U

// Protocol v1 command result numbers (cycleiq-protocol docs/spec.md, "Command result").
typedef enum {
	RIDE_RESULT_NONE = 0,
	RIDE_RESULT_APPLIED = 1,
	RIDE_RESULT_AT_LIMIT = 2,
	RIDE_RESULT_UNAVAILABLE = 3,
	RIDE_RESULT_OUTSIDE_WINDOW = 4,
	RIDE_RESULT_NOT_READY = 5,
	RIDE_RESULT_INVALID = 6,
} ride_result_t;

typedef enum {
	RIDE_REQ_NONE = 0,
	RIDE_REQ_GEAR_UP,
	RIDE_REQ_GEAR_DOWN,
	RIDE_REQ_SET_MODE,
	RIDE_REQ_SET_RIDE_MODE,
} ride_req_type_t;

// Opens once, when the display switches on (its first heartbeat since BOOT), and never reopens.
typedef enum {
	MOUNTAIN_WINDOW_WAITING = 0,
	MOUNTAIN_WINDOW_OPEN,
	MOUNTAIN_WINDOW_CLOSED,
} mountain_window_t;

typedef struct {
	ride_req_type_t type;
	uint8_t value; // mode_id_t for SET_MODE, mode_ride_t for SET_RIDE_MODE
} ride_request_t;

typedef struct {
	bool ready;          // gear and set-mode requests allowed
	bool allow_mountain; // set_ride_mode(Mountain) allowed by power state
	bool allow_normal;   // set_ride_mode(Normal) allowed by power state
} ride_permissions_t;

typedef struct {
	float assist_speed_kph;
	float walk_speed_kph;
	float battery_current_max_a;
} ride_profile_t;

typedef struct {
	uint8_t gear;          // 0..ASSIST_GEAR_COUNT; 1 at BOOT
	mode_id_t mode;        // active assist mode once mode_picked is true
	mode_ride_t ride_mode; // MODE_RIDE_NORMAL at BOOT
	uint8_t modes_offered; // bitmask: 1 << mode_id_t
	bool mode_picked;      // startup mode pick has run
	mountain_window_t mountain_window;
	bool has_last_mode; // from stored_last_mode; updated only on an accepted set_mode
	mode_id_t last_mode;
	// Internal.
	bool started;
	uint32_t boot_ms;
	uint32_t mountain_window_ms; // when it opened
	bool pas_seen_good;
	bool torque_seen_good;
	bool torque_seen_needs_zero;
	bool brake_seen_good;
	uint32_t pas_bad_ms;
	uint32_t torque_bad_ms;
	uint32_t brake_bad_ms;
} ride_state_t;

typedef struct {
	uint32_t now_ms;
	bool heartbeat; // a valid one from the display arrived this tick
	signal_f32_t pedalling;
	signal_f32_t torque_nm;
	bool torque_zero_valid;
	bool torque_zero_boot_done;
	bool torque_needs_zero;
	signal_f32_t braking;
	bool has_stored_last_mode;
	mode_id_t stored_last_mode;
} ride_state_inputs_t;

void ride_state_init(ride_state_t *rs);

// Regional legal profile for params->region.
ride_profile_t ride_state_profile(uint8_t region);

// Active assist speed limit (0 means no speed fade in Mountain).
float ride_state_speed_limit_kph(const ride_state_t *rs, const params_t *params);

// Active battery current cap: min(pack, region) in Normal, pack in Mountain.
float ride_state_battery_current_max_a(const ride_state_t *rs, const params_t *params);

// One tick: updates the Mountain window, offered modes and startup mode pick.
// Returns true on the single tick that mode pick detects a startup input fault (FAULT_INPUT).
bool ride_state_step(ride_state_t *rs, const params_t *params, const ride_state_inputs_t *in, uint32_t tick_ms);

// Handles a gear, mode or ride-mode request under the current permissions.
ride_result_t ride_state_request(ride_state_t *rs, const ride_request_t *req, const ride_permissions_t *perms);

#endif
