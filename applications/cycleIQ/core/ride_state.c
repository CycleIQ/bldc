#include "ride_state.h"

#include <string.h>

static const ride_profile_t regional_profiles[] = {
	[PARAMS_REGION_EU] = { .assist_speed_kph = 25.0f, .walk_speed_kph = 6.0f, .battery_current_max_a = 10.0f },
	[PARAMS_REGION_US_CLASS1] = { .assist_speed_kph = 32.0f, .walk_speed_kph = 6.0f, .battery_current_max_a = 15.0f },
	[PARAMS_REGION_US_CLASS2] = { .assist_speed_kph = 32.0f, .walk_speed_kph = 6.0f, .battery_current_max_a = 15.0f },
	[PARAMS_REGION_US_CLASS3] = { .assist_speed_kph = 45.0f, .walk_speed_kph = 6.0f, .battery_current_max_a = 15.0f },
};

void ride_state_init(ride_state_t *rs) {
	memset(rs, 0, sizeof(*rs));
	rs->gear = 1;
	rs->ride_mode = MODE_RIDE_NORMAL;
}

ride_profile_t ride_state_profile(uint8_t region) {
	return regional_profiles[region];
}

float ride_state_speed_limit_kph(const ride_state_t *rs, const params_t *params) {
	if (rs->ride_mode == MODE_RIDE_NORMAL) {
		return ride_state_profile(params->region).assist_speed_kph;
	}
	return params->mountain_speed_limit_kph;
}

float ride_state_battery_current_max_a(const ride_state_t *rs, const params_t *params) {
	if (rs->ride_mode == MODE_RIDE_NORMAL) {
		float region_max_a = ride_state_profile(params->region).battery_current_max_a;
		return params->battery_current_max_a > region_max_a ? region_max_a : params->battery_current_max_a;
	}
	return params->battery_current_max_a;
}

static uint32_t add_sat(uint32_t a, uint32_t b) {
	return a <= UINT32_MAX - b ? a + b : UINT32_MAX;
}

static bool update_sensor(bool *seen_good, uint32_t *bad_ms, const signal_f32_t *s, uint32_t now_ms, uint32_t tick_ms,
		bool needs_zero, uint16_t fault_time_ms) {
	if (s->status == SIGNAL_ABSENT) {
		*seen_good = false;
		*bad_ms = 0;
		return false;
	}
	if (signal_ok(s, now_ms, SIGNAL_MAX_AGE_MS)) {
		*seen_good = true;
		*bad_ms = 0;
	} else if (needs_zero) {
		*bad_ms = 0;
	} else {
		*bad_ms = add_sat(*bad_ms, tick_ms);
	}
	return *seen_good && *bad_ms < fault_time_ms;
}

static bool mode_offered(uint8_t modes_offered, mode_id_t mode) {
	return (modes_offered & (uint8_t)(1U << mode)) != 0;
}

bool ride_state_step(ride_state_t *rs, const params_t *params, const ride_state_inputs_t *in, uint32_t tick_ms) {
	if (!rs->started) {
		rs->started = true;
		rs->boot_ms = in->now_ms;
		if (in->has_stored_last_mode && in->stored_last_mode < MODE_COUNT) {
			rs->has_last_mode = true;
			rs->last_mode = in->stored_last_mode;
		}
	}

	uint32_t uptime_ms = in->now_ms - rs->boot_ms;
	if (rs->mountain_window == MOUNTAIN_WINDOW_WAITING && in->heartbeat) {
		rs->mountain_window = MOUNTAIN_WINDOW_OPEN;
		rs->mountain_window_ms = in->now_ms;
	}
	// Latched closed at 5 s so a 49.7-day uint32_t wrap can never reopen it.
	if (rs->mountain_window == MOUNTAIN_WINDOW_OPEN && in->now_ms - rs->mountain_window_ms >= RIDE_MOUNTAIN_WINDOW_MS) {
		rs->mountain_window = MOUNTAIN_WINDOW_CLOSED;
	}

	bool pas_configured = in->pedalling.status != SIGNAL_ABSENT;
	bool torque_configured = in->torque_nm.status != SIGNAL_ABSENT;
	bool pas_offered = update_sensor(&rs->pas_seen_good, &rs->pas_bad_ms, &in->pedalling, in->now_ms, tick_ms, false,
			params->sensor_fault_time_ms);
	bool torque_offered = update_sensor(&rs->torque_seen_good, &rs->torque_bad_ms, &in->torque_nm, in->now_ms, tick_ms,
								  in->torque_needs_zero, params->sensor_fault_time_ms) &&
			in->torque_zero_valid;
	if (!torque_configured) {
		rs->torque_seen_needs_zero = false;
	} else if (in->torque_needs_zero) {
		rs->torque_seen_needs_zero = true;
	}
	rs->modes_offered =
			(uint8_t)((pas_offered ? (1U << MODE_ID_PAS) : 0U) | (torque_offered ? (1U << MODE_ID_TORQUE) : 0U));

	if (rs->mode_picked) {
		return false;
	}

	bool torque_zero_ready = !torque_configured || in->torque_zero_boot_done;
	bool brake_ok = in->braking.status == SIGNAL_ABSENT ||
			update_sensor(&rs->brake_seen_good, &rs->brake_bad_ms, &in->braking, in->now_ms, tick_ms, false,
					params->sensor_fault_time_ms);
	bool preferred_ready = true;
	if (rs->has_last_mode &&
			((rs->last_mode == MODE_ID_PAS && pas_configured) ||
					(rs->last_mode == MODE_ID_TORQUE && torque_configured))) {
		preferred_ready =
				rs->last_mode == MODE_ID_PAS ? rs->pas_seen_good : (rs->torque_seen_good && in->torque_zero_valid);
	} else if (pas_configured) {
		preferred_ready = rs->pas_seen_good;
	} else if (torque_configured) {
		preferred_ready = rs->torque_seen_good && in->torque_zero_valid;
	}

	if (uptime_ms < params->sensor_fault_time_ms && !(torque_zero_ready && preferred_ready && brake_ok)) {
		return false;
	}

	bool torque_awaiting_zero = torque_configured && !in->torque_zero_valid && rs->torque_seen_needs_zero &&
			rs->torque_bad_ms < params->sensor_fault_time_ms;

	rs->mode_picked = true;
	if (rs->has_last_mode && mode_offered(rs->modes_offered, rs->last_mode)) {
		rs->mode = rs->last_mode;
	} else if (mode_offered(rs->modes_offered, MODE_ID_PAS)) {
		rs->mode = MODE_ID_PAS;
	} else if (mode_offered(rs->modes_offered, MODE_ID_TORQUE) || torque_awaiting_zero) {
		rs->mode = MODE_ID_TORQUE;
	}

	bool no_mode_fault = rs->modes_offered == 0 && !torque_awaiting_zero;
	return !brake_ok || no_mode_fault;
}

ride_result_t ride_state_request(ride_state_t *rs, const ride_request_t *req, const ride_permissions_t *perms) {
	switch (req->type) {
	case RIDE_REQ_NONE: return RIDE_RESULT_NONE;
	case RIDE_REQ_GEAR_UP:
		rs->mountain_window = MOUNTAIN_WINDOW_CLOSED;
		if (!perms->ready) {
			return RIDE_RESULT_NOT_READY;
		}
		if (rs->gear >= ASSIST_GEAR_COUNT) {
			return RIDE_RESULT_AT_LIMIT;
		}
		rs->gear++;
		return RIDE_RESULT_APPLIED;
	case RIDE_REQ_GEAR_DOWN:
		rs->mountain_window = MOUNTAIN_WINDOW_CLOSED;
		if (!perms->ready) {
			return RIDE_RESULT_NOT_READY;
		}
		if (rs->gear == 0) {
			return RIDE_RESULT_AT_LIMIT;
		}
		rs->gear--;
		return RIDE_RESULT_APPLIED;
	case RIDE_REQ_SET_MODE:
		rs->mountain_window = MOUNTAIN_WINDOW_CLOSED;
		if (req->value >= MODE_COUNT) {
			return RIDE_RESULT_INVALID;
		}
		if (!perms->ready) {
			return RIDE_RESULT_NOT_READY;
		}
		if (!mode_offered(rs->modes_offered, (mode_id_t)req->value)) {
			return RIDE_RESULT_UNAVAILABLE;
		}
		rs->mode = (mode_id_t)req->value;
		rs->has_last_mode = true;
		rs->last_mode = rs->mode;
		return RIDE_RESULT_APPLIED;
	case RIDE_REQ_SET_RIDE_MODE:
		if (req->value == MODE_RIDE_NORMAL) {
			rs->mountain_window = MOUNTAIN_WINDOW_CLOSED;
			if (!perms->allow_normal) {
				return RIDE_RESULT_NOT_READY;
			}
			rs->ride_mode = MODE_RIDE_NORMAL;
			return RIDE_RESULT_APPLIED;
		}
		if (req->value == MODE_RIDE_MOUNTAIN) {
			if (!perms->allow_mountain) {
				return RIDE_RESULT_NOT_READY;
			}
			if (rs->mountain_window != MOUNTAIN_WINDOW_OPEN) {
				return RIDE_RESULT_OUTSIDE_WINDOW;
			}
			rs->ride_mode = MODE_RIDE_MOUNTAIN;
			return RIDE_RESULT_APPLIED;
		}
		return RIDE_RESULT_INVALID;
	default: return RIDE_RESULT_INVALID;
	}
}
