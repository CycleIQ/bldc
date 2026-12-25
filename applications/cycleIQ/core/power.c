#include "power.h"

static uint16_t next_boot_id(uint16_t previous) {
	return previous == UINT16_MAX ? 1 : (uint16_t)(previous + 1);
}

static power_state_t state_for_display(bool seen, uint32_t silent_for_ms, uint16_t hold_time_ms) {
	if (!seen || silent_for_ms >= POWER_HEARTBEAT_STALE_MS + hold_time_ms) {
		return POWER_DEGRADED;
	}
	return silent_for_ms >= POWER_HEARTBEAT_STALE_MS ? POWER_HOLD : POWER_READY;
}

bool power_wakes(const power_t *power, bool heartbeat, bool off) {
	return power->state == POWER_OFF && heartbeat && !off;
}

bool power_step(power_t *power, const params_t *params, const power_inputs_t *in) {
	if (power->state == POWER_OFF) {
		return false;
	}
	bool first_step = !power->booted;
	if (first_step) {
		power->booted = true;
		power->boot_id = next_boot_id(power->boot_id != 0 ? power->boot_id : in->previous_boot_id);
		power->silent_since_ms = in->now_ms;
	}
	if (in->heartbeat) {
		power->display_seen = true;
		power->silent_since_ms = in->now_ms;
	}

	uint32_t silent_for_ms = in->now_ms - power->silent_since_ms;
	if (in->off || silent_for_ms >= params->power_off_time_s * 1000U) {
		power->state = POWER_OFF;
		return true;
	}
	if (first_step) {
		return false; // BOOT lasts one tick
	}
	if (power->state == POWER_BOOT) {
		power->state = POWER_SELFTEST;
	}
	if (power->state == POWER_DEGRADED && !in->heartbeat) {
		return false; // a longer hold time set meanwhile must not bring assist back
	}
	if (power->state != POWER_SELFTEST || in->selftest_done) {
		power->state = state_for_display(power->display_seen, silent_for_ms, params->power_hold_time_ms);
	}
	return false;
}

bool power_limp_home(const power_t *power, const params_t *params) {
	return power->state == POWER_DEGRADED && power->display_seen && params->limp_home_gear > 0;
}

bool power_allows_assist(const power_t *power, const params_t *params) {
	return power->state == POWER_READY || power->state == POWER_HOLD || power_limp_home(power, params);
}

power_state_t power_reported_state(const power_t *power, bool fault_latched) {
	return fault_latched && power->state != POWER_OFF ? POWER_FAULT : power->state;
}
