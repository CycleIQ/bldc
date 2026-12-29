#include "faults.h"

#include <math.h>

// Takes out sensor noise but keeps a pedal stroke. The torque that drives assist may be smoothed for
// over a second, which would hide the strokes and outlast a rider who stops.
#define PEDAL_FILTER_MS 50.0f

void faults_latch(faults_t *faults, fault_id_t fault, const fault_snapshot_t *snapshot) {
	uint16_t bit = (uint16_t)(1U << fault);
	if (faults->bits & bit) {
		return;
	}
	faults->bits |= bit;
	faults->log[faults->log_count++] = (fault_entry_t){ .fault = fault, .at = *snapshot };
}

static bool vesc_fault_latches(uint8_t vesc_fault) {
	switch (vesc_fault) {
	case 0:
	// Overtemperature clears itself, and a motor whose temperature can't be read raises it when cool.
	case FAULTS_VESC_OVER_TEMP_FET:
	case FAULTS_VESC_OVER_TEMP_MOTOR:
	// Also raised after a firmware update or a reset command.
	case FAULTS_VESC_WATCHDOG_RESET: return false;
	default: return true;
	}
}

static uint32_t add_sat(uint32_t a, uint32_t b) {
	return a <= UINT32_MAX - b ? a + b : UINT32_MAX;
}

// How long a configured sensor has gone without a good reading.
static uint32_t bad_ms(uint32_t so_far_ms, const signal_f32_t *s, uint32_t now_ms, uint32_t tick_ms) {
	if (s->status == SIGNAL_ABSENT || signal_ok(s, now_ms, SIGNAL_MAX_AGE_MS)) {
		return 0;
	}
	return add_sat(so_far_ms, tick_ms);
}

static bool foc_hall_ok(const hall_input_t *hall) {
	int16_t seen[6];
	int valid = 0;
	for (int i = 0; i < 8; i++) {
		int16_t v = hall->table[i];
		if (v < 0 || v > 255) {
			return false;
		}
		if (v > FAULTS_HALL_FOC_MAX_ANGLE) {
			continue;
		}
		if (valid == 6) {
			return false;
		}
		for (int j = 0; j < valid; j++) {
			if (seen[j] == v) {
				return false;
			}
		}
		seen[valid++] = v;
	}
	return valid == 6 && hall->table[hall->state] <= FAULTS_HALL_FOC_MAX_ANGLE;
}

static bool bldc_hall_ok(const hall_input_t *hall) {
	uint8_t seen = 0;
	int invalid = 0;
	for (int i = 0; i < 8; i++) {
		int16_t v = hall->table[i];
		if (v == -1) {
			invalid++;
			continue;
		}
		if (v < 1 || v > 6) {
			return false;
		}
		uint8_t bit = (uint8_t)(1U << (v - 1));
		if ((seen & bit) != 0) {
			return false;
		}
		seen |= bit;
	}
	return invalid == 2 && seen == 0x3FU && hall->table[hall->state] >= 1;
}

static bool hall_ok(const hall_input_t *hall) {
	if (hall->mode == HALL_MODE_NONE) {
		return true;
	}
	if (!hall->port_ok || hall->state >= 8) {
		return false;
	}
	if (hall->mode == HALL_MODE_FOC) {
		return foc_hall_ok(hall);
	}
	if (hall->mode == HALL_MODE_BLDC) {
		return bldc_hall_ok(hall);
	}
	return false;
}

bool faults_hall_passed(const faults_t *faults, const hall_input_t *hall) {
	if (hall->mode == HALL_MODE_NONE) {
		return true;
	}
	if ((faults->bits & (uint16_t)(1U << FAULT_HALL)) != 0) {
		return true;
	}
	return faults->hall_seen_good && faults->hall_bad_ms == 0 && hall_ok(hall);
}

static bool hall_failed(faults_t *faults, const hall_input_t *hall, uint32_t tick_ms) {
	if (hall->mode == HALL_MODE_NONE) {
		faults->hall_bad_ms = 0;
		return false;
	}
	if (hall_ok(hall)) {
		faults->hall_seen_good = true;
		faults->hall_bad_ms = 0;
		return false;
	}
	faults->hall_bad_ms = add_sat(faults->hall_bad_ms, tick_ms);
	return faults->hall_bad_ms >= FAULTS_HALL_DEBOUNCE_MS;
}

static bool sensor_failed(faults_t *faults, const params_t *p, const faults_inputs_t *in, uint32_t tick_ms) {
	faults->pas_bad_ms = bad_ms(faults->pas_bad_ms, &in->pedalling, in->now_ms, tick_ms);
	faults->brake_bad_ms = bad_ms(faults->brake_bad_ms, &in->braking, in->now_ms, tick_ms);
	faults->torque_bad_ms =
			in->torque_needs_zero ? 0 : bad_ms(faults->torque_bad_ms, &in->torque_nm, in->now_ms, tick_ms);

	uint32_t mode_bad_ms = in->mode == MODE_ID_TORQUE ? faults->torque_bad_ms : faults->pas_bad_ms;
	return mode_bad_ms >= p->sensor_fault_time_ms || faults->brake_bad_ms >= p->sensor_fault_time_ms;
}

// Without a cadence sensor, torque that moves shows a rider: a pedal stroke swings by tens of Nm.
static bool rider_pedalling(const faults_t *faults, const params_t *p, const faults_inputs_t *in) {
	if (in->cadence_rpm.status == SIGNAL_ABSENT) {
		return faults->stuck_max_nm - faults->stuck_min_nm > p->stuck_torque_spread_nm;
	}
	return signal_ok(&in->cadence_rpm, in->now_ms, SIGNAL_MAX_AGE_MS) && in->cadence_rpm.value > 0.0f;
}

static bool torque_stuck(faults_t *faults, const params_t *p, const faults_inputs_t *in, uint32_t tick_ms) {
	// A bad reading is no evidence either way: it neither counts nor restarts the time.
	if (in->mode != MODE_ID_TORQUE || !signal_ok(&in->torque_nm, in->now_ms, SIGNAL_MAX_AGE_MS)) {
		return false;
	}
	faults->pedal_nm += (float)tick_ms / (PEDAL_FILTER_MS + (float)tick_ms) * (in->raw_torque_nm - faults->pedal_nm);
	faults->stuck_min_nm = fminf(faults->stuck_min_nm, faults->pedal_nm);
	faults->stuck_max_nm = fmaxf(faults->stuck_max_nm, faults->pedal_nm);
	if (faults->pedal_nm < p->stuck_torque_nm || rider_pedalling(faults, p, in)) {
		faults->stuck_torque_ms = 0;
		faults->stuck_min_nm = faults->stuck_max_nm = faults->pedal_nm;
	} else if (in->assisting) {
		// Only pauses without assist, so that tapping the brake can't hide a stuck sensor.
		faults->stuck_torque_ms += tick_ms;
	}
	return faults->stuck_torque_ms >= p->stuck_torque_time_ms;
}

void faults_step(faults_t *faults, const params_t *params, const faults_inputs_t *in, uint32_t tick_ms) {
	// Suppress FAULT_SENSOR before mode pick and while FAULT_INPUT is latched.
	bool input_fault = (faults->bits & (uint16_t)(1U << FAULT_INPUT)) != 0;
	if (in->check_sensors && !input_fault && sensor_failed(faults, params, in, tick_ms)) {
		faults_latch(faults, FAULT_SENSOR, &in->snapshot);
	}
	if (torque_stuck(faults, params, in, tick_ms)) {
		faults_latch(faults, FAULT_STUCK_TORQUE, &in->snapshot);
	}
	if (hall_failed(faults, &in->hall, tick_ms)) {
		faults_latch(faults, FAULT_HALL, &in->snapshot);
	}
	if (vesc_fault_latches(in->snapshot.vesc_fault)) {
		faults_latch(faults, FAULT_VESC, &in->snapshot);
	}
}
