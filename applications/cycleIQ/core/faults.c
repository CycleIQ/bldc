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

// How long a configured sensor has gone without a good reading.
static uint32_t bad_ms(uint32_t so_far_ms, const signal_f32_t *s, uint32_t now_ms, uint32_t tick_ms) {
	if (s->status == SIGNAL_ABSENT || signal_ok(s, now_ms, SIGNAL_MAX_AGE_MS)) {
		return 0;
	}
	return so_far_ms + tick_ms;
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
	if (vesc_fault_latches(in->snapshot.vesc_fault)) {
		faults_latch(faults, FAULT_VESC, &in->snapshot);
	}
}
