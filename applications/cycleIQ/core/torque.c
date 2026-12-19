#include "torque.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "input_plan.h"

#define RPM_TO_RAD_PER_S (2.0f * 3.14159265f / 60.0f)

// From the datasheets: T15/T17 14.7 mV/Nm; T9 0.025 V/kgf on a 175 mm crank.
static const float preset_nm_per_v[] = {
	[PARAMS_TORQUE_PRESET_T9] = 1.0f / (0.025f / (9.80665f * 0.175f)),
	[PARAMS_TORQUE_PRESET_T15_T17] = 1.0f / 0.0147f,
};

void torque_init(torque_t *t) {
	if (t == NULL) {
		return;
	}
	memset(t, 0, sizeof(*t));
}

signal_status_t torque_source(const params_t *p, pin_roles_error_t roles, uint8_t *pin) {
	if (p == NULL || pin == NULL) {
		return SIGNAL_INVALID;
	}
	signal_status_t status = SIGNAL_ABSENT;
	for (size_t i = 0; i < PIN_ROLES_MAX_PINS; i++) {
		if (p->pin_role[i] == PARAMS_PIN_ROLE_TORQUE_ANALOG) {
			if (status == SIGNAL_OK) {
				return SIGNAL_INVALID;
			}
			*pin = (uint8_t)i;
			status = SIGNAL_OK;
		}
	}
	return status == SIGNAL_OK && roles != PIN_ROLES_OK ? SIGNAL_INVALID : status;
}

float torque_slope_nm_per_v(const params_t *p) {
	if (p == NULL || p->torque_preset > PARAMS_TORQUE_PRESET_T15_T17) {
		return 0.0f;
	}
	float slope = p->torque_preset == PARAMS_TORQUE_PRESET_CUSTOM ? p->torque_slope_nm_per_v
																  : preset_nm_per_v[p->torque_preset];
	return isfinite(slope) && slope > 0.0f ? slope : 0.0f;
}

static bool in_bounds(float v, params_id_t id) {
	return v >= params_meta[id].min_f32 && v <= params_meta[id].max_f32;
}

static bool zero_params_ok(const params_t *p) {
	const params_meta_t *window = &params_meta[PARAMS_ID_TORQUE_ZERO_WINDOW_MS];
	return p->torque_zero_window_ms >= window->min_int && p->torque_zero_window_ms <= window->max_int &&
			in_bounds(p->torque_zero_v, PARAMS_ID_TORQUE_ZERO_V) &&
			in_bounds(p->torque_zero_spread_v, PARAMS_ID_TORQUE_ZERO_SPREAD_V) &&
			in_bounds(p->torque_zero_tolerance_v, PARAMS_ID_TORQUE_ZERO_TOLERANCE_V) &&
			in_bounds(p->torque_zero_low_v, PARAMS_ID_TORQUE_ZERO_LOW_V);
}

static bool zero_allowed(torque_zero_t *z, const params_t *p, const torque_input_t *in, uint32_t now_ms) {
	const signal_f32_t *rpm = in->cadence_rpm;
	bool stopped = signal_ok(rpm, now_ms, TORQUE_CADENCE_MAX_AGE_MS) && rpm->value == 0.0f;
	bool no_pas = rpm == NULL || rpm->status == SIGNAL_ABSENT;
	// Reverse rotation and a single forward pulse can both report zero rpm.
	if (in->recent_pas_edge || (!stopped && !no_pas)) {
		z->boot_done = true;
		z->collecting = false;
		return false;
	}
	if (!z->boot_started && in->samples.n > 0) {
		z->boot_started = true;
		z->boot_ms = now_ms;
	}
	if (!z->boot_done && z->boot_started && now_ms - z->boot_ms >= 3U * p->torque_zero_window_ms) {
		z->boot_done = true;
		z->collecting = false;
	}
	return !z->boot_done || stopped;
}

static void measure_zero(torque_zero_t *z, const params_t *p, const torque_input_t *in, float v, uint32_t now_ms) {
	// Keep the original anchor even after refinement so successive small loads cannot walk the zero up.
	float anchor = in->stored_zero_v != 0.0f ? in->stored_zero_v : p->torque_zero_v;
	float current = z->zero_valid ? z->zero_v : anchor;
	if (fabsf(v - anchor) > p->torque_zero_tolerance_v || (z->boot_done && fabsf(v - current) > p->torque_zero_low_v)) {
		z->collecting = false;
		return;
	}
	if (z->collecting && (v - z->min_v > p->torque_zero_spread_v || z->max_v - v > p->torque_zero_spread_v)) {
		z->collecting = false;
		return;
	}
	if (in->samples.n == 0) {
		return;
	}
	if (!z->collecting) {
		z->collecting = true;
		z->start_ms = now_ms;
		z->min_v = z->max_v = v;
		z->sum_v = 0.0f;
		z->count = 0;
	}
	if (v < z->min_v) {
		z->min_v = v;
	}
	if (v > z->max_v) {
		z->max_v = v;
	}
	z->sum_v += v;
	z->count++;
	if (now_ms - z->start_ms < p->torque_zero_window_ms) {
		return;
	}
	float mean = z->sum_v / (float)z->count;
	z->collecting = false;
	z->boot_done = true;
	z->measured = true;
	// Ignore sub-count noise to avoid repeated writes at rest.
	if (!z->zero_valid || fabsf(mean - z->zero_v) >= in->adc_ref_v / (float)INPUT_PLAN_ADC_MAX) {
		z->zero_v = mean;
		z->zero_valid = true;
		z->store = true;
	}
}

void torque_set_missing(torque_t *t, bool invalid, uint32_t now_ms) {
	if (t == NULL) {
		return;
	}
	t->zero.store = false;
	t->zero.collecting = false;
	if (invalid) {
		signal_set_invalid(&t->torque_nm, now_ms);
		signal_set_invalid(&t->rider_power_w, now_ms);
	} else {
		signal_set_absent(&t->torque_nm);
		signal_set_absent(&t->rider_power_w);
	}
	t->voltage_v = 0.0f;
	t->raw_nm = 0.0f;
	t->method = TORQUE_METHOD_NONE;
	t->running = false;
}

// A full window of nm, so the average starts where the output is and moves only
// toward new samples, never back to torque the low-pass already let go of.
static void seed(torque_t *t, float nm, uint32_t now_ms) {
	for (size_t i = 0; i < TORQUE_BUCKETS; i++) {
		t->bucket_sum_nm[i] = nm * TORQUE_BUCKET_MS;
		t->bucket_n[i] = TORQUE_BUCKET_MS;
	}
	t->head = 0;
	t->bucket_sum_nm[0] = 0.0f;
	t->bucket_n[0] = 0;
	t->history = TORQUE_BUCKETS - 1;
	t->bucket_start_ms = now_ms;
}

static void push(torque_t *t, float raw_nm, uint32_t now_ms) {
	uint32_t steps = (now_ms - t->bucket_start_ms) / TORQUE_BUCKET_MS;
	if (steps >= TORQUE_BUCKETS) {
		seed(t, t->smooth_nm, now_ms);
	} else {
		t->bucket_start_ms += steps * TORQUE_BUCKET_MS;
		for (uint32_t i = 0; i < steps; i++) {
			t->head = (uint8_t)((t->head + 1) % TORQUE_BUCKETS);
			t->bucket_sum_nm[t->head] = 0.0f;
			t->bucket_n[t->head] = 0;
			if (t->history < TORQUE_BUCKETS - 1) {
				t->history++;
			}
		}
	}
	t->bucket_sum_nm[t->head] += raw_nm;
	t->bucket_n[t->head]++;
}

// Mean of the last window_ms of samples; the oldest bucket counts in part.
static float window_mean(const torque_t *t, float window_ms, uint32_t now_ms) {
	float sum = t->bucket_sum_nm[t->head];
	float n = t->bucket_n[t->head];
	float remaining_ms = window_ms - (float)(now_ms - t->bucket_start_ms + 1);
	for (uint8_t i = 1; i <= t->history && remaining_ms > 0.0f; i++) {
		uint8_t k = (uint8_t)((t->head + TORQUE_BUCKETS - i) % TORQUE_BUCKETS);
		float part = remaining_ms >= TORQUE_BUCKET_MS ? 1.0f : remaining_ms / TORQUE_BUCKET_MS;
		sum += part * t->bucket_sum_nm[k];
		n += part * (float)t->bucket_n[k];
		remaining_ms -= TORQUE_BUCKET_MS;
	}
	return n > 0.0f ? sum / n : t->smooth_nm;
}

void torque_step(torque_t *t, const params_t *p, const torque_input_t *in, uint32_t now_ms) {
	if (t == NULL) {
		return;
	}
	t->zero.store = false;
	float slope = torque_slope_nm_per_v(p);
	float ref_v = in != NULL ? in->adc_ref_v : 0.0f;
	if (in == NULL || slope <= 0.0f || p->torque_smoothing > PARAMS_TORQUE_SMOOTHING_LOW_PASS || !isfinite(ref_v) ||
			ref_v <= 2.0f * TORQUE_RAIL_MARGIN_V || !zero_params_ok(p) ||
			(in->stored_zero_v != 0.0f &&
					!(in->stored_zero_v >= TORQUE_RAIL_MARGIN_V &&
							in->stored_zero_v <= ref_v - TORQUE_RAIL_MARGIN_V)) ||
			(t->zero.zero_valid && t->zero.zero_v > ref_v - TORQUE_RAIL_MARGIN_V)) {
		torque_set_missing(t, true, now_ms);
		return;
	}
	bool calibrate = zero_allowed(&t->zero, p, in, now_ms);
	if (!t->zero.zero_valid && in->stored_zero_v != 0.0f) {
		t->zero.zero_valid = true;
		t->zero.zero_v = in->stored_zero_v;
	}
	if (t->zero.collecting && now_ms - t->voltage_ms > TORQUE_MAX_GAP_MS) {
		t->zero.collecting = false;
	}
	if (in->samples.n > 0) {
		t->voltage_v = (float)in->samples.sum / (float)in->samples.n / (float)INPUT_PLAN_ADC_MAX * ref_v;
		t->voltage_ms = now_ms;
	} else if (!t->zero.boot_started) {
		// The control thread can start before the first ADC batch.
		signal_set_invalid(&t->torque_nm, now_ms);
		signal_set_invalid(&t->rider_power_w, now_ms);
		return;
	} else if ((!t->running && !t->zero.collecting) || now_ms - t->voltage_ms > TORQUE_MAX_GAP_MS) {
		torque_set_missing(t, true, now_ms);
		return;
	}
	// A broken wire or short sits at a rail; at the top rail it would read as full torque.
	float voltage_v = t->voltage_v;
	if (voltage_v < TORQUE_RAIL_MARGIN_V || voltage_v > ref_v - TORQUE_RAIL_MARGIN_V) {
		torque_set_missing(t, true, now_ms);
		t->voltage_v = voltage_v;
		return;
	}

	if (calibrate) {
		measure_zero(&t->zero, p, in, voltage_v, now_ms);
	} else {
		t->zero.collecting = false;
	}
	if (t->zero.store) {
		t->running = false;
		t->method = TORQUE_METHOD_NONE;
	}
	if (!t->zero.zero_valid) {
		signal_set_invalid(&t->torque_nm, now_ms);
		signal_set_invalid(&t->rider_power_w, now_ms);
		return;
	}
	float raw_nm = (voltage_v - t->zero.zero_v) * slope;
	if (!t->running) {
		t->smooth_nm = raw_nm;
		t->last_ms = now_ms;
		t->running = true;
	}
	t->raw_nm = raw_nm;

	const signal_f32_t *cadence = in->cadence_rpm;
	bool cadence_fresh = signal_ok(cadence, now_ms, TORQUE_CADENCE_MAX_AGE_MS) && cadence->value >= 0.0f;
	if (p->torque_smoothing == PARAMS_TORQUE_SMOOTHING_HALF_REV && cadence_fresh && cadence->value > 0.0f) {
		if (t->method != TORQUE_METHOD_HALF_REV) {
			seed(t, t->smooth_nm, now_ms);
		}
		push(t, raw_nm, now_ms);
		float window_ms = 30000.0f / cadence->value;
		t->smooth_nm = window_mean(t, window_ms < TORQUE_WINDOW_MAX_MS ? window_ms : TORQUE_WINDOW_MAX_MS, now_ms);
		t->method = TORQUE_METHOD_HALF_REV;
	} else {
		// Continues from the last output; with seed() neither switch jumps.
		float dt_ms = (float)(now_ms - t->last_ms);
		float tau_ms = (float)p->torque_filter_ms;
		t->smooth_nm = tau_ms > 0.0f ? t->smooth_nm + dt_ms / (tau_ms + dt_ms) * (raw_nm - t->smooth_nm) : raw_nm;
		t->method = TORQUE_METHOD_LOW_PASS;
	}
	t->last_ms = now_ms;

	float torque_nm = t->smooth_nm > 0.0f ? t->smooth_nm : 0.0f;
	signal_update(&t->torque_nm, torque_nm, now_ms);
	if (cadence_fresh) {
		signal_update(&t->rider_power_w, torque_nm * cadence->value * RPM_TO_RAD_PER_S, now_ms);
	} else {
		signal_set_absent(&t->rider_power_w);
	}
}
