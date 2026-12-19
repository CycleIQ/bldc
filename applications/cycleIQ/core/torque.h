/*
 * torque: the analog torque sensor's voltage -> pedal torque in Nm and rider
 * power (docs/spec.md, "TORQUE"). Runs once per control tick, after pas; the
 * tests document the behaviour.
 */
#ifndef CYCLEIQ_CORE_TORQUE_H
#define CYCLEIQ_CORE_TORQUE_H

#include <stdbool.h>
#include <stdint.h>

#include "params.h"
#include "pin_roles.h"
#include "sampler.h"
#include "signal.h"

// Half a revolution at 30 rpm. Slower cadence averages over this window.
#define TORQUE_WINDOW_MAX_MS 1000
#define TORQUE_BUCKET_MS 8
#define TORQUE_BUCKETS (TORQUE_WINDOW_MAX_MS / TORQUE_BUCKET_MS)
#define TORQUE_RAIL_MARGIN_V 0.1f
// A tick without ADC samples reuses the last voltage for this long.
#define TORQUE_MAX_GAP_MS 10
#define TORQUE_CADENCE_MAX_AGE_MS 50

typedef enum {
	TORQUE_METHOD_NONE,
	TORQUE_METHOD_LOW_PASS,
	TORQUE_METHOD_HALF_REV,
} torque_method_t;

typedef struct {
	float zero_v;
	bool zero_valid;
	bool measured;
	bool store;
	bool boot_started;
	bool boot_done;
	uint32_t boot_ms;
	bool collecting;
	uint32_t start_ms;
	float min_v, max_v, sum_v;
	uint32_t count;
} torque_zero_t;

typedef struct {
	torque_zero_t zero;
	signal_f32_t torque_nm;     // smoothed, >= 0
	signal_f32_t rider_power_w; // ABSENT without fresh cadence
	float voltage_v;            // last sensor voltage, for cycleiq_inputs; 0 when not read
	float raw_nm;               // last unsmoothed torque, may be negative
	uint8_t method;             // torque_method_t used this tick
	// Internal.
	float bucket_sum_nm[TORQUE_BUCKETS]; // filled only while the method is HALF_REV
	uint16_t bucket_n[TORQUE_BUCKETS];
	uint32_t bucket_start_ms; // of the bucket at head, which is still filling
	uint8_t head;
	uint8_t history; // complete buckets behind head
	float smooth_nm; // last smoothed value before the clamp
	uint32_t last_ms;
	uint32_t voltage_ms;
	bool running; // smooth_nm is valid
} torque_t;

typedef struct {
	sampler_analog_t samples;
	float adc_ref_v;     // pin voltage at full ADC scale
	float stored_zero_v; // fixed at boot, 0 if absent
	bool recent_pas_edge;
	const signal_f32_t *cadence_rpm;
} torque_input_t;

void torque_init(torque_t *t);

// SIGNAL_OK and *pin for one torque_analog role, ABSENT for none, otherwise INVALID.
signal_status_t torque_source(const params_t *p, pin_roles_error_t roles, uint8_t *pin);

// The preset's slope, or the custom one; 0 if the parameters are unusable.
float torque_slope_nm_per_v(const params_t *p);

// One tick. With NULL p or in both signals are INVALID; with a NULL t it does nothing.
void torque_step(torque_t *t, const params_t *p, const torque_input_t *in, uint32_t now_ms);

// No torque source: both signals ABSENT, or INVALID, and the filters reset.
void torque_set_missing(torque_t *t, bool invalid, uint32_t now_ms);

#endif
