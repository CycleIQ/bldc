/*
 * torque: the analog torque sensor's voltage -> pedal torque in Nm and rider
 * power (docs/spec.md, "TORQUE"). Runs once per control tick, after pas; the
 * tests document the behaviour.
 */
#ifndef CYCLEIQ_CORE_TORQUE_H
#define CYCLEIQ_CORE_TORQUE_H

#include <stdbool.h>
#include <stdint.h>

#include "inputs.h"
#include "params.h"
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
	bool needs_zero;            // the sensor reads well, but torque_nm is INVALID for lack of a zero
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
	analog_input_t sensor;
	float stored_zero_v; // fixed at boot, 0 if absent
	bool recent_pas_edge;
	const signal_f32_t *cadence_rpm;
} torque_input_t;

void torque_init(torque_t *t);

// The preset's slope, or the custom one.
float torque_slope_nm_per_v(const params_t *p);

// One tick.
void torque_step(torque_t *t, const params_t *p, const torque_input_t *in, uint32_t now_ms);

// Reseeds the smoothing filter to the current raw_nm, updating torque_nm and rider_power_w.
// Call only after torque_step() produced a valid torque_nm on this tick.
void torque_reseed(torque_t *t, const signal_f32_t *cadence_rpm, uint32_t now_ms);

#endif
