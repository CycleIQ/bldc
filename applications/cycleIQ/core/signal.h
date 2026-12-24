/*
 * signal: a sensor value with its age and health.
 *
 * Every sensor value reaches the rest of core/ as a signal_f32_t. Only the
 * sensor modules (pas, torque, wheel, motor_temp, can_sensors, speed) write
 * signals, through the setters below. Consumers never read a raw sensor value,
 * and never read `value` without first passing the signal through signal_ok()
 * with the maximum age they tolerate. A signal that fails signal_ok() is
 * missing: the consumer takes its safe path (less assist, down to zero).
 *
 * Status:
 * - SIGNAL_ABSENT: no value; the sensor isn't configured or hasn't reported
 *   since start. It is 0, so a zero-initialised signal is absent.
 * - SIGNAL_OK: `value` is valid as of `t_ms`.
 * - SIGNAL_STALE: the writer knows its source stopped updating. `value` and
 *   `t_ms` are the last good ones, kept for diagnostics.
 * - SIGNAL_INVALID: the source reported a value out of range or not finite at
 *   `t_ms`; `value` is 0.
 *
 * Time is the core's millisecond clock (core_inputs_t.now_ms), a uint32_t that
 * wraps after about 49.7 days. Ages are computed as `now_ms - t_ms` in
 * unsigned arithmetic, so they are correct across the wrap as long as the
 * real age is below 2^31 ms. A t_ms later than now_ms reads as a huge age and
 * fails signal_ok().
 *
 * No state outside the struct; every function takes the signal by pointer.
 */
#ifndef CYCLEIQ_CORE_SIGNAL_H
#define CYCLEIQ_CORE_SIGNAL_H

#include <stdbool.h>
#include <stdint.h>

// The maximum age for a signal that is refreshed every tick.
#define SIGNAL_MAX_AGE_MS 50

typedef enum {
	SIGNAL_ABSENT = 0,
	SIGNAL_OK,
	SIGNAL_STALE,
	SIGNAL_INVALID,
} signal_status_t;

typedef struct {
	float value;    // in the unit the writer documents (e.g. torque_nm, speed_kph)
	uint32_t t_ms;  // when value or status was last set
	uint8_t status; // signal_status_t
} signal_f32_t;

// True only if status is SIGNAL_OK and now_ms - t_ms <= max_age_ms (the
// boundary counts as fresh).
bool signal_ok(const signal_f32_t *s, uint32_t now_ms, uint32_t max_age_ms);

// Age of the last update in ms (now_ms - t_ms, wrap-safe), whatever the status.
uint32_t signal_age_ms(const signal_f32_t *s, uint32_t now_ms);

// A new reading at now_ms. A NaN or infinite value becomes SIGNAL_INVALID with
// value 0 instead of SIGNAL_OK.
void signal_update(signal_f32_t *s, float value, uint32_t now_ms);

// The source reported a bad reading at now_ms: SIGNAL_INVALID, value 0.
void signal_set_invalid(signal_f32_t *s, uint32_t now_ms);

// The source stopped updating: SIGNAL_STALE, value and t_ms unchanged.
void signal_set_stale(signal_f32_t *s);

// No source: SIGNAL_ABSENT, value 0, t_ms 0 (the zero-initialised state).
void signal_set_absent(signal_f32_t *s);

#endif
