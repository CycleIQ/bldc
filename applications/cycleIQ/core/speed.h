#ifndef CYCLEIQ_CORE_SPEED_H
#define CYCLEIQ_CORE_SPEED_H

#include "wheel.h"

typedef struct {
	signal_f32_t speed_cutoff_kph;
	signal_f32_t speed_display_kph;
	bool wheel_sensor_lost;
	bool timing;
	uint32_t loss_start_ms;
	uint32_t pulse_count;
} speed_t;

// Zero-initialise once. Both inputs come from this control tick (docs/architecture.md, Speed).
void speed_step(speed_t *speed, const params_t *p, float erpm, const wheel_t *wheel, uint32_t now_ms);

#endif
