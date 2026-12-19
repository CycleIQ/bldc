#ifndef CYCLEIQ_CORE_MOTOR_TEMP_H
#define CYCLEIQ_CORE_MOTOR_TEMP_H

#include "params.h"
#include "sampler.h"
#include "signal.h"

// Zero-initialise temp_c. An empty batch holds a good reading until it ages out.
void motor_temp_step(signal_f32_t *temp_c, const params_t *p, sampler_analog_t samples, uint32_t now_ms);

#endif
