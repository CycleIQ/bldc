#ifndef CYCLEIQ_CORE_MOTOR_TEMP_H
#define CYCLEIQ_CORE_MOTOR_TEMP_H

#include "inputs.h"
#include "params.h"
#include "signal.h"

float motor_temp_override_c(const signal_f32_t *temp_c, const params_t *p, uint32_t now_ms, float cutoff_c);

// Zero-initialise temp_c. A tick without samples holds a good reading until it ages out.
void motor_temp_step(signal_f32_t *temp_c, const params_t *p, const analog_input_t *ntc, uint32_t now_ms);

#endif
