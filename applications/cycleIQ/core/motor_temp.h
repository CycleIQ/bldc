#ifndef CYCLEIQ_CORE_MOTOR_TEMP_H
#define CYCLEIQ_CORE_MOTOR_TEMP_H

#include "params.h"
#include "pin_roles.h"
#include "sampler.h"
#include "signal.h"

// Returns SIGNAL_OK and writes pin for one configured NTC, otherwise ABSENT or INVALID.
signal_status_t motor_temp_source(const params_t *p, pin_roles_error_t roles, uint8_t *pin);

float motor_temp_override_c(const signal_f32_t *temp_c, const params_t *p, uint32_t now_ms, float cutoff_c);

// Zero-initialise temp_c. An empty batch holds a good reading until it ages out.
void motor_temp_step(signal_f32_t *temp_c, const params_t *p, sampler_analog_t samples, uint32_t now_ms);

#endif
