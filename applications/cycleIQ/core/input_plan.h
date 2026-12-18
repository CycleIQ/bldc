/*
 * input_plan: turns the validated pin roles into one sampler channel per board
 * pin, with the parameters converted to the integers the TIM7 ISR uses
 * (docs/architecture.md, "Input capture").
 */
#ifndef CYCLEIQ_CORE_INPUT_PLAN_H
#define CYCLEIQ_CORE_INPUT_PLAN_H

#include <stdbool.h>
#include <stdint.h>

#include "params.h"
#include "pin_roles.h"
#include "sampler.h"

#define INPUT_PLAN_ADC_MAX 4095

typedef enum {
	INPUT_CH_NONE,
	INPUT_CH_PULSE,     // 1-wire PAS, wheel
	INPUT_CH_QUAD,      // pas_a with pas_b: one quadrature channel on the pas_a pin
	INPUT_CH_QUAD_B,    // pas_b: read by its pas_a channel
	INPUT_CH_LEVEL,     // brake_digital: the debounced pin level
	INPUT_CH_ANALOG,    // torque, analog brake, plain motor NTC
	INPUT_CH_NTC_PULSE, // motor NTC + wheel pulse
} input_ch_kind_t;

typedef struct {
	uint8_t kind;  // input_ch_kind_t
	uint8_t role;  // params_pin_role_t
	bool digital;  // read from the GPIO input register with pull; otherwise from the ADC
	uint8_t pull;  // params_pin_pull_t
	uint8_t pin_b; // INPUT_CH_QUAD: index of the pas_b pin
	sampler_cfg_t cfg;
} input_ch_t;

// Validates p's roles (pin_roles_validate) and fills ch[] by board pin index.
// When they are rejected, or the table gives an ADC read no ADC index
// (PIN_ROLES_ERR_BAD_TABLE), every channel is NONE, so no pin is touched.
// adc_ref_v is the pin voltage at INPUT_PLAN_ADC_MAX.
bool input_plan_build(const pin_board_t *board, const params_t *p, uint32_t enabled_upstream, float adc_ref_v,
		input_ch_t ch[PIN_ROLES_MAX_PINS], pin_roles_result_t *result);

// For a running plan: true when an enabled upstream peripheral now owns a
// planned pin. *result names the lowest such pin (PIN_ROLES_ERR_UPSTREAM).
// *taken gets bit i for each such pin whose owner sets its mode, which must
// not be restored; READ_ONLY owners get the pin back as it was before start.
bool input_plan_upstream_conflict(const pin_board_t *board, const input_ch_t ch[PIN_ROLES_MAX_PINS],
		uint32_t enabled_upstream, pin_roles_result_t *result, uint32_t *taken);

#endif
