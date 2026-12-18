/*
 * inputs_view: what cycleiq_inputs shows, folded from each tick's
 * core_inputs_t by the control thread. Totals run since the view was zeroed.
 */
#ifndef CYCLEIQ_CORE_INPUTS_VIEW_H
#define CYCLEIQ_CORE_INPUTS_VIEW_H

#include "core.h"

typedef struct {
	uint8_t role;
	bool has_edge;
	uint8_t level;
	uint32_t edges;
	uint32_t reverse_edges;
	uint32_t period_ticks;
	uint32_t edge_age_ticks; // valid only if has_edge
	uint16_t analog_avg;     // of the last tick that had samples
	uint16_t analog_n;       // samples in the last tick
} pin_view_t;

typedef struct {
	pin_roles_result_t roles;
	pin_view_t pins[PIN_ROLES_MAX_PINS];
} inputs_view_t;

// A NULL argument does nothing.
void inputs_view_fold(inputs_view_t *view, const core_inputs_t *in);

#endif
