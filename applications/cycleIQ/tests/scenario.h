/*
 * Scenario helper for host tests: steps core_step() at 1 ms over a scripted
 * timeline.
 *
 * A scenario owns a core_state_t, the inputs and the last outputs. Each tick,
 * scenario_run() sets inputs.now_ms, calls set_inputs (the script: change any
 * input at any tick), runs core_step() and then calls check_outputs (the
 * asserts). Inputs persist from tick to tick, so the script only writes what
 * changes. Several runs can follow each other on the same scenario, and
 * start_ms lets a test start just before the uint32_t millisecond wrap.
 */
#ifndef CYCLEIQ_TEST_SCENARIO_H
#define CYCLEIQ_TEST_SCENARIO_H

#include "core/core.h"

#include <stdint.h>

typedef struct {
	core_state_t state;
	core_inputs_t inputs;
	core_outputs_t outputs;
	uint32_t now_ms; // time of the next tick
	uint32_t ticks;  // ticks run since scenario_init()
} scenario_t;

// Called once per tick; elapsed_ms counts from the start of this run.
typedef void (*scenario_fn)(scenario_t *sc, uint32_t elapsed_ms, void *ctx);

// core_init() and zeroed inputs and outputs; the first tick runs at start_ms.
void scenario_init(scenario_t *sc, uint32_t start_ms);

// Runs duration_ms ticks, 1 ms apart. Either callback may be NULL.
void scenario_run(scenario_t *sc, uint32_t duration_ms, scenario_fn set_inputs, scenario_fn check_outputs, void *ctx);

#endif
