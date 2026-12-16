#include "scenario.h"

#include <string.h>

void scenario_init(scenario_t *sc, uint32_t start_ms) {
	memset(sc, 0, sizeof(*sc));
	core_init(&sc->state);
	sc->now_ms = start_ms;
}

void scenario_run(scenario_t *sc, uint32_t duration_ms, scenario_fn set_inputs, scenario_fn check_outputs, void *ctx) {
	for (uint32_t elapsed_ms = 0; elapsed_ms < duration_ms; elapsed_ms++) {
		sc->inputs.now_ms = sc->now_ms;
		if (set_inputs != NULL) {
			set_inputs(sc, elapsed_ms, ctx);
		}
		core_step(&sc->state, &sc->inputs, &sc->outputs);
		if (check_outputs != NULL) {
			check_outputs(sc, elapsed_ms, ctx);
		}
		sc->now_ms++;
		sc->ticks++;
	}
}
