/*
 * cycleIQ: the CycleIQ e-bike assist application (VESC custom app).
 * Threads and tick order: docs/architecture.md, "Threads and timing".
 *
 * The VESC timeout is reset only on ticks that drove the motor: an idle app
 * must not keep another source's stale command (VESC Tool, CAN) alive.
 * After an overrun the schedule restarts from now instead of catching up.
 * The old app's custom EEPROM vars (tag v1.0.0) are left in place, ignored.
 */

#include "app.h"
#include "ch.h"
#include "commands.h"
#include "hal.h"
#include "terminal.h"
#include "timeout.h"
#include "timer.h"

#include "core/core.h"
#include "hal/hal_inputs.h"
#include "hal/hal_motor.h"
#include "hal/hal_sampler.h"
#include "hal/hal_service.h"

#include <stdbool.h>
#include <stdint.h>

#define CYCLEIQ_TICK_PERIOD_MS 1
#define CYCLEIQ_CONTROL_PRIO (NORMALPRIO + 2)

typedef struct {
	uint32_t ticks;
	uint32_t max_tick_timer; // TIM5 counts; converted only when printed, off the hot path
	uint32_t overruns;
	uint32_t uptime_ms;
	bool drive_allowed;
} tick_stats_t;

static THD_FUNCTION(control_thread, arg);
static THD_WORKING_AREA(control_thread_wa, 1024);
static thread_t *control_tp;

static tick_stats_t stats;

static params_t params;

static core_state_t core_state;
static core_inputs_t core_inputs;
static core_outputs_t core_outputs;

static void terminal_status(int argc, const char **argv);

void app_custom_start(void) {
	if (control_tp != NULL) {
		return;
	}

	chSysLock();
	stats = (tick_stats_t){ 0 };
	chSysUnlock();

	// Until stored parameters exist, the defaults apply.
	params_defaults(&params);
	hal_sampler_start(&params);
	hal_service_start();
	control_tp =
			chThdCreateStatic(control_thread_wa, sizeof(control_thread_wa), CYCLEIQ_CONTROL_PRIO, control_thread, NULL);

	terminal_register_command_callback(
			"cycleiq_status", "Print the cycleIQ control tick statistics.", 0, terminal_status);
}

void app_custom_stop(void) {
	if (control_tp == NULL) {
		return;
	}

	terminal_unregister_callback(terminal_status);

	chThdTerminate(control_tp);
	(void)chThdWait(control_tp);
	control_tp = NULL;
	hal_motor_release();

	hal_sampler_stop();
	hal_service_stop();
}

void app_custom_configure(app_configuration *conf) {
	(void)conf;
}

static void record_tick(uint32_t tick_timer, uint32_t now_ms, bool overrun) {
	chSysLock();
	stats.ticks++;
	stats.uptime_ms = now_ms;
	stats.drive_allowed = core_drive_allowed(&core_inputs);
	if (tick_timer > stats.max_tick_timer) {
		stats.max_tick_timer = tick_timer;
	}
	if (overrun) {
		stats.overruns++;
	}
	chSysUnlock();
}

static THD_FUNCTION(control_thread, arg) {
	(void)arg;
	chRegSetThreadName("CYCLEIQ");

	core_init(&core_state);
	hal_inputs_init();
	hal_motor_init();

	const systime_t period = MS2ST(CYCLEIQ_TICK_PERIOD_MS);
	systime_t prev = chVTGetSystemTimeX();
	systime_t next = prev + period;

	while (!chThdShouldTerminateX()) {
		uint32_t tick_start = timer_time_now();

		hal_inputs_read(&core_inputs);
		core_step(&core_state, &core_inputs, &core_outputs);
		bool driving = hal_motor_apply(&core_outputs);

		uint32_t tick_timer = timer_time_now() - tick_start;
		systime_t now = chVTGetSystemTimeX();
		bool overrun = !chVTIsTimeWithinX(now, prev, next);
		record_tick(tick_timer, core_inputs.now_ms, overrun);

		if (driving) {
			hal_motor_feed_timeout();
		}

		if (overrun) {
			prev = now;
			next = now + period;
		}
		chThdSleepUntilWindowed(prev, next);
		prev = next;
		next += period;
	}
}

static void terminal_status(int argc, const char **argv) {
	(void)argc;
	(void)argv;

	chSysLock();
	tick_stats_t s = stats;
	chSysUnlock();

	float up_s = (float)s.uptime_ms / 1000.0f;
	uint32_t max_tick_us = (uint32_t)(timer_calc_diff(0, s.max_tick_timer) * 1e6f);
	commands_printf("cycleIQ control tick");
	commands_printf("  uptime:     %.1f s", (double)up_s);
	commands_printf(
			"  ticks:      %u (%.0f /s)", (unsigned)s.ticks, (double)(up_s > 0.0f ? (float)s.ticks / up_s : 0.0f));
	commands_printf("  max tick:   %u us", (unsigned)max_tick_us);
	commands_printf("  overruns:   %u", (unsigned)s.overruns);
	commands_printf("  timeout:    %u ms, %g A brake (drive needs 1..%u ms, 0 A)", (unsigned)timeout_get_timeout_msec(),
			(double)timeout_get_brake_current(), (unsigned)CORE_TIMEOUT_MAX_MS);
	commands_printf("  app output: %s", app_is_output_disabled() ? "disabled by VESC" : "enabled");
	commands_printf("  drive:      %s", s.drive_allowed ? "allowed" : "blocked");

	hal_sampler_stats_t is;
	hal_sampler_get_stats(&is);
	float cycles_per_us = (float)STM32_HCLK / 1e6f;
	float cpu_pct = 0.0f;
	if (is.samples > 0) {
		cpu_pct = (float)is.total_cycles / (float)is.samples / (cycles_per_us * (float)SAMPLER_TICK_US) * 100.0f;
	}
	commands_printf("  sampler:    %u samples, max ISR %.2f us, %.2f %% CPU (wall time, FOC preemption included)",
			(unsigned)is.samples, (double)((float)is.max_cycles / cycles_per_us), (double)cpu_pct);
	commands_printf(" ");
}
