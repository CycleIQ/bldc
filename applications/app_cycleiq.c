/*
 * cycleIQ: the CycleIQ e-bike assist application (VESC custom app).
 *
 * VESC calls app_custom_start() when the app configuration selects the custom
 * app (APPCONF_APP_TO_USE 8 in the cycleIQ boards), and app_custom_stop()
 * before a new app is started. Two threads run while the app is started
 * (applications/cycleIQ/docs/architecture.md, "Threads and timing"):
 *
 * - The control thread (NORMALPRIO + 2) owns all app state and runs one tick
 *   every 1 ms on chThdSleepUntilWindowed(): hal_inputs_read() builds the
 *   snapshot, core_step() runs the core, hal_motor_apply() applies the command
 *   and, last, hal_motor_feed_timeout() resets the VESC timeout. A tick that
 *   stalls stops resetting it, and VESC's timeout (about 50 ms, 0 A brake
 *   current) stops the motor. A tick that ends past its deadline counts as an
 *   overrun and the schedule restarts from now instead of catching up.
 * - The service thread (hal/hal_service.c, LOWPRIO) runs blocking work the
 *   control thread posts to it.
 *
 * The terminal command cycleiq_status prints the tick statistics. Custom
 * EEPROM variables stored by the old app (tag v1.0.0) are left in place and
 * ignored.
 */

#include "app.h"
#include "ch.h"
#include "commands.h"
#include "terminal.h"
#include "timeout.h"
#include "timer.h"

#include "core/core.h"
#include "hal/hal_inputs.h"
#include "hal/hal_motor.h"
#include "hal/hal_service.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#define CYCLEIQ_TICK_PERIOD_MS 1
#define CYCLEIQ_CONTROL_PRIO (NORMALPRIO + 2)
// What the cycleIQ boards' appconf set; the app warns at start otherwise.
#define CYCLEIQ_TIMEOUT_MS 50
#define CYCLEIQ_TIMEOUT_BRAKE_CURRENT_A 0.0f

typedef struct {
	uint32_t ticks;       // completed ticks since start
	uint32_t max_tick_us; // longest tick, from snapshot to the timeout reset
	uint32_t overruns;    // ticks that ended past their deadline
	systime_t started;    // system time at start
} tick_stats_t;

static THD_FUNCTION(control_thread, arg);
static THD_WORKING_AREA(control_thread_wa, 1024);
static thread_t *control_tp;

// Written only by the control thread; read by the terminal under chSysLock.
static tick_stats_t stats;

// Owned by the control thread.
static core_state_t core_state;
static core_inputs_t core_inputs;
static core_outputs_t core_outputs;

static void terminal_status(int argc, const char **argv);
static void check_timeout_config(void);

void app_custom_start(void) {
	if (control_tp != NULL) {
		return;
	}

	check_timeout_config();

	chSysLock();
	stats = (tick_stats_t){ .started = chVTGetSystemTimeX() };
	chSysUnlock();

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

	hal_service_stop();
}

void app_custom_configure(app_configuration *conf) {
	(void)conf;
}

static void check_timeout_config(void) {
	const app_configuration *conf = app_get_configuration();
	if (conf->timeout_msec != CYCLEIQ_TIMEOUT_MS ||
			fabsf(conf->timeout_brake_current - CYCLEIQ_TIMEOUT_BRAKE_CURRENT_A) > 0.001f) {
		commands_printf("cycleIQ warning: app config timeout is %u ms with %.1f A brake current; expected %u ms "
						"with %.1f A",
				(unsigned)conf->timeout_msec, (double)conf->timeout_brake_current, (unsigned)CYCLEIQ_TIMEOUT_MS,
				(double)CYCLEIQ_TIMEOUT_BRAKE_CURRENT_A);
	}
}

static void record_tick(uint32_t tick_us, bool overrun) {
	chSysLock();
	stats.ticks++;
	if (tick_us > stats.max_tick_us) {
		stats.max_tick_us = tick_us;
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

	const systime_t period = MS2ST(CYCLEIQ_TICK_PERIOD_MS);
	systime_t prev = chVTGetSystemTimeX();
	systime_t next = prev + period;

	while (!chThdShouldTerminateX()) {
		uint32_t tick_start = timer_time_now();

		hal_inputs_read(&core_inputs);
		core_step(&core_state, &core_inputs, &core_outputs);
		hal_motor_apply(&core_outputs);

		uint32_t tick_us = (uint32_t)(timer_seconds_elapsed_since(tick_start) * 1e6f);
		systime_t now = chVTGetSystemTimeX();
		bool overrun = !chVTIsTimeWithinX(now, prev, next);
		record_tick(tick_us, overrun);

		// Last: only a completed tick keeps the motor enabled.
		hal_motor_feed_timeout();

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
	systime_t now = chVTGetSystemTimeX();
	chSysUnlock();

	float up_s = (float)(systime_t)(now - s.started) / (float)CH_CFG_ST_FREQUENCY;
	commands_printf("cycleIQ control tick");
	commands_printf("  uptime:     %.1f s", (double)up_s);
	commands_printf(
			"  ticks:      %u (%.0f /s)", (unsigned)s.ticks, (double)(up_s > 0.0f ? (float)s.ticks / up_s : 0.0f));
	commands_printf("  max tick:   %u us", (unsigned)s.max_tick_us);
	commands_printf("  overruns:   %u", (unsigned)s.overruns);
	commands_printf("  timeout:    %u ms, %.1f A brake (expected %u ms, %.1f A)", (unsigned)timeout_get_timeout_msec(),
			(double)timeout_get_brake_current(), (unsigned)CYCLEIQ_TIMEOUT_MS, (double)CYCLEIQ_TIMEOUT_BRAKE_CURRENT_A);
	commands_printf(" ");
}
