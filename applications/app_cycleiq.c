/*
 * cycleIQ: the CycleIQ e-bike assist application (VESC custom app).
 *
 * Starter only. VESC calls app_custom_start() when the app configuration
 * selects the custom app (APPCONF_APP_TO_USE 8 in the cycleIQ boards), and
 * app_custom_stop() before a new configuration is applied. The thread below
 * does nothing yet: it never commands the motor and never resets the VESC
 * timeout, so the motor stays off. Custom EEPROM variables stored by the old
 * app (tag v1.0.0) are left in place and ignored.
 */

#include "app.h"
#include "ch.h"

#include <stdbool.h>

#define CYCLEIQ_THREAD_PERIOD_MS 10

static THD_FUNCTION(cycleiq_thread, arg);
static THD_WORKING_AREA(cycleiq_thread_wa, 1024);

static volatile bool stop_now = true;
static volatile bool is_running = false;

void app_custom_start(void) {
	stop_now = false;
	is_running = true;
	chThdCreateStatic(cycleiq_thread_wa, sizeof(cycleiq_thread_wa), NORMALPRIO, cycleiq_thread, NULL);
}

void app_custom_stop(void) {
	stop_now = true;
	while (is_running) {
		chThdSleepMilliseconds(1);
	}
}

void app_custom_configure(app_configuration *conf) {
	(void)conf;
}

static THD_FUNCTION(cycleiq_thread, arg) {
	(void)arg;
	chRegSetThreadName("CYCLEIQ");

	while (!stop_now) {
		chThdSleepMilliseconds(CYCLEIQ_THREAD_PERIOD_MS);
	}

	is_running = false;
}
