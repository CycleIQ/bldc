/* State behind the VESC, ChibiOS and PAS fakes. Tests set the inputs, call
 * the production code, then read what it commanded. */
#ifndef CYCLEIQ_FAKES_H
#define CYCLEIQ_FAKES_H

#include <stdbool.h>
#include <stdint.h>

#include "ch.h"
#include "conf_general.h"
#include "mc_interface.h"

#define FAKE_EEPROM_VARS 128

/* The board defaults from hwconf/cycleIQ/<target>/mcconf_<target>.h:
 * MCCONF_SI_MOTOR_POLES and MCCONF_FOC_MOTOR_FLUX_LINKAGE. */
#ifdef CYCLEIQ_HIGH_POWER
#define FAKE_MOTOR_POLES 118u
#define FAKE_FLUX_LINKAGE_WB 0.011736f
#else
#define FAKE_MOTOR_POLES 72u
#define FAKE_FLUX_LINKAGE_WB 0.006247f
#endif

typedef struct {
	/* ChibiOS */
	systime_t now;

	/* mc_interface inputs */
	mc_configuration mcconf;
	float erpm;
	float duty;
	float input_voltage_v;
	float current_in_a;
	float current_directional_a;
	float temp_fet_c;
	float amp_hours;
	float amp_hours_charged;
	float watt_hours;
	float watt_hours_charged;

	/* mc_interface outputs */
	float set_current_a;
	unsigned set_current_calls;

	/* PAS and torque sensor */
	bool pas_pedaling;
	float ts_percentage;
	bool ts_release_fast;

	/* Custom EEPROM */
	eeprom_var eeprom[FAKE_EEPROM_VARS];
	bool eeprom_written[FAKE_EEPROM_VARS];
} fake_state_t;

extern fake_state_t fake;

/* Defaults: time 0, stopped motor, 0 duty, 100 A phase limit, the board's
 * detected flux linkage, no pedaling,
 * empty EEPROM, nothing commanded yet (set_current_a is NaN). */
void fake_reset(void);

/* Advance the fake system clock. */
void fake_advance_ms(uint32_t ms);

#endif
