#include "fakes.h"

#include <math.h>
#include <string.h>

#include "pas.h"

fake_state_t fake;

void fake_reset(void) {
	memset(&fake, 0, sizeof(fake));
	fake.mcconf.l_current_max = 100.0f;
	fake.mcconf.lo_current_max = 100.0f;
	fake.mcconf.foc_motor_flux_linkage = FAKE_FLUX_LINKAGE_WB;
	fake.set_current_a = NAN;
}

void fake_advance_ms(uint32_t ms) {
	fake.now += MS2ST(ms);
}

/* ChibiOS */

systime_t chVTGetSystemTimeX(void) {
	return fake.now;
}
void chSysLock(void) {
}
void chSysUnlock(void) {
}

/* mc_interface */

const volatile mc_configuration *mc_interface_get_configuration(void) {
	return &fake.mcconf;
}

void mc_interface_set_current(float current) {
	fake.set_current_a = current;
	fake.set_current_calls++;
}

float mc_interface_get_duty_cycle_now(void) {
	return fake.duty;
}
float mc_interface_get_rpm(void) {
	return fake.erpm;
}

float mc_interface_get_input_voltage_filtered(void) {
	return fake.input_voltage_v;
}

float mc_interface_get_tot_current_in_filtered(void) {
	return fake.current_in_a;
}

float mc_interface_get_tot_current_directional_filtered(void) {
	return fake.current_directional_a;
}

float mc_interface_temp_fet_filtered(void) {
	return fake.temp_fet_c;
}

float mc_interface_get_amp_hours(bool reset) {
	(void)reset;
	return fake.amp_hours;
}

float mc_interface_get_amp_hours_charged(bool reset) {
	(void)reset;
	return fake.amp_hours_charged;
}

float mc_interface_get_watt_hours(bool reset) {
	(void)reset;
	return fake.watt_hours;
}

float mc_interface_get_watt_hours_charged(bool reset) {
	(void)reset;
	return fake.watt_hours_charged;
}

/* conf_general custom EEPROM */

bool conf_general_read_eeprom_var_custom(eeprom_var *v, int address) {
	if (address < 0 || address >= FAKE_EEPROM_VARS || !fake.eeprom_written[address]) {
		return false;
	}
	*v = fake.eeprom[address];
	return true;
}

bool conf_general_store_eeprom_var_custom(eeprom_var *v, int address) {
	if (address < 0 || address >= FAKE_EEPROM_VARS) {
		return false;
	}
	fake.eeprom[address] = *v;
	fake.eeprom_written[address] = true;
	return true;
}

/* PAS and torque sensor (pas.c needs timers and ADCs, so it is faked) */

bool cycleiq_pas_is_pedaling(void) {
	return fake.pas_pedaling;
}
float cycleiq_ts_get_percentage(void) {
	return fake.ts_percentage;
}
bool cycleiq_ts_should_release_fast(void) {
	return fake.ts_release_fast;
}
