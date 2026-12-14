/* Host-test stand-in for VESC motor/mc_interface.h. Prototypes match the real
 * header; the implementations in fakes.c return values the tests set. */
#ifndef CYCLEIQ_FAKE_MC_INTERFACE_H
#define CYCLEIQ_FAKE_MC_INTERFACE_H

#include <stdbool.h>

/* Only the fields the cycleIQ app reads (VESC datatypes.h). */
typedef struct {
	float l_current_max;
	float lo_current_max;
	float foc_motor_flux_linkage;
} mc_configuration;

const volatile mc_configuration *mc_interface_get_configuration(void);
void mc_interface_set_current(float current);
float mc_interface_get_duty_cycle_now(void);
float mc_interface_get_amp_hours(bool reset);
float mc_interface_get_amp_hours_charged(bool reset);
float mc_interface_get_watt_hours(bool reset);
float mc_interface_get_watt_hours_charged(bool reset);
float mc_interface_get_tot_current_directional_filtered(void);
float mc_interface_get_tot_current_in_filtered(void);
float mc_interface_get_input_voltage_filtered(void);
float mc_interface_temp_fet_filtered(void);
float mc_interface_get_rpm(void);

#endif
