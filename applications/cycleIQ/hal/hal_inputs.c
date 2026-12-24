#include "hal_inputs.h"

#include "ch.h"
#include "app.h"
#include "hw.h"
#include "mc_interface.h"
#include "timeout.h"

#include "hal_can.h"
#include "hal_sampler.h"

_Static_assert(FAULTS_VESC_OVER_TEMP_FET == FAULT_CODE_OVER_TEMP_FET &&
				FAULTS_VESC_OVER_TEMP_MOTOR == FAULT_CODE_OVER_TEMP_MOTOR &&
				FAULTS_VESC_WATCHDOG_RESET == FAULT_CODE_BOOTING_FROM_WATCHDOG_RESET,
		"core/faults.h matches VESC's fault codes");

#define SYSTEM_TICKS_PER_MS (CH_CFG_ST_FREQUENCY / 1000)

static systime_t last_system_ticks;
static uint32_t pending_ticks;
static uint32_t now_ms;
static input_map_t input_map;

void hal_inputs_init(const params_t *p) {
	input_map_init(&input_map, p);
	last_system_ticks = chVTGetSystemTimeX();
	pending_ticks = 0;
	now_ms = 0;
}

static uint32_t clock_ms(void) {
	systime_t ticks = chVTGetSystemTimeX();
	pending_ticks += (uint32_t)(systime_t)(ticks - last_system_ticks);
	last_system_ticks = ticks;
	now_ms += pending_ticks / SYSTEM_TICKS_PER_MS;
	pending_ticks %= SYSTEM_TICKS_PER_MS;
	return now_ms;
}

void hal_inputs_read(core_inputs_t *inputs, pin_samples_t *samples) {
	inputs->now_ms = clock_ms();
	inputs->erpm = mc_interface_get_rpm();
	inputs->duty = mc_interface_get_duty_cycle_now();
	inputs->battery_current_a = mc_interface_get_tot_current_in_filtered();
	inputs->motor_current_a = mc_interface_get_tot_current_directional_filtered();
	inputs->battery_voltage_v = mc_interface_get_input_voltage_filtered();
	inputs->fet_temp_c = mc_interface_temp_fet_filtered();
	inputs->drawn_ah = mc_interface_get_amp_hours(false);
	inputs->charged_ah = mc_interface_get_amp_hours_charged(false);
	inputs->drawn_wh = mc_interface_get_watt_hours(false);
	inputs->charged_wh = mc_interface_get_watt_hours_charged(false);
	inputs->vesc_fault = (uint8_t)mc_interface_get_fault();
	inputs->motor_cutoff_c = mc_interface_get_configuration()->l_temp_motor_end;
	inputs->motor_current_max_a = mc_interface_get_configuration()->l_current_max;
	inputs->overmod_factor = mc_interface_get_configuration()->foc_overmod_factor;
	inputs->timeout_ms = (uint32_t)timeout_get_timeout_msec();
	inputs->timeout_brake_current_a = timeout_get_brake_current();
	inputs->app_output_disabled = app_is_output_disabled();
	hal_sampler_take(samples);
	input_map_read(&input_map, samples, (float)V_REG, &inputs->sensors);
	hal_can_take(&inputs->sensors.can_torque); // after input_map_read(), which clears sensors
}
