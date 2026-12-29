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
#include "mc_interface.h"
#include "terminal.h"
#include "timeout.h"
#include "timer.h"

#include "core/core.h"
#include "core/inputs_view.h"
#include "hal/hal_can.h"
#include "hal/hal_inputs.h"
#include "hal/hal_motor.h"
#include "hal/hal_pins.h"
#include "hal/hal_sampler.h"
#include "hal/hal_service.h"

#include <stdbool.h>
#include <stdint.h>

#define CYCLEIQ_CONTROL_PRIO (NORMALPRIO + 2)

typedef struct {
	uint32_t ticks;
	uint32_t max_tick_timer; // TIM5 counts; converted only when printed, off the hot path
	uint32_t overruns;
	uint32_t uptime_ms;
	bool drive_allowed;
	core_assist_t assist;
	power_t power;
	bool assist_allowed;
	power_state_t power_state;
	ride_state_t ride;
	bool torque_unloaded;
	faults_t faults;
	signal_f32_t motor_temp_c;
	float fet_temp_c;
	float battery_voltage_v;
} tick_stats_t;

static THD_FUNCTION(control_thread, arg);
static THD_WORKING_AREA(control_thread_wa, 1024);
static thread_t *control_tp;

static tick_stats_t stats;
static inputs_view_t inputs_view; // control thread only
// The terminal asks for a copy and the control thread publishes it at the end
// of a tick, so the tick never takes a lock for a diagnostic. Single core, and
// the copy is written before view_ready.
static inputs_view_t inputs_view_copy;
static volatile bool view_requested;
static volatile bool view_ready;

static params_t own_params; // the bike's own, valid or not
static params_t params;     // active: own_params, or the defaults if one of them is invalid

static core_state_t core_state;
static core_inputs_t core_inputs;
static pin_samples_t pin_samples;
static core_outputs_t core_outputs;

static void terminal_status(int argc, const char **argv);
static void terminal_inputs(int argc, const char **argv);

void app_custom_start(void) {
	if (control_tp != NULL) {
		return;
	}

	chSysLock();
	stats = (tick_stats_t){ 0 };
	chSysUnlock();
	inputs_view = (inputs_view_t){ 0 };

	// Until stored parameters exist (#57), the bike's own are the defaults with the board's motor and battery.
	params_defaults(&own_params);
	own_params.hub_effective_pole_pairs = 0.5f * MCCONF_SI_MOTOR_POLES * MCCONF_SI_GEAR_RATIO;
	own_params.battery_cells = MCCONF_SI_BATTERY_CELLS;
	core_inputs.previous_boot_id = core_state.power.boot_id; // 0 after a power loss, until storage (#54)
	core_inputs.params = &params;
	core_inputs.invalid_param = core_load_params(&params, &own_params);
	hal_sampler_start(&params);
	hal_can_start(&params);
	hal_service_start();
	control_tp =
			chThdCreateStatic(control_thread_wa, sizeof(control_thread_wa), CYCLEIQ_CONTROL_PRIO, control_thread, NULL);

	terminal_register_command_callback(
			"cycleiq_status", "Print the cycleIQ control tick statistics.", 0, terminal_status);
	terminal_register_command_callback(
			"cycleiq_inputs", "Print the cycleIQ pin roles and sampled inputs.", 0, terminal_inputs);
}

void app_custom_stop(void) {
	if (control_tp == NULL) {
		return;
	}

	terminal_unregister_callback(terminal_status);
	terminal_unregister_callback(terminal_inputs);

	chThdTerminate(control_tp);
	(void)chThdWait(control_tp);
	control_tp = NULL;
	hal_motor_release();

	hal_can_stop();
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
	stats.assist = core_outputs.assist;
	stats.power = core_state.power;
	stats.assist_allowed = core_state.assist_allowed;
	stats.power_state = core_outputs.power_state;
	stats.ride = core_state.ride;
	stats.torque_unloaded = (core_state.torque_unloaded_mask & (uint8_t)(1U << core_state.ride.ride_mode)) != 0;
	stats.faults = core_state.faults;
	stats.motor_temp_c = core_state.motor_temp_c;
	stats.fet_temp_c = core_inputs.fet_temp_c;
	stats.battery_voltage_v = core_inputs.battery_voltage_v;
	if (tick_timer > stats.max_tick_timer) {
		stats.max_tick_timer = tick_timer;
	}
	if (overrun) {
		stats.overruns++;
	}
	chSysUnlock();
}

static void record_inputs(const pin_samples_t *samples, const core_state_t *state) {
	inputs_view_fold(&inputs_view, samples);
	inputs_view_fold_signals(&inputs_view, state);
	if (view_requested && !view_ready) {
		inputs_view_copy = inputs_view;
		view_ready = true;
	}
}

static THD_FUNCTION(control_thread, arg) {
	(void)arg;
	chRegSetThreadName("CYCLEIQ");

	core_init(&core_state);
	hal_inputs_init(&params);
	hal_motor_init();

	const systime_t period = MS2ST(CORE_TICK_MS);
	systime_t prev = chVTGetSystemTimeX();
	systime_t next = prev + period;

	while (!chThdShouldTerminateX()) {
		uint32_t tick_start = timer_time_now();

		hal_inputs_read(&core_inputs, &pin_samples);
		core_step(&core_state, &core_inputs, &core_outputs);
		bool driving = hal_motor_apply(&core_outputs);
		// After core_step() for this tick's sensor signals, after apply so it doesn't delay the command.
		record_inputs(&pin_samples, &core_state);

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

static const char *bound_name(core_bound_t bound) {
	static const char *const names[CORE_BOUND_COUNT] = {
		[CORE_BOUND_NONE] = "nothing: no assist asked for, faded out at the speed limit, or held to 0 by a limiter",
		[CORE_BOUND_PHASE] = "the phase target",
		[CORE_BOUND_BATTERY] = "the battery target",
		[CORE_BOUND_FAULT] = "a cut: latched fault",
		[CORE_BOUND_VESC_FAULT] = "a cut: active VESC fault",
		[CORE_BOUND_DRIVE_GATE] = "a cut: drive is blocked",
		[CORE_BOUND_NOT_READY] = "a cut: waiting for startup mode pick",
		[CORE_BOUND_TORQUE_UNLOAD] = "a cut: waiting for the pedal to unload",
		[CORE_BOUND_BRAKE] = "a cut: brake, or it can't be read",
		[CORE_BOUND_MAX_CADENCE] = "a cut: maximum cadence",
		[CORE_BOUND_OUTPUT_FAULT] = "a cut: OUTPUT FAULT",
		[CORE_BOUND_VESC_READING] = "a bad VESC reading (duty, current, voltage or FET temp)",
		[CORE_BOUND_MODE_SENSOR] = "a bad or missing reading from the mode's sensor",
		[CORE_BOUND_SPEED] = "an unknown speed",
	};
	return names[bound];
}

static const char *power_name(power_state_t state) {
	static const char *const names[POWER_STATE_COUNT] = {
		[POWER_BOOT] = "BOOT",
		[POWER_SELFTEST] = "SELFTEST",
		[POWER_READY] = "READY",
		[POWER_HOLD] = "HOLD",
		[POWER_DEGRADED] = "DEGRADED",
		[POWER_FAULT] = "FAULT",
		[POWER_OFF] = "OFF",
	};
	return names[state];
}

static const char *reason_name(limit_reason_t reason) {
	static const char *const names[LIMIT_REASON_COUNT] = {
		[LIMIT_REASON_NONE] = "none",
		[LIMIT_REASON_SPEED] = "speed limit",
		[LIMIT_REASON_BATTERY] = "battery limit",
		[LIMIT_REASON_MOTOR_THERMAL] = "motor thermal",
		[LIMIT_REASON_FET_THERMAL] = "FET thermal",
		[LIMIT_REASON_LOW_VOLTAGE] = "low voltage",
	};
	return reason < LIMIT_REASON_COUNT ? names[reason] : "?";
}

static const char *mode_name(mode_id_t mode) {
	static const char *const names[MODE_COUNT] = {
		[MODE_ID_PAS] = "PAS",
		[MODE_ID_TORQUE] = "TORQUE",
	};
	return mode < MODE_COUNT ? names[mode] : "?";
}

static const char *offered_modes_name(uint8_t offered) {
	bool pas = (offered & (1U << MODE_ID_PAS)) != 0;
	bool torque = (offered & (1U << MODE_ID_TORQUE)) != 0;
	if (pas && torque) {
		return "PAS, TORQUE";
	}
	if (pas) {
		return "PAS";
	}
	if (torque) {
		return "TORQUE";
	}
	return "none";
}

static void print_faults(const faults_t *faults) {
	static const char *const names[FAULT_COUNT] = {
		[FAULT_OUTPUT] = "output check",
		[FAULT_INPUT] = "input",
		[FAULT_SENSOR] = "sensor",
		[FAULT_STUCK_TORQUE] = "stuck torque",
		[FAULT_HALL] = "Hall",
		[FAULT_VESC] = "VESC",
	};
	commands_printf("  faults:     %s", faults->log_count == 0 ? "none" : "LATCHED until OFF/ON or an app restart");
	for (uint8_t i = 0; i < faults->log_count; i++) {
		const fault_entry_t *e = &faults->log[i];
		commands_printf("    %s at %u s, %.1f km/h, %.1f A, VESC: %s", names[e->fault], (unsigned)e->at.uptime_s,
				(double)e->at.speed_kph, (double)e->at.current_a,
				mc_interface_fault_to_string((mc_fault_code)e->at.vesc_fault));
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
	commands_printf("  overmod:    %.2f (drive needs %.1f..%.1f)",
			(double)mc_interface_get_configuration()->foc_overmod_factor, (double)CORE_OVERMOD_FACTOR_MIN,
			(double)CORE_OVERMOD_FACTOR_MAX);
	commands_printf("  app output: %s", app_is_output_disabled() ? "disabled by VESC" : "enabled");
	params_id_t invalid = core_inputs.invalid_param; // set before the control thread starts, then constant
	if (invalid == PARAMS_COUNT) {
		commands_printf("  params:     valid");
	} else {
		commands_printf(
				"  params:     INVALID %s: drive is blocked, the defaults are loaded", params_meta[invalid].name);
	}
	commands_printf("  drive:      %s", s.drive_allowed ? "allowed" : "blocked");
	commands_printf("  power:      %s%s, boot id %u, display %s", power_name(s.power.state),
			s.power_state == POWER_FAULT ? " (reported as FAULT)" : "", (unsigned)s.power.boot_id,
			s.power.display_seen ? "heard since BOOT" : "not heard since BOOT");
	bool waiting_unload = s.ride.mode_picked && s.ride.mode == MODE_ID_TORQUE && !s.torque_unloaded;
	commands_printf("  ride:       %s, gear %u, mode %s%s (offered: %s)",
			s.ride.ride_mode == MODE_RIDE_MOUNTAIN ? "Mountain" : "Normal", (unsigned)s.ride.gear,
			s.ride.mode_picked ? mode_name(s.ride.mode) : "waiting for mode pick",
			waiting_unload ? ", waiting for unloaded pedal" : "", offered_modes_name(s.ride.modes_offered));
	commands_printf("  assist:     f %.2f, targets %.1f A phase, %.1f A battery", (double)s.assist.f,
			(double)s.assist.target.phase_a, (double)s.assist.target.battery_a);
	commands_printf(
			"  limiters:   scale %.2f, reason %s", (double)s.assist.limiter_scale, reason_name(s.assist.reason));
	if (s.motor_temp_c.status == SIGNAL_OK || s.motor_temp_c.status == SIGNAL_STALE) {
		commands_printf("  motor temp: %.1f C%s", (double)s.motor_temp_c.value,
				s.motor_temp_c.status == SIGNAL_STALE ? " STALE" : "");
	} else {
		commands_printf("  motor temp: %s", s.motor_temp_c.status == SIGNAL_ABSENT ? "ABSENT" : "INVALID");
	}
	commands_printf("  FET temp:   %.1f C", (double)s.fet_temp_c);
	commands_printf("  battery:    %.2f V/cell (%.1f V, %uS)",
			(double)(s.battery_voltage_v / (float)params.battery_cells), (double)s.battery_voltage_v,
			(unsigned)params.battery_cells);
	print_faults(&s.faults);
	commands_printf("  command:    %.1f A phase (%s), set by %s", (double)s.assist.command_a,
			s.assist_allowed ? "applied" : "not applied in this power state", bound_name(s.assist.bound));

	hal_sampler_stats_t is;
	hal_sampler_get_stats(&is);
	float cycles_per_us = (float)STM32_HCLK / 1e6f;
	float cpu_pct = 0.0f;
	if (is.samples > 0) {
		cpu_pct = (float)is.total_cycles / (float)is.samples / (cycles_per_us * (float)SAMPLER_TICK_US) * 100.0f;
	}
	commands_printf("  sampler:    %llu samples, max ISR %.2f us, %.2f %% CPU (wall time, FOC preemption included)",
			(unsigned long long)is.samples, (double)((float)is.max_cycles / cycles_per_us), (double)cpu_pct);
	commands_printf(" ");
}

static const char *role_name(uint8_t role) {
	static const char *const names[] = { "none", "pas_a", "pas_b", "wheel", "brake_digital", "brake_analog",
		"torque_analog", "motor_ntc", "motor_ntc_wheel" };
	return role < sizeof(names) / sizeof(names[0]) ? names[role] : "?";
}

static void terminal_inputs(int argc, const char **argv) {
	(void)argc;
	(void)argv;

	view_ready = false;
	view_requested = true;
	for (int t = 0; t < 20 && !view_ready; t++) {
		chThdSleepMilliseconds(1);
	}
	view_requested = false;
	if (!view_ready) {
		commands_printf("cycleIQ inputs: the control thread is not running");
		return;
	}
	const inputs_view_t *view = &inputs_view_copy;

	const pin_board_t *board = hal_pins_board();
	commands_printf("cycleIQ inputs (%s)", board ? board->name : "no pin table");
	if (view->roles.error == PIN_ROLES_OK) {
		commands_printf("  roles:    ok");
	} else {
		commands_printf("  roles:    REJECTED at %s: %s; no pin is sampled",
				board && view->roles.pin < board->count ? board->pins[view->roles.pin].name : "?",
				pin_roles_error_name(view->roles.error));
	}
	commands_printf("  upstream: 0x%02x enabled (UART3 1, I2C2 2, SPI 4, servo/ICU 8, ADC2 kill sw 16, PPM kill sw 32)",
			(unsigned)hal_sampler_enabled_upstream());

	for (uint8_t i = 0; board && i < board->count && i < PIN_ROLES_MAX_PINS; i++) {
		const pin_view_t *p = &view->pins[i];
		const char *name = board->pins[i].name;
		uint8_t configured = params.pin_role[i];
		switch (p->role) {
		case PARAMS_PIN_ROLE_NONE:
			commands_printf("  %-5s %-16s%s", name, role_name(configured),
					configured == PARAMS_PIN_ROLE_NONE ? "" : " (not sampled)");
			break;
		case PARAMS_PIN_ROLE_PAS_B: commands_printf("  %-5s %-16s read with pas_a", name, role_name(p->role)); break;
		case PARAMS_PIN_ROLE_BRAKE_DIGITAL:
			commands_printf("  %-5s %-16s level %s", name, role_name(p->role),
					p->level == SAMPLER_LEVEL_UNKNOWN ? "unknown" : (p->level ? "high" : "low"));
			break;
		case PARAMS_PIN_ROLE_BRAKE_ANALOG:
		case PARAMS_PIN_ROLE_TORQUE_ANALOG:
		case PARAMS_PIN_ROLE_MOTOR_NTC:
			commands_printf("  %-5s %-16s avg %u/4095 (%u samples/tick)", name, role_name(p->role),
					(unsigned)p->analog_avg, (unsigned)p->analog_n);
			break;
		default:
			commands_printf("  %-5s %-16s edges %u, reverse %u, period %.1f ms, last edge %.1f s ago%s", name,
					role_name(p->role), (unsigned)p->edges, (unsigned)p->reverse_edges,
					(double)((float)p->period_ticks * SAMPLER_TICK_US / 1000.0f),
					(double)(p->has_edge ? (float)p->edge_age_ticks * SAMPLER_TICK_US / 1e6f : 0.0f),
					p->has_edge ? "" : " (none)");
			if (p->role == PARAMS_PIN_ROLE_MOTOR_NTC_WHEEL) {
				commands_printf("  %-5s %-16s temperature avg %u/4095 (%u samples/tick)", "", "",
						(unsigned)p->analog_avg, (unsigned)p->analog_n);
			}
			break;
		}
	}

	const pas_view_t *pas = &view->pas;
	if (pas->cadence_rpm.status == SIGNAL_OK && pas->pedalling.status == SIGNAL_OK) {
		static const char *const directions[] = { "direction unknown", "forward", "backward" };
		commands_printf("  pas:      cadence %.1f rpm, %s, %s%s", (double)pas->cadence_rpm.value,
				pas->direction < 3 ? directions[pas->direction] : "?",
				pas->pedalling.value > 0.5f ? "pedalling" : "not pedalling",
				pas->over_max_cadence ? ", over max cadence" : "");
	} else if (pas->cadence_rpm.status == SIGNAL_ABSENT) {
		commands_printf("  pas:      none (no pas_a role)");
	} else {
		commands_printf("  pas:      INVALID (roles rejected or not sampled)");
	}

	const can_view_t *can = &view->can;
	if (can->torque_v.status == SIGNAL_OK) {
		commands_printf("  can:      torque %.3f V, cadence %.0f rpm, %u frames", (double)can->torque_v.value,
				(double)can->cadence_rpm.value, (unsigned)can->frames);
	} else if (can->torque_v.status == SIGNAL_ABSENT) {
		commands_printf("  can:      none (no CAN torque sensor)");
	} else {
		commands_printf("  can:      %s, %u frames",
				can->torque_v.status == SIGNAL_STALE ? "STALE" : "INVALID (malformed frame)", (unsigned)can->frames);
	}

	const torque_view_t *torque = &view->torque;
	if (torque->zero_valid) {
		commands_printf("  zero:     %.4f V (%s)", (double)torque->zero_v, torque->measured ? "measured" : "stored");
	} else if (torque->torque_nm.status != SIGNAL_ABSENT) {
		commands_printf("  zero:     unavailable");
	}
	if (torque->torque_nm.status == SIGNAL_OK) {
		commands_printf("  torque:   %.1f Nm (%s), raw %.1f Nm at %.3f V", (double)torque->torque_nm.value,
				torque->method == TORQUE_METHOD_HALF_REV ? "half rev" : "low-pass", (double)torque->raw_nm,
				(double)torque->voltage_v);
		if (torque->rider_power_w.status == SIGNAL_OK) {
			commands_printf("  rider:    %.0f W", (double)torque->rider_power_w.value);
		} else {
			commands_printf("  rider:    no cadence");
		}
	} else if (torque->torque_nm.status == SIGNAL_ABSENT) {
		commands_printf("  torque:   none (no torque_analog role or CAN sensor)");
	} else if (torque->voltage_v > 0.0f) {
		commands_printf("  torque:   INVALID at %.3f V", (double)torque->voltage_v);
	} else {
		commands_printf("  torque:   INVALID (roles rejected or not sampled, or no samples or CAN frames)");
	}

	const signal_f32_t *temp = &view->motor_temp_c;
	if (temp->status == SIGNAL_OK || temp->status == SIGNAL_STALE) {
		commands_printf("  motor:    %.1f C%s", (double)temp->value, temp->status == SIGNAL_STALE ? " STALE" : "");
	} else {
		commands_printf("  motor:    %s", temp->status == SIGNAL_ABSENT ? "ABSENT" : "INVALID");
	}
	if (view->speed_cutoff_kph.status == SIGNAL_OK) {
		commands_printf("  speed:    cutoff %.1f, display %.1f km/h%s", (double)view->speed_cutoff_kph.value,
				(double)view->speed_display_kph.value, view->wheel_sensor_lost ? ", wheel sensor lost" : "");
	} else {
		commands_printf("  speed:    INVALID%s", view->wheel_sensor_lost ? ", wheel sensor lost" : "");
	}
	const wheel_view_t *wheel = &view->wheel;
	if (wheel->speed_kph.status == SIGNAL_OK) {
		if (wheel->pulse_age_ms == WHEEL_NO_PULSE_MS) {
			commands_printf("  wheel:    %.1f km/h, no pulse yet", (double)wheel->speed_kph.value);
		} else {
			commands_printf("  wheel:    %.1f km/h, last pulse %.1f s ago, %u pulses", (double)wheel->speed_kph.value,
					(double)((float)wheel->pulse_age_ms / 1000.0f), (unsigned)wheel->pulse_count);
		}
	} else if (wheel->speed_kph.status == SIGNAL_ABSENT) {
		commands_printf("  wheel:    none (no wheel or motor_ntc_wheel role)");
	} else {
		commands_printf("  wheel:    INVALID (roles rejected or not sampled)");
	}

	const brake_view_t *brake = &view->brake;
	if (brake->braking.status == SIGNAL_OK) {
		commands_printf("  brake:    %s", brake->braking.value > 0.5f ? "braking" : "released");
	} else if (brake->braking.status == SIGNAL_ABSENT) {
		commands_printf("  brake:    none (no brake role)");
	} else {
		commands_printf("  brake:    INVALID (roles rejected or not sampled, level unknown, or analog at a rail)");
	}
	bool analog_brake = false;
	for (size_t i = 0; i < PIN_ROLES_MAX_PINS; i++) {
		analog_brake |= params.pin_role[i] == PARAMS_PIN_ROLE_BRAKE_ANALOG;
	}
	if (analog_brake) {
		commands_printf("  brake:    analog %.2f V (braking from %.2f V, released below %.2f V)",
				(double)brake->analog_v, (double)params.brake_analog_threshold_v,
				(double)(params.brake_analog_threshold_v - params.brake_analog_hysteresis_v));
	}
	commands_printf(" ");
}
