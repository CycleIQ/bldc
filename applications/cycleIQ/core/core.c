#include "core.h"
#include "motor_temp.h"

#include <math.h>
#include <string.h>

#define TICK_S (CORE_TICK_MS / 1000.0f)

static params_id_t first_invalid(const params_t *p) {
	params_id_t id;
	if (!params_validate(p, &id)) {
		return id;
	}
	// Each in range, but the lever could never release: that voltage reads as a broken wire.
	if (p->brake_analog_threshold_v - p->brake_analog_hysteresis_v < BRAKE_RAIL_MARGIN_V) {
		return PARAMS_ID_BRAKE_ANALOG_HYSTERESIS_V;
	}
	if (p->motor_temp_limit_end_c - p->motor_temp_limit_start_c < LIMITERS_TEMP_MIN_SPAN_C) {
		return PARAMS_ID_MOTOR_TEMP_LIMIT_END_C;
	}
	if (p->fet_temp_limit_end_c - p->fet_temp_limit_start_c < LIMITERS_TEMP_MIN_SPAN_C) {
		return PARAMS_ID_FET_TEMP_LIMIT_END_C;
	}
	// 1e-4 V margin so exact 0.05 V decimal spans like 3.05 - 3.00 pass in float32.
	if (p->cell_voltage_limit_start_v - p->cell_voltage_limit_end_v < LIMITERS_CELL_V_MIN_SPAN_V - 1e-4f) {
		return PARAMS_ID_CELL_VOLTAGE_LIMIT_END_V;
	}
	return PARAMS_COUNT;
}

params_id_t core_load_params(params_t *active, const params_t *own) {
	params_id_t invalid = first_invalid(own);
	if (invalid == PARAMS_COUNT) {
		*active = *own;
	} else {
		params_defaults(active);
	}
	return invalid;
}

void core_init(core_state_t *state) {
	memset(state, 0, sizeof(*state));
	ride_state_init(&state->ride);
	pas_init(&state->pas);
	torque_init(&state->torque);
	wheel_init(&state->wheel);
	brake_init(&state->brake);
	limiters_init(&state->limiters);
}

// OFF to BOOT: only the boot id survives, so that the next one differs.
static void reboot(core_state_t *state) {
	uint16_t boot_id = state->power.boot_id;
	core_init(state);
	state->power.boot_id = boot_id;
}

// A configured CAN torque sensor replaces the PAS here.
static const signal_f32_t *torque_cadence(const core_state_t *state) {
	return state->can.torque_v.status != SIGNAL_ABSENT ? &state->can.cadence_rpm : &state->pas.cadence_rpm;
}

// A configured CAN sensor is the only torque source: if it fails, torque is
// invalid even with a torque_analog pin.
static torque_input_t torque_source(const core_state_t *state, const core_inputs_t *in) {
	torque_input_t torque = { .sensor = in->sensors.torque,
		.stored_zero_v = in->stored_torque_zero_v,
		.recent_pas_edge = state->pas.recent_edge,
		.cadence_rpm = torque_cadence(state) };
	const signal_f32_t *can_v = &state->can.torque_v;
	if (can_v->status != SIGNAL_ABSENT) {
		// can_sensors already applied the timeout, so a held value counts as a sample.
		bool ok = can_v->status == SIGNAL_OK;
		torque.sensor = (analog_input_t){ .status = ok ? SIGNAL_OK : SIGNAL_INVALID,
			.fresh = ok,
			.voltage_v = can_v->value,
			.ref_v = state->can.torque_ref_v };
	}
	return torque;
}

static void sensors_step(core_state_t *state, const core_inputs_t *in) {
	const sensor_inputs_t *s = &in->sensors;
	pas_step(&state->pas, in->params, &s->pas, in->now_ms);
	can_sensors_step(&state->can, in->params, &s->can_torque, in->now_ms);
	// Kept through bad frames, so that they can't undo the hysteresis.
	if (signal_ok(&state->can.cadence_rpm, in->now_ms, SIGNAL_MAX_AGE_MS)) {
		state->can_over_max_cadence =
				pas_over_max_cadence(in->params, state->can_over_max_cadence, state->can.cadence_rpm.value);
	}
	torque_input_t torque = torque_source(state, in);
	torque_step(&state->torque, in->params, &torque, in->now_ms);
	wheel_step(&state->wheel, in->params, &s->wheel, in->now_ms);
	brake_step(&state->brake, in->params, &s->brake_analog, &s->brake_digital, in->now_ms);
	motor_temp_step(&state->motor_temp_c, in->params, &s->motor_ntc, in->now_ms);
}

// False on a bad reading from the sensor the mode needs.
static bool mode_f(const core_state_t *state, const core_inputs_t *in, float *f) {
	const params_t *p = in->params;
	const signal_f32_t *pedalling = &state->pas.pedalling;
	const signal_f32_t *torque_nm = &state->torque.torque_nm;
	mode_ride_t ride = state->ride.ride_mode;
	switch (state->ride.mode) {
	case MODE_ID_PAS:
		if (!signal_ok(pedalling, in->now_ms, SIGNAL_MAX_AGE_MS)) {
			return false;
		}
		*f = modes_pas_f(pedalling->value > 0.5f);
		return true;
	case MODE_ID_TORQUE:
		if (!signal_ok(torque_nm, in->now_ms, SIGNAL_MAX_AGE_MS)) {
			return false;
		}
		*f = modes_torque_f(
				torque_nm->value, p->torque_full_nm[ride], p->torque_deadband_nm[ride], p->torque_exponent[ride]);
		return true;
	default: return false;
	}
}

// A configured brake that can't be read counts as braking.
static bool is_braking(const signal_f32_t *braking, uint32_t now_ms) {
	if (braking->status == SIGNAL_ABSENT) {
		return false;
	}
	return !signal_ok(braking, now_ms, SIGNAL_MAX_AGE_MS) || braking->value > 0.5f;
}

static fault_snapshot_t fault_snapshot(const core_state_t *state, const core_inputs_t *in) {
	const signal_f32_t *speed_kph = &state->speed.speed_cutoff_kph;
	return (fault_snapshot_t){ .uptime_s = in->now_ms / 1000U,
		.speed_kph = signal_ok(speed_kph, in->now_ms, SIGNAL_MAX_AGE_MS) ? speed_kph->value : NAN,
		.current_a = in->motor_current_a,
		.vesc_fault = in->vesc_fault };
}

static void find_faults(core_state_t *state, const core_inputs_t *in) {
	faults_inputs_t faults_in = { .snapshot = fault_snapshot(state, in),
		.now_ms = in->now_ms,
		.mode = state->ride.mode,
		.check_sensors = state->ride.mode_picked,
		.assisting = state->assisting,
		.pedalling = state->pas.pedalling,
		.torque_nm = state->torque.torque_nm,
		.raw_torque_nm = state->torque.raw_nm,
		.torque_needs_zero = state->torque.needs_zero,
		.cadence_rpm = *torque_cadence(state),
		.braking = state->brake.braking,
		.hall = in->hall };
	faults_step(&state->faults, in->params, &faults_in, CORE_TICK_MS);
}

static bool hall_selftest_done(const core_state_t *state, const core_inputs_t *in) {
	if (in->hall.mode == HALL_MODE_NONE) {
		return true;
	}
	if ((state->faults.bits & (uint16_t)(1U << FAULT_HALL)) != 0) {
		return true;
	}
	return state->faults.hall_seen_good && state->faults.hall_bad_ms == 0 && faults_hall_ok(&in->hall);
}

static bool torque_unloaded(const core_state_t *state) {
	return (state->torque_unloaded_mask & (uint8_t)(1U << state->ride.ride_mode)) != 0;
}

static void update_torque_unloaded(core_state_t *state, const core_inputs_t *in) {
	if (!signal_ok(&state->torque.torque_nm, in->now_ms, SIGNAL_MAX_AGE_MS)) {
		return;
	}
	uint8_t was = state->torque_unloaded_mask;
	for (uint8_t ride = 0; ride < MODE_RIDE_COUNT; ride++) {
		if (state->torque.raw_nm <= in->params->torque_deadband_nm[ride]) {
			state->torque_unloaded_mask |= (uint8_t)(1U << ride);
		}
	}
	uint8_t active = (uint8_t)(1U << state->ride.ride_mode);
	if ((was & active) == 0 && (state->torque_unloaded_mask & active) != 0) {
		// Drop any pre-unlock smoothing tail so lifting a held foot never lurches forward.
		torque_reseed(&state->torque, torque_cadence(state), in->now_ms);
	}
}

static core_bound_t find_cut(const core_state_t *state, const core_inputs_t *in) {
	if (state->faults.bits != 0) {
		return CORE_BOUND_FAULT;
	}
	// VESC ignores commands for a while after a fault. Without the reset, assist would come back in one step.
	if (in->vesc_fault != 0) {
		return CORE_BOUND_VESC_FAULT;
	}
	if (!core_drive_allowed(in)) {
		return CORE_BOUND_DRIVE_GATE;
	}
	if (!state->ride.mode_picked) {
		return CORE_BOUND_NOT_READY;
	}
	if (is_braking(&state->brake.braking, in->now_ms)) {
		return CORE_BOUND_BRAKE;
	}
	// A CAN sensor that went silent over the maximum must not keep a working PAS cut.
	bool can_over = state->can_over_max_cadence && signal_ok(&state->can.cadence_rpm, in->now_ms, SIGNAL_MAX_AGE_MS);
	if (state->pas.over_max_cadence || can_over) {
		return CORE_BOUND_MAX_CADENCE;
	}
	if (state->ride.mode == MODE_ID_TORQUE && !torque_unloaded(state)) {
		return CORE_BOUND_TORQUE_UNLOAD;
	}
	return CORE_BOUND_NONE;
}

static void reset_assist(core_state_t *state) {
	state->ramped = (assist_currents_t){ 0 };
	state->batt_limit = (batt_limit_state_t){ 0 };
}

static core_assist_t assist_pipeline(core_state_t *state, const core_inputs_t *in, float battery_current_max_a) {
	// Run every tick so hysteresis keeps tracking through cuts and at rest.
	limiters_inputs_t lim_in = {
		.motor_temp_c = state->motor_temp_c,
		.now_ms = in->now_ms,
		.fet_temp_c = in->fet_temp_c,
		.battery_voltage_v = in->battery_voltage_v,
	};
	limiters_output_t lim = limiters_step(&state->limiters, in->params, &lim_in);

	core_assist_t out = {
		.limiter_scale = lim.scale,
		.reason = lim.reason,
		.bound = find_cut(state, in),
	};
	if (out.bound != CORE_BOUND_NONE) {
		reset_assist(state);
		return out;
	}

	const signal_f32_t *speed_kph = &state->speed.speed_cutoff_kph;
	float speed_limit_kph = ride_state_speed_limit_kph(&state->ride, in->params);
	float fade = 1.0f;
	float scale = 0.0f;
	if (!batt_limit_readings_ok(in->duty, in->battery_current_a) ||
			!limiters_readings_ok(in->fet_temp_c, in->battery_voltage_v)) {
		out.bound = CORE_BOUND_VESC_READING;
	} else if (!signal_ok(speed_kph, in->now_ms, SIGNAL_MAX_AGE_MS)) {
		out.bound = CORE_BOUND_SPEED;
	} else if (!mode_f(state, in, &out.f)) {
		out.bound = CORE_BOUND_MODE_SENSOR;
	} else {
		fade = speed_limit_kph == 0.0f ? 1.0f : assist_fade(speed_kph->value, speed_limit_kph);
		scale = out.f * fade;
	}

	const ride_state_t *ride = &state->ride;
	assist_gear_t gear = assist_gear(in->params, ride->mode, ride->ride_mode, ride->gear);
	if (power_limp_home(&state->power, in->params)) {
		assist_gear_t limp_home = assist_gear(in->params, ride->mode, ride->ride_mode, in->params->limp_home_gear);
		gear = assist_gear_at_most(gear, &limp_home);
	}
	assist_currents_t caps = { .phase_a = in->motor_current_max_a, .battery_a = battery_current_max_a };
	bool battery_capped = assist_step(&state->ramped, &gear, scale, &caps, TICK_S);
	assist_currents_t limited = {
		.phase_a = state->ramped.phase_a * lim.scale,
		.battery_a = state->ramped.battery_a * lim.scale,
	};
	out.target = limited;

	if (state->ride.gear > 0 && out.f > 0.0f && fade < lim.scale) {
		out.reason = LIMIT_REASON_SPEED;
	}

	bool zero_target = limited.phase_a == 0.0f && limited.battery_a == 0.0f;
	if (out.bound == CORE_BOUND_VESC_READING || zero_target) {
		state->batt_limit = (batt_limit_state_t){ 0 };
	}
	if (out.bound != CORE_BOUND_NONE || zero_target) {
		return out; // on a bad speed or mode sensor the battery loop pauses and keeps its state
	}

	batt_limit_inputs_t loop = { .phase_target_a = limited.phase_a,
		.battery_target_a = limited.battery_a,
		.duty = in->duty,
		.overmod_factor = in->overmod_factor,
		.battery_current_a = in->battery_current_a };
	batt_limit_output_t batt = batt_limit_step(&state->batt_limit, in->params, &loop, TICK_S);
	out.command_a = batt.phase_a;
	out.bound = batt.battery_bound ? CORE_BOUND_BATTERY : CORE_BOUND_PHASE;
	if (out.f > 0.0f && out.reason == LIMIT_REASON_NONE && battery_capped && batt.battery_bound) {
		out.reason = LIMIT_REASON_BATTERY;
	}
	return out;
}

// Protocol v1, "When the ESC accepts a command".
static ride_permissions_t ride_permissions(power_state_t state) {
	bool starting = state == POWER_BOOT || state == POWER_SELFTEST;
	return (ride_permissions_t){ .ready = state == POWER_READY,
		.allow_mountain = starting || state == POWER_READY,
		.allow_normal = state != POWER_OFF };
}

void core_step(core_state_t *state, const core_inputs_t *inputs, core_outputs_t *outputs) {
	memset(outputs, 0, sizeof(*outputs));
	if (power_wakes(&state->power, inputs->display_heartbeat, inputs->display_off)) {
		reboot(state);
	}

	sensors_step(state, inputs);
	speed_step(&state->speed, inputs->params, inputs->erpm, &state->wheel, inputs->now_ms);
	outputs->store_torque_zero = state->torque.zero.store;
	outputs->torque_zero_v = state->torque.zero.zero_v;

	outputs->motor_temp_override_c =
			motor_temp_override_c(&state->motor_temp_c, inputs->params, inputs->now_ms, inputs->motor_cutoff_c);

	ride_state_inputs_t ride_in = { .now_ms = inputs->now_ms,
		.heartbeat = inputs->display_heartbeat,
		.pedalling = state->pas.pedalling,
		.torque_nm = state->torque.torque_nm,
		.torque_zero_valid = state->torque.zero.zero_valid,
		.torque_zero_boot_done = state->torque.zero.boot_done,
		.torque_needs_zero = state->torque.needs_zero,
		.braking = state->brake.braking,
		.has_stored_last_mode = inputs->has_stored_last_mode,
		.stored_last_mode = inputs->stored_last_mode };
	if (ride_state_step(&state->ride, inputs->params, &ride_in, CORE_TICK_MS)) {
		fault_snapshot_t snapshot = fault_snapshot(state, inputs);
		faults_latch(&state->faults, FAULT_INPUT, &snapshot);
	}

	power_inputs_t power_in = { .now_ms = inputs->now_ms,
		.heartbeat = inputs->display_heartbeat,
		.off = inputs->display_off,
		.selftest_done = state->ride.mode_picked && hall_selftest_done(state, inputs),
		.previous_boot_id = inputs->previous_boot_id };
	outputs->save_state = power_step(&state->power, inputs->params, &power_in);
	bool allowed = power_allows_assist(&state->power, inputs->params);
	if (allowed && !state->assist_allowed) {
		reset_assist(state); // the unapplied command may be at full current
	}
	state->assist_allowed = allowed;

	ride_permissions_t perms = ride_permissions(state->power.state);
	outputs->ride_result = ride_state_request(&state->ride, &inputs->ride_request, &perms);
	update_torque_unloaded(state, inputs);

	outputs->battery_current_max_a = ride_state_battery_current_max_a(&state->ride, inputs->params);
	find_faults(state, inputs);
	outputs->assist = assist_pipeline(state, inputs, outputs->battery_current_max_a);
	if (core_check_output(state, outputs, inputs->motor_current_max_a)) {
		fault_snapshot_t snapshot = fault_snapshot(state, inputs);
		faults_latch(&state->faults, FAULT_OUTPUT, &snapshot);
	}
	outputs->phase_current_a = allowed ? outputs->assist.command_a : 0.0f;
	outputs->power_state = power_reported_state(&state->power, state->faults.bits != 0);
	state->assisting = outputs->phase_current_a > 0.0f;
}

bool core_drive_allowed(const core_inputs_t *inputs) {
	return inputs->invalid_param == PARAMS_COUNT && !inputs->app_output_disabled && inputs->timeout_ms > 0 &&
			inputs->timeout_ms <= CORE_TIMEOUT_MAX_MS && inputs->timeout_brake_current_a == 0.0f &&
			inputs->overmod_factor >= CORE_OVERMOD_FACTOR_MIN && inputs->overmod_factor <= CORE_OVERMOD_FACTOR_MAX;
}

bool core_check_output(core_state_t *state, core_outputs_t *outputs, float max_current_a) {
	// Written so a NaN command or limit fails. 0 passes whatever the limit.
	float current_a = outputs->assist.command_a;
	bool ok = isfinite(current_a) && current_a >= 0.0f &&
			(current_a == 0.0f || (isfinite(max_current_a) && current_a <= max_current_a));
	outputs->output_fault = !ok;
	if (outputs->output_fault) {
		outputs->assist.command_a = 0.0f;
		outputs->assist.bound = CORE_BOUND_OUTPUT_FAULT;
		reset_assist(state);
		limiters_clear_invalid(&state->limiters);
	}
	return outputs->output_fault;
}
