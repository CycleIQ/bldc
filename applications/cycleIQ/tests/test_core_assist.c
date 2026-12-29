// Scenarios for the assist pipeline in core_step(): pedals in, command out,
// with VESC's current equation closing the loop. The display never goes silent;
// test_core_power.c covers that.
#include "test.h"

#include "core/core.h"
#include "scenario.h"

#include <stdint.h>

#define ERPM_PER_KPH (36.0f / (0.00006f * 2200.0f)) // the default pole pairs and wheel
#define RAMP_A_PER_TICK 0.04f                       // the default 40 A/s
#define TORQUE_ZERO_V 1.5f
#define NOT_HELD_A 1000.0f

typedef struct {
	params_t p;
	scenario_t sc;
	float cadence_rpm;      // on the PAS pins; 0 stops the crank
	uint32_t next_pulse_us; // until the next PAS pulse
	uint32_t pulse_age_us;
	// The motor: battery current = modulation x phase current x (1 + model_error).
	float model_error;
	float lag_ms;
	float noise_a; // peak to peak, on the reading only
	float held_a;  // VESC holds the phase current here
	float battery_a;
	uint32_t seed;
	uint32_t bad_ticks; // ticks that broke what must hold on every tick
} ride_t;

static const float duty_low = 0.1f; // the phase target binds
static const float duty_mid = 0.6f; // the battery target binds

// 60 rpm on a 1-wire PAS, no other sensor, 10 km/h.
static void ride_init(ride_t *r, float duty) {
	*r = (ride_t){ .cadence_rpm = 60.0f, .pulse_age_us = INPUT_NO_PULSE, .held_a = NOT_HELD_A, .seed = 42 };
	params_defaults(&r->p);
	scenario_init(&r->sc, UINT32_MAX - 1000); // crosses the wrap
	core_inputs_t *in = &r->sc.inputs;
	in->params = &r->p;
	in->invalid_param = PARAMS_COUNT;
	in->timeout_ms = CORE_TIMEOUT_MAX_MS;
	in->motor_current_max_a = 50.0f;
	in->overmod_factor = 1.0f;
	in->duty = duty;
	in->erpm = 10.0f * ERPM_PER_KPH;
	in->fet_temp_c = 25.0f;
	in->battery_voltage_v = 48.0f;
	in->sensors.pas.status = SIGNAL_OK;
}

static void step_pas(ride_t *r) {
	pulse_input_t *pas = &r->sc.inputs.sensors.pas;
	pas->forward_pulses = 0;
	if (r->cadence_rpm > 0.0f) {
		uint32_t period_us = (uint32_t)(60e6f / (r->cadence_rpm * (float)r->p.pas_magnets));
		if (r->next_pulse_us <= 1000) {
			pas->forward_pulses = 1;
			pas->period_us = period_us;
			r->pulse_age_us = 0;
			r->next_pulse_us += period_us;
		} else {
			r->pulse_age_us += r->pulse_age_us == INPUT_NO_PULSE ? 0 : 1000;
		}
		r->next_pulse_us -= 1000;
	} else if (r->pulse_age_us != INPUT_NO_PULSE) {
		r->pulse_age_us += 1000;
	}
	pas->age_us = r->pulse_age_us;
}

static void step_motor(ride_t *r) {
	core_inputs_t *in = &r->sc.inputs;
	const core_outputs_t *out = &r->sc.outputs;
	float phase_a = fminf(out->phase_current_a, r->held_a);
	float modulation = 0.8660254f * in->overmod_factor * fabsf(in->duty);
	// VESC limits the battery current it measures, on every FOC cycle.
	float battery_a = fminf(phase_a * modulation * (1.0f + r->model_error), out->battery_current_max_a);
	r->battery_a += (battery_a - r->battery_a) / (1.0f + r->lag_ms);
	r->seed = r->seed * 1664525u + 1013904223u;
	in->battery_current_a = r->battery_a + r->noise_a * ((float)(r->seed >> 16) / 65535.0f - 0.5f);
}

static void ride_inputs(scenario_t *sc, uint32_t elapsed_ms, void *ctx) {
	sc->inputs.display_heartbeat = sc->ticks % 100 == 0;
	(void)elapsed_ms;
	step_pas(ctx);
	step_motor(ctx);
}

static void ride_check(scenario_t *sc, uint32_t elapsed_ms, void *ctx) {
	(void)elapsed_ms;
	ride_t *r = ctx;
	const core_outputs_t *out = &sc->outputs;
	bool cut = out->assist.bound != CORE_BOUND_PHASE && out->assist.bound != CORE_BOUND_BATTERY;
	bool ready = sc->state.power.state == POWER_READY; // from the second tick or so, for good
	bool ok = out->phase_current_a == (ready ? out->assist.command_a : 0.0f) && out->assist.command_a >= 0.0f &&
			out->assist.command_a <= sc->inputs.motor_current_max_a &&
			out->output_fault == (out->assist.bound == CORE_BOUND_OUTPUT_FAULT) &&
			(!cut || out->assist.command_a == 0.0f) &&
			out->battery_current_max_a == ride_state_battery_current_max_a(&sc->state.ride, &r->p);
	r->bad_ticks += ok ? 0 : 1;
}

static void run(ride_t *r, uint32_t duration_ms) {
	scenario_run(&r->sc, duration_ms, ride_inputs, ride_check, r);
	CHECK(r->bad_ticks == 0);
}

static ride_result_t send_request(ride_t *r, ride_req_type_t type, uint8_t value) {
	r->sc.inputs.ride_request = (ride_request_t){ .type = type, .value = value };
	run(r, 1);
	ride_result_t res = r->sc.outputs.ride_result;
	r->sc.inputs.ride_request = (ride_request_t){ 0 };
	return res;
}

static const core_assist_t *assist(const ride_t *r) {
	return &r->sc.outputs.assist;
}

// The last tick was 0 for this reason, with the ramp reset: assist restarts from 0.
static void check_cut(const ride_t *r, core_bound_t reason) {
	CHECK(assist(r)->bound == reason);
	CHECK(assist(r)->command_a == 0.0f);
	CHECK(r->sc.state.ramped.phase_a == 0.0f && r->sc.state.ramped.battery_a == 0.0f);
	CHECK(r->sc.state.batt_limit.integral == 0.0f && !r->sc.state.batt_limit.filter_ready);
}

static void check_ramps_from_0(ride_t *r) {
	run(r, 1);
	CHECK_NEAR(assist(r)->target.phase_a, RAMP_A_PER_TICK, 1e-5);
	CHECK(assist(r)->command_a > 0.0f && assist(r)->command_a <= RAMP_A_PER_TICK * 1.0001f);
	run(r, 99);
	CHECK_NEAR(assist(r)->target.phase_a, 100.0f * RAMP_A_PER_TICK, 1e-3);
	run(r, 900);
}

// Bike with a torque sensor instead of the PAS, its zero stored, no smoothing.
static void use_torque(ride_t *r, float torque_nm) {
	core_inputs_t *in = &r->sc.inputs;
	in->sensors.pas.status = SIGNAL_ABSENT;
	in->stored_torque_zero_v = TORQUE_ZERO_V;
	r->p.torque_filter_ms = 0;
	in->sensors.torque = (analog_input_t){ .status = SIGNAL_OK,
		.fresh = true,
		.voltage_v = TORQUE_ZERO_V + torque_nm / r->p.torque_slope_nm_per_v,
		.ref_v = 3.3f };
}

static void set_torque(ride_t *r, float torque_nm) {
	r->sc.inputs.sensors.torque.voltage_v = TORQUE_ZERO_V + torque_nm / r->p.torque_slope_nm_per_v;
}

static void bafang_frame_mv(ride_t *r, uint16_t torque_mv, float cadence_rpm) {
	r->sc.inputs.sensors.can_torque = (can_frame_input_t){ .fresh = true,
		.len = 4,
		.data = { (uint8_t)(torque_mv & 0xFFU), (uint8_t)(torque_mv >> 8), (uint8_t)cadence_rpm, 0x01 } };
}

static void bafang_frame(ride_t *r, float cadence_rpm) {
	bafang_frame_mv(r, 1500, cadence_rpm); // 1.5 V = 75 Nm above 0.75 V zero
}

// One unloaded tick at BOOT so tests that check riding behaviour aren't held by the startup unload gate.
static void unload_torque_once(ride_t *r) {
	float v = r->sc.inputs.sensors.torque.voltage_v;
	set_torque(r, 0.0f);
	run(r, 1);
	r->sc.inputs.sensors.torque.voltage_v = v;
}

static void unload_can_torque_once(ride_t *r) {
	bafang_frame_mv(r, 750, 0.0f); // 0.75 V, the zero
	run(r, 1);
}

static void test_pedalling_ramps_to_the_gear_current(void) {
	ride_t r;
	ride_init(&r, duty_low);
	uint32_t ticks = 0;
	while (assist(&r)->f == 0.0f && ticks < 1000) {
		CHECK(assist(&r)->bound == CORE_BOUND_NONE);
		run(&r, 1);
		ticks++;
	}
	CHECK(ticks < 400); // the 9 start pulses at 36 per second
	CHECK_NEAR(assist(&r)->command_a, RAMP_A_PER_TICK, 1e-5);
	run(&r, 99);
	CHECK_NEAR(assist(&r)->command_a, 4.0, 1e-3);
	run(&r, 100);
	CHECK(assist(&r)->command_a == 6.0f && assist(&r)->bound == CORE_BOUND_PHASE);
	CHECK(assist(&r)->f == 1.0f && assist(&r)->target.phase_a == 6.0f && assist(&r)->target.battery_a == 2.0f);

	r.cadence_rpm = 0.0f; // stopping ramps down
	ticks = 0;
	while (assist(&r)->f == 1.0f && ticks < 1000) {
		run(&r, 1);
		ticks++;
	}
	CHECK(ticks <= r.p.pas_stop_delay_ms + 1u);
	CHECK_NEAR(assist(&r)->command_a, 6.0f - RAMP_A_PER_TICK, 1e-4);
	run(&r, 300);
	CHECK(assist(&r)->command_a == 0.0f && assist(&r)->bound == CORE_BOUND_NONE);
	CHECK(!r.sc.state.batt_limit.filter_ready);
}

static void test_battery_current_settles(void) {
	const float errors[] = { -0.1f, 0.0f, 0.1f };
	const float factors[] = { 1.0f, 1.25f, 1.5f };
	const float duties[] = { -0.3f, 0.6f, 0.95f };
	for (unsigned i = 0; i < 27; i++) {
		ride_t r;
		ride_init(&r, duties[i % 3]);
		r.sc.inputs.overmod_factor = factors[i / 3 % 3];
		r.model_error = errors[i / 9];
		r.lag_ms = 5.0f;
		r.noise_a = 1.0f;
		r.p.normal_pas_gear_phase_a[0] = 50.0f;
		r.p.normal_pas_gear_battery_a[0] = 10.0f;
		run(&r, 3000);
		for (int tick = 0; tick < 500; tick++) {
			run(&r, 1);
			CHECK(assist(&r)->bound == CORE_BOUND_BATTERY);
			CHECK_NEAR(r.battery_a, 10.0, 0.3);
		}
	}
}

// VESC's own limits hold the current down for a while, then let go.
static float peak_after_hold_a(float model_error, float target_a) {
	ride_t r;
	ride_init(&r, duty_mid);
	r.p.region = PARAMS_REGION_US_CLASS1; // 15 A regional cap so 10 A target has overshoot headroom
	r.model_error = model_error;
	r.p.normal_pas_gear_phase_a[0] = 50.0f;
	r.p.normal_pas_gear_battery_a[0] = target_a;
	run(&r, 2000);
	r.held_a = 5.0f;
	run(&r, 1000);
	CHECK(r.battery_a < 0.5f * target_a);
	r.held_a = NOT_HELD_A;
	float peak_a = 0.0f;
	for (int tick = 0; tick < 1000; tick++) {
		run(&r, 1);
		peak_a = fmaxf(peak_a, r.battery_a);
	}
	CHECK_NEAR(r.battery_a, target_a, 0.02f * target_a);
	return peak_a;
}

static void test_overshoot_after_vesc_held_the_current(void) {
	float exact_a = peak_after_hold_a(0.0f, 10.0f);
	CHECK(exact_a > 11.0f && exact_a <= 12.001f);
	float high_a = peak_after_hold_a(0.1f, 10.0f);
	CHECK(high_a > exact_a && high_a <= 13.201f);
	CHECK(peak_after_hold_a(-0.1f, 10.0f) <= 12.0f);
	// At the pack's cap, VESC's own limit holds the overshoot.
	for (int i = -1; i <= 1; i++) {
		CHECK(peak_after_hold_a(0.1f * (float)i, 15.0f) <= 15.0f);
	}
}

static void test_mountain_gear_5_stops_at_vescs_limit(void) {
	ride_t r;
	ride_init(&r, duty_low);
	CHECK(send_request(&r, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN) == RIDE_RESULT_APPLIED);
	for (int i = 0; i < 4; i++) {
		CHECK(send_request(&r, RIDE_REQ_GEAR_UP, 0) == RIDE_RESULT_APPLIED);
	}
	CHECK(r.sc.state.ride.gear == 5 && r.sc.state.ride.ride_mode == MODE_RIDE_MOUNTAIN);
	run(&r, 3000);
	CHECK(assist(&r)->command_a == 50.0f && assist(&r)->bound == CORE_BOUND_PHASE);
	CHECK(assist(&r)->target.battery_a == 15.0f); // the pack's cap (Mountain ignores EU's 10 A cap)
	CHECK(r.sc.outputs.battery_current_max_a == 15.0f);
	CHECK(r.sc.state.faults.bits == 0);

	r.p.battery_current_max_a = 8.0f; // live, and at once
	run(&r, 1);
	CHECK(assist(&r)->target.battery_a == 8.0f && r.sc.outputs.battery_current_max_a == 8.0f);
	r.sc.inputs.motor_current_max_a = 20.0f;
	run(&r, 1);
	CHECK(assist(&r)->command_a == 20.0f && r.sc.state.faults.bits == 0);
}

static void test_brake_cuts_and_restarts_the_ramp(void) {
	ride_t r;
	ride_init(&r, duty_low);
	brake_levers_input_t *brake = &r.sc.inputs.sensors.brake_digital;
	*brake = (brake_levers_input_t){ .status = SIGNAL_OK, .count = 1, .level = { INPUT_LEVEL_HIGH } };
	run(&r, 2000);
	CHECK(assist(&r)->command_a == 6.0f);
	brake->level[0] = INPUT_LEVEL_LOW;
	run(&r, 1);
	check_cut(&r, CORE_BOUND_BRAKE);
	brake->level[0] = INPUT_LEVEL_HIGH;
	check_ramps_from_0(&r);

	// A configured brake that can't be read counts as braking.
	brake->level[0] = INPUT_LEVEL_UNKNOWN;
	for (int tick = 0; tick < 500; tick++) {
		run(&r, 1);
		check_cut(&r, CORE_BOUND_BRAKE);
	}
	brake->level[0] = INPUT_LEVEL_HIGH;
	check_ramps_from_0(&r);
	brake->status = SIGNAL_INVALID;
	run(&r, 1);
	check_cut(&r, CORE_BOUND_BRAKE);
}

static void test_drive_gate_cuts(void) {
	ride_t r;
	ride_init(&r, duty_low);
	run(&r, 2000);
	r.sc.inputs.app_output_disabled = true;
	run(&r, 1);
	check_cut(&r, CORE_BOUND_DRIVE_GATE);
	r.sc.inputs.app_output_disabled = false;
	check_ramps_from_0(&r);
	r.sc.inputs.overmod_factor = NAN;
	run(&r, 1);
	check_cut(&r, CORE_BOUND_DRIVE_GATE);
}

static void test_maximum_cadence_cuts(void) {
	ride_t r;
	ride_init(&r, duty_low);
	run(&r, 2000);
	r.cadence_rpm = 160.0f;
	run(&r, 500);
	check_cut(&r, CORE_BOUND_MAX_CADENCE);
	r.cadence_rpm = 145.0f; // inside the hysteresis
	run(&r, 500);
	check_cut(&r, CORE_BOUND_MAX_CADENCE);
	r.cadence_rpm = 130.0f;
	run(&r, 1000);
	CHECK(assist(&r)->command_a == 6.0f);
}

// Bike with a CAN torque sensor instead of the PAS, at full torque.
static void use_can_torque(ride_t *r) {
	use_torque(r, 0.0f);
	r->sc.inputs.sensors.torque.status = SIGNAL_ABSENT;
	r->p.can_torque_sensor = PARAMS_CAN_TORQUE_SENSOR_BAFANG;
	r->p.torque_slope_nm_per_v = 100.0f;
	r->sc.inputs.stored_torque_zero_v = 0.75f; // the frame says 1.5 V
}

static void test_maximum_cadence_cuts_from_a_can_sensor(void) {
	ride_t r;
	ride_init(&r, duty_low);
	use_can_torque(&r);
	unload_can_torque_once(&r);
	const struct {
		float cadence_rpm;
		bool cut;
	} steps[] = { { 90.0f, false }, { 150.0f, false }, { 151.0f, true }, { 141.0f, true }, { 140.0f, false } };
	for (unsigned i = 0; i < sizeof(steps) / sizeof(steps[0]); i++) {
		bafang_frame(&r, steps[i].cadence_rpm);
		run(&r, 1);
		if (steps[i].cut) {
			check_cut(&r, CORE_BOUND_MAX_CADENCE);
		}
		bafang_frame(&r, steps[i].cadence_rpm);
		run(&r, 1000);
		CHECK((assist(&r)->bound == CORE_BOUND_MAX_CADENCE) == steps[i].cut);
		CHECK(assist(&r)->command_a == (steps[i].cut ? 0.0f : 6.0f));
	}
}

static void test_bad_can_frames_dont_end_the_cadence_cut(void) {
	for (int silent = 0; silent < 2; silent++) {
		ride_t r;
		ride_init(&r, duty_low);
		use_can_torque(&r);
		unload_can_torque_once(&r);
		can_frame_input_t *frame = &r.sc.inputs.sensors.can_torque;
		bafang_frame(&r, 151.0f);
		run(&r, 100);
		check_cut(&r, CORE_BOUND_MAX_CADENCE);
		if (silent) {
			frame->fresh = false;
		} else {
			frame->len = 3;
		}
		run(&r, 100);
		CHECK(r.sc.state.can.cadence_rpm.status == (silent ? SIGNAL_STALE : SIGNAL_INVALID));
		CHECK(assist(&r)->command_a == 0.0f && assist(&r)->bound == CORE_BOUND_MODE_SENSOR);
		bafang_frame(&r, 145.0f); // inside the hysteresis
		run(&r, 100);
		check_cut(&r, CORE_BOUND_MAX_CADENCE);
		bafang_frame(&r, 140.0f);
		run(&r, 1);
		CHECK_NEAR(assist(&r)->command_a, 0.08, 1e-5); // from 0, at TORQUE's 80 A/s
	}
}

static void test_silent_can_sensor_doesnt_keep_a_working_pas_cut(void) {
	ride_t r;
	ride_init(&r, duty_low);
	use_can_torque(&r);
	r.sc.inputs.sensors.pas.status = SIGNAL_OK;
	bafang_frame(&r, 151.0f);
	run(&r, 1000);
	check_cut(&r, CORE_BOUND_MAX_CADENCE);
	r.sc.inputs.sensors.can_torque.fresh = false;
	run(&r, 1000);
	CHECK(assist(&r)->command_a == 6.0f);
}

static void test_assist_fades_at_the_limit(void) {
	const struct {
		float speed_kph;
		float command_a;
	} steps[] = { { 22.9f, 6.0f }, { 24.0f, 3.0f }, { 24.5f, 1.5f }, { 25.1f, 0.0f }, { 40.0f, 0.0f },
		{ 10.0f, 6.0f } };
	ride_t r;
	ride_init(&r, duty_low);
	run(&r, 1000);
	for (unsigned i = 0; i < sizeof(steps) / sizeof(steps[0]); i++) {
		r.sc.inputs.erpm = steps[i].speed_kph * ERPM_PER_KPH;
		run(&r, 500);
		CHECK_NEAR(assist(&r)->command_a, steps[i].command_a, 0.001);
	}
}

static void test_unknown_speed_gives_0_while_it_lasts(void) {
	ride_t r;
	ride_init(&r, duty_low);
	run(&r, 2000);
	r.sc.inputs.erpm = NAN;
	for (int tick = 0; tick < 20; tick++) {
		run(&r, 1);
		CHECK(assist(&r)->command_a == 0.0f && assist(&r)->f == 0.0f && assist(&r)->bound == CORE_BOUND_SPEED);
	}
	r.sc.inputs.erpm = 10.0f * ERPM_PER_KPH;
	run(&r, 1);
	CHECK_NEAR(assist(&r)->command_a, 6.0f - 19.0f * RAMP_A_PER_TICK, 1e-3); // ran down underneath
}

static void test_torque_needs_no_cadence(void) {
	ride_t r;
	ride_init(&r, duty_low);
	use_torque(&r, 22.0f); // half of 40 Nm above the 2 Nm deadband
	unload_torque_once(&r);
	run(&r, 1000);
	CHECK_NEAR(assist(&r)->f, 0.5, 1e-3);
	CHECK_NEAR(assist(&r)->command_a, 3.0, 0.01);
}

static void test_one_tick_torque_dropout_costs_one_tick(void) {
	ride_t r;
	ride_init(&r, duty_mid);
	use_torque(&r, 60.0f);
	r.p.normal_torque_gear_phase_a[0] = 50.0f;
	r.p.normal_torque_gear_battery_a[0] = 10.0f;
	r.model_error = 0.1f; // so the trim has something to lose
	unload_torque_once(&r);
	run(&r, 3000);
	float before_a = assist(&r)->command_a;
	CHECK(assist(&r)->bound == CORE_BOUND_BATTERY);

	r.sc.inputs.sensors.torque.status = SIGNAL_INVALID;
	run(&r, 1);
	CHECK(assist(&r)->command_a == 0.0f && assist(&r)->bound == CORE_BOUND_MODE_SENSOR);
	r.sc.inputs.sensors.torque.status = SIGNAL_OK;
	run(&r, 1);
	CHECK_NEAR(assist(&r)->command_a, before_a, 0.05f * before_a);
	for (int tick = 0; tick < 500; tick++) {
		run(&r, 1);
		CHECK(r.battery_a < 10.5f);
	}
	CHECK_NEAR(assist(&r)->command_a, before_a, 0.01f * before_a);
}

static void test_failed_pas_never_switches_to_torque(void) {
	ride_t r;
	ride_init(&r, duty_low);
	use_torque(&r, 60.0f);
	r.sc.inputs.sensors.pas.status = SIGNAL_OK;
	run(&r, 2000);
	CHECK(assist(&r)->command_a == 6.0f);
	r.sc.inputs.sensors.pas.status = SIGNAL_INVALID;
	for (uint32_t tick = 1; tick <= 3000; tick++) {
		run(&r, 1);
		CHECK(assist(&r)->command_a == 0.0f);
		CHECK(assist(&r)->bound == (tick < r.p.sensor_fault_time_ms ? CORE_BOUND_MODE_SENSOR : CORE_BOUND_FAULT));
	}
	CHECK(r.sc.state.torque.torque_nm.status == SIGNAL_OK);

	// A PAS already dead at power-on falls back to TORQUE at mode pick with no fault.
	ride_init(&r, duty_low);
	use_torque(&r, 0.0f);
	r.sc.inputs.sensors.pas.status = SIGNAL_INVALID;
	run(&r, r.p.sensor_fault_time_ms);
	CHECK(assist(&r)->command_a == 0.0f && assist(&r)->bound == CORE_BOUND_NOT_READY);
	run(&r, 1);
	CHECK(r.sc.state.ride.mode_picked && r.sc.state.ride.mode == MODE_ID_TORQUE);
	CHECK(r.sc.state.faults.bits == 0);
	set_torque(&r, 60.0f);
	run(&r, 500);
	CHECK(assist(&r)->command_a == 6.0f && r.sc.state.faults.bits == 0);
}

static void test_no_sensor_gives_0(void) {
	ride_t r;
	ride_init(&r, duty_low);
	r.sc.inputs.sensors.pas.status = SIGNAL_ABSENT;
	run(&r, 1000);
	CHECK(assist(&r)->command_a == 0.0f && assist(&r)->bound == CORE_BOUND_FAULT);
	CHECK(r.sc.state.faults.bits == (1U << FAULT_INPUT) && r.sc.state.faults.log_count == 1);
}

static void step_bad_reading(ride_t *r, float duty, float battery_current_a) {
	step_pas(r);
	float good_duty = r->sc.inputs.duty;
	r->sc.inputs.duty = duty;
	r->sc.inputs.battery_current_a = battery_current_a;
	scenario_run(&r->sc, 1, NULL, ride_check, r);
	r->sc.inputs.duty = good_duty;
}

static void test_bad_vesc_reading_gives_0_and_resets_the_loop(void) {
	const float bad[][2] = { { NAN, 2.0f }, { 1.1f, 2.0f }, { 0.6f, NAN }, { 0.6f, -INFINITY } };
	ride_t r;
	ride_init(&r, duty_mid);
	r.model_error = 0.1f;
	run(&r, 3000);
	for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		CHECK(assist(&r)->bound == CORE_BOUND_BATTERY && r.sc.state.batt_limit.integral != 0.0f);
		step_bad_reading(&r, bad[i][0], bad[i][1]);
		CHECK(assist(&r)->command_a == 0.0f && assist(&r)->bound == CORE_BOUND_VESC_READING);
		CHECK(r.sc.state.batt_limit.integral == 0.0f && !r.sc.state.batt_limit.filter_ready);
		CHECK_NEAR(r.sc.state.ramped.phase_a, 6.0f - RAMP_A_PER_TICK, 1e-4); // runs down, no reset
		run(&r, 1000);
	}
	CHECK(r.sc.state.faults.bits == 0);
}

static void set_motor_ntc_c(ride_t *r, float temp_c) {
	const params_t *p = &r->p;
	float r_ohm = (float)p->ntc_r25_ohm * expf((float)p->ntc_beta_k * (1.0f / (temp_c + 273.15f) - 1.0f / 298.15f));
	float ratio = r_ohm / ((float)p->ntc_divider_ohm + r_ohm);
	r->sc.inputs.sensors.motor_ntc =
			(analog_input_t){ .status = SIGNAL_OK, .fresh = true, .voltage_v = 3.3f * ratio, .ref_v = 3.3f };
}

static void test_limiters_scale_battery_current_and_recover_smoothly(void) {
	ride_t r;
	ride_init(&r, duty_mid);
	r.model_error = 0.1f;
	r.lag_ms = 5.0f;
	r.noise_a = 0.2f;
	r.p.normal_pas_gear_phase_a[0] = 50.0f;
	r.p.normal_pas_gear_battery_a[0] = 10.0f;
	run(&r, 2000);
	CHECK_NEAR(r.battery_a, 10.0, 0.2);

	const struct {
		float fet_c;
		float scale;
	} levels[] = { { 81.5f, 0.9f }, { 83.0f, 0.8f }, { 87.5f, 0.5f } };
	for (unsigned i = 0; i < sizeof(levels) / sizeof(levels[0]); i++) {
		r.sc.inputs.fet_temp_c = levels[i].fet_c;
		run(&r, 1500);
		CHECK_NEAR(assist(&r)->limiter_scale, levels[i].scale, 1e-4);
		CHECK(assist(&r)->reason == LIMIT_REASON_FET_THERMAL);
		CHECK(assist(&r)->bound == CORE_BOUND_BATTERY);
		CHECK_NEAR(r.battery_a, 10.0f * levels[i].scale, 0.25);
	}

	// Recover linearly from 0.5 to 1.0 over 300 ms (FET 82.5 C -> 75.0 C with 5 C hysteresis).
	float peak_a = 0.0f;
	for (int tick = 1; tick <= 300; tick++) {
		r.sc.inputs.fet_temp_c = 82.5f - 7.5f * ((float)tick / 300.0f);
		run(&r, 1);
		peak_a = fmaxf(peak_a, r.battery_a);
	}
	for (int tick = 0; tick < 500; tick++) {
		run(&r, 1);
		peak_a = fmaxf(peak_a, r.battery_a);
	}
	CHECK(peak_a < 10.5f); // less than 5% overshoot
	CHECK_NEAR(assist(&r)->limiter_scale, 1.0, 1e-5);
	CHECK(assist(&r)->reason == LIMIT_REASON_NONE);
	CHECK_NEAR(r.battery_a, 10.0, 0.25);
}

static void test_limiter_at_zero_resets_loop_and_recovers_cleanly(void) {
	ride_t r;
	ride_init(&r, duty_mid);
	r.model_error = 0.1f;
	r.lag_ms = 5.0f;
	r.noise_a = 0.2f;
	r.p.normal_pas_gear_phase_a[0] = 50.0f;
	r.p.normal_pas_gear_battery_a[0] = 10.0f;
	run(&r, 2000);
	CHECK(assist(&r)->bound == CORE_BOUND_BATTERY && r.sc.state.batt_limit.integral != 0.0f);

	// At and past taper end: 0 A, bound NONE, limiter reason kept, batt_limit reset, ramp stays underneath.
	const float hot[] = { 95.0f, 95.1f };
	for (unsigned i = 0; i < sizeof(hot) / sizeof(hot[0]); i++) {
		r.sc.inputs.fet_temp_c = hot[i];
		run(&r, 50);
		CHECK(assist(&r)->limiter_scale == 0.0f && !signbit(assist(&r)->limiter_scale));
		CHECK(assist(&r)->command_a == 0.0f);
		CHECK(assist(&r)->bound == CORE_BOUND_NONE);
		CHECK(assist(&r)->reason == LIMIT_REASON_FET_THERMAL);
		CHECK(r.sc.state.batt_limit.integral == 0.0f && !r.sc.state.batt_limit.filter_ready);
		CHECK_NEAR(r.sc.state.ramped.phase_a, 50.0, 1e-4);
		CHECK_NEAR(r.sc.state.ramped.battery_a, 10.0, 1e-4);
	}

	// Cool across the recovery band (90 C -> 75 C over 600 ms): loop re-seeds and recovers without overshoot.
	float peak_a = 0.0f;
	for (int tick = 1; tick <= 600; tick++) {
		r.sc.inputs.fet_temp_c = 90.0f - 15.0f * ((float)tick / 600.0f);
		run(&r, 1);
		peak_a = fmaxf(peak_a, r.battery_a);
	}
	for (int tick = 0; tick < 500; tick++) {
		run(&r, 1);
		peak_a = fmaxf(peak_a, r.battery_a);
	}
	CHECK(peak_a < 10.5f);
	CHECK_NEAR(assist(&r)->limiter_scale, 1.0, 1e-5);
	CHECK(assist(&r)->bound == CORE_BOUND_BATTERY);
	CHECK(assist(&r)->reason == LIMIT_REASON_NONE);
	CHECK_NEAR(r.battery_a, 10.0, 0.25);
}

static void test_bad_fet_temp_and_voltage_give_vesc_reading_and_hold_limiters(void) {
	const struct {
		float fet_c;
		float voltage_v;
	} bad[] = {
		{ NAN, 48.0f },
		{ -40.1f, 48.0f },
		{ 600.1f, 48.0f },
		{ 25.0f, NAN },
		{ 25.0f, -INFINITY },
		{ 25.0f, 0.0f },
		{ 25.0f, -1.0f },
	};
	ride_t r;
	ride_init(&r, duty_mid);
	r.p.ntc_filter_ms = 0;
	r.model_error = 0.1f;
	set_motor_ntc_c(&r, 95.0f);             // 0.5
	r.sc.inputs.fet_temp_c = 89.0f;         // 0.4
	r.sc.inputs.battery_voltage_v = 40.56f; // 13 * 3.12 V -> 0.3
	run(&r, 2000);
	CHECK(assist(&r)->bound == CORE_BOUND_BATTERY && r.sc.state.batt_limit.integral != 0.0f);

	for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		float before_phase_a = r.sc.state.ramped.phase_a;
		float good_fet = r.sc.inputs.fet_temp_c;
		float good_v = r.sc.inputs.battery_voltage_v;
		set_motor_ntc_c(&r, 25.0f);
		r.sc.inputs.fet_temp_c = bad[i].fet_c;
		r.sc.inputs.battery_voltage_v = bad[i].voltage_v;
		run(&r, 1);
		CHECK(assist(&r)->command_a == 0.0f && assist(&r)->bound == CORE_BOUND_VESC_READING);
		CHECK(r.sc.state.batt_limit.integral == 0.0f && !r.sc.state.batt_limit.filter_ready);
		CHECK_NEAR(r.sc.state.ramped.phase_a, before_phase_a - RAMP_A_PER_TICK, 1e-4);
		CHECK_NEAR(r.sc.state.limiters.motor_scale, 0.5, 1e-2);
		CHECK_NEAR(r.sc.state.limiters.fet_scale, 0.4, 1e-4);
		CHECK_NEAR(r.sc.state.limiters.voltage_scale, 0.3, 1e-4);

		set_motor_ntc_c(&r, 95.0f);
		r.sc.inputs.fet_temp_c = good_fet;
		r.sc.inputs.battery_voltage_v = good_v;
		run(&r, 500);
	}
	CHECK(r.sc.state.faults.bits == 0);
}

static void test_limiters_keep_tracking_through_brake_cut(void) {
	ride_t r;
	ride_init(&r, duty_low);
	brake_levers_input_t *brake = &r.sc.inputs.sensors.brake_digital;
	*brake = (brake_levers_input_t){ .status = SIGNAL_OK, .count = 1, .level = { INPUT_LEVEL_HIGH } };
	run(&r, 1500);
	CHECK(assist(&r)->command_a == 6.0f);

	brake->level[0] = INPUT_LEVEL_LOW;
	run(&r, 1);
	check_cut(&r, CORE_BOUND_BRAKE);

	// Heating, full recovery and re-heating all track during the brake cut.
	r.sc.inputs.fet_temp_c = 87.5f;
	run(&r, 1);
	check_cut(&r, CORE_BOUND_BRAKE);
	CHECK_NEAR(assist(&r)->limiter_scale, 0.5, 1e-5);
	CHECK(assist(&r)->reason == LIMIT_REASON_FET_THERMAL);

	r.sc.inputs.fet_temp_c = 75.0f;
	run(&r, 1);
	CHECK_NEAR(assist(&r)->limiter_scale, 1.0, 1e-5);
	CHECK(assist(&r)->reason == LIMIT_REASON_NONE);

	r.sc.inputs.fet_temp_c = 87.5f;
	run(&r, 1);
	CHECK_NEAR(assist(&r)->limiter_scale, 0.5, 1e-5);

	// Release brake in deadband: brake cut did not reset limiter state.
	r.sc.inputs.fet_temp_c = 85.0f;
	brake->level[0] = INPUT_LEVEL_HIGH;
	run(&r, 500);
	CHECK_NEAR(assist(&r)->limiter_scale, 0.5, 1e-5);
	CHECK_NEAR(assist(&r)->command_a, 3.0, 1e-3);
	CHECK(assist(&r)->reason == LIMIT_REASON_FET_THERMAL);
}

static void test_assist_limited_reason_precedence(void) {
	ride_t r;
	ride_init(&r, duty_mid);
	r.p.ntc_filter_ms = 0;
	r.p.normal_pas_gear_phase_a[0] = 50.0f;
	r.p.normal_pas_gear_battery_a[0] = 20.0f; // above pack cap (15 A)
	set_motor_ntc_c(&r, 25.0f);
	run(&r, 1500);

	// Battery cap reports battery limit only when battery-bound and capped.
	CHECK(assist(&r)->bound == CORE_BOUND_BATTERY);
	CHECK(assist(&r)->reason == LIMIT_REASON_BATTERY);

	// Phase-bound at low duty: battery cap did not set the command.
	r.sc.inputs.duty = duty_low;
	run(&r, 500);
	CHECK(assist(&r)->bound == CORE_BOUND_PHASE);
	CHECK(assist(&r)->reason == LIMIT_REASON_NONE);

	// Uncapped gear (below or equal to Normal EU's 10 A cap) never reports battery limit.
	r.sc.inputs.duty = duty_mid;
	r.p.normal_pas_gear_battery_a[0] = 8.0f;
	run(&r, 1000);
	CHECK(assist(&r)->bound == CORE_BOUND_BATTERY);
	CHECK(assist(&r)->reason == LIMIT_REASON_NONE);
	r.p.normal_pas_gear_battery_a[0] = 10.0f;
	run(&r, 1000);
	CHECK(assist(&r)->bound == CORE_BOUND_BATTERY);
	CHECK(assist(&r)->reason == LIMIT_REASON_NONE);
	r.p.normal_pas_gear_battery_a[0] = 15.0f; // above EU cap (10 A) even though at pack cap
	run(&r, 1000);
	CHECK(assist(&r)->bound == CORE_BOUND_BATTERY);
	CHECK(assist(&r)->reason == LIMIT_REASON_BATTERY);

	// Speed fade beats battery cap, and ties break motor > FET > low voltage > speed.
	r.p.normal_pas_gear_battery_a[0] = 20.0f;
	r.sc.inputs.erpm = 24.0f * ERPM_PER_KPH; // fade = 0.5
	run(&r, 500);
	CHECK(assist(&r)->reason == LIMIT_REASON_SPEED);

	r.sc.inputs.battery_voltage_v = 13.0f * 3.20f; // voltage scale = 0.5 (tie with speed)
	run(&r, 1);
	CHECK(assist(&r)->reason == LIMIT_REASON_LOW_VOLTAGE);

	r.sc.inputs.erpm = 24.5f * ERPM_PER_KPH; // fade = 0.25 < 0.5
	run(&r, 1);
	CHECK(assist(&r)->reason == LIMIT_REASON_SPEED);

	r.sc.inputs.fet_temp_c = 91.25f; // FET scale = 0.25 (tie with speed)
	run(&r, 1);
	CHECK(assist(&r)->reason == LIMIT_REASON_FET_THERMAL);

	set_motor_ntc_c(&r, 100.0f); // motor scale = 0.25 (tie with FET and speed)
	run(&r, 1);
	CHECK(assist(&r)->reason == LIMIT_REASON_MOTOR_THERMAL);

	// At rest (f == 0): active thermal/voltage limiter still reports, speed fade does not.
	r.cadence_rpm = 0.0f;
	run(&r, 500);
	CHECK(assist(&r)->f == 0.0f);
	CHECK(assist(&r)->reason == LIMIT_REASON_MOTOR_THERMAL);

	set_motor_ntc_c(&r, 25.0f);
	r.sc.inputs.fet_temp_c = 25.0f;
	r.sc.inputs.battery_voltage_v = 48.0f;
	run(&r, 1);
	CHECK(assist(&r)->reason == LIMIT_REASON_NONE); // speed still 24.4 km/h, but f == 0
}

static void test_nan_in_any_state_latches_an_output_fault(void) {
	const float duties[] = { duty_low, duty_mid }; // phase-bound and battery-bound
	for (unsigned i = 0; i < 14; i++) {
		ride_t r;
		ride_init(&r, duties[i / 7]);
		r.p.ntc_filter_ms = 0;
		set_motor_ntc_c(&r, 25.0f);
		run(&r, 2000);
		float *states[] = { &r.sc.state.ramped.phase_a, &r.sc.state.ramped.battery_a, &r.sc.state.batt_limit.integral,
			&r.sc.state.batt_limit.filtered_a, &r.sc.state.limiters.motor_scale, &r.sc.state.limiters.fet_scale,
			&r.sc.state.limiters.voltage_scale };
		*states[i % 7] = NAN;
		run(&r, 1);
		CHECK(r.sc.outputs.output_fault);
		check_cut(&r, CORE_BOUND_OUTPUT_FAULT);
		CHECK(*states[i % 7] == 0.0f);
		run(&r, 1000);
		check_cut(&r, CORE_BOUND_FAULT);
		CHECK(r.sc.state.faults.bits == 1U << FAULT_OUTPUT && r.sc.state.faults.log_count == 1);
		CHECK(assist(&r)->limiter_scale == 1.0f);
	}
}

static void test_output_fault_preserves_held_limiters(void) {
	// FET held at 0.5 in its hysteresis deadband must stay 0.5 after an unrelated output fault.
	ride_t r;
	ride_init(&r, duty_low);
	r.p.ntc_filter_ms = 0;
	set_motor_ntc_c(&r, 25.0f);
	run(&r, 1500);
	r.sc.inputs.fet_temp_c = 87.5f;
	run(&r, 10);
	r.sc.inputs.fet_temp_c = 85.0f; // inside deadband: holds 0.5 (raw would be 0.67)
	run(&r, 10);
	CHECK_NEAR(r.sc.state.limiters.fet_scale, 0.5, 1e-5);

	r.sc.state.ramped.phase_a = NAN;
	run(&r, 1);
	CHECK(r.sc.outputs.output_fault);
	CHECK_NEAR(r.sc.state.limiters.fet_scale, 0.5, 1e-5);
	run(&r, 500);
	CHECK_NEAR(r.sc.state.limiters.fet_scale, 0.5, 1e-5);

	// Motor at 0 with invalid NTC must stay 0 after an unrelated output fault.
	ride_init(&r, duty_low);
	r.p.ntc_filter_ms = 0;
	run(&r, 1500);
	set_motor_ntc_c(&r, 105.0f);
	run(&r, 10);
	CHECK(r.sc.state.limiters.motor_scale == 0.0f);
	r.sc.inputs.sensors.motor_ntc.status = SIGNAL_INVALID;
	run(&r, 10);
	r.sc.state.ramped.phase_a = NAN;
	run(&r, 1);
	CHECK(r.sc.outputs.output_fault);
	CHECK(r.sc.state.limiters.motor_scale == 0.0f);
	run(&r, 500);
	CHECK(r.sc.state.limiters.motor_scale == 0.0f);

	// A NaN motor_scale with absent NTC clears to 0 and stays 0 until a good reading arrives.
	ride_init(&r, duty_low);
	run(&r, 1500);
	r.sc.state.limiters.motor_scale = NAN;
	run(&r, 1);
	CHECK(r.sc.outputs.output_fault);
	CHECK(r.sc.state.limiters.motor_scale == 0.0f);
	run(&r, 500);
	CHECK(r.sc.state.limiters.motor_scale == 0.0f);
}

static uint16_t fault_bits(const ride_t *r) {
	return r->sc.state.faults.bits;
}

static void test_unplugged_torque_sensor_latches_until_boot(void) {
	ride_t r;
	ride_init(&r, duty_low);
	use_torque(&r, 60.0f);
	r.sc.inputs.motor_current_a = 6.0f;
	unload_torque_once(&r);
	run(&r, 2000);
	CHECK(assist(&r)->command_a == 6.0f);
	analog_input_t *torque = &r.sc.inputs.sensors.torque;
	float good_v = torque->voltage_v;

	torque->voltage_v = 0.0f;
	run(&r, 999);
	CHECK(assist(&r)->command_a == 0.0f && fault_bits(&r) == 0);
	torque->voltage_v = good_v;
	run(&r, 500);
	CHECK(assist(&r)->command_a == 6.0f);

	torque->voltage_v = 0.0f;
	run(&r, 999);
	CHECK(assist(&r)->bound == CORE_BOUND_MODE_SENSOR);
	run(&r, 1);
	check_cut(&r, CORE_BOUND_FAULT);
	const faults_t *faults = &r.sc.state.faults;
	CHECK(faults->bits == 1U << FAULT_SENSOR && faults->log_count == 1);
	CHECK(faults->log[0].at.uptime_s == r.sc.inputs.now_ms / 1000 && faults->log[0].at.current_a == 6.0f);
	CHECK_NEAR(faults->log[0].at.speed_kph, 10.0, 0.01);

	torque->voltage_v = good_v;
	run(&r, 5000);
	check_cut(&r, CORE_BOUND_FAULT);
	CHECK(faults->log_count == 1);

	core_init(&r.sc.state); // BOOT
	unload_torque_once(&r);
	run(&r, 1000);
	CHECK(assist(&r)->command_a == 6.0f && fault_bits(&r) == 0);
}

static void test_broken_torque_sensor_doesnt_stop_a_pas_rider(void) {
	ride_t r;
	ride_init(&r, duty_low);
	use_torque(&r, 60.0f);
	r.sc.inputs.sensors.pas.status = SIGNAL_OK;
	r.sc.inputs.sensors.torque.voltage_v = 0.0f;
	run(&r, 5000);
	CHECK(assist(&r)->command_a == 6.0f && fault_bits(&r) == 0);
}

static void test_unreadable_brake_latches(void) {
	ride_t r;
	ride_init(&r, duty_low);
	brake_levers_input_t *brake = &r.sc.inputs.sensors.brake_digital;
	*brake = (brake_levers_input_t){ .status = SIGNAL_OK, .count = 1, .level = { INPUT_LEVEL_HIGH } };
	run(&r, 2000);
	brake->level[0] = INPUT_LEVEL_UNKNOWN;
	run(&r, 999);
	check_cut(&r, CORE_BOUND_BRAKE);
	run(&r, 1);
	check_cut(&r, CORE_BOUND_FAULT);
	CHECK(fault_bits(&r) == 1U << FAULT_SENSOR);
}

static void test_foot_on_the_pedal_at_first_boot_isnt_a_fault(void) {
	ride_t r;
	ride_init(&r, duty_low);
	use_torque(&r, 10.0f);
	r.sc.inputs.stored_torque_zero_v = 0.0f;
	run(&r, 10000);
	CHECK(r.sc.state.torque.torque_nm.status == SIGNAL_INVALID);
	CHECK(assist(&r)->command_a == 0.0f && fault_bits(&r) == 0);

	r.sc.inputs.sensors.torque.voltage_v = 0.0f; // now the wire breaks
	run(&r, 1000);
	CHECK(fault_bits(&r) == 1U << FAULT_SENSOR);
}

static void test_vesc_fault_cuts_and_only_some_latch(void) {
	ride_t r;
	ride_init(&r, duty_low);
	run(&r, 2000);
	r.sc.inputs.vesc_fault = FAULTS_VESC_OVER_TEMP_MOTOR;
	for (int tick = 0; tick < 500; tick++) {
		run(&r, 1);
		check_cut(&r, CORE_BOUND_VESC_FAULT);
	}
	r.sc.inputs.vesc_fault = 0;
	check_ramps_from_0(&r);

	r.sc.inputs.vesc_fault = 4; // absolute overcurrent
	run(&r, 1);
	check_cut(&r, CORE_BOUND_FAULT);
	r.sc.inputs.vesc_fault = 0;
	run(&r, 1000);
	check_cut(&r, CORE_BOUND_FAULT);
	CHECK(fault_bits(&r) == 1U << FAULT_VESC && r.sc.state.faults.log[0].at.vesc_fault == 4);
}

static void test_stuck_can_torque_latches_despite_brake_taps(void) {
	ride_t r;
	ride_init(&r, duty_low);
	use_can_torque(&r); // 75 Nm
	unload_can_torque_once(&r);
	brake_levers_input_t *brake = &r.sc.inputs.sensors.brake_digital;
	*brake = (brake_levers_input_t){ .status = SIGNAL_OK, .count = 1, .level = { INPUT_LEVEL_LOW } };
	bafang_frame(&r, 0.0f);
	run(&r, 60000); // at the lights: brake held, foot on the pedal
	CHECK(fault_bits(&r) == 0);
	uint32_t assisted_ms = 0;
	for (uint32_t ms = 0; ms < 20000 && fault_bits(&r) == 0; ms++) {
		brake->level[0] = ms % 2000 < 200 ? INPUT_LEVEL_LOW : INPUT_LEVEL_HIGH;
		assisted_ms += assist(&r)->command_a > 0.0f ? 1 : 0;
		run(&r, 1);
	}
	CHECK(assisted_ms == r.p.stuck_torque_time_ms);
	check_cut(&r, CORE_BOUND_FAULT);
	CHECK(fault_bits(&r) == 1U << FAULT_STUCK_TORQUE);
}

static void check_stuck_analog_torque_without_cadence(uint16_t torque_filter_ms) {
	ride_t r;
	ride_init(&r, duty_low);
	use_torque(&r, 20.0f);
	r.p.torque_filter_ms = torque_filter_ms;
	unload_torque_once(&r);
	for (uint32_t ms = 0; ms < 30000; ms++) { // 60 rpm: a stroke every 500 ms
		float torque_nm = 40.0f + 10.0f * sinf(6.2831853f * (float)(ms % 500) / 500.0f);
		r.sc.inputs.sensors.torque.voltage_v = TORQUE_ZERO_V + torque_nm / r.p.torque_slope_nm_per_v;
		run(&r, 1);
	}
	CHECK(assist(&r)->command_a > 0.0f && fault_bits(&r) == 0);
	run(&r, r.p.stuck_torque_time_ms - 100);
	CHECK(fault_bits(&r) == 0);
	run(&r, 1000);
	check_cut(&r, CORE_BOUND_FAULT);
	CHECK(fault_bits(&r) == 1U << FAULT_STUCK_TORQUE);
}

// The rider's smoothing setting must not hide the pedal strokes from the check.
static void test_stuck_analog_torque_without_cadence(void) {
	const uint16_t filters_ms[] = { 0, 100, 1000 };
	for (unsigned i = 0; i < sizeof(filters_ms) / sizeof(filters_ms[0]); i++) {
		check_stuck_analog_torque_without_cadence(filters_ms[i]);
	}
}

// The smoothed torque, and with it assist, outlasts the rider's by over a second here.
static void test_stopping_never_latches_stuck_torque(void) {
	for (int can = 0; can < 2; can++) {
		ride_t r;
		ride_init(&r, duty_low);
		if (can) {
			use_can_torque(&r);
			unload_can_torque_once(&r);
			bafang_frame(&r, 60.0f); // 75 Nm
		} else {
			use_torque(&r, 75.0f);
			unload_torque_once(&r);
		}
		r.p.torque_filter_ms = 1000;
		r.p.stuck_torque_time_ms = 1000;
		run(&r, 900);
		CHECK(assist(&r)->command_a > 0.0f && fault_bits(&r) == 0);
		r.sc.inputs.sensors.torque.voltage_v = TORQUE_ZERO_V;
		if (can) {
			bafang_frame(&r, 0.0f);
			r.sc.inputs.sensors.can_torque.data[0] = 0xEE; // 0.75 V, the zero
			r.sc.inputs.sensors.can_torque.data[1] = 0x02;
		}
		run(&r, 1200);
		CHECK(assist(&r)->command_a > 0.0f);
		run(&r, 5000);
		CHECK(assist(&r)->command_a == 0.0f && fault_bits(&r) == 0);
	}
}

// A late tick ramps like any other.
static void test_overrun_neither_cuts_nor_jumps(void) {
	ride_t r;
	ride_init(&r, duty_low);
	while (assist(&r)->command_a < 3.0f && r.sc.ticks < 1000) {
		run(&r, 1);
	}
	const uint32_t late_ms[] = { 1, 20, 200 };
	for (unsigned i = 0; i < sizeof(late_ms) / sizeof(late_ms[0]); i++) {
		float before_a = assist(&r)->command_a;
		r.sc.now_ms += late_ms[i];
		run(&r, 1);
		CHECK_NEAR(assist(&r)->command_a, before_a + RAMP_A_PER_TICK, 1e-4);
	}
}

static void test_regional_profiles_cap_speed_and_battery(void) {
	const struct {
		params_region_t region;
		float speed_kph;
		float battery_a;
	} cases[] = {
		{ PARAMS_REGION_EU, 25.0f, 10.0f },
		{ PARAMS_REGION_US_CLASS1, 32.0f, 15.0f },
		{ PARAMS_REGION_US_CLASS2, 32.0f, 15.0f },
		{ PARAMS_REGION_US_CLASS3, 45.0f, 15.0f },
	};
	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		ride_t r;
		ride_init(&r, duty_mid);
		r.p.region = cases[i].region;
		r.p.battery_current_max_a = 20.0f; // above every region cap
		r.p.normal_pas_gear_phase_a[0] = 50.0f;
		r.p.normal_pas_gear_battery_a[0] = 20.0f;
		run(&r, 2000);
		CHECK(r.sc.outputs.battery_current_max_a == cases[i].battery_a);
		CHECK(assist(&r)->target.battery_a == cases[i].battery_a);
		CHECK_NEAR(r.battery_a, cases[i].battery_a, 0.25);

		// Halfway through the 2 km/h speed fade band, and 0 above the cap.
		r.sc.inputs.duty = duty_low;
		r.sc.inputs.erpm = (cases[i].speed_kph - 1.0f) * ERPM_PER_KPH;
		run(&r, 1500);
		CHECK_NEAR(assist(&r)->command_a, 25.0, 0.05);
		r.sc.inputs.erpm = (cases[i].speed_kph + 0.1f) * ERPM_PER_KPH;
		run(&r, 1500);
		CHECK(assist(&r)->command_a == 0.0f);
	}

	// Pack lower than region wins in Normal.
	ride_t r;
	ride_init(&r, duty_mid);
	r.p.region = PARAMS_REGION_US_CLASS1;
	r.p.battery_current_max_a = 8.0f;
	r.p.normal_pas_gear_phase_a[0] = 50.0f;
	r.p.normal_pas_gear_battery_a[0] = 20.0f;
	run(&r, 2000);
	CHECK(r.sc.outputs.battery_current_max_a == 8.0f && assist(&r)->target.battery_a == 8.0f);
}

static void test_mountain_speed_limit_battery_cap_and_torque_curve(void) {
	ride_t r;
	ride_init(&r, duty_mid);
	r.p.battery_current_max_a = 20.0f;
	r.p.mountain_pas_gear_phase_a[0] = 50.0f;
	r.p.mountain_pas_gear_battery_a[0] = 20.0f;
	r.p.normal_pas_gear_phase_a[0] = 50.0f;
	r.p.normal_pas_gear_battery_a[0] = 20.0f;
	run(&r, 1500);
	CHECK(r.sc.outputs.battery_current_max_a == 10.0f); // Normal EU cap

	// Switch to Mountain inside 5 s: battery cap rises to pack (20 A), speed limit 0 = no fade even at 60 km/h.
	CHECK(send_request(&r, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN) == RIDE_RESULT_APPLIED);
	CHECK(r.sc.outputs.battery_current_max_a == 20.0f);
	r.sc.inputs.erpm = 60.0f * ERPM_PER_KPH;
	run(&r, 1500);
	CHECK(assist(&r)->target.battery_a == 20.0f);
	CHECK_NEAR(r.battery_a, 20.0, 0.3);
	CHECK(assist(&r)->reason == LIMIT_REASON_NONE);

	// Even with no Mountain speed limit (0), unknown speed still cuts assist.
	r.sc.inputs.erpm = NAN;
	run(&r, 1);
	CHECK(assist(&r)->command_a == 0.0f && assist(&r)->bound == CORE_BOUND_SPEED);
	r.sc.inputs.erpm = 60.0f * ERPM_PER_KPH;
	run(&r, 500);
	CHECK(assist(&r)->command_a > 0.0f);

	// Configured Mountain speed limit fades and cuts at that limit.
	r.p.mountain_speed_limit_kph = 40.0f;
	r.sc.inputs.duty = duty_low;
	r.sc.inputs.erpm = 39.0f * ERPM_PER_KPH;
	run(&r, 2000);
	CHECK_NEAR(assist(&r)->command_a, 25.0, 0.05);
	CHECK(assist(&r)->reason == LIMIT_REASON_SPEED);
	r.sc.inputs.erpm = 40.1f * ERPM_PER_KPH;
	run(&r, 2000);
	CHECK(assist(&r)->command_a == 0.0f);

	// Switching back to Normal restores EU battery cap immediately.
	CHECK(send_request(&r, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_NORMAL) == RIDE_RESULT_APPLIED);
	CHECK(r.sc.outputs.battery_current_max_a == 10.0f);

	// Mountain uses torque_*[MODE_RIDE_MOUNTAIN] parameters.
	ride_init(&r, duty_low);
	use_torque(&r, 22.0f);
	r.p.torque_full_nm[MODE_RIDE_NORMAL] = 40.0f;   // f = (22 - 2)/40 = 0.5
	r.p.torque_full_nm[MODE_RIDE_MOUNTAIN] = 20.0f; // f = (22 - 2)/20 = 1.0
	unload_torque_once(&r);
	run(&r, 1000);
	CHECK_NEAR(assist(&r)->f, 0.5, 1e-3);
	CHECK(send_request(&r, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN) == RIDE_RESULT_APPLIED);
	run(&r, 1);
	CHECK_NEAR(assist(&r)->f, 1.0, 1e-3);
}

static void test_gear_and_mode_changes_ramp_smoothly(void) {
	ride_t r;
	ride_init(&r, duty_low);
	use_torque(&r, 22.0f); // f = 0.5 in TORQUE
	r.sc.inputs.sensors.pas.status = SIGNAL_OK;
	unload_torque_once(&r);
	run(&r, 1000);
	CHECK(r.sc.state.ride.mode == MODE_ID_PAS && r.sc.state.ride.gear == 1);
	CHECK(assist(&r)->command_a == 6.0f);

	// Gear 1 (6 A) -> Gear 2 (9 A) ramps at 40 A/s (0.04 A/tick).
	CHECK(send_request(&r, RIDE_REQ_GEAR_UP, 0) == RIDE_RESULT_APPLIED);
	CHECK_NEAR(assist(&r)->command_a, 6.0f + RAMP_A_PER_TICK, 1e-4);
	run(&r, 200);
	CHECK(assist(&r)->command_a == 9.0f);

	// Mode PAS (f=1, 9 A) -> TORQUE (f=0.5, 4.5 A) ramps down smoothly at 40 A/s.
	CHECK(send_request(&r, RIDE_REQ_SET_MODE, MODE_ID_TORQUE) == RIDE_RESULT_APPLIED);
	CHECK_NEAR(assist(&r)->command_a, 9.0f - RAMP_A_PER_TICK, 1e-4);
	run(&r, 200);
	CHECK_NEAR(assist(&r)->command_a, 4.5, 1e-3);

	// Gear 2 -> Gear 1 -> Gear 0 ramps down smoothly to 0 A.
	CHECK(send_request(&r, RIDE_REQ_GEAR_DOWN, 0) == RIDE_RESULT_APPLIED);
	CHECK(send_request(&r, RIDE_REQ_GEAR_DOWN, 0) == RIDE_RESULT_APPLIED);
	CHECK(r.sc.state.ride.gear == 0);
	CHECK(assist(&r)->command_a > 0.0f && assist(&r)->command_a < 4.5f);
	run(&r, 200);
	CHECK(assist(&r)->command_a == 0.0f && assist(&r)->bound == CORE_BOUND_NONE);

	// Gear 0 never reports LIMIT_REASON_SPEED even while pedalling inside the fade band; gear 1 does.
	CHECK(send_request(&r, RIDE_REQ_SET_MODE, MODE_ID_PAS) == RIDE_RESULT_APPLIED);
	r.sc.inputs.erpm = 24.0f * ERPM_PER_KPH;
	run(&r, 100);
	CHECK(assist(&r)->f == 1.0f && assist(&r)->command_a == 0.0f && assist(&r)->reason == LIMIT_REASON_NONE);
	CHECK(send_request(&r, RIDE_REQ_GEAR_UP, 0) == RIDE_RESULT_APPLIED);
	CHECK(assist(&r)->reason == LIMIT_REASON_SPEED);
}

static void test_input_fault_at_boot_suppresses_sensor_fault(void) {
	ride_t r;
	ride_init(&r, duty_low);
	brake_levers_input_t *brake = &r.sc.inputs.sensors.brake_digital;
	*brake = (brake_levers_input_t){ .status = SIGNAL_OK, .count = 1, .level = { INPUT_LEVEL_UNKNOWN } };
	run(&r, r.p.sensor_fault_time_ms);
	CHECK(r.sc.state.faults.bits == 0);
	CHECK(assist(&r)->bound == CORE_BOUND_NOT_READY);

	run(&r, 1);
	check_cut(&r, CORE_BOUND_FAULT);
	CHECK(r.sc.state.faults.bits == (1U << FAULT_INPUT) && r.sc.state.faults.log_count == 1);

	// Running several seconds longer never adds a duplicate FAULT_SENSOR entry.
	run(&r, 5000);
	check_cut(&r, CORE_BOUND_FAULT);
	CHECK(r.sc.state.faults.bits == (1U << FAULT_INPUT) && r.sc.state.faults.log_count == 1);
}

static void test_deadline_tick_glitches_do_not_latch_input_fault(void) {
	// Loaded torque-only first boot: empty ADC batch (fresh = false) on the deadline tick.
	ride_t r;
	ride_init(&r, duty_low);
	use_torque(&r, 10.0f);
	r.sc.inputs.stored_torque_zero_v = 0.0f;
	brake_levers_input_t *brake = &r.sc.inputs.sensors.brake_digital;
	*brake = (brake_levers_input_t){ .status = SIGNAL_OK, .count = 1, .level = { INPUT_LEVEL_HIGH } };
	run(&r, r.p.sensor_fault_time_ms);
	CHECK(!r.sc.state.ride.mode_picked && r.sc.state.faults.bits == 0);

	// Both sensors glitch on the exact deadline tick.
	r.sc.inputs.sensors.torque.fresh = false;
	brake->level[0] = INPUT_LEVEL_UNKNOWN;
	run(&r, 1);
	CHECK(r.sc.state.ride.mode_picked && r.sc.state.ride.mode == MODE_ID_TORQUE);
	CHECK(r.sc.state.faults.bits == 0);

	// Next tick recovers cleanly; no FAULT_INPUT or FAULT_SENSOR.
	r.sc.inputs.sensors.torque.fresh = true;
	brake->level[0] = INPUT_LEVEL_HIGH;
	run(&r, 2000);
	CHECK(r.sc.state.faults.bits == 0);
}

void run_core_assist_tests(void) {
	RUN_TEST(test_pedalling_ramps_to_the_gear_current);
	RUN_TEST(test_battery_current_settles);
	RUN_TEST(test_overshoot_after_vesc_held_the_current);
	RUN_TEST(test_mountain_gear_5_stops_at_vescs_limit);
	RUN_TEST(test_brake_cuts_and_restarts_the_ramp);
	RUN_TEST(test_drive_gate_cuts);
	RUN_TEST(test_maximum_cadence_cuts);
	RUN_TEST(test_maximum_cadence_cuts_from_a_can_sensor);
	RUN_TEST(test_bad_can_frames_dont_end_the_cadence_cut);
	RUN_TEST(test_silent_can_sensor_doesnt_keep_a_working_pas_cut);
	RUN_TEST(test_assist_fades_at_the_limit);
	RUN_TEST(test_unknown_speed_gives_0_while_it_lasts);
	RUN_TEST(test_torque_needs_no_cadence);
	RUN_TEST(test_one_tick_torque_dropout_costs_one_tick);
	RUN_TEST(test_failed_pas_never_switches_to_torque);
	RUN_TEST(test_no_sensor_gives_0);
	RUN_TEST(test_bad_vesc_reading_gives_0_and_resets_the_loop);
	RUN_TEST(test_limiters_scale_battery_current_and_recover_smoothly);
	RUN_TEST(test_limiter_at_zero_resets_loop_and_recovers_cleanly);
	RUN_TEST(test_bad_fet_temp_and_voltage_give_vesc_reading_and_hold_limiters);
	RUN_TEST(test_limiters_keep_tracking_through_brake_cut);
	RUN_TEST(test_assist_limited_reason_precedence);
	RUN_TEST(test_nan_in_any_state_latches_an_output_fault);
	RUN_TEST(test_output_fault_preserves_held_limiters);
	RUN_TEST(test_unplugged_torque_sensor_latches_until_boot);
	RUN_TEST(test_broken_torque_sensor_doesnt_stop_a_pas_rider);
	RUN_TEST(test_unreadable_brake_latches);
	RUN_TEST(test_foot_on_the_pedal_at_first_boot_isnt_a_fault);
	RUN_TEST(test_vesc_fault_cuts_and_only_some_latch);
	RUN_TEST(test_stuck_can_torque_latches_despite_brake_taps);
	RUN_TEST(test_stuck_analog_torque_without_cadence);
	RUN_TEST(test_stopping_never_latches_stuck_torque);
	RUN_TEST(test_overrun_neither_cuts_nor_jumps);
	RUN_TEST(test_regional_profiles_cap_speed_and_battery);
	RUN_TEST(test_mountain_speed_limit_battery_cap_and_torque_curve);
	RUN_TEST(test_gear_and_mode_changes_ramp_smoothly);
	RUN_TEST(test_input_fault_at_boot_suppresses_sensor_fault);
	RUN_TEST(test_deadline_tick_glitches_do_not_latch_input_fault);
}
