// Scenarios for the power states in core_step(): what the motor gets while the
// display talks, goes silent, comes back or sends OFF.
#include "test.h"

#include "core/core.h"
#include "scenario.h"

#define ERPM_PER_KPH (36.0f / (0.00006f * 2200.0f)) // the default pole pairs and wheel
#define RAMP_A_PER_TICK 0.04f                       // the default 40 A/s
#define PAS_PERIOD_MS 28                            // 60 rpm at 36 magnets
#define GEAR_1_A 6.0f
#define GEAR_2_A 9.0f
#define GEAR_3_A 15.0f

// 1-wire PAS, a released digital brake, 10 km/h, at a duty where the phase target binds.
typedef struct {
	params_t p;
	scenario_t sc;
	bool pedalling;
	bool display_on; // a heartbeat every 100 ms
	uint32_t saves;
	uint32_t bad_ticks; // current without a permitting state, or an unchecked one
} bike_t;

static void bike_init(bike_t *b, bool display_on) {
	*b = (bike_t){ .pedalling = true, .display_on = display_on };
	params_defaults(&b->p);
	scenario_init(&b->sc, UINT32_MAX - 1000); // crosses the wrap
	core_inputs_t *in = &b->sc.inputs;
	in->params = &b->p;
	in->invalid_param = PARAMS_COUNT;
	in->timeout_ms = CORE_TIMEOUT_MAX_MS;
	in->motor_current_max_a = 50.0f;
	in->overmod_factor = 1.0f;
	in->duty = 0.1f;
	in->erpm = 10.0f * ERPM_PER_KPH;
	in->fet_temp_c = 25.0f;
	in->battery_voltage_v = 48.0f;
	in->sensors.pas = (pulse_input_t){ .status = SIGNAL_OK, .period_us = PAS_PERIOD_MS * 1000 };
	in->sensors.brake_digital =
			(brake_levers_input_t){ .status = SIGNAL_OK, .count = 1, .level = { INPUT_LEVEL_HIGH } };
}

static void bike_inputs(scenario_t *sc, uint32_t elapsed_ms, void *ctx) {
	(void)elapsed_ms;
	bike_t *b = ctx;
	pulse_input_t *pas = &sc->inputs.sensors.pas;
	bool pulse = b->pedalling && sc->ticks % PAS_PERIOD_MS == 0;
	pas->forward_pulses = pulse ? 1 : 0;
	pas->age_us = pulse ? 0 : pas->age_us + 1000;
	sc->inputs.display_heartbeat = b->display_on && sc->ticks % 100 == 0;
}

static void bike_check(scenario_t *sc, uint32_t elapsed_ms, void *ctx) {
	(void)elapsed_ms;
	bike_t *b = ctx;
	const core_outputs_t *out = &sc->outputs;
	power_state_t state = sc->state.power.state;
	bool may_drive =
			state == POWER_READY || state == POWER_HOLD || (state == POWER_DEGRADED && b->p.limp_home_gear > 0);
	bool ok = out->phase_current_a == 0.0f || (may_drive && out->phase_current_a == out->assist.command_a);
	b->bad_ticks += ok ? 0 : 1;
	b->saves += out->save_state ? 1 : 0;
}

static void run(bike_t *b, uint32_t duration_ms) {
	scenario_run(&b->sc, duration_ms, bike_inputs, bike_check, b);
	CHECK(b->bad_ticks == 0);
}

static ride_result_t send_request(bike_t *b, ride_req_type_t type, uint8_t value) {
	b->sc.inputs.ride_request = (ride_request_t){ .type = type, .value = value };
	run(b, 1);
	b->sc.inputs.ride_request = (ride_request_t){ 0 };
	return b->sc.outputs.ride_result;
}

static void send_off(bike_t *b) {
	b->display_on = false;
	b->sc.inputs.display_off = true;
	run(b, 1);
	b->sc.inputs.display_off = false;
}

static float motor_a(const bike_t *b) {
	return b->sc.outputs.phase_current_a;
}

static power_state_t state(const bike_t *b) {
	return b->sc.state.power.state;
}

// Riding with the display on, at the gear's full current.
static void ride(bike_t *b, uint8_t gear) {
	bike_init(b, true);
	run(b, 1000);
	for (uint8_t g = 1; g < gear; g++) {
		CHECK(send_request(b, RIDE_REQ_GEAR_UP, 0) == RIDE_RESULT_APPLIED);
	}
	if (gear == 0) {
		CHECK(send_request(b, RIDE_REQ_GEAR_DOWN, 0) == RIDE_RESULT_APPLIED);
	}
	run(b, 1000);
	CHECK(state(b) == POWER_READY && b->sc.state.ride.gear == gear);
}

static void run_until(bike_t *b, power_state_t wanted) {
	for (uint32_t ms = 0; ms < 70000 && state(b) != wanted; ms++) {
		run(b, 1);
	}
	CHECK(state(b) == wanted);
}

static void check_ramps_from_0(bike_t *b, float gear_a) {
	CHECK_NEAR(motor_a(b), RAMP_A_PER_TICK, 1e-5);
	run(b, 1000);
	CHECK(motor_a(b) == gear_a);
}

static void test_no_display_since_boot_never_drives(void) {
	bike_t b;
	bike_init(&b, false);
	b.p.limp_home_gear = 5;
	for (uint32_t ms = 0; ms < 60000; ms++) {
		run(&b, 1);
		CHECK(motor_a(&b) == 0.0f);
	}
	CHECK(state(&b) == POWER_DEGRADED && b.saves == 0);
	CHECK(b.sc.outputs.assist.command_a == GEAR_1_A); // worked out for the bench
	run(&b, 5000);
	CHECK(state(&b) == POWER_OFF && b.saves == 1 && motor_a(&b) == 0.0f);
	CHECK(b.sc.outputs.assist.command_a == GEAR_1_A);
}

// Pedalling before the display is on: the worked-out command is already at full current.
static void test_switching_the_display_on_ramps_from_0(void) {
	bike_t b;
	bike_init(&b, false);
	run(&b, 20000);
	CHECK(b.sc.outputs.assist.command_a == GEAR_1_A && motor_a(&b) == 0.0f);
	b.display_on = true;
	run_until(&b, POWER_READY);
	CHECK(b.sc.state.power.boot_id == 1); // no new BOOT
	check_ramps_from_0(&b, GEAR_1_A);
}

static void test_mountain_works_when_the_display_comes_on_late(void) {
	bike_t b;
	bike_init(&b, false);
	run(&b, 20000);
	CHECK(send_request(&b, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN) == RIDE_RESULT_NOT_READY);
	b.display_on = true;
	run_until(&b, POWER_READY);
	run(&b, 4000);
	CHECK(send_request(&b, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN) == RIDE_RESULT_APPLIED);

	// Coming back from a silence isn't switching on.
	ride(&b, 1);
	run(&b, 5000);
	b.display_on = false;
	run_until(&b, POWER_DEGRADED);
	b.display_on = true;
	run_until(&b, POWER_READY);
	CHECK(send_request(&b, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN) == RIDE_RESULT_OUTSIDE_WINDOW);
}

static void test_display_reboot_inside_the_hold_time_costs_nothing(void) {
	bike_t b;
	ride(&b, 3);
	b.display_on = false;
	run_until(&b, POWER_HOLD);
	for (int tick = 0; tick < 2500; tick++) {
		run(&b, 1);
		CHECK(motor_a(&b) == GEAR_3_A);
	}
	CHECK(state(&b) == POWER_HOLD);
	CHECK(send_request(&b, RIDE_REQ_GEAR_DOWN, 0) == RIDE_RESULT_NOT_READY);
	CHECK(send_request(&b, RIDE_REQ_SET_MODE, MODE_ID_PAS) == RIDE_RESULT_NOT_READY);
	CHECK(send_request(&b, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN) == RIDE_RESULT_NOT_READY);
	CHECK(send_request(&b, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_NORMAL) == RIDE_RESULT_APPLIED);
	b.display_on = true;
	run_until(&b, POWER_READY);
	CHECK(motor_a(&b) == GEAR_3_A && b.sc.state.ride.gear == 3);
	CHECK(send_request(&b, RIDE_REQ_GEAR_DOWN, 0) == RIDE_RESULT_APPLIED);
}

static void test_brake_and_pedals_work_in_hold(void) {
	bike_t b;
	ride(&b, 1);
	b.display_on = false;
	run_until(&b, POWER_HOLD);
	uint8_t *lever = &b.sc.inputs.sensors.brake_digital.level[0];
	*lever = INPUT_LEVEL_LOW;
	run(&b, 1);
	CHECK(motor_a(&b) == 0.0f);
	*lever = INPUT_LEVEL_HIGH;
	run(&b, 1);
	check_ramps_from_0(&b, GEAR_1_A);
	b.pedalling = false;
	run(&b, 1000);
	CHECK(state(&b) == POWER_HOLD && motor_a(&b) == 0.0f);
}

static void test_silence_past_the_hold_time_cuts_until_the_display_is_back(void) {
	bike_t b;
	ride(&b, 3);
	b.display_on = false;
	run_until(&b, POWER_HOLD);
	run(&b, 2999);
	CHECK(state(&b) == POWER_HOLD && motor_a(&b) == GEAR_3_A);
	run(&b, 1);
	CHECK(state(&b) == POWER_DEGRADED && motor_a(&b) == 0.0f);
	run(&b, 20000);
	b.display_on = true;
	run_until(&b, POWER_READY);
	CHECK(b.sc.state.ride.gear == 3 && b.sc.state.power.boot_id == 1);
	check_ramps_from_0(&b, GEAR_3_A);
}

static void test_limp_home_never_adds_current(void) {
	const struct {
		uint8_t gear;
		uint8_t limp_home_gear;
		float limp_home_a;
		float gear_a;
	} cases[] = { { 3, 1, GEAR_1_A, GEAR_3_A }, { 1, 3, GEAR_1_A, GEAR_1_A }, { 0, 5, 0.0f, 0.0f } };
	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		bike_t b;
		ride(&b, cases[i].gear);
		b.p.limp_home_gear = cases[i].limp_home_gear;
		b.display_on = false;
		run_until(&b, POWER_DEGRADED);
		CHECK_NEAR(motor_a(&b), cases[i].gear_a, RAMP_A_PER_TICK * 1.001f); // ramps, no cut
		run(&b, 1000);
		CHECK(motor_a(&b) == cases[i].limp_home_a);
		b.display_on = true;
		run_until(&b, POWER_READY);
		CHECK_NEAR(motor_a(&b), cases[i].limp_home_a, RAMP_A_PER_TICK * 1.001f);
		run(&b, 1000);
		CHECK(motor_a(&b) == cases[i].gear_a);
	}

	// Also with a gear table that isn't in rising order.
	bike_t b;
	ride(&b, 2);
	b.p.limp_home_gear = 1;
	b.p.normal_pas_gear_phase_a[0] = 20.0f;
	b.display_on = false;
	run_until(&b, POWER_DEGRADED);
	run(&b, 1000);
	CHECK(motor_a(&b) == GEAR_2_A);
}

static void test_off_cuts_and_only_a_heartbeat_boots(void) {
	bike_t b;
	ride(&b, 3);
	CHECK(send_request(&b, RIDE_REQ_SET_MODE, MODE_ID_PAS) == RIDE_RESULT_APPLIED);
	send_off(&b);
	CHECK(state(&b) == POWER_OFF && motor_a(&b) == 0.0f && b.saves == 1);
	for (int i = 0; i < 2; i++) { // the display's repeats, 50 ms apart
		run(&b, 49);
		send_off(&b);
		CHECK(state(&b) == POWER_OFF);
	}
	CHECK(send_request(&b, RIDE_REQ_GEAR_UP, 0) == RIDE_RESULT_NOT_READY);
	CHECK(send_request(&b, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_NORMAL) == RIDE_RESULT_NOT_READY);
	run(&b, 100000);
	CHECK(state(&b) == POWER_OFF && b.saves == 1);

	b.display_on = true;
	run_until(&b, POWER_BOOT);
	CHECK(b.sc.state.power.boot_id == 2 && b.sc.state.ride.gear == 1);
	run_until(&b, POWER_READY);
	CHECK(send_request(&b, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN) == RIDE_RESULT_APPLIED);
	run(&b, 2000);
	CHECK(state(&b) == POWER_READY && motor_a(&b) == 7.5f); // Mountain gear 1
}

static void test_fault_reaches_off_and_clears_at_boot(void) {
	bike_t b;
	ride(&b, 1);
	b.sc.inputs.vesc_fault = 4; // absolute overcurrent, latches
	run(&b, 1);
	b.sc.inputs.vesc_fault = 0;
	CHECK(motor_a(&b) == 0.0f && b.sc.outputs.power_state == POWER_FAULT && state(&b) == POWER_READY);
	b.display_on = false;
	run_until(&b, POWER_DEGRADED);
	CHECK(b.sc.outputs.power_state == POWER_FAULT);
	b.display_on = true; // coming back isn't OFF/ON
	run_until(&b, POWER_READY);
	run(&b, 1000);
	CHECK(b.sc.outputs.power_state == POWER_FAULT && motor_a(&b) == 0.0f);

	b.display_on = false;
	run_until(&b, POWER_OFF);
	CHECK(b.sc.outputs.power_state == POWER_OFF);
	b.display_on = true;
	run_until(&b, POWER_READY);
	run(&b, 1000);
	CHECK(b.sc.outputs.power_state == POWER_READY && motor_a(&b) == GEAR_1_A);
}

// A foot resting on the pedal while the display is silent must not cost the rider an OFF/ON.
static void test_stuck_torque_counts_only_applied_assist(void) {
	bike_t b;
	bike_init(&b, true);
	core_inputs_t *in = &b.sc.inputs;
	in->sensors.pas.status = SIGNAL_ABSENT;
	in->stored_torque_zero_v = 1.5f;
	in->sensors.torque = (analog_input_t){ .status = SIGNAL_OK, .fresh = true, .voltage_v = 2.0f, .ref_v = 3.3f };
	run(&b, 1000);
	in->sensors.torque.voltage_v = 1.5f;
	run(&b, 1000);
	b.display_on = false;
	run_until(&b, POWER_DEGRADED);
	in->sensors.torque.voltage_v = 2.0f; // 33 Nm
	run(&b, 20000);
	CHECK(b.sc.outputs.assist.command_a > 0.0f && b.sc.state.faults.bits == 0);
	b.display_on = true;
	run_until(&b, POWER_READY);
	run(&b, b.p.stuck_torque_time_ms + 10);
	CHECK(b.sc.state.faults.bits == 1U << FAULT_STUCK_TORQUE && motor_a(&b) == 0.0f);
}

void run_core_power_tests(void) {
	RUN_TEST(test_no_display_since_boot_never_drives);
	RUN_TEST(test_switching_the_display_on_ramps_from_0);
	RUN_TEST(test_mountain_works_when_the_display_comes_on_late);
	RUN_TEST(test_display_reboot_inside_the_hold_time_costs_nothing);
	RUN_TEST(test_brake_and_pedals_work_in_hold);
	RUN_TEST(test_silence_past_the_hold_time_cuts_until_the_display_is_back);
	RUN_TEST(test_limp_home_never_adds_current);
	RUN_TEST(test_off_cuts_and_only_a_heartbeat_boots);
	RUN_TEST(test_fault_reaches_off_and_clears_at_boot);
	RUN_TEST(test_stuck_torque_counts_only_applied_assist);
}
