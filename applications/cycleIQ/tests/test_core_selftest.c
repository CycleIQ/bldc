// Scenarios for startup self-test, continuous Hall sanity and the TORQUE
// unloaded-pedal interlock in core_step() (CycleIQ/bldc#49).
#include "test.h"

#include "core/core.h"
#include "scenario.h"

#include <stdint.h>

#define ERPM_PER_KPH (36.0f / (0.00006f * 2200.0f))
#define PAS_PERIOD_MS 28 // 60 rpm at 36 magnets
#define TORQUE_ZERO_V 1.5f
#define GEAR_1_A 6.0f

typedef struct {
	params_t p;
	scenario_t sc;
	bool pedalling;
	bool display_on;
	uint32_t bad_ticks;
} rig_t;

static hall_input_t foc_hall(void) {
	return (hall_input_t){
		.mode = HALL_MODE_FOC, .port_ok = true, .state = 1, .table = { 255, 132, 199, 168, 65, 96, 32, 255 }
	};
}

static hall_input_t bldc_hall(void) {
	return (hall_input_t){ .mode = HALL_MODE_BLDC, .port_ok = true, .state = 1, .table = { -1, 1, 3, 2, 5, 6, 4, -1 } };
}

// 1-wire PAS, released digital brake, valid FOC Halls, 10 km/h, display on.
static void rig_init(rig_t *r) {
	*r = (rig_t){ .pedalling = true, .display_on = true };
	params_defaults(&r->p);
	scenario_init(&r->sc, UINT32_MAX - 1000);
	core_inputs_t *in = &r->sc.inputs;
	in->params = &r->p;
	in->invalid_param = PARAMS_COUNT;
	in->timeout_ms = CORE_TIMEOUT_MAX_MS;
	in->motor_current_max_a = 50.0f;
	in->overmod_factor = 1.0f;
	in->duty = 0.1f;
	in->erpm = 10.0f * ERPM_PER_KPH;
	in->fet_temp_c = 25.0f;
	in->battery_voltage_v = 48.0f;
	in->hall = foc_hall();
	in->sensors.pas = (pulse_input_t){ .status = SIGNAL_OK, .period_us = PAS_PERIOD_MS * 1000 };
	in->sensors.brake_digital =
			(brake_levers_input_t){ .status = SIGNAL_OK, .count = 1, .level = { INPUT_LEVEL_HIGH } };
}

static void rig_inputs(scenario_t *sc, uint32_t elapsed_ms, void *ctx) {
	(void)elapsed_ms;
	rig_t *r = ctx;
	pulse_input_t *pas = &sc->inputs.sensors.pas;
	if (pas->status == SIGNAL_OK) {
		bool pulse = r->pedalling && sc->ticks % PAS_PERIOD_MS == 0;
		pas->forward_pulses = pulse ? 1 : 0;
		pas->age_us = pulse ? 0 : (pas->age_us == INPUT_NO_PULSE ? INPUT_NO_PULSE : pas->age_us + 1000);
	}
	sc->inputs.display_heartbeat = r->display_on && sc->ticks % 100 == 0;
}

static void rig_check(scenario_t *sc, uint32_t elapsed_ms, void *ctx) {
	(void)elapsed_ms;
	rig_t *r = ctx;
	const core_outputs_t *out = &sc->outputs;
	bool ok = out->phase_current_a >= 0.0f && out->phase_current_a <= sc->inputs.motor_current_max_a &&
			!out->output_fault;
	if (sc->state.faults.bits != 0) {
		ok = ok && out->phase_current_a == 0.0f && out->assist.command_a == 0.0f;
	}
	r->bad_ticks += ok ? 0 : 1;
}

static void run(rig_t *r, uint32_t duration_ms) {
	scenario_run(&r->sc, duration_ms, rig_inputs, rig_check, r);
	CHECK(r->bad_ticks == 0);
}

static void set_analog_torque(rig_t *r, float torque_nm) {
	r->sc.inputs.sensors.torque = (analog_input_t){ .status = SIGNAL_OK,
		.fresh = true,
		.voltage_v = TORQUE_ZERO_V + torque_nm / r->p.torque_slope_nm_per_v,
		.ref_v = 3.3f };
}

static void set_bafang_mv(rig_t *r, uint16_t torque_mv, uint8_t cadence_rpm) {
	r->sc.inputs.sensors.can_torque = (can_frame_input_t){
		.fresh = true, .len = 4, .data = { (uint8_t)(torque_mv & 0xFFU), (uint8_t)(torque_mv >> 8), cadence_rpm, 0x01 }
	};
}

static ride_result_t send_request(rig_t *r, ride_req_type_t type, uint8_t value) {
	r->sc.inputs.ride_request = (ride_request_t){ .type = type, .value = value };
	run(r, 1);
	r->sc.inputs.ride_request = (ride_request_t){ 0 };
	return r->sc.outputs.ride_result;
}

static void apply_hall_failure(hall_input_t *h, unsigned kind) {
	switch (kind) {
	case 0:
		*h = foc_hall();
		h->state = 0; // shorted
		break;
	case 1:
		*h = foc_hall();
		h->state = 7; // unplugged
		break;
	case 2:
		*h = foc_hall();
		h->table[3] = 255; // invalid FOC slot
		break;
	case 3:
		*h = foc_hall();
		h->table[2] = h->table[5]; // duplicate FOC slot
		break;
	case 4:
		*h = foc_hall();
		h->port_ok = false; // wrong sensor port mode
		break;
	case 5:
		*h = bldc_hall();
		h->table[4] = -1; // invalid BLDC slot
		break;
	case 6:
		*h = bldc_hall();
		h->table[6] = h->table[1]; // duplicate BLDC slot
		break;
	case 7:
		*h = bldc_hall();
		h->port_ok = false;
		break;
	}
}

#define HALL_FAILURE_KINDS 8

static void test_hall_failures_at_boot_hold_selftest_and_latch(void) {
	for (unsigned kind = 0; kind < HALL_FAILURE_KINDS; kind++) {
		rig_t r;
		rig_init(&r);
		apply_hall_failure(&r.sc.inputs.hall, kind);

		// PAS-only finishes mode_picked on tick 0; SELFTEST must still hold 0 A while Hall debounces.
		for (uint32_t ms = 0; ms < FAULTS_HALL_DEBOUNCE_MS - 1; ms++) {
			run(&r, 1);
			CHECK(r.sc.outputs.phase_current_a == 0.0f);
			CHECK(r.sc.state.faults.bits == 0);
			CHECK(r.sc.state.power.state == (ms == 0 ? POWER_BOOT : POWER_SELFTEST));
		}
		run(&r, 1); // 20th bad tick latches FAULT_HALL
		CHECK(r.sc.state.faults.bits == (1U << FAULT_HALL));
		CHECK(r.sc.outputs.power_state == POWER_FAULT);
		CHECK(r.sc.outputs.assist.bound == CORE_BOUND_FAULT);
		CHECK(r.sc.outputs.phase_current_a == 0.0f);

		// Fixing Hall does not clear the latch until OFF -> BOOT.
		r.sc.inputs.hall = kind < 5 ? foc_hall() : bldc_hall();
		run(&r, 1000);
		CHECK(r.sc.state.faults.bits == (1U << FAULT_HALL) && r.sc.outputs.phase_current_a == 0.0f);

		// OFF -> heartbeat boots cleanly and assist works.
		r.display_on = false;
		r.sc.inputs.display_off = true;
		run(&r, 1);
		r.sc.inputs.display_off = false;
		CHECK(r.sc.state.power.state == POWER_OFF);
		r.display_on = true;
		run(&r, 1000);
		CHECK(r.sc.state.faults.bits == 0 && r.sc.outputs.phase_current_a == GEAR_1_A);
	}
}

static void test_hall_failures_while_riding_and_single_glitch(void) {
	for (unsigned kind = 0; kind < HALL_FAILURE_KINDS; kind++) {
		rig_t r;
		rig_init(&r);
		r.sc.inputs.hall = kind < 5 ? foc_hall() : bldc_hall();
		run(&r, 1000);
		CHECK(r.sc.outputs.phase_current_a == GEAR_1_A);

		// One bad Hall sample (and 19 bad samples) neither cuts nor latches.
		apply_hall_failure(&r.sc.inputs.hall, kind);
		run(&r, 1);
		CHECK(r.sc.outputs.phase_current_a == GEAR_1_A && r.sc.state.faults.bits == 0);
		r.sc.inputs.hall = kind < 5 ? foc_hall() : bldc_hall();
		run(&r, 10);
		apply_hall_failure(&r.sc.inputs.hall, kind);
		run(&r, FAULTS_HALL_DEBOUNCE_MS - 1);
		CHECK(r.sc.outputs.phase_current_a == GEAR_1_A && r.sc.state.faults.bits == 0);
		r.sc.inputs.hall = kind < 5 ? foc_hall() : bldc_hall();
		run(&r, 1);
		CHECK(r.sc.state.faults.bits == 0);

		// 20 consecutive bad ticks cut immediately without ramp and latch FAULT_HALL.
		apply_hall_failure(&r.sc.inputs.hall, kind);
		run(&r, FAULTS_HALL_DEBOUNCE_MS - 1);
		CHECK(r.sc.state.faults.bits == 0);
		run(&r, 1);
		CHECK(r.sc.state.faults.bits == (1U << FAULT_HALL));
		CHECK(r.sc.outputs.power_state == POWER_FAULT);
		CHECK(r.sc.outputs.assist.bound == CORE_BOUND_FAULT);
		CHECK(r.sc.outputs.phase_current_a == 0.0f);
		CHECK(r.sc.state.ramped.phase_a == 0.0f && r.sc.state.batt_limit.integral == 0.0f);
	}
}

static void test_hall_unplug_on_selftest_exit_tick_never_drives(void) {
	// 1. PAS-only: mode_picked finishes on tick 0 with a good Hall; unplugging Hall on tick 1
	// (the exact tick SELFTEST would exit to READY) must hold SELFTEST at 0 A until FAULT_HALL.
	rig_t r;
	rig_init(&r);
	run(&r, 1);
	CHECK(r.sc.state.ride.mode_picked && r.sc.state.power.state == POWER_BOOT);
	r.sc.inputs.hall.state = 7;
	for (uint32_t ms = 0; ms < FAULTS_HALL_DEBOUNCE_MS; ms++) {
		run(&r, 1);
		CHECK(r.sc.state.ride.mode_picked && r.sc.state.power.state == POWER_SELFTEST);
		CHECK(r.sc.outputs.phase_current_a == 0.0f);
	}
	CHECK(r.sc.state.faults.bits == (1U << FAULT_HALL));

	// 2. Torque-only: keep 0 Nm through tick 200 so zero completes and mode_picked flips true on
	// that tick, while Hall unplugs on the same tick. SELFTEST must hold 0 A even once loaded.
	rig_init(&r);
	r.sc.inputs.sensors.pas.status = SIGNAL_ABSENT;
	r.sc.inputs.stored_torque_zero_v = TORQUE_ZERO_V;
	set_analog_torque(&r, 0.0f);
	run(&r, r.p.torque_zero_window_ms);
	CHECK(!r.sc.state.ride.mode_picked && r.sc.state.power.state == POWER_SELFTEST);
	r.sc.inputs.hall.state = 7;
	run(&r, 1); // tick 200: torque zero settles, mode_picked becomes true, Hall fails
	CHECK(r.sc.state.ride.mode_picked && r.sc.state.power.state == POWER_SELFTEST);
	CHECK(r.sc.outputs.phase_current_a == 0.0f);
	set_analog_torque(&r, 30.0f);
	for (uint32_t ms = 1; ms < FAULTS_HALL_DEBOUNCE_MS; ms++) {
		run(&r, 1);
		CHECK(r.sc.state.power.state == POWER_SELFTEST && r.sc.outputs.phase_current_a == 0.0f);
	}
	CHECK(r.sc.state.faults.bits == (1U << FAULT_HALL));
}

static void test_60_degree_hall_motor_drives_and_faults_on_unused_states(void) {
	const hall_input_t tables[2] = {
		{ .mode = HALL_MODE_FOC, .port_ok = true, .state = 0, .table = { 0, 33, 255, 66, 100, 255, 133, 166 } },
		{ .mode = HALL_MODE_BLDC, .port_ok = true, .state = 7, .table = { 1, 2, -1, 3, 4, -1, 5, 6 } },
	};
	const uint8_t ok_states[] = { 0, 1, 3, 4, 6, 7 };
	for (unsigned t = 0; t < 2; t++) {
		rig_t r;
		rig_init(&r);
		r.sc.inputs.hall = tables[t];
		for (unsigned i = 0; i < sizeof(ok_states); i++) {
			r.sc.inputs.hall.state = ok_states[i];
			run(&r, 200);
		}
		CHECK(r.sc.state.power.state == POWER_READY && r.sc.state.faults.bits == 0);
		CHECK(r.sc.outputs.phase_current_a == GEAR_1_A);

		// Unused state 2 (255 / -1) latches FAULT_HALL after 20 ms.
		r.sc.inputs.hall.state = 2;
		run(&r, FAULTS_HALL_DEBOUNCE_MS - 1);
		CHECK(r.sc.state.faults.bits == 0);
		run(&r, 1);
		CHECK(r.sc.state.faults.bits == (1U << FAULT_HALL) && r.sc.outputs.phase_current_a == 0.0f);
	}
}

static void test_hall_skipped_when_unconfigured(void) {
	rig_t r;
	rig_init(&r);
	r.sc.inputs.hall = (hall_input_t){ .mode = HALL_MODE_NONE, .port_ok = false, .state = 7, .table = { 0 } };
	run(&r, 1000);
	CHECK(r.sc.state.power.state == POWER_READY && r.sc.state.faults.bits == 0);
	CHECK(r.sc.outputs.phase_current_a == GEAR_1_A);
}

static void test_brake_held_through_power_on_latches_nothing(void) {
	// Digital brake held active-low through boot, then released.
	rig_t r;
	rig_init(&r);
	r.sc.inputs.sensors.brake_digital.level[0] = INPUT_LEVEL_LOW;
	run(&r, 3000);
	CHECK(r.sc.state.power.state == POWER_READY && r.sc.state.ride.mode_picked);
	CHECK(r.sc.state.faults.bits == 0);
	CHECK(r.sc.outputs.assist.bound == CORE_BOUND_BRAKE && r.sc.outputs.phase_current_a == 0.0f);
	r.sc.inputs.sensors.brake_digital.level[0] = INPUT_LEVEL_HIGH;
	run(&r, 1000);
	CHECK(r.sc.outputs.phase_current_a == GEAR_1_A && r.sc.state.faults.bits == 0);

	// Analog brake held above threshold through boot, then released.
	rig_init(&r);
	r.sc.inputs.sensors.brake_digital.status = SIGNAL_ABSENT;
	r.sc.inputs.sensors.brake_analog =
			(analog_input_t){ .status = SIGNAL_OK, .fresh = true, .voltage_v = 2.5f, .ref_v = 3.3f };
	run(&r, 3000);
	CHECK(r.sc.state.power.state == POWER_READY && r.sc.state.faults.bits == 0);
	CHECK(r.sc.outputs.assist.bound == CORE_BOUND_BRAKE && r.sc.outputs.phase_current_a == 0.0f);
	r.sc.inputs.sensors.brake_analog.voltage_v = 0.5f;
	run(&r, 1000);
	CHECK(r.sc.outputs.phase_current_a == GEAR_1_A && r.sc.state.faults.bits == 0);
}

static bool unloaded(const rig_t *r) {
	return (r->sc.state.torque_unloaded_mask & (uint8_t)(1U << r->sc.state.ride.ride_mode)) != 0;
}

static void test_foot_on_pedal_with_stored_zero_then_lifted_no_lurch(void) {
	const uint16_t filters_ms[] = { 100, 1000 };
	for (unsigned i = 0; i < sizeof(filters_ms) / sizeof(filters_ms[0]); i++) {
		rig_t r;
		rig_init(&r);
		r.p.torque_filter_ms = filters_ms[i];
		r.sc.inputs.sensors.pas.status = SIGNAL_ABSENT;
		r.sc.inputs.stored_torque_zero_v = TORQUE_ZERO_V;
		set_analog_torque(&r, 30.0f);

		// Boot retry runs for 3 * torque_zero_window_ms (600 ms), then READY with unload cut.
		run(&r, 3 * r.p.torque_zero_window_ms);
		CHECK(!r.sc.state.ride.mode_picked && r.sc.outputs.assist.bound == CORE_BOUND_NOT_READY);
		run(&r, 2000);
		CHECK(r.sc.state.power.state == POWER_READY && r.sc.state.ride.mode == MODE_ID_TORQUE);
		CHECK(!unloaded(&r) && r.sc.state.faults.bits == 0);
		CHECK(r.sc.outputs.assist.bound == CORE_BOUND_TORQUE_UNLOAD);
		CHECK(r.sc.outputs.assist.command_a == 0.0f && r.sc.outputs.phase_current_a == 0.0f);

		// Just above deadband stays locked; lifting foot reseeds smoothing so assist stays 0 A.
		set_analog_torque(&r, r.p.torque_deadband_nm[MODE_RIDE_NORMAL] + 0.05f);
		run(&r, 50);
		CHECK(!unloaded(&r) && r.sc.outputs.assist.bound == CORE_BOUND_TORQUE_UNLOAD);

		// Lift foot off pedal: smoothing reseeds so assist stays strictly 0 A (no surge).
		set_analog_torque(&r, 0.0f);
		for (uint32_t ms = 0; ms < 1000; ms++) {
			run(&r, 1);
			CHECK(unloaded(&r));
			CHECK(r.sc.outputs.assist.command_a == 0.0f && r.sc.outputs.phase_current_a == 0.0f);
		}
		CHECK(r.sc.state.faults.bits == 0);

		// Pressing the pedal now gives assist.
		set_analog_torque(&r, 22.0f);
		run(&r, 3000);
		CHECK_NEAR(r.sc.outputs.phase_current_a, 3.0f, 0.2f);
		CHECK(r.sc.state.faults.bits == 0);
	}
}

// Raw torque (before smoothing) unlocks while pedalling even when smoothed torque stays above deadband.
static void test_foot_on_pedal_raw_unlocks_while_pedalling(void) {
	rig_t r;
	rig_init(&r);
	r.sc.inputs.has_stored_last_mode = true;
	r.sc.inputs.stored_last_mode = MODE_ID_TORQUE;
	r.sc.inputs.stored_torque_zero_v = TORQUE_ZERO_V;
	r.p.torque_slope_nm_per_v = 64.0f; // 2.0 Nm / 64 = 0.03125 V, exact in float32
	r.p.torque_smoothing = PARAMS_TORQUE_SMOOTHING_HALF_REV;
	set_analog_torque(&r, 30.0f);

	// Pedal from boot above deadband: half-rev average sits at 30 Nm, still locked.
	run(&r, 1000);
	CHECK(r.sc.state.power.state == POWER_READY && r.sc.state.ride.mode == MODE_ID_TORQUE);
	CHECK(!unloaded(&r) && r.sc.outputs.assist.bound == CORE_BOUND_TORQUE_UNLOAD);
	CHECK(r.sc.state.torque.method == TORQUE_METHOD_HALF_REV);
	CHECK(r.sc.state.torque.torque_nm.value > 25.0f);

	// One tick at deadband unlocks on raw torque even though the half-rev average was ~30 Nm.
	set_analog_torque(&r, r.p.torque_deadband_nm[MODE_RIDE_NORMAL]);
	run(&r, 1);
	CHECK(unloaded(&r));
	CHECK(r.sc.outputs.phase_current_a == 0.0f); // reseeded to deadband, no jump

	// Next pedal stroke ramps assist cleanly.
	set_analog_torque(&r, 30.0f);
	run(&r, 1000);
	CHECK(r.sc.outputs.phase_current_a > 3.5f && r.sc.state.faults.bits == 0);
}

static void test_foot_on_pedal_without_stored_zero_then_lifted(void) {
	// 1. Torque-only, lifted inside the boot window: calibrates zero, no fault, assist works.
	rig_t r;
	rig_init(&r);
	r.sc.inputs.sensors.pas.status = SIGNAL_ABSENT;
	set_analog_torque(&r, 20.0f);
	run(&r, 200);
	CHECK(!r.sc.state.torque.zero.zero_valid && r.sc.state.faults.bits == 0);
	set_analog_torque(&r, 0.0f);
	run(&r, r.p.torque_zero_window_ms + 5);
	CHECK(r.sc.state.torque.zero.zero_valid && r.sc.state.ride.mode_picked && r.sc.state.ride.mode == MODE_ID_TORQUE);
	CHECK(unloaded(&r) && r.sc.state.faults.bits == 0);
	set_analog_torque(&r, 50.0f);
	run(&r, 1000);
	CHECK(r.sc.outputs.phase_current_a == GEAR_1_A);

	// 2. Torque + PAS stopped at 0 rpm, foot held past boot window: falls back to PAS with no fault;
	// lifting foot calibrates zero and makes TORQUE selectable and working.
	rig_init(&r);
	r.pedalling = false;
	r.sc.inputs.sensors.pas.age_us = INPUT_NO_PULSE;
	r.sc.inputs.has_stored_last_mode = true;
	r.sc.inputs.stored_last_mode = MODE_ID_TORQUE;
	set_analog_torque(&r, 20.0f);
	run(&r, r.p.sensor_fault_time_ms + 50);
	CHECK(r.sc.state.ride.mode_picked && r.sc.state.ride.mode == MODE_ID_PAS && r.sc.state.faults.bits == 0);
	set_analog_torque(&r, 0.0f);
	run(&r, r.p.torque_zero_window_ms + 5);
	CHECK(r.sc.state.torque.zero.zero_valid && unloaded(&r));
	CHECK(send_request(&r, RIDE_REQ_SET_MODE, MODE_ID_TORQUE) == RIDE_RESULT_APPLIED);
	set_analog_torque(&r, 50.0f);
	run(&r, 1000);
	CHECK(r.sc.outputs.phase_current_a == GEAR_1_A && r.sc.state.faults.bits == 0);

	// 3. Torque-only (CAN sensor reporting 0 rpm), foot held past boot window: picks TORQUE awaiting
	// zero with no fault; lifting foot calibrates zero and unlocks assist.
	rig_init(&r);
	r.sc.inputs.sensors.pas.status = SIGNAL_ABSENT;
	r.p.can_torque_sensor = PARAMS_CAN_TORQUE_SENSOR_BAFANG;
	r.p.torque_zero_v = 0.75f;
	r.p.torque_slope_nm_per_v = 100.0f;
	set_bafang_mv(&r, 1200, 0); // 45 Nm, 0 rpm
	for (uint32_t ms = 0; ms < r.p.sensor_fault_time_ms + 50U; ms++) {
		if (ms % 10 == 0) {
			set_bafang_mv(&r, 1200, 0);
		} else {
			r.sc.inputs.sensors.can_torque.fresh = false;
		}
		run(&r, 1);
	}
	CHECK(r.sc.state.ride.mode_picked && r.sc.state.ride.mode == MODE_ID_TORQUE && r.sc.state.faults.bits == 0);
	CHECK(r.sc.outputs.assist.bound == CORE_BOUND_TORQUE_UNLOAD && r.sc.outputs.phase_current_a == 0.0f);
	for (uint32_t ms = 0; ms < r.p.torque_zero_window_ms + 20U; ms++) {
		if (ms % 10 == 0) {
			set_bafang_mv(&r, 750, 0); // unloaded
		} else {
			r.sc.inputs.sensors.can_torque.fresh = false;
		}
		run(&r, 1);
	}
	CHECK(r.sc.state.torque.zero.zero_valid && unloaded(&r) && r.sc.state.faults.bits == 0);
	for (uint32_t ms = 0; ms < 1000; ms++) {
		if (ms % 10 == 0) {
			set_bafang_mv(&r, 1500, 60); // 75 Nm, 60 rpm
		} else {
			r.sc.inputs.sensors.can_torque.fresh = false;
		}
		run(&r, 1);
	}
	CHECK(r.sc.outputs.phase_current_a == GEAR_1_A && r.sc.state.faults.bits == 0);
}

static void test_torque_stuck_high_with_stored_zero_never_assists(void) {
	// Analog torque stuck high from boot: 0 A forever, no fault, no limiter reason.
	rig_t r;
	rig_init(&r);
	r.sc.inputs.sensors.pas.status = SIGNAL_ABSENT;
	r.sc.inputs.stored_torque_zero_v = TORQUE_ZERO_V;
	set_analog_torque(&r, 30.0f);
	for (uint32_t ms = 0; ms < 20000; ms++) {
		run(&r, 1);
		CHECK(r.sc.outputs.assist.command_a == 0.0f && r.sc.outputs.phase_current_a == 0.0f);
	}
	CHECK(r.sc.state.power.state == POWER_READY && r.sc.state.faults.bits == 0);
	CHECK(r.sc.outputs.assist.bound == CORE_BOUND_TORQUE_UNLOAD);
	CHECK(r.sc.outputs.assist.reason == LIMIT_REASON_NONE);

	// A rail reading at boot (where torque.c clears raw_nm to 0) must not falsely unlock the gate.
	rig_init(&r);
	r.sc.inputs.sensors.pas.status = SIGNAL_ABSENT;
	r.sc.inputs.stored_torque_zero_v = TORQUE_ZERO_V;
	r.sc.inputs.sensors.torque =
			(analog_input_t){ .status = SIGNAL_OK, .fresh = true, .voltage_v = 0.0f, .ref_v = 3.3f };
	run(&r, 100);
	CHECK(!unloaded(&r));
	set_analog_torque(&r, 30.0f);
	run(&r, 2000);
	CHECK(!unloaded(&r) && r.sc.outputs.phase_current_a == 0.0f);
	CHECK(r.sc.outputs.assist.bound == CORE_BOUND_TORQUE_UNLOAD);

	// Booting in PAS with a stuck-high torque sensor: PAS works, switching to TORQUE cuts to 0 A.
	rig_init(&r);
	r.sc.inputs.stored_torque_zero_v = TORQUE_ZERO_V;
	set_analog_torque(&r, 30.0f);
	run(&r, 1500);
	CHECK(r.sc.state.ride.mode == MODE_ID_PAS && r.sc.outputs.phase_current_a == GEAR_1_A);
	CHECK(send_request(&r, RIDE_REQ_SET_MODE, MODE_ID_TORQUE) == RIDE_RESULT_APPLIED);
	CHECK(r.sc.outputs.phase_current_a == 0.0f && r.sc.outputs.assist.bound == CORE_BOUND_TORQUE_UNLOAD);
	CHECK(r.sc.state.ramped.phase_a == 0.0f);
	run(&r, 10000);
	CHECK(r.sc.outputs.phase_current_a == 0.0f && r.sc.state.faults.bits == 0);

	// Normal deadband > Mountain deadband: stuck between the two must stay locked in Mountain.
	rig_init(&r);
	r.sc.inputs.sensors.pas.status = SIGNAL_ABSENT;
	r.sc.inputs.stored_torque_zero_v = TORQUE_ZERO_V;
	r.p.torque_deadband_nm[MODE_RIDE_NORMAL] = 5.0f;
	r.p.torque_deadband_nm[MODE_RIDE_MOUNTAIN] = 2.0f;
	set_analog_torque(&r, 3.5f);
	run(&r, 1000);
	CHECK(r.sc.state.power.state == POWER_READY && unloaded(&r) && r.sc.outputs.phase_current_a == 0.0f);
	CHECK(send_request(&r, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN) == RIDE_RESULT_APPLIED);
	CHECK(!unloaded(&r) && r.sc.outputs.assist.bound == CORE_BOUND_TORQUE_UNLOAD);
	CHECK(r.sc.outputs.phase_current_a == 0.0f);
	run(&r, 1000);
	CHECK(r.sc.outputs.phase_current_a == 0.0f && r.sc.state.faults.bits == 0);

	// OFF -> fresh BOOT re-arms the unload interlock.
	set_analog_torque(&r, 0.0f);
	run(&r, 10);
	CHECK(unloaded(&r));
	set_analog_torque(&r, 30.0f);
	run(&r, 500);
	CHECK(r.sc.outputs.phase_current_a > 0.0f);
	r.display_on = false;
	r.sc.inputs.display_off = true;
	run(&r, 1);
	r.sc.inputs.display_off = false;
	r.display_on = true;
	run(&r, 1500);
	CHECK(r.sc.state.power.state == POWER_READY && !unloaded(&r));
	CHECK(r.sc.outputs.assist.bound == CORE_BOUND_TORQUE_UNLOAD && r.sc.outputs.phase_current_a == 0.0f);
}

static void test_ride_mode_switch_from_locked_mode_reseeds_no_lurch(void) {
	const uint16_t filters_ms[] = { 100, 1000 };
	for (unsigned i = 0; i < sizeof(filters_ms) / sizeof(filters_ms[0]); i++) {
		// 1. Normal deadband (5 Nm) > Mountain deadband (2 Nm): hold 30 Nm through boot, enter
		// Mountain, ease to 4 Nm (unlocks Normal while Mountain stays locked), then switch to Normal.
		rig_t r;
		rig_init(&r);
		r.sc.inputs.sensors.pas.status = SIGNAL_ABSENT;
		r.sc.inputs.stored_torque_zero_v = TORQUE_ZERO_V;
		r.p.torque_filter_ms = filters_ms[i];
		r.p.torque_deadband_nm[MODE_RIDE_NORMAL] = 5.0f;
		r.p.torque_deadband_nm[MODE_RIDE_MOUNTAIN] = 2.0f;
		set_analog_torque(&r, 30.0f);
		run(&r, 3 * r.p.torque_zero_window_ms + 50);
		CHECK(r.sc.state.power.state == POWER_READY && !unloaded(&r));
		CHECK(send_request(&r, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN) == RIDE_RESULT_APPLIED);
		set_analog_torque(&r, 4.0f);
		run(&r, 50); // Normal bit is now set while smooth_nm is still ~20+ Nm
		CHECK(!unloaded(&r) && r.sc.state.torque.torque_nm.value > 15.0f);
		CHECK(send_request(&r, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_NORMAL) == RIDE_RESULT_APPLIED);
		CHECK(unloaded(&r) && r.sc.outputs.phase_current_a == 0.0f && r.sc.outputs.assist.command_a == 0.0f);
		for (uint32_t ms = 0; ms < 1000; ms++) {
			run(&r, 1);
			CHECK(r.sc.outputs.phase_current_a == 0.0f && r.sc.outputs.assist.command_a == 0.0f);
		}

		// 2. Mirror: Mountain deadband (5 Nm) > Normal deadband (2 Nm), switch to Mountain in window.
		rig_init(&r);
		r.sc.inputs.sensors.pas.status = SIGNAL_ABSENT;
		r.sc.inputs.stored_torque_zero_v = TORQUE_ZERO_V;
		r.p.torque_filter_ms = filters_ms[i];
		r.p.torque_deadband_nm[MODE_RIDE_NORMAL] = 2.0f;
		r.p.torque_deadband_nm[MODE_RIDE_MOUNTAIN] = 5.0f;
		set_analog_torque(&r, 30.0f);
		run(&r, 3 * r.p.torque_zero_window_ms + 50);
		CHECK(r.sc.state.power.state == POWER_READY && !unloaded(&r));
		set_analog_torque(&r, 4.0f);
		run(&r, 50); // Mountain bit is now set while smooth_nm is still ~20+ Nm
		CHECK(!unloaded(&r) && r.sc.state.torque.torque_nm.value > 15.0f);
		CHECK(send_request(&r, RIDE_REQ_SET_RIDE_MODE, MODE_RIDE_MOUNTAIN) == RIDE_RESULT_APPLIED);
		CHECK(unloaded(&r) && r.sc.outputs.phase_current_a == 0.0f && r.sc.outputs.assist.command_a == 0.0f);
		for (uint32_t ms = 0; ms < 1000; ms++) {
			run(&r, 1);
			CHECK(r.sc.outputs.phase_current_a == 0.0f && r.sc.outputs.assist.command_a == 0.0f);
		}
	}
}

static void test_no_torque_sensor(void) {
	rig_t r;
	rig_init(&r);
	CHECK(r.sc.inputs.sensors.torque.status == SIGNAL_ABSENT);
	run(&r, 1);
	CHECK(r.sc.state.power.state == POWER_BOOT);
	run(&r, 1);
	CHECK(r.sc.state.power.state == POWER_READY && r.sc.state.ride.mode == MODE_ID_PAS);
	run(&r, 1000);
	CHECK(r.sc.outputs.phase_current_a == GEAR_1_A && r.sc.state.faults.bits == 0);
}

void run_core_selftest_tests(void) {
	RUN_TEST(test_hall_failures_at_boot_hold_selftest_and_latch);
	RUN_TEST(test_hall_failures_while_riding_and_single_glitch);
	RUN_TEST(test_hall_unplug_on_selftest_exit_tick_never_drives);
	RUN_TEST(test_60_degree_hall_motor_drives_and_faults_on_unused_states);
	RUN_TEST(test_hall_skipped_when_unconfigured);
	RUN_TEST(test_brake_held_through_power_on_latches_nothing);
	RUN_TEST(test_foot_on_pedal_with_stored_zero_then_lifted_no_lurch);
	RUN_TEST(test_ride_mode_switch_from_locked_mode_reseeds_no_lurch);
	RUN_TEST(test_foot_on_pedal_raw_unlocks_while_pedalling);
	RUN_TEST(test_foot_on_pedal_without_stored_zero_then_lifted);
	RUN_TEST(test_torque_stuck_high_with_stored_zero_never_assists);
	RUN_TEST(test_no_torque_sensor);
}
