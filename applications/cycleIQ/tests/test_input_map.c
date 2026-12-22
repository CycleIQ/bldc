#include "test.h"

#include "core/core.h"
#include "core/input_map.h"
#include "core/input_plan.h"
#include "cycleiq_pins_cycleiq_mini.h"

#include <string.h>

#define REF_V 3.3f

enum { PA5, PA6, PB6, PB10, PB11, PC4 };

// The plan, the per-pin samples and the map of one boot, as hal_sampler and
// hal_inputs hold them.
typedef struct {
	params_t p;
	input_ch_t plan[PIN_ROLES_MAX_PINS];
	pin_samples_t s;
	input_map_t map;
	sensor_inputs_t in;
} rig_t;

static void no_roles(rig_t *r) {
	memset(r, 0, sizeof(*r));
	params_defaults(&r->p);
	memset(r->p.pin_role, PARAMS_PIN_ROLE_NONE, sizeof(r->p.pin_role));
}

static bool boot(rig_t *r) {
	bool ok = input_plan_build(&cycleiq_pins_cycleiq_mini, &r->p, 0, REF_V, r->plan, &r->s.roles);
	for (size_t i = 0; i < PIN_ROLES_MAX_PINS; i++) {
		r->s.pins[i] = (pin_sample_t){ .role = r->plan[i].role };
	}
	input_map_init(&r->map, &r->p);
	return ok;
}

// An upstream peripheral takes a pin while sampling, as hal_sampler_take() handles it.
static bool take_over(rig_t *r, uint32_t upstream) {
	bool conflict = input_plan_upstream_conflict(&cycleiq_pins_cycleiq_mini, r->plan, upstream, &r->s.roles, NULL);
	if (conflict) {
		memset(r->s.pins, 0, sizeof(r->s.pins));
	}
	return conflict;
}

static const sensor_inputs_t *read(rig_t *r) {
	input_map_read(&r->map, &r->s, REF_V, &r->in);
	return &r->in;
}

static bool statuses(rig_t *r, uint8_t pas, uint8_t wheel, uint8_t torque, uint8_t brake_analog, uint8_t brake_digital,
		uint8_t motor_ntc) {
	const sensor_inputs_t *in = read(r);
	return in->pas.status == pas && in->wheel.status == wheel && in->torque.status == torque &&
			in->brake_analog.status == brake_analog && in->brake_digital.status == brake_digital &&
			in->motor_ntc.status == motor_ntc;
}

static void test_default_roles_in_physical_units(void) {
	rig_t r;
	no_roles(&r);
	params_defaults(&r.p);
	CHECK(boot(&r));
	r.s.tick = 1000;
	r.s.pins[PB11].pulse = (sampler_pulse_out_t){
		.edge_count = 2, .last_edge_tick = 990, .last_period_ticks = 278, .has_edge = true
	}; // 1-wire: no direction
	r.s.pins[PA5].analog = (sampler_analog_t){ .sum = 10 * 2047 + 5, .n = 10 };
	r.s.pins[PC4].pulse = (sampler_pulse_out_t){
		.edge_count = 1, .last_edge_tick = 500, .last_period_ticks = 3168, .has_edge = true
	};
	r.s.pins[PC4].analog = (sampler_analog_t){ .sum = 4 * 1365, .n = 4 };
	CHECK(statuses(&r, SIGNAL_OK, SIGNAL_OK, SIGNAL_OK, SIGNAL_ABSENT, SIGNAL_ABSENT, SIGNAL_OK));
	CHECK(r.in.pas.forward_pulses == 2 && r.in.pas.backward_pulses == 0 && !r.in.pas.backward);
	CHECK(r.in.pas.period_us == 27800 && r.in.pas.age_us == 1000);
	CHECK(r.in.wheel.forward_pulses == 1 && r.in.wheel.period_us == 316800 && r.in.wheel.age_us == 50000);
	CHECK(r.in.torque.fresh && r.in.torque.ref_v == REF_V);
	CHECK_NEAR(r.in.torque.voltage_v, 1.65f, 1e-5f);
	CHECK(r.in.motor_ntc.fresh);
	CHECK_NEAR(r.in.motor_ntc.voltage_v, 1.1f, 1e-5f);
}

static void test_each_role_reaches_its_input(void) {
	rig_t r;
	no_roles(&r);
	r.p.pin_role[PA5] = PARAMS_PIN_ROLE_BRAKE_ANALOG;
	r.p.pin_role[PB6] = PARAMS_PIN_ROLE_BRAKE_DIGITAL;
	r.p.pin_role[PB10] = PARAMS_PIN_ROLE_BRAKE_DIGITAL;
	r.p.pin_role[PB11] = PARAMS_PIN_ROLE_WHEEL;
	r.p.pin_role[PC4] = PARAMS_PIN_ROLE_MOTOR_NTC;
	CHECK(boot(&r));
	r.s.pins[PA5].analog = (sampler_analog_t){ .sum = 4095, .n = 1 };
	r.s.pins[PB6].level = 1;
	r.s.pins[PB10].level = SAMPLER_LEVEL_UNKNOWN;
	r.s.pins[PB11].pulse.edge_count = 7;
	r.s.pins[PC4].analog = (sampler_analog_t){ .sum = 819, .n = 1 };
	CHECK(statuses(&r, SIGNAL_ABSENT, SIGNAL_OK, SIGNAL_ABSENT, SIGNAL_OK, SIGNAL_OK, SIGNAL_OK));
	CHECK(r.in.brake_analog.voltage_v == REF_V);
	CHECK(r.in.brake_digital.count == 2);
	CHECK(r.in.brake_digital.level[0] == INPUT_LEVEL_HIGH && r.in.brake_digital.level[1] == INPUT_LEVEL_UNKNOWN);
	CHECK(r.in.wheel.forward_pulses == 7);
	CHECK_NEAR(r.in.motor_ntc.voltage_v, 0.66f, 1e-5f);
	r.s.pins[PB10].level = 0;
	CHECK(read(&r)->brake_digital.level[1] == INPUT_LEVEL_LOW);
}

// pas_b alone makes the sensor 2-wire, on either side of pas_a; its pulses come on the pas_a pin.
static void test_two_wire_pas(void) {
	for (int swap = 0; swap < 2; swap++) {
		uint8_t a = swap ? PB10 : PB11;
		rig_t r;
		no_roles(&r);
		r.p.pin_role[a] = PARAMS_PIN_ROLE_PAS_A;
		r.p.pin_role[swap ? PB11 : PB10] = PARAMS_PIN_ROLE_PAS_B;
		CHECK(boot(&r));
		r.s.tick = 100;
		r.s.pins[a].pulse = (sampler_pulse_out_t){ .edge_count = 1,
			.reverse_edge_count = 2,
			.last_edge_tick = 100,
			.last_period_ticks = 50,
			.direction = -1,
			.has_edge = true };
		CHECK(read(&r)->pas.status == SIGNAL_OK && r.in.pas.backward);
		CHECK(r.in.pas.forward_pulses == 1 && r.in.pas.backward_pulses == 2);
		CHECK(r.in.pas.period_us == 5000 && r.in.pas.age_us == 0);
		r.s.pins[a].pulse.direction = 1;
		CHECK(!read(&r)->pas.backward);
	}
}

static void test_rejected_roles_are_invalid_and_missing_ones_absent(void) {
	rig_t r;
	no_roles(&r);
	r.p.pin_role[PB11] = PARAMS_PIN_ROLE_PAS_B; // without pas_a
	CHECK(!boot(&r) && r.s.roles.error == PIN_ROLES_ERR_PAS_B_ALONE);
	CHECK(statuses(&r, SIGNAL_INVALID, SIGNAL_ABSENT, SIGNAL_ABSENT, SIGNAL_ABSENT, SIGNAL_ABSENT, SIGNAL_ABSENT));

	// One bad role rejects them all; the sensors that aren't configured stay absent.
	no_roles(&r);
	params_defaults(&r.p);
	r.p.pin_role[PB6] = PARAMS_PIN_ROLE_TORQUE_ANALOG;
	CHECK(!boot(&r) && r.s.roles.error == PIN_ROLES_ERR_CAPABILITY);
	CHECK(statuses(&r, SIGNAL_INVALID, SIGNAL_INVALID, SIGNAL_INVALID, SIGNAL_ABSENT, SIGNAL_ABSENT, SIGNAL_INVALID));

	no_roles(&r);
	r.p.pin_role[PB6] = PARAMS_PIN_ROLE_BRAKE_DIGITAL;
	r.p.pin_role[PA5] = PARAMS_PIN_ROLE_BRAKE_ANALOG;
	r.p.pin_role[PC4] = PARAMS_PIN_ROLE_MOTOR_NTC_WHEEL + 1;
	CHECK(!boot(&r) && r.s.roles.error == PIN_ROLES_ERR_BAD_VALUE);
	CHECK(statuses(&r, SIGNAL_ABSENT, SIGNAL_ABSENT, SIGNAL_ABSENT, SIGNAL_INVALID, SIGNAL_INVALID, SIGNAL_ABSENT));

	// The same sensor on two pins.
	const uint8_t twice[] = { PARAMS_PIN_ROLE_TORQUE_ANALOG, PARAMS_PIN_ROLE_BRAKE_ANALOG, PARAMS_PIN_ROLE_MOTOR_NTC };
	for (unsigned i = 0; i < sizeof(twice) / sizeof(twice[0]); i++) {
		no_roles(&r);
		r.p.pin_role[PA5] = r.p.pin_role[PA6] = twice[i];
		CHECK(!boot(&r) && r.s.roles.error == PIN_ROLES_ERR_DUPLICATE_ROLE);
		CHECK(statuses(&r, SIGNAL_ABSENT, SIGNAL_ABSENT, i == 0 ? SIGNAL_INVALID : SIGNAL_ABSENT,
				i == 1 ? SIGNAL_INVALID : SIGNAL_ABSENT, SIGNAL_ABSENT, i == 2 ? SIGNAL_INVALID : SIGNAL_ABSENT));
	}

	// The rejection counts even if a pin still carries its role.
	no_roles(&r);
	r.p.pin_role[PB11] = PARAMS_PIN_ROLE_PAS_A;
	CHECK(boot(&r) && read(&r)->pas.status == SIGNAL_OK);
	r.s.roles.error = PIN_ROLES_ERR_UPSTREAM;
	CHECK(read(&r)->pas.status == SIGNAL_INVALID);

	// Accepted, but the pin isn't sampled.
	no_roles(&r);
	r.p.pin_role[PB6] = r.p.pin_role[PB10] = PARAMS_PIN_ROLE_BRAKE_DIGITAL;
	r.p.pin_role[PB11] = PARAMS_PIN_ROLE_PAS_A;
	CHECK(boot(&r));
	r.s.pins[PB6].role = r.s.pins[PB11].role = PARAMS_PIN_ROLE_NONE;
	CHECK(statuses(&r, SIGNAL_INVALID, SIGNAL_ABSENT, SIGNAL_ABSENT, SIGNAL_ABSENT, SIGNAL_INVALID, SIGNAL_ABSENT));
}

static void test_upstream_conflict_while_running(void) {
	rig_t r;
	no_roles(&r);
	params_defaults(&r.p);
	CHECK(boot(&r));
	r.s.tick = 1000;
	r.s.pins[PB11].pulse =
			(sampler_pulse_out_t){ .edge_count = 1, .last_edge_tick = 990, .last_period_ticks = 278, .has_edge = true };
	r.s.pins[PC4].pulse = r.s.pins[PB11].pulse;
	r.s.pins[PA5].analog = r.s.pins[PC4].analog = (sampler_analog_t){ .sum = 2047, .n = 1 };
	CHECK(!take_over(&r, PIN_UPSTREAM_SERVO_ICU)); // owns PB6, which has no role
	CHECK(statuses(&r, SIGNAL_OK, SIGNAL_OK, SIGNAL_OK, SIGNAL_ABSENT, SIGNAL_ABSENT, SIGNAL_OK));

	CHECK(take_over(&r, PIN_UPSTREAM_I2C2) && r.s.roles.error == PIN_ROLES_ERR_UPSTREAM);
	CHECK(statuses(&r, SIGNAL_INVALID, SIGNAL_INVALID, SIGNAL_INVALID, SIGNAL_ABSENT, SIGNAL_ABSENT, SIGNAL_INVALID));
	CHECK(r.in.pas.forward_pulses == 0 && r.in.pas.age_us == INPUT_NO_PULSE);
	CHECK(!r.in.torque.fresh && r.in.torque.voltage_v == 0.0f);
}

static void test_ticks_without_samples(void) {
	rig_t r;
	no_roles(&r);
	params_defaults(&r.p);
	CHECK(boot(&r));
	const sensor_inputs_t *in = read(&r);
	CHECK(in->torque.status == SIGNAL_OK && !in->torque.fresh && in->torque.voltage_v == 0.0f);
	CHECK(in->torque.ref_v == REF_V);
	CHECK(in->pas.status == SIGNAL_OK && in->pas.forward_pulses == 0);

	r.s.pins[PA5].analog = (sampler_analog_t){ .sum = UINT16_MAX * 4095U, .n = UINT16_MAX };
	CHECK(read(&r)->torque.fresh);
	CHECK_NEAR(r.in.torque.voltage_v, REF_V, 1e-5f);
}

static void test_pulse_age_across_the_wrap_and_past_the_range(void) {
	rig_t r;
	no_roles(&r);
	params_defaults(&r.p);
	CHECK(boot(&r));
	sampler_pulse_out_t *o = &r.s.pins[PB11].pulse;

	// No pulse yet, whatever the other fields say.
	*o = (sampler_pulse_out_t){ .last_edge_tick = 3, .last_period_ticks = 9 };
	r.s.tick = 5;
	CHECK(read(&r)->pas.age_us == INPUT_NO_PULSE && r.in.pas.period_us == 0);

	o->has_edge = true;
	o->last_edge_tick = UINT32_MAX - 4;
	CHECK(read(&r)->pas.age_us == 1000 && r.in.pas.period_us == 900);

	const uint32_t last_exact = UINT32_MAX / SAMPLER_TICK_US;
	r.s.tick = o->last_edge_tick + last_exact;
	CHECK(read(&r)->pas.age_us == last_exact * SAMPLER_TICK_US);
	const uint32_t old[] = { last_exact + 1, 2 * last_exact, SAMPLER_EDGE_MAX_AGE_TICKS };
	for (unsigned i = 0; i < sizeof(old) / sizeof(old[0]); i++) {
		r.s.tick = o->last_edge_tick + old[i];
		o->last_period_ticks = old[i];
		CHECK(read(&r)->pas.age_us == INPUT_NO_PULSE - 1);
		CHECK(r.in.pas.period_us == INPUT_NO_PULSE - 1);
	}
}

// Through core_step(): a wheel whose last pulse is hours old is stopped and,
// with the motor turning, lost; the crank reads stopped.
static void test_very_old_pulses_in_core(void) {
	rig_t r;
	no_roles(&r);
	params_defaults(&r.p);
	CHECK(boot(&r));
	core_state_t state;
	core_init(&state);
	core_outputs_t out;
	core_inputs_t in = { .params = &r.p, .erpm = 4000.0f };
	r.s.pins[PB11].pulse = (sampler_pulse_out_t){ .last_edge_tick = 0, .last_period_ticks = 278, .has_edge = true };
	r.s.pins[PC4].pulse = r.s.pins[PB11].pulse;
	// 10 ticks past the point where ticks * 100 wraps to a fresh-looking 1 ms.
	const uint32_t ages[] = { UINT32_MAX / SAMPLER_TICK_US + 11, SAMPLER_EDGE_MAX_AGE_TICKS };
	for (unsigned i = 0; i < 2; i++) {
		r.s.tick = ages[i];
		for (int step = 0; step < 2; step++) {
			in.sensors = *read(&r);
			core_step(&state, &in, &out);
			in.now_ms += 6000;
		}
		CHECK(state.wheel.speed_kph.status == SIGNAL_OK && state.wheel.speed_kph.value == 0.0f);
		CHECK(state.wheel.pulse_age_ms == (INPUT_NO_PULSE - 1) / 1000U);
		CHECK(state.speed.wheel_sensor_lost);
		CHECK(state.pas.cadence_rpm.value == 0.0f && !state.pas.recent_edge);
		CHECK(state.pas.direction == PAS_DIRECTION_FORWARD);
	}
}

static bool core_statuses(rig_t *r, uint8_t sensors, uint8_t brake) {
	core_state_t state;
	core_init(&state);
	core_outputs_t out;
	core_inputs_t in = { .params = &r->p, .sensors = *read(r) };
	core_step(&state, &in, &out);
	return state.pas.cadence_rpm.status == sensors && state.pas.pedalling.status == sensors &&
			state.wheel.speed_kph.status == sensors && state.torque.torque_nm.status == sensors &&
			state.motor_temp_c.status == sensors && state.brake.braking.status == brake && out.phase_current_a == 0.0f;
}

// Every sensor signal, from the roles through core_step().
static void test_roles_to_signals(void) {
	rig_t r;
	no_roles(&r);
	CHECK(boot(&r));
	CHECK(core_statuses(&r, SIGNAL_ABSENT, SIGNAL_ABSENT));
	r.p.pin_role[PA5] = PARAMS_PIN_ROLE_WHEEL + 100; // rejected, but nothing is configured
	CHECK(!boot(&r));
	CHECK(core_statuses(&r, SIGNAL_ABSENT, SIGNAL_ABSENT));

	no_roles(&r);
	params_defaults(&r.p);
	r.p.torque_zero_window_ms = params_meta[PARAMS_ID_TORQUE_ZERO_WINDOW_MS].min_int;
	r.p.pin_role[PA6] = PARAMS_PIN_ROLE_BRAKE_ANALOG;
	CHECK(boot(&r));
	r.s.pins[PA6].analog = r.s.pins[PC4].analog = (sampler_analog_t){ .sum = 1200, .n = 1 };
	r.s.pins[PA5].analog = (sampler_analog_t){ .sum = 1861, .n = 1 }; // the nominal 1.5 V zero
	core_state_t state;
	core_init(&state);
	core_outputs_t out;
	core_inputs_t in = { .params = &r.p, .stored_torque_zero_v = 1.5f, .sensors = *read(&r) };
	core_step(&state, &in, &out);
	CHECK(state.pas.cadence_rpm.status == SIGNAL_OK && state.wheel.speed_kph.status == SIGNAL_OK);
	CHECK(state.torque.torque_nm.status == SIGNAL_OK && state.motor_temp_c.status == SIGNAL_OK);
	CHECK(state.brake.braking.status == SIGNAL_OK && state.brake.braking.value == 0.0f);

	CHECK(take_over(&r, PIN_UPSTREAM_UART3));
	CHECK(core_statuses(&r, SIGNAL_INVALID, SIGNAL_INVALID));
}

void run_input_map_tests(void) {
	RUN_TEST(test_default_roles_in_physical_units);
	RUN_TEST(test_each_role_reaches_its_input);
	RUN_TEST(test_two_wire_pas);
	RUN_TEST(test_rejected_roles_are_invalid_and_missing_ones_absent);
	RUN_TEST(test_upstream_conflict_while_running);
	RUN_TEST(test_ticks_without_samples);
	RUN_TEST(test_pulse_age_across_the_wrap_and_past_the_range);
	RUN_TEST(test_very_old_pulses_in_core);
	RUN_TEST(test_roles_to_signals);
}
