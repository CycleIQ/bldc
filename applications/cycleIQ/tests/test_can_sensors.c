#include "test.h"

#include "core/can_sensors.h"
#include "core/core.h"
#include "core/inputs_view.h"
#include "scenario.h"

#define TIMEOUT_MS 50

typedef struct {
	can_torque_sensor_t c;
	params_t p;
	uint32_t now_ms;
} rig_t;

static rig_t rig(void) {
	rig_t r = { .now_ms = 1000 };
	params_defaults(&r.p);
	r.p.can_torque_sensor = PARAMS_CAN_TORQUE_SENSOR_BAFANG;
	r.p.can_sensor_timeout_ms = TIMEOUT_MS;
	return r;
}

static can_frame_input_t bafang(uint16_t torque_mv, uint8_t cadence_rpm) {
	return (can_frame_input_t){
		.fresh = true, .len = 4, .data = { (uint8_t)(torque_mv & 0xFF), (uint8_t)(torque_mv >> 8), cadence_rpm, 0x01 }
	};
}

static void step(rig_t *r, can_frame_input_t frame) {
	can_sensors_step(&r->c, &r->p, &frame, r->now_ms);
}

static bool both(const rig_t *r, signal_status_t status) {
	return r->c.torque_v.status == status && r->c.cadence_rpm.status == status;
}

static const can_frame_input_t no_frame = { 0 };

static void test_bafang_frame(void) {
	rig_t r = rig();
	CHECK(can_sensors_frame_id(&r.p) == 0x01F83100U);
	step(&r, (can_frame_input_t){ .fresh = true, .len = 4, .data = { 0xEE, 0x02, 0x00, 0x01 } });
	CHECK(both(&r, SIGNAL_OK));
	CHECK_NEAR(r.c.torque_v.value, 0.75f, 1e-6f);
	CHECK(r.c.cadence_rpm.value == 0.0f);
	step(&r, bafang(3200, 87));
	CHECK_NEAR(r.c.torque_v.value, 3.2f, 1e-6f);
	CHECK(r.c.cadence_rpm.value == 87.0f);
	CHECK(r.c.frames == 2);
}

static void test_absent_when_not_configured(void) {
	rig_t r = rig();
	r.p.can_torque_sensor = PARAMS_CAN_TORQUE_SENSOR_NONE;
	CHECK(can_sensors_frame_id(&r.p) == 0);
	step(&r, bafang(750, 0));
	CHECK(both(&r, SIGNAL_ABSENT));
}

static void test_stale_until_the_first_frame_and_after_the_timeout(void) {
	rig_t r = rig();
	r.now_ms = UINT32_MAX - 20; // the timeout spans the clock wrap
	step(&r, no_frame);
	CHECK(both(&r, SIGNAL_STALE));
	step(&r, bafang(1000, 60));
	for (int i = 0; i < TIMEOUT_MS; i++) {
		r.now_ms++;
		step(&r, no_frame);
		CHECK(both(&r, SIGNAL_OK));
	}
	r.now_ms++;
	step(&r, no_frame);
	CHECK(both(&r, SIGNAL_STALE));
	CHECK(r.c.torque_v.value == 1.0f); // kept for diagnostics
	step(&r, bafang(1000, 60));
	CHECK(both(&r, SIGNAL_OK));
}

static void test_age_counts_from_reception(void) {
	rig_t r = rig();
	can_frame_input_t frame = bafang(1000, 60);
	frame.age_ms = TIMEOUT_MS;
	step(&r, frame);
	CHECK(both(&r, SIGNAL_OK) && r.c.torque_v.t_ms == r.now_ms - TIMEOUT_MS);
	frame.age_ms = TIMEOUT_MS + 1;
	step(&r, frame);
	CHECK(both(&r, SIGNAL_STALE));
}

static void test_malformed_frame_is_invalid_until_a_good_one_or_the_timeout(void) {
	const uint8_t lens[] = { 0, 3, 5, 8, 15 };
	rig_t r = rig();
	for (unsigned i = 0; i < sizeof(lens); i++) {
		step(&r, bafang(1000, 60));
		CHECK(both(&r, SIGNAL_OK));
		can_frame_input_t bad = bafang(3000, 60);
		bad.len = lens[i];
		step(&r, bad);
		CHECK(both(&r, SIGNAL_INVALID));
		r.now_ms++;
		step(&r, no_frame);
		CHECK(both(&r, SIGNAL_INVALID));
	}
	r.now_ms += TIMEOUT_MS;
	step(&r, no_frame);
	CHECK(both(&r, SIGNAL_STALE));
}

// core_step() with a frame every 10 ms.
typedef struct {
	uint16_t torque_mv;
	uint8_t cadence_rpm;
	bool silent;
} bus_t;

static void send(scenario_t *sc, uint32_t elapsed_ms, void *ctx) {
	const bus_t *bus = ctx;
	bool due = !bus->silent && elapsed_ms % 10 == 0;
	sc->inputs.sensors.can_torque = due ? bafang(bus->torque_mv, bus->cadence_rpm) : no_frame;
}

static void core_rig(scenario_t *sc, params_t *p) {
	params_defaults(p);
	p->can_torque_sensor = PARAMS_CAN_TORQUE_SENSOR_BAFANG;
	p->torque_zero_v = 0.75f;
	p->torque_slope_nm_per_v = 1000.0f / 35.0f;
	p->torque_filter_ms = 0;
	scenario_init(sc, 0);
	sc->inputs.params = p;
	// A healthy analog pin and a still PAS, which must not be used.
	sc->inputs.sensors.torque =
			(analog_input_t){ .status = SIGNAL_OK, .fresh = true, .voltage_v = 0.8f, .ref_v = 3.3f };
	sc->inputs.sensors.pas = (pulse_input_t){ .status = SIGNAL_OK, .age_us = INPUT_NO_PULSE };
}

static void test_core_zeroes_and_reads_torque_from_can(void) {
	scenario_t sc;
	params_t p;
	core_rig(&sc, &p);
	const torque_t *t = &sc.state.torque;

	scenario_run(&sc, 30, NULL, NULL, NULL);
	CHECK(t->torque_nm.status == SIGNAL_INVALID && !t->zero.zero_valid); // no frame yet

	bus_t bus = { .torque_mv = 760 };
	scenario_run(&sc, 300, send, NULL, &bus);
	CHECK(t->zero.measured);
	CHECK_NEAR(t->zero.zero_v, 0.76f, 1e-4f);
	CHECK(t->torque_nm.status == SIGNAL_OK);
	CHECK_NEAR(t->torque_nm.value, 0.0f, 0.01f);

	bus.torque_mv = 1460;
	scenario_run(&sc, 100, send, NULL, &bus);
	CHECK_NEAR(t->torque_nm.value, 20.0f, 0.05f);
	CHECK(t->method == TORQUE_METHOD_LOW_PASS);

	bus.cadence_rpm = 60;
	scenario_run(&sc, 1000, send, NULL, &bus);
	CHECK(t->method == TORQUE_METHOD_HALF_REV);
	CHECK_NEAR(t->rider_power_w.value, 20.0f * 6.2832f, 0.5f);

	inputs_view_t view = { 0 };
	inputs_view_fold_signals(&view, &sc.state);
	CHECK(view.can.torque_v.value == 1.46f && view.can.cadence_rpm.value == 60.0f);
	CHECK(view.can.frames == sc.state.can.frames && view.can.frames == 140);
}

static void test_core_full_scale_is_valid_and_a_rail_is_not(void) {
	scenario_t sc;
	params_t p;
	core_rig(&sc, &p);
	sc.inputs.stored_torque_zero_v = 0.75f;
	bus_t bus = { .torque_mv = 3250, .cadence_rpm = 60 };
	scenario_run(&sc, 20, send, NULL, &bus);
	CHECK(sc.state.torque.torque_nm.status == SIGNAL_OK);
	const uint16_t rails[] = { 0, 50, 3350, 5000, UINT16_MAX };
	for (unsigned i = 0; i < sizeof(rails) / sizeof(rails[0]); i++) {
		bus.torque_mv = rails[i];
		scenario_run(&sc, 20, send, NULL, &bus);
		CHECK(sc.state.torque.torque_nm.status == SIGNAL_INVALID && sc.state.torque.torque_nm.value == 0.0f);
	}
}

static void test_core_silent_sensor_never_falls_back_to_the_pin(void) {
	scenario_t sc;
	params_t p;
	core_rig(&sc, &p);
	sc.inputs.stored_torque_zero_v = 0.75f;
	bus_t bus = { .torque_mv = 1450, .cadence_rpm = 60 };
	scenario_run(&sc, 11, send, NULL, &bus); // the last frame is on the last tick
	bus.silent = true;
	scenario_run(&sc, p.can_sensor_timeout_ms, send, NULL, &bus);
	CHECK(sc.state.torque.torque_nm.status == SIGNAL_OK);
	scenario_run(&sc, 1, send, NULL, &bus);
	CHECK(sc.state.torque.torque_nm.status == SIGNAL_INVALID && sc.state.torque.torque_nm.value == 0.0f);
	scenario_run(&sc, 500, send, NULL, &bus);
	CHECK(sc.state.torque.torque_nm.status == SIGNAL_INVALID);
}

// The PAS reads 0 rpm here; the CAN cadence has to block the zero.
static void test_core_turning_crank_blocks_the_zero(void) {
	scenario_t sc;
	params_t p;
	core_rig(&sc, &p);
	bus_t bus = { .torque_mv = 760, .cadence_rpm = 40 };
	scenario_run(&sc, 1000, send, NULL, &bus);
	CHECK(!sc.state.torque.zero.zero_valid);
	CHECK(sc.state.torque.torque_nm.status == SIGNAL_INVALID);
}

void run_can_sensors_tests(void) {
	RUN_TEST(test_bafang_frame);
	RUN_TEST(test_absent_when_not_configured);
	RUN_TEST(test_stale_until_the_first_frame_and_after_the_timeout);
	RUN_TEST(test_age_counts_from_reception);
	RUN_TEST(test_malformed_frame_is_invalid_until_a_good_one_or_the_timeout);
	RUN_TEST(test_core_zeroes_and_reads_torque_from_can);
	RUN_TEST(test_core_full_scale_is_valid_and_a_rail_is_not);
	RUN_TEST(test_core_silent_sensor_never_falls_back_to_the_pin);
	RUN_TEST(test_core_turning_crank_blocks_the_zero);
}
