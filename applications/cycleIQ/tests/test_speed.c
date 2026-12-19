#include "test.h"
#include "core/inputs_view.h"
#include <string.h>

static void check_speeds(const speed_t *s, uint32_t now_ms, float cutoff, float display) {
	CHECK(signal_ok(&s->speed_cutoff_kph, now_ms, 0));
	CHECK(signal_ok(&s->speed_display_kph, now_ms, 0));
	CHECK_NEAR(s->speed_cutoff_kph.value, cutoff, 0.001);
	CHECK_NEAR(s->speed_display_kph.value, display, 0.001);
}

static void check_invalid(const speed_t *s) {
	CHECK(s->speed_cutoff_kph.status == SIGNAL_INVALID);
	CHECK(s->speed_display_kph.status == SIGNAL_INVALID);
}

static void test_speed_sources(void) {
	params_t p;
	params_defaults(&p);
	speed_t s = { 0 };
	wheel_t w;
	wheel_init(&w);
	p.hub_effective_pole_pairs = 20;
	speed_step(&s, &p, -4000, &w, 1);
	check_speeds(&s, 1, 26.4, 26.4);
	p.hub_effective_pole_pairs = 52.5f;
	signal_update(&w.speed_kph, 10, 2);
	speed_step(&s, &p, 5250, &w, 2);
	check_speeds(&s, 2, 13.2, 10);
	speed_step(&s, &p, 0, &w, 2);
	check_speeds(&s, 2, 10, 10);
	speed_step(&s, &p, 1050, &w, 2);
	check_speeds(&s, 2, 10, 10);
	speed_step(&s, &p, NAN, &w, 2);
	check_speeds(&s, 2, 10, 10);
	speed_step(&s, &p, INFINITY, &w, 3);
	check_invalid(&s);
	speed_step(&s, &p, 5250, &w, 3);
	check_speeds(&s, 3, 13.2, 13.2);
	signal_set_stale(&w.speed_kph);
	speed_step(&s, &p, NAN, &w, 3);
	check_invalid(&s);
	signal_set_invalid(&w.speed_kph, 3);
	speed_step(&s, &p, 5250, &w, 3);
	check_speeds(&s, 3, 13.2, 13.2);
	float bad[] = { 0, -1, NAN, INFINITY };
	for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		p.hub_effective_pole_pairs = bad[i];
		speed_step(&s, &p, 5250, &w, 3);
		check_invalid(&s);
		signal_update(&w.speed_kph, 15, 4);
		speed_step(&s, &p, 5250, &w, 4);
		check_speeds(&s, 4, 15, 15);
	}
	speed_step(&s, NULL, 5250, &w, 4);
	check_invalid(&s);
	p.drive_type = PARAMS_DRIVE_TYPE_MID;
	speed_step(&s, &p, 5250, &w, 4);
	check_speeds(&s, 4, 15, 15);
	p.hub_effective_pole_pairs = 20;
	speed_step(&s, &p, 5250, &w, 5);
	check_invalid(&s);
	speed_step(&s, &p, 5250, NULL, 5);
	check_invalid(&s);
	signal_set_invalid(&w.speed_kph, 5);
	speed_step(&s, &p, 5250, &w, 5);
	check_invalid(&s);
}

static void test_speed_loss(void) {
	params_t p;
	params_defaults(&p);
	p.hub_effective_pole_pairs = 20;
	p.wheel_sensor_lost_ms = 1000;
	speed_t s = { 0 };
	wheel_t w;
	wheel_init(&w);
	speed_step(&s, &p, 4000, &w, UINT32_MAX - 500);
	speed_step(&s, &p, 4000, &w, 498);
	CHECK(!s.wheel_sensor_lost);
	signal_update(&w.speed_kph, 0, 499);
	speed_step(&s, &p, 4000, &w, 499);
	CHECK(s.wheel_sensor_lost);
	check_speeds(&s, 499, 26.4, 26.4);
	speed_step(&s, &p, NAN, &w, 499);
	check_invalid(&s);
	speed_step(&s, &p, INFINITY, &w, 499);
	check_invalid(&s);
	speed_step(&s, &p, 0, &w, 500);
	CHECK(s.wheel_sensor_lost);
	w.pulse_count++;
	w.pulse_age_ms = 0;
	signal_update(&w.speed_kph, 22, 501);
	speed_step(&s, &p, 4000, &w, 501);
	CHECK(!s.wheel_sensor_lost);
	check_speeds(&s, 501, 26.4, 22);
	speed_step(&s, &p, 0, &w, 1400);
	speed_step(&s, &p, 4000, &w, 1500);
	speed_step(&s, &p, 4000, &w, 1600);
	CHECK(!s.wheel_sensor_lost);
	memset(p.pin_role, 0, sizeof(p.pin_role));
	wheel_init(&w);
	speed_step(&s, &p, 4000, &w, 3000);
	speed_step(&s, &p, 4000, &w, 5000);
	CHECK(!s.wheel_sensor_lost);
	check_speeds(&s, 5000, 26.4, 26.4);
}

static void test_speed_loss_floor(void) {
	params_t p;
	params_defaults(&p);
	p.hub_effective_pole_pairs = 60;
	p.wheel_circumference_mm = 2000;
	p.wheel_sensor_lost_ms = 1000;
	speed_t s = { 0 };
	wheel_t w;
	wheel_init(&w);

	// 1000 eRPM gives 2 km/h with this gearing.
	speed_step(&s, &p, 1001, &w, 0);
	speed_step(&s, &p, 999, &w, 999);
	speed_step(&s, &p, 1001, &w, 1000);
	speed_step(&s, &p, 1001, &w, 1999);
	CHECK(!s.wheel_sensor_lost);
	speed_step(&s, &p, 1001, &w, 2000);
	CHECK(s.wheel_sensor_lost);

	s = (speed_t){ 0 };
	speed_step(&s, &p, 1000, &w, 0);
	speed_step(&s, &p, 1000, &w, 1000);
	CHECK(s.wheel_sensor_lost);
}

static void test_speed_loss_stale_wheel(void) {
	params_t p;
	params_defaults(&p);
	p.hub_effective_pole_pairs = 20;
	speed_t s = { 0 };
	wheel_t w = { .pulse_count = 1, .pulse_age_ms = 0 };
	signal_update(&w.speed_kph, 30, 0);
	speed_step(&s, &p, 4000, &w, 0);
	check_speeds(&s, 0, 30, 30);

	// A stale snapshot still carries the old pulse age of zero.
	speed_step(&s, &p, 4000, &w, p.wheel_sensor_lost_ms);
	CHECK(s.wheel_sensor_lost);
	check_speeds(&s, p.wheel_sensor_lost_ms, 26.4, 26.4);
}

static void test_speed_pulse_timeout(void) {
	params_t p;
	params_defaults(&p);
	speed_t s = { 0 };
	wheel_t w = { 0 };
	speed_step(&s, &p, 4000, &w, 0);
	signal_update(&w.speed_kph, 12, 5000);
	w.pulse_count = 1;
	speed_step(&s, &p, 4000, &w, 5000);
	speed_step(&s, &p, 4000, &w, 10999);
	CHECK(!s.wheel_sensor_lost);
	w.pulse_age_ms = 6000;
	signal_update(&w.speed_kph, 0, 11000);
	speed_step(&s, &p, 4000, &w, 11000);
	CHECK(s.wheel_sensor_lost);
}

static void test_speed_core(void) {
	params_t p;
	params_defaults(&p);
	p.hub_effective_pole_pairs = 20;
	core_inputs_t in = { .params = &p, .erpm = 4000 };
	uint8_t pin;
	CHECK(wheel_source(&p, PIN_ROLES_OK, &pin) == WHEEL_SOURCE_PULSE);
	in.pins[pin].role = p.pin_role[pin];
	core_state_t state;
	core_outputs_t out;
	core_init(&state);
	core_step(&state, &in, &out);
	check_speeds(&state.speed, 0, 26.4, 0);
	in.now_ms = p.wheel_sensor_lost_ms;
	core_step(&state, &in, &out);
	inputs_view_t view = { 0 };
	inputs_view_fold_signals(&view, &state);
	CHECK(view.wheel_sensor_lost);
	CHECK_NEAR(view.speed_cutoff_kph.value, 26.4, 0.001);
	CHECK_NEAR(view.speed_display_kph.value, 26.4, 0.001);
	CHECK(out.phase_current_a == 0);
}

void run_speed_tests(void) {
	RUN_TEST(test_speed_sources);
	RUN_TEST(test_speed_loss);
	RUN_TEST(test_speed_loss_floor);
	RUN_TEST(test_speed_loss_stale_wheel);
	RUN_TEST(test_speed_pulse_timeout);
	RUN_TEST(test_speed_core);
}
