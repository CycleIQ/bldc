#include "test.h"

#include "core/power.h"

typedef struct {
	params_t p;
	power_t power;
	power_inputs_t in;
} rig_t;

static void rig_init(rig_t *r, uint32_t start_ms) {
	*r = (rig_t){ .in = { .now_ms = start_ms } };
	params_defaults(&r->p);
}

// One tick; the heartbeat and OFF last only for it. Returns power_step()'s "entered OFF".
static bool tick(rig_t *r, bool heartbeat, bool off) {
	r->in.heartbeat = heartbeat;
	r->in.off = off;
	bool entered_off = power_step(&r->power, &r->p, &r->in);
	r->in.now_ms++;
	return entered_off;
}

static void silent(rig_t *r, uint32_t ms) {
	for (uint32_t i = 0; i < ms; i++) {
		CHECK(!tick(r, false, false));
	}
}

static void rig_ready(rig_t *r, uint32_t start_ms) {
	rig_init(r, start_ms);
	r->in.selftest_done = true;
	tick(r, true, false);
	tick(r, true, false);
	CHECK(r->power.state == POWER_READY);
}

static void test_numbers_match_the_protocol(void) {
	CHECK(POWER_BOOT == 0 && POWER_SELFTEST == 1 && POWER_READY == 2);
	CHECK(POWER_HOLD == 3 && POWER_DEGRADED == 4 && POWER_FAULT == 5);
	CHECK(POWER_HEARTBEAT_STALE_MS == 300);
}

static void test_boot_waits_for_the_selftest(void) {
	for (int seen = 0; seen < 2; seen++) {
		rig_t r;
		rig_init(&r, 0);
		tick(&r, seen, false);
		CHECK(r.power.state == POWER_BOOT && r.power.boot_id == 1);
		silent(&r, 100);
		CHECK(r.power.state == POWER_SELFTEST && !power_allows_assist(&r.power, &r.p));
		r.in.selftest_done = true;
		tick(&r, false, false);
		CHECK(r.power.state == (seen ? POWER_READY : POWER_DEGRADED));
	}
}

// The display can go silent while the self-test runs.
static void test_selftest_ends_in_the_state_for_the_silence(void) {
	const struct {
		uint32_t silent_ms;
		power_state_t state;
		bool assist;
	} cases[] = { { 299, POWER_READY, true }, { 300, POWER_HOLD, true }, { 3299, POWER_HOLD, true },
		{ 3300, POWER_DEGRADED, false } };
	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		rig_t r;
		rig_init(&r, 0);
		tick(&r, true, false);
		silent(&r, cases[i].silent_ms - 1);
		CHECK(r.power.state == POWER_SELFTEST);
		r.in.selftest_done = true;
		silent(&r, 1);
		CHECK(r.power.state == cases[i].state);
		CHECK(power_allows_assist(&r.power, &r.p) == cases[i].assist);
		r.p.limp_home_gear = 1;
		CHECK(power_limp_home(&r.power, &r.p) == (cases[i].state == POWER_DEGRADED));
	}
}

static void test_a_longer_hold_time_doesnt_bring_assist_back(void) {
	rig_t r;
	rig_ready(&r, 0);
	silent(&r, 3300);
	CHECK(r.power.state == POWER_DEGRADED);
	r.p.power_hold_time_ms = 5000;
	silent(&r, 10);
	CHECK(r.power.state == POWER_DEGRADED && !power_allows_assist(&r.power, &r.p));
}

static void test_silence_steps_down_at_exact_times(void) {
	const uint32_t starts_ms[] = { 0, UINT32_MAX - 30000 }; // crosses the wrap
	for (unsigned i = 0; i < 2; i++) {
		rig_t r;
		rig_ready(&r, starts_ms[i]); // the last heartbeat was one tick ago
		silent(&r, 299);
		CHECK(r.power.state == POWER_READY);
		silent(&r, 1);
		CHECK(r.power.state == POWER_HOLD && power_allows_assist(&r.power, &r.p));
		silent(&r, 2999);
		CHECK(r.power.state == POWER_HOLD);
		silent(&r, 1);
		CHECK(r.power.state == POWER_DEGRADED && !power_allows_assist(&r.power, &r.p));
		silent(&r, 56699);
		CHECK(r.power.state == POWER_DEGRADED);
		CHECK(tick(&r, false, false)); // 60 s after the heartbeat
		CHECK(r.power.state == POWER_OFF);
		silent(&r, 100); // reported once
		CHECK(r.power.state == POWER_OFF);
	}
}

static void test_a_heartbeat_returns_to_ready(void) {
	const uint32_t silences_ms[] = { 1000, 20000 }; // HOLD, DEGRADED
	for (unsigned i = 0; i < 2; i++) {
		rig_t r;
		rig_ready(&r, 0);
		silent(&r, silences_ms[i]);
		CHECK(r.power.state == (i == 0 ? POWER_HOLD : POWER_DEGRADED));
		tick(&r, true, false);
		CHECK(r.power.state == POWER_READY && r.power.boot_id == 1);
	}
}

static void test_limp_home_needs_a_display_since_boot(void) {
	rig_t r;
	rig_ready(&r, 0);
	r.p.limp_home_gear = 2;
	CHECK(!power_limp_home(&r.power, &r.p));
	silent(&r, 5000);
	CHECK(r.power.state == POWER_DEGRADED);
	CHECK(power_limp_home(&r.power, &r.p) && power_allows_assist(&r.power, &r.p));

	rig_init(&r, 0);
	r.p.limp_home_gear = 2;
	r.in.selftest_done = true;
	silent(&r, 5000);
	CHECK(r.power.state == POWER_DEGRADED);
	CHECK(!power_limp_home(&r.power, &r.p) && !power_allows_assist(&r.power, &r.p));
}

static void test_off_from_every_state(void) {
	const uint32_t silences_ms[] = { 0, 1000, 20000 }; // READY, HOLD, DEGRADED
	for (unsigned i = 0; i < 5; i++) {
		rig_t r;
		if (i < 3) {
			rig_ready(&r, 0);
			silent(&r, silences_ms[i]);
		} else {
			rig_init(&r, 0);
			silent(&r, i == 3 ? 0 : 10); // BOOT, SELFTEST
		}
		CHECK(tick(&r, true, true)); // OFF wins over a heartbeat in the same tick
		CHECK(r.power.state == POWER_OFF && !power_allows_assist(&r.power, &r.p));
	}
}

static void test_only_a_heartbeat_wakes(void) {
	rig_t r;
	rig_ready(&r, 0);
	CHECK(!power_wakes(&r.power, true, false)); // not in OFF
	tick(&r, false, true);
	CHECK(!power_wakes(&r.power, false, false));
	CHECK(!power_wakes(&r.power, false, true));
	CHECK(!power_wakes(&r.power, true, true));
	CHECK(power_wakes(&r.power, true, false));
}

static void test_boot_id_differs_and_skips_0(void) {
	const struct {
		uint16_t own;
		uint16_t previous;
		uint16_t next;
	} cases[] = { { 0, 0, 1 }, { 0, 7, 8 }, { 0, UINT16_MAX, 1 }, { 9, 7, 10 }, { UINT16_MAX, 7, 1 } };
	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		rig_t r;
		rig_init(&r, 0);
		r.power.boot_id = cases[i].own;
		r.in.previous_boot_id = cases[i].previous;
		silent(&r, 1);
		CHECK(r.power.boot_id == cases[i].next);
		silent(&r, 10);
		CHECK(r.power.boot_id == cases[i].next);
	}
}

static void test_fault_is_only_reported(void) {
	rig_t r;
	rig_ready(&r, 0);
	CHECK(power_reported_state(&r.power, false) == POWER_READY);
	CHECK(power_reported_state(&r.power, true) == POWER_FAULT && r.power.state == POWER_READY);
	tick(&r, false, true);
	CHECK(power_reported_state(&r.power, true) == POWER_OFF); // hal/ must see OFF
}

static void test_off_time_is_longer_than_any_hold(void) {
	uint32_t longest_hold_ms = params_meta[PARAMS_ID_POWER_HOLD_TIME_MS].max_int;
	uint32_t shortest_off_ms = params_meta[PARAMS_ID_POWER_OFF_TIME_S].min_int * 1000;
	CHECK(shortest_off_ms > POWER_HEARTBEAT_STALE_MS + longest_hold_ms);
}

void run_power_tests(void) {
	RUN_TEST(test_numbers_match_the_protocol);
	RUN_TEST(test_boot_waits_for_the_selftest);
	RUN_TEST(test_selftest_ends_in_the_state_for_the_silence);
	RUN_TEST(test_a_longer_hold_time_doesnt_bring_assist_back);
	RUN_TEST(test_silence_steps_down_at_exact_times);
	RUN_TEST(test_a_heartbeat_returns_to_ready);
	RUN_TEST(test_limp_home_needs_a_display_since_boot);
	RUN_TEST(test_off_from_every_state);
	RUN_TEST(test_only_a_heartbeat_wakes);
	RUN_TEST(test_boot_id_differs_and_skips_0);
	RUN_TEST(test_fault_is_only_reported);
	RUN_TEST(test_off_time_is_longer_than_any_hold);
}
