#include "test.h"

#include "core/signal.h"

#include <stdint.h>
#include <string.h>

static void test_zeroed_signal_is_absent(void) {
	signal_f32_t s;
	memset(&s, 0, sizeof(s));
	CHECK(s.status == SIGNAL_ABSENT);
	CHECK(!signal_ok(&s, 0, UINT32_MAX));
}

static void test_ok_until_max_age(void) {
	signal_f32_t s = { 0 };
	signal_update(&s, 12.5f, 1000);
	CHECK(s.status == SIGNAL_OK);
	CHECK_NEAR(s.value, 12.5, 0.0);
	CHECK(s.t_ms == 1000);
	CHECK(signal_ok(&s, 1000, 0));
	CHECK(signal_ok(&s, 1100, 100));  // the boundary is fresh
	CHECK(!signal_ok(&s, 1101, 100)); // one past it is not
	CHECK(signal_age_ms(&s, 1101) == 101);
}

static void test_not_ok_unless_status_ok(void) {
	signal_f32_t s = { 0 };
	signal_update(&s, 3.0f, 500);

	signal_set_stale(&s);
	CHECK(s.status == SIGNAL_STALE);
	CHECK_NEAR(s.value, 3.0, 0.0); // last good value kept for diagnostics
	CHECK(s.t_ms == 500);
	CHECK(!signal_ok(&s, 500, UINT32_MAX));

	signal_set_invalid(&s, 600);
	CHECK(s.status == SIGNAL_INVALID);
	CHECK_NEAR(s.value, 0.0, 0.0);
	CHECK(s.t_ms == 600);
	CHECK(!signal_ok(&s, 600, UINT32_MAX));

	signal_set_absent(&s);
	CHECK(s.status == SIGNAL_ABSENT);
	CHECK_NEAR(s.value, 0.0, 0.0);
	CHECK(s.t_ms == 0);
	CHECK(!signal_ok(&s, 0, UINT32_MAX));

	signal_update(&s, 4.0f, 700); // a new reading recovers
	CHECK(signal_ok(&s, 700, 0));
}

static void test_non_finite_update_is_invalid(void) {
	const float bad[] = { NAN, INFINITY, -INFINITY };
	for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		signal_f32_t s = { 0 };
		signal_update(&s, 1.0f, 10);
		signal_update(&s, bad[i], 20);
		CHECK(s.status == SIGNAL_INVALID);
		CHECK_NEAR(s.value, 0.0, 0.0);
		CHECK(s.t_ms == 20);
		CHECK(!signal_ok(&s, 20, UINT32_MAX));
	}
}

static void test_age_across_wrap(void) {
	signal_f32_t s = { 0 };
	signal_update(&s, 1.0f, UINT32_MAX - 2); // 3 ms before the wrap
	CHECK(signal_ok(&s, UINT32_MAX, 2));
	CHECK(signal_ok(&s, 5, 8)); // age 8 after the wrap
	CHECK(!signal_ok(&s, 5, 7));
	CHECK(signal_age_ms(&s, 5) == 8);
}

static void test_future_timestamp_is_not_ok(void) {
	signal_f32_t s = { 0 };
	signal_update(&s, 1.0f, 2000);
	CHECK(!signal_ok(&s, 1999, 1000));
}

static void test_null_signal(void) {
	CHECK(!signal_ok(NULL, 0, UINT32_MAX));
	CHECK(signal_age_ms(NULL, 0) == UINT32_MAX);
	signal_update(NULL, 1.0f, 0);
	signal_set_invalid(NULL, 0);
	signal_set_stale(NULL);
	signal_set_absent(NULL);
}

void run_signal_tests(void) {
	RUN_TEST(test_zeroed_signal_is_absent);
	RUN_TEST(test_ok_until_max_age);
	RUN_TEST(test_not_ok_unless_status_ok);
	RUN_TEST(test_non_finite_update_is_invalid);
	RUN_TEST(test_age_across_wrap);
	RUN_TEST(test_future_timestamp_is_not_ok);
	RUN_TEST(test_null_signal);
}
