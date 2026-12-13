/* Minimal test harness: no framework, plain C, one binary per build. */
#ifndef CYCLEIQ_TEST_H
#define CYCLEIQ_TEST_H

#include <math.h>
#include <stdio.h>

extern int test_checks;
extern int test_failures;

#define CHECK(cond)                                                                                                    \
	do {                                                                                                               \
		test_checks++;                                                                                                 \
		if (!(cond)) {                                                                                                 \
			test_failures++;                                                                                           \
			printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                                   \
		}                                                                                                              \
	} while (0)

#define CHECK_NEAR(actual, expected, tolerance)                                                                        \
	do {                                                                                                               \
		double check_actual_ = (double)(actual);                                                                       \
		double check_expected_ = (double)(expected);                                                                   \
		test_checks++;                                                                                                 \
		if (!(fabs(check_actual_ - check_expected_) <= (double)(tolerance))) {                                         \
			test_failures++;                                                                                           \
			printf("  FAIL %s:%d: %s = %g, expected %g (+/- %g)\n", __FILE__, __LINE__, #actual, check_actual_,        \
					check_expected_, (double)(tolerance));                                                             \
		}                                                                                                              \
	} while (0)

#define RUN_TEST(fn)                                                                                                   \
	do {                                                                                                               \
		int failures_before_ = test_failures;                                                                          \
		fn();                                                                                                          \
		printf("%s %s\n", test_failures == failures_before_ ? "ok  " : "FAIL", #fn);                                   \
	} while (0)

void run_control_tests(void);
void run_data_tests(void);
void run_walk_tests(void);

#endif
