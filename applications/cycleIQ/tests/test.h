/* Minimal test harness: no framework, plain C, one binary. */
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

// One run_<module>_tests() per test_<module>.c, called from test_main.c.
void run_signal_tests(void);
void run_core_tests(void);
void run_core_assist_tests(void);
void run_core_power_tests(void);
void run_core_selftest_tests(void);
void run_power_tests(void);
void run_params_tests(void);
void run_sampler_tests(void);
void run_pin_roles_tests(void);
void run_input_plan_tests(void);
void run_input_map_tests(void);
void run_inputs_view_tests(void);
void run_modes_tests(void);
void run_assist_tests(void);
void run_limiters_tests(void);
void run_batt_limit_tests(void);
void run_faults_tests(void);
void run_ride_state_tests(void);
void run_pas_tests(void);
void run_wheel_tests(void);
void run_speed_tests(void);
void run_motor_temp_tests(void);
void run_brake_tests(void);
void run_torque_tests(void);
void run_bafang_pa232_tests(void);
void run_can_sensors_tests(void);

#endif
