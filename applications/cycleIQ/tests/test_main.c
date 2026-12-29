#include "test.h"

int test_checks;
int test_failures;

int main(void) {
	// Call each test_<module>.c's run_<module>_tests() here.
	run_signal_tests();
	run_core_tests();
	run_core_assist_tests();
	run_core_power_tests();
	run_core_selftest_tests();
	run_power_tests();
	run_params_tests();
	run_sampler_tests();
	run_pin_roles_tests();
	run_input_plan_tests();
	run_input_map_tests();
	run_inputs_view_tests();
	run_modes_tests();
	run_assist_tests();
	run_limiters_tests();
	run_batt_limit_tests();
	run_faults_tests();
	run_ride_state_tests();
	run_pas_tests();
	run_wheel_tests();
	run_speed_tests();
	run_motor_temp_tests();
	run_brake_tests();
	run_torque_tests();
	run_bafang_pa232_tests();
	run_can_sensors_tests();

	printf("%d checks, %d failed\n", test_checks, test_failures);
	return test_failures == 0 ? 0 : 1;
}
