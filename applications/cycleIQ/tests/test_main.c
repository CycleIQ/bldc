#include "test.h"

int test_checks;
int test_failures;

int main(void) {
  run_data_tests();
  run_walk_tests();
  run_control_tests();

  printf("%d checks, %d failed\n", test_checks, test_failures);
  return test_failures == 0 ? 0 : 1;
}
