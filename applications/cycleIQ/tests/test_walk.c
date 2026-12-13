/* Walk Mode command heartbeat (walk.c). */
#include "test.h"

#include "fakes.h"
#include "walk.h"

static void setup(void) {
  fake_reset();
  cycleiq_walk_init();
}

static void walk_starts_inactive(void) {
  setup();
  CHECK(!cycleiq_walk_is_active());
}

static void walk_on_expires_after_1000_ms(void) {
  setup();
  cycleiq_walk_set_enabled(true);
  CHECK(cycleiq_walk_is_active());

  fake_advance_ms(999);
  cycleiq_walk_loop();
  CHECK(cycleiq_walk_is_active());

  fake_advance_ms(1);
  cycleiq_walk_loop();
  CHECK(!cycleiq_walk_is_active());
}

static void walk_on_refreshes_deadline(void) {
  setup();
  cycleiq_walk_set_enabled(true);
  fake_advance_ms(900);
  cycleiq_walk_set_enabled(true);
  fake_advance_ms(900);
  cycleiq_walk_loop();
  CHECK(cycleiq_walk_is_active());

  fake_advance_ms(100);
  cycleiq_walk_loop();
  CHECK(!cycleiq_walk_is_active());
}

static void walk_off_clears_immediately(void) {
  setup();
  cycleiq_walk_set_enabled(true);
  cycleiq_walk_set_enabled(false);
  CHECK(!cycleiq_walk_is_active());
}

static void walk_deadline_survives_tick_wraparound(void) {
  setup();
  fake.now = UINT32_MAX - MS2ST(500);
  cycleiq_walk_set_enabled(true);
  fake_advance_ms(999);
  cycleiq_walk_loop();
  CHECK(cycleiq_walk_is_active());

  fake_advance_ms(1);
  cycleiq_walk_loop();
  CHECK(!cycleiq_walk_is_active());
}

void run_walk_tests(void) {
  RUN_TEST(walk_starts_inactive);
  RUN_TEST(walk_on_expires_after_1000_ms);
  RUN_TEST(walk_on_refreshes_deadline);
  RUN_TEST(walk_off_clears_immediately);
  RUN_TEST(walk_deadline_survives_tick_wraparound);
}
