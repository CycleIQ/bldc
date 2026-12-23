#include "test.h"

#include "core/modes.h"
#include "cycleiq_protocol.h"

static void test_ids_match_protocol(void) {
	CHECK((int)MODE_ID_PAS == (int)CYCLEIQ_SUPPORT_MODE_PAS);
	CHECK((int)MODE_ID_TORQUE == (int)CYCLEIQ_SUPPORT_MODE_TORQUE);
}

static void test_pas_f(void) {
	CHECK(modes_pas_f(true) == 1.0f);
	CHECK(modes_pas_f(false) == 0.0f);
}

static void test_torque_f(void) {
	const struct {
		float torque_nm;
		float linear;
		float squared;
	} cases[] = {
		{ -10.0f, 0.0f, 0.0f },
		{ 0.0f, 0.0f, 0.0f },
		{ 2.0f, 0.0f, 0.0f },      // at the deadband
		{ 12.0f, 0.25f, 0.0625f }, // (12 - 2) / 40
		{ 22.0f, 0.5f, 0.25f },
		{ 42.0f, 1.0f, 1.0f }, // deadband + T_full
		{ 500.0f, 1.0f, 1.0f },
	};
	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		CHECK_NEAR(modes_torque_f(cases[i].torque_nm, 40.0f, 2.0f, 1.0f), cases[i].linear, 1e-6);
		CHECK_NEAR(modes_torque_f(cases[i].torque_nm, 40.0f, 2.0f, 2.0f), cases[i].squared, 1e-6);
	}
	CHECK(isnan(modes_torque_f(NAN, 40.0f, 2.0f, 1.0f)));
}

void run_modes_tests(void) {
	RUN_TEST(test_ids_match_protocol);
	RUN_TEST(test_pas_f);
	RUN_TEST(test_torque_f);
}
