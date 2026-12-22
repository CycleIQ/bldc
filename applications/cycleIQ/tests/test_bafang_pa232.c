#include "test.h"

#include "core/bafang_pa232.h"

// An M500/M600 sensor at rest (docs/architecture.md, "CAN torque sensors").
static void test_captured_frame(void) {
	const can_frame_input_t frame = { .fresh = true, .len = 4, .data = { 0xEE, 0x02, 0x00, 0x01 } };
	float torque_v = -1.0f, cadence_rpm = -1.0f;
	CHECK(bafang_pa232_decode(&frame, &torque_v, &cadence_rpm));
	CHECK_NEAR(torque_v, 0.75f, 1e-6f);
	CHECK(cadence_rpm == 0.0f);
}

static void test_full_range(void) {
	const can_frame_input_t frame = { .fresh = true, .len = 4, .data = { 0xFF, 0xFF, 0xFF, 0xFF } };
	float torque_v, cadence_rpm;
	CHECK(bafang_pa232_decode(&frame, &torque_v, &cadence_rpm));
	CHECK_NEAR(torque_v, 65.535f, 1e-4f);
	CHECK(cadence_rpm == 255.0f);
}

static void test_wrong_length_is_malformed(void) {
	for (uint8_t len = 0; len <= 15; len++) {
		const can_frame_input_t frame = { .fresh = true, .len = len, .data = { 0xEE, 0x02, 0x3C, 0x01 } };
		float torque_v = -1.0f, cadence_rpm = -1.0f;
		bool ok = bafang_pa232_decode(&frame, &torque_v, &cadence_rpm);
		CHECK(ok == (len == 4));
		CHECK(ok || (torque_v == -1.0f && cadence_rpm == -1.0f));
	}
}

void run_bafang_pa232_tests(void) {
	RUN_TEST(test_captured_frame);
	RUN_TEST(test_full_range);
	RUN_TEST(test_wrong_length_is_malformed);
}
