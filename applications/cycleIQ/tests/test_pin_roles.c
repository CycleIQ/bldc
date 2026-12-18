#include "test.h"

#include "core/params.h"
#include "core/pin_roles.h"
#include "cycleiq_pins_cycleiq_75_100.h"
#include "cycleiq_pins_cycleiq_mini.h"

#include <stdio.h>
#include <string.h>

enum { PA5, PA6, PB6, PB10, PB11, PC4 };

static const pin_board_t *const boards[] = { &cycleiq_pins_cycleiq_mini, &cycleiq_pins_cycleiq_75_100 };
#define BOARD_COUNT (sizeof(boards) / sizeof(boards[0]))

typedef struct {
	uint8_t role[PIN_ROLES_MAX_PINS];
	uint8_t pull[PIN_ROLES_MAX_PINS];
} assign_t;

static assign_t none(void) {
	assign_t a;
	memset(&a, 0, sizeof(a));
	for (size_t i = 0; i < PIN_ROLES_MAX_PINS; i++) {
		a.role[i] = PARAMS_PIN_ROLE_NONE;
		a.pull[i] = PARAMS_PIN_PULL_UP;
	}
	return a;
}

static assign_t defaults(void) {
	params_t p;
	params_defaults(&p);
	assign_t a;
	memcpy(a.role, p.pin_role, sizeof(a.role));
	memcpy(a.pull, p.pin_pull, sizeof(a.pull));
	return a;
}

static pin_roles_result_t run(const pin_board_t *board, const assign_t *a, uint32_t upstream) {
	pin_roles_result_t r = { PIN_ROLES_OK, 0xff };
	bool ok = pin_roles_validate(board, a->role, a->pull, upstream, &r);
	CHECK(ok == (r.error == PIN_ROLES_OK));
	return r;
}

#define CHECK_REJECT(board, a, upstream, err, at)                                                                      \
	do {                                                                                                               \
		pin_roles_result_t r_ = run((board), (a), (upstream));                                                         \
		CHECK(r_.error == (err));                                                                                      \
		CHECK(r_.pin == (at));                                                                                         \
	} while (0)

static const pin_board_t *mini = &cycleiq_pins_cycleiq_mini;

static void test_board_tables_are_sane(void) {
	for (size_t b = 0; b < BOARD_COUNT; b++) {
		const pin_board_t *board = boards[b];
		CHECK(board->count == 6 && board->count <= PIN_ROLES_MAX_PINS);
		int motor_temp = 0;
		for (size_t i = 0; i < board->count; i++) {
			const pin_desc_t *p = &board->pins[i];
			char name[8];
			snprintf(name, sizeof(name), "P%c%u", p->port, (unsigned)p->pin);
			CHECK(strcmp(name, p->name) == 0);
			CHECK(p->caps != 0);
			bool reads_adc = (p->caps & (PIN_CAP_ANALOG | PIN_CAP_PULSE_ANALOG)) != 0;
			CHECK(reads_adc == (p->adc_index >= 0));
			if (p->motor_temp) {
				motor_temp++;
				CHECK((p->caps & PIN_CAP_ANALOG) && (p->caps & PIN_CAP_PULSE_ANALOG));
			}
			for (size_t j = 0; j < i; j++) {
				const pin_desc_t *q = &board->pins[j];
				CHECK(!(q->port == p->port && q->pin == p->pin));
				CHECK(!(q->adc_index >= 0 && q->adc_index == p->adc_index));
			}
		}
		CHECK(motor_temp == 1);
	}
}

static void test_defaults_validate_on_both_boards(void) {
	assign_t a = defaults();
	CHECK(a.role[PA5] == PARAMS_PIN_ROLE_TORQUE_ANALOG);
	CHECK(a.role[PB11] == PARAMS_PIN_ROLE_PAS_A);
	CHECK(a.role[PC4] == PARAMS_PIN_ROLE_MOTOR_NTC_WHEEL);
	for (size_t i = PC4 + 1; i < PIN_ROLES_MAX_PINS; i++) {
		CHECK(a.role[i] == PARAMS_PIN_ROLE_NONE);
	}
	for (size_t b = 0; b < BOARD_COUNT; b++) {
		CHECK_REJECT(boards[b], &a, 0, PIN_ROLES_OK, 0);
		// Owners of pins the defaults leave free don't matter.
		CHECK_REJECT(boards[b], &a, PIN_UPSTREAM_SERVO_ICU, PIN_ROLES_OK, 0);
	}
}

static void test_2_wire_pas_validates(void) {
	assign_t a = defaults();
	a.role[PB10] = PARAMS_PIN_ROLE_PAS_B;
	CHECK_REJECT(&cycleiq_pins_cycleiq_75_100, &a, 0, PIN_ROLES_OK, 0);
}

static void test_rejects_missing_capability(void) {
	assign_t a = none();
	a.role[PB6] = PARAMS_PIN_ROLE_BRAKE_ANALOG;
	CHECK_REJECT(mini, &a, 0, PIN_ROLES_ERR_CAPABILITY, PB6);

	a = none();
	a.role[PB11] = PARAMS_PIN_ROLE_TORQUE_ANALOG;
	CHECK_REJECT(mini, &a, 0, PIN_ROLES_ERR_CAPABILITY, PB11);

	a = none();
	a.role[PC4] = PARAMS_PIN_ROLE_BRAKE_DIGITAL;
	CHECK_REJECT(mini, &a, 0, PIN_ROLES_ERR_CAPABILITY, PC4);

	// A pulse role on an ADC-only pin uses the analog threshold.
	a = none();
	a.role[PC4] = PARAMS_PIN_ROLE_WHEEL;
	CHECK_REJECT(mini, &a, 0, PIN_ROLES_OK, 0);
}

static void test_rejects_ntc_wheel_off_the_motor_temp_pin(void) {
	assign_t a = none();
	a.role[PA6] = PARAMS_PIN_ROLE_MOTOR_NTC_WHEEL;
	CHECK_REJECT(mini, &a, 0, PIN_ROLES_ERR_NOT_MOTOR_TEMP, PA6);

	a.role[PA6] = PARAMS_PIN_ROLE_NONE;
	a.role[PC4] = PARAMS_PIN_ROLE_MOTOR_NTC_WHEEL;
	CHECK_REJECT(mini, &a, 0, PIN_ROLES_OK, 0);

	// A plain NTC may sit on any analog pin.
	a = none();
	a.role[PA6] = PARAMS_PIN_ROLE_MOTOR_NTC;
	CHECK_REJECT(mini, &a, 0, PIN_ROLES_OK, 0);
}

static void test_rejects_pins_of_enabled_upstream_peripherals(void) {
	assign_t a = defaults();
	CHECK_REJECT(mini, &a, PIN_UPSTREAM_SPI, PIN_ROLES_ERR_UPSTREAM, PA5);
	CHECK_REJECT(mini, &a, PIN_UPSTREAM_UART3, PIN_ROLES_ERR_UPSTREAM, PB11);
	CHECK_REJECT(mini, &a, PIN_UPSTREAM_I2C2, PIN_ROLES_ERR_UPSTREAM, PB11);

	a = none();
	a.role[PB6] = PARAMS_PIN_ROLE_WHEEL;
	CHECK_REJECT(mini, &a, PIN_UPSTREAM_SERVO_ICU, PIN_ROLES_ERR_UPSTREAM, PB6);
	CHECK_REJECT(mini, &a, PIN_UPSTREAM_PPM_KILL_SW, PIN_ROLES_ERR_UPSTREAM, PB6);
	CHECK_REJECT(mini, &a, PIN_UPSTREAM_UART3 | PIN_UPSTREAM_I2C2 | PIN_UPSTREAM_SPI, PIN_ROLES_OK, 0);

	for (size_t b = 0; b < BOARD_COUNT; b++) {
		a = defaults();
		CHECK_REJECT(boards[b], &a, PIN_UPSTREAM_ADC2_KILL_SW, PIN_ROLES_OK, 0);
		a.role[PA6] = PARAMS_PIN_ROLE_BRAKE_ANALOG;
		CHECK_REJECT(boards[b], &a, PIN_UPSTREAM_ADC2_KILL_SW, PIN_ROLES_ERR_UPSTREAM, PA6);
	}
}

static void test_rejects_two_roles_on_one_pin(void) {
	// Two table entries for one physical pin: only one may take a role.
	static const pin_desc_t pins[] = {
		{ "PB11", 'B', 11, -1, PIN_CAP_DIGITAL | PIN_CAP_PULSE_DIGITAL, 0, false },
		{ "PA5", 'A', 5, 6, PIN_CAP_ANALOG, 0, false },
		{ "PB11", 'B', 11, -1, PIN_CAP_DIGITAL | PIN_CAP_PULSE_DIGITAL, 0, false },
	};
	const pin_board_t board = { "shared", pins, 3 };

	assign_t a = none();
	a.role[0] = PARAMS_PIN_ROLE_PAS_A;
	a.role[2] = PARAMS_PIN_ROLE_BRAKE_DIGITAL;
	CHECK_REJECT(&board, &a, 0, PIN_ROLES_ERR_SHARED_PIN, 2);

	a.role[0] = PARAMS_PIN_ROLE_NONE;
	CHECK_REJECT(&board, &a, 0, PIN_ROLES_OK, 0);
}

static void test_rejects_single_instance_roles_twice(void) {
	assign_t a = none();
	a.role[PB10] = PARAMS_PIN_ROLE_PAS_A;
	a.role[PB11] = PARAMS_PIN_ROLE_PAS_A;
	CHECK_REJECT(mini, &a, 0, PIN_ROLES_ERR_DUPLICATE_ROLE, PB11);

	a = none();
	a.role[PA5] = PARAMS_PIN_ROLE_TORQUE_ANALOG;
	a.role[PA6] = PARAMS_PIN_ROLE_TORQUE_ANALOG;
	CHECK_REJECT(mini, &a, 0, PIN_ROLES_ERR_DUPLICATE_ROLE, PA6);

	a = none();
	a.role[PA5] = PARAMS_PIN_ROLE_BRAKE_ANALOG;
	a.role[PA6] = PARAMS_PIN_ROLE_BRAKE_ANALOG;
	CHECK_REJECT(mini, &a, 0, PIN_ROLES_ERR_DUPLICATE_ROLE, PA6);

	a = none();
	a.role[PB10] = PARAMS_PIN_ROLE_PAS_B;
	a.role[PB11] = PARAMS_PIN_ROLE_PAS_B;
	CHECK_REJECT(mini, &a, 0, PIN_ROLES_ERR_DUPLICATE_ROLE, PB11);

	// NTC + wheel pulse is both the wheel and the motor NTC.
	a = none();
	a.role[PB6] = PARAMS_PIN_ROLE_WHEEL;
	a.role[PC4] = PARAMS_PIN_ROLE_MOTOR_NTC_WHEEL;
	CHECK_REJECT(mini, &a, 0, PIN_ROLES_ERR_DUPLICATE_ROLE, PC4);

	a = none();
	a.role[PA6] = PARAMS_PIN_ROLE_MOTOR_NTC;
	a.role[PC4] = PARAMS_PIN_ROLE_MOTOR_NTC_WHEEL;
	CHECK_REJECT(mini, &a, 0, PIN_ROLES_ERR_DUPLICATE_ROLE, PC4);

	// One digital brake per lever is fine, and so is a digital and an analog one.
	a = none();
	a.role[PB6] = PARAMS_PIN_ROLE_BRAKE_DIGITAL;
	a.role[PB10] = PARAMS_PIN_ROLE_BRAKE_DIGITAL;
	a.role[PA6] = PARAMS_PIN_ROLE_BRAKE_ANALOG;
	CHECK_REJECT(mini, &a, 0, PIN_ROLES_OK, 0);
}

static void test_rejects_2_wire_pas_with_one_pin(void) {
	assign_t a = none();
	a.role[PB10] = PARAMS_PIN_ROLE_PAS_B;
	CHECK_REJECT(mini, &a, 0, PIN_ROLES_ERR_PAS_B_ALONE, PB10);

	// pas_a alone is 1-wire PAS.
	a = none();
	a.role[PB11] = PARAMS_PIN_ROLE_PAS_A;
	CHECK_REJECT(mini, &a, 0, PIN_ROLES_OK, 0);
}

static void test_rejects_out_of_range_values(void) {
	assign_t a = defaults();
	a.role[PA6] = PARAMS_PIN_ROLE_MOTOR_NTC_WHEEL + 1;
	CHECK_REJECT(mini, &a, 0, PIN_ROLES_ERR_BAD_VALUE, PA6);

	a = defaults();
	a.pull[PB6] = PARAMS_PIN_PULL_NONE + 1;
	CHECK_REJECT(mini, &a, 0, PIN_ROLES_ERR_BAD_VALUE, PB6);
}

static void test_rejects_roles_past_the_board(void) {
	static const pin_desc_t pins[] = {
		{ "PB11", 'B', 11, -1, PIN_CAP_DIGITAL | PIN_CAP_PULSE_DIGITAL, 0, false },
	};
	const pin_board_t board = { "small", pins, 1 };

	assign_t a = none();
	a.role[0] = PARAMS_PIN_ROLE_PAS_A;
	CHECK_REJECT(&board, &a, 0, PIN_ROLES_OK, 0);
	a.role[3] = PARAMS_PIN_ROLE_BRAKE_DIGITAL;
	CHECK_REJECT(&board, &a, 0, PIN_ROLES_ERR_NO_PIN, 3);

	// The v1 boards leave the last elements of pin_role unused.
	a = defaults();
	a.role[PIN_ROLES_MAX_PINS - 1] = PARAMS_PIN_ROLE_BRAKE_DIGITAL;
	CHECK_REJECT(mini, &a, 0, PIN_ROLES_ERR_NO_PIN, PIN_ROLES_MAX_PINS - 1);
}

static void test_reports_the_first_rejected_pin(void) {
	assign_t a = none();
	a.role[PA6] = PARAMS_PIN_ROLE_MOTOR_NTC_WHEEL;
	a.role[PB6] = PARAMS_PIN_ROLE_TORQUE_ANALOG;
	CHECK_REJECT(mini, &a, 0, PIN_ROLES_ERR_NOT_MOTOR_TEMP, PA6);

	// The 2-wire PAS check comes after the per-pin checks.
	a = none();
	a.role[PB10] = PARAMS_PIN_ROLE_PAS_B;
	a.role[PC4] = PARAMS_PIN_ROLE_BRAKE_DIGITAL;
	CHECK_REJECT(mini, &a, 0, PIN_ROLES_ERR_CAPABILITY, PC4);
}

static void test_rejects_bad_arguments(void) {
	assign_t a = defaults();
	pin_roles_result_t r;
	CHECK(!pin_roles_validate(NULL, a.role, a.pull, 0, &r));
	CHECK(r.error == PIN_ROLES_ERR_BAD_TABLE);
	CHECK(!pin_roles_validate(mini, NULL, a.pull, 0, &r));
	CHECK(r.error == PIN_ROLES_ERR_BAD_TABLE);
	CHECK(!pin_roles_validate(mini, a.role, NULL, 0, &r));
	CHECK(r.error == PIN_ROLES_ERR_BAD_TABLE);
	CHECK(pin_roles_validate(mini, a.role, a.pull, 0, NULL));
	CHECK(!pin_roles_validate(mini, a.role, a.pull, PIN_UPSTREAM_SPI, NULL));

	const pin_board_t no_pins = { "no pins", NULL, 1 };
	CHECK(!pin_roles_validate(&no_pins, a.role, a.pull, 0, &r));
	CHECK(r.error == PIN_ROLES_ERR_BAD_TABLE);

	pin_desc_t many[PIN_ROLES_MAX_PINS + 1];
	memset(many, 0, sizeof(many));
	const pin_board_t too_many = { "too many", many, (uint8_t)(PIN_ROLES_MAX_PINS + 1) };
	CHECK(!pin_roles_validate(&too_many, a.role, a.pull, 0, &r));
	CHECK(r.error == PIN_ROLES_ERR_BAD_TABLE);
}

static void test_error_names(void) {
	for (int e = PIN_ROLES_OK; e <= PIN_ROLES_ERR_PAS_B_ALONE; e++) {
		const char *name = pin_roles_error_name((pin_roles_error_t)e);
		CHECK(name != NULL && strcmp(name, "unknown") != 0);
	}
	CHECK(strcmp(pin_roles_error_name((pin_roles_error_t)99), "unknown") == 0);
}

void run_pin_roles_tests(void) {
	RUN_TEST(test_board_tables_are_sane);
	RUN_TEST(test_defaults_validate_on_both_boards);
	RUN_TEST(test_2_wire_pas_validates);
	RUN_TEST(test_rejects_missing_capability);
	RUN_TEST(test_rejects_ntc_wheel_off_the_motor_temp_pin);
	RUN_TEST(test_rejects_pins_of_enabled_upstream_peripherals);
	RUN_TEST(test_rejects_two_roles_on_one_pin);
	RUN_TEST(test_rejects_single_instance_roles_twice);
	RUN_TEST(test_rejects_2_wire_pas_with_one_pin);
	RUN_TEST(test_rejects_out_of_range_values);
	RUN_TEST(test_rejects_roles_past_the_board);
	RUN_TEST(test_reports_the_first_rejected_pin);
	RUN_TEST(test_rejects_bad_arguments);
	RUN_TEST(test_error_names);
}
