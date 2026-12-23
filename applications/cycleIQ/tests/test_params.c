#include "test.h"

#include "core/params.h"
#include "tparams.h"

#include <math.h>
#include <string.h>

// Validates p and checks the result and the reported id.
static bool rejects(const tparams_t *p, tparams_id_t expected_id) {
	tparams_id_t bad_id = TPARAMS_COUNT;
	return !tparams_validate(p, &bad_id) && bad_id == expected_id;
}

static bool params_rejects(const params_t *p, params_id_t expected_id) {
	params_id_t bad_id = PARAMS_COUNT;
	return !params_validate(p, &bad_id) && bad_id == expected_id;
}

static void test_defaults_validate(void) {
	params_t p;
	memset(&p, 0xFF, sizeof(p));
	params_defaults(&p);
	params_id_t bad_id = PARAMS_ID_REGION;
	CHECK(params_validate(&p, &bad_id));
	CHECK(bad_id == PARAMS_ID_REGION); // untouched on success
	CHECK(p.region == PARAMS_REGION_EU);
	CHECK(p.drive_type == PARAMS_DRIVE_TYPE_HUB);

	tparams_t t;
	memset(&t, 0xFF, sizeof(t));
	tparams_defaults(&t);
	CHECK(tparams_validate(&t, NULL));
	CHECK(t.large == 3000000000u);
	CHECK_NEAR(t.real, 0.1, 1e-7);
	CHECK_NEAR(t.gear_current_a[4], 25.0, 0.0);
	CHECK(t.gear_ramp[0] == 3 && t.gear_ramp[4] == 3);
}

static void test_null(void) {
	params_id_t bad_id = PARAMS_ID_REGION;
	CHECK(!params_validate(NULL, &bad_id));
	CHECK(bad_id == PARAMS_COUNT);
	CHECK(!params_validate(NULL, NULL));
	params_defaults(NULL);

	params_t p;
	params_defaults(&p);
	p.wheel_circumference_mm = 0;
	CHECK(!params_validate(&p, NULL)); // bad_id may be NULL
}

static void test_integers_reject_below_min_and_above_max(void) {
	tparams_t t;
	tparams_defaults(&t);

	t.small = 10; // u8, 10..200
	CHECK(tparams_validate(&t, NULL));
	t.small = 9;
	CHECK(rejects(&t, TPARAMS_ID_SMALL));
	t.small = 200;
	CHECK(tparams_validate(&t, NULL));
	t.small = 201;
	CHECK(rejects(&t, TPARAMS_ID_SMALL));
	tparams_defaults(&t);

	t.medium = 99; // u16, 100..60000
	CHECK(rejects(&t, TPARAMS_ID_MEDIUM));
	t.medium = 60001;
	CHECK(rejects(&t, TPARAMS_ID_MEDIUM));
	t.medium = 60000;
	CHECK(tparams_validate(&t, NULL));
	tparams_defaults(&t);

	t.offset = -41; // i16, -40..120
	CHECK(rejects(&t, TPARAMS_ID_OFFSET));
	t.offset = -40;
	CHECK(tparams_validate(&t, NULL));
	t.offset = 121;
	CHECK(rejects(&t, TPARAMS_ID_OFFSET));
	tparams_defaults(&t);

	t.large = 0; // u32, 1..4000000000
	CHECK(rejects(&t, TPARAMS_ID_LARGE));
	t.large = 4000000001u;
	CHECK(rejects(&t, TPARAMS_ID_LARGE));
	t.large = 4000000000u;
	CHECK(tparams_validate(&t, NULL));
}

static void test_bool(void) {
	tparams_t t;
	tparams_defaults(&t);
	t.flag = false; // full range: both values pass
	CHECK(tparams_validate(&t, NULL));
	t.flag = true;
	CHECK(tparams_validate(&t, NULL));

	t.forced_on = false; // true..true: false is below min
	CHECK(rejects(&t, TPARAMS_ID_FORCED_ON));
	tparams_defaults(&t);

	memset(&t.flag, 2, sizeof(t.flag)); // corrupt storage: neither value
	CHECK(rejects(&t, TPARAMS_ID_FLAG));
}

static void test_f32_rejects_out_of_range_and_non_finite(void) {
	tparams_t t;
	tparams_defaults(&t);

	t.real = -2.5f; // -2.5..30
	CHECK(tparams_validate(&t, NULL));
	t.real = nextafterf(-2.5f, -INFINITY);
	CHECK(rejects(&t, TPARAMS_ID_REAL));
	t.real = 30.0f;
	CHECK(tparams_validate(&t, NULL));
	t.real = nextafterf(30.0f, INFINITY);
	CHECK(rejects(&t, TPARAMS_ID_REAL));

	const float bad[] = { NAN, -NAN, INFINITY, -INFINITY };
	for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		t.real = bad[i];
		CHECK(rejects(&t, TPARAMS_ID_REAL));
	}

	params_t p;
	params_defaults(&p);
	p.battery_current_max_a = NAN;
	CHECK(params_rejects(&p, PARAMS_ID_BATTERY_CURRENT_MAX_A));
}

static void test_enum(void) {
	tparams_t t;
	tparams_defaults(&t);
	t.mode = TPARAMS_MODE_OFF; // below min (low)
	CHECK(rejects(&t, TPARAMS_ID_MODE));
	t.mode = TPARAMS_MODE_HIGH;
	CHECK(tparams_validate(&t, NULL));
	t.mode = TPARAMS_MODE_LATER; // above max (high)
	CHECK(rejects(&t, TPARAMS_ID_MODE));
	t.mode = 200; // not a value at all
	CHECK(rejects(&t, TPARAMS_ID_MODE));
}

static void test_arrays_check_every_element(void) {
	tparams_t t;
	tparams_defaults(&t);
	t.gear_current_a[3] = 50.5f;
	CHECK(rejects(&t, TPARAMS_ID_GEAR_CURRENT_A));
	tparams_defaults(&t);
	t.gear_current_a[0] = NAN;
	CHECK(rejects(&t, TPARAMS_ID_GEAR_CURRENT_A));
	tparams_defaults(&t);
	t.gear_ramp[4] = 10;
	CHECK(rejects(&t, TPARAMS_ID_GEAR_RAMP));
	t.gear_ramp[4] = 0;
	CHECK(rejects(&t, TPARAMS_ID_GEAR_RAMP));
}

static void test_reports_first_bad_param(void) {
	tparams_t t;
	tparams_defaults(&t);
	t.gear_ramp[0] = 0;
	t.small = 0;
	CHECK(rejects(&t, TPARAMS_ID_SMALL)); // table order, not the order they broke
}

static void test_seed_params(void) {
	params_t p;
	params_defaults(&p);

	p.drive_type = PARAMS_DRIVE_TYPE_MID; // declared, rejected in v1
	CHECK(params_rejects(&p, PARAMS_ID_DRIVE_TYPE));
	params_defaults(&p);

	p.region = PARAMS_REGION_US_CLASS3;
	CHECK(params_validate(&p, NULL));
	p.region = PARAMS_REGION_US_CLASS3 + 1;
	CHECK(params_rejects(&p, PARAMS_ID_REGION));
	params_defaults(&p);

	p.wheel_circumference_mm = 499;
	CHECK(params_rejects(&p, PARAMS_ID_WHEEL_CIRCUMFERENCE_MM));
	p.wheel_circumference_mm = 3001;
	CHECK(params_rejects(&p, PARAMS_ID_WHEEL_CIRCUMFERENCE_MM));
	params_defaults(&p);

	p.battery_current_max_a = 0.5f;
	CHECK(params_rejects(&p, PARAMS_ID_BATTERY_CURRENT_MAX_A));
	p.battery_current_max_a = 100.5f;
	CHECK(params_rejects(&p, PARAMS_ID_BATTERY_CURRENT_MAX_A));
	params_defaults(&p);

	p.pin_role[5] = PARAMS_PIN_ROLE_MOTOR_NTC_WHEEL + 1;
	CHECK(params_rejects(&p, PARAMS_ID_PIN_ROLE));
	params_defaults(&p);
	p.pin_pull[5] = PARAMS_PIN_PULL_NONE + 1;
	CHECK(params_rejects(&p, PARAMS_ID_PIN_PULL));
}

static void test_meta(void) {
	for (int i = 0; i < PARAMS_COUNT; i++) {
		CHECK(params_meta[i].id == (params_id_t)i);
		CHECK(params_meta[i].name != NULL && params_meta[i].unit != NULL);
		CHECK(params_meta[i].count >= 1);
	}
	CHECK(params_meta[PARAMS_ID_PIN_ROLE].count == sizeof(((params_t *)0)->pin_role));
	CHECK(params_meta[PARAMS_ID_PIN_PULL].count == sizeof(((params_t *)0)->pin_pull));
	CHECK(params_meta[PARAMS_ID_PIN_ROLE].apply == PARAMS_APPLY_BOOT);
	CHECK(params_meta[PARAMS_ID_PIN_PULL].apply == PARAMS_APPLY_BOOT);
	const params_meta_t *m = &params_meta[PARAMS_ID_DRIVE_TYPE];
	CHECK(strcmp(m->name, "drive_type") == 0);
	CHECK(m->type == PARAMS_TYPE_ENUM);
	CHECK(m->apply == PARAMS_APPLY_BOOT);
	CHECK(m->min_int == PARAMS_DRIVE_TYPE_HUB && m->max_int == PARAMS_DRIVE_TYPE_HUB);

	m = &params_meta[PARAMS_ID_BATTERY_CURRENT_MAX_A];
	CHECK(strcmp(m->unit, "A") == 0);
	CHECK(m->type == PARAMS_TYPE_F32);
	CHECK_NEAR(m->min_f32, 1.0, 0.0);
	CHECK_NEAR(m->max_f32, 100.0, 0.0);

	const tparams_meta_t *t = &tparams_meta[TPARAMS_ID_LARGE];
	CHECK(t->max_int == 4000000000);
	CHECK(tparams_meta[TPARAMS_ID_OFFSET].min_int == -40);
	CHECK(tparams_meta[TPARAMS_ID_GEAR_CURRENT_A].count == 5);
	CHECK(tparams_meta[TPARAMS_ID_SMALL].access == TPARAMS_ACCESS_RIDER);
	CHECK(tparams_meta[TPARAMS_ID_FORCED_ON].access == TPARAMS_ACCESS_LOCKED);
}

void run_params_tests(void) {
	RUN_TEST(test_defaults_validate);
	RUN_TEST(test_null);
	RUN_TEST(test_integers_reject_below_min_and_above_max);
	RUN_TEST(test_bool);
	RUN_TEST(test_f32_rejects_out_of_range_and_non_finite);
	RUN_TEST(test_enum);
	RUN_TEST(test_arrays_check_every_element);
	RUN_TEST(test_reports_first_bad_param);
	RUN_TEST(test_seed_params);
	RUN_TEST(test_meta);
}
