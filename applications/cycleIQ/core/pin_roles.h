/*
 * pin_roles: checks the user's pin roles against the board's capability table
 * (docs/architecture.md, "Pin roles"). Roles and pulls come from
 * params_t.pin_role and pin_pull, one element per board pin in table order.
 * The tables are in hwconf/cycleIQ/<board>/cycleiq_pins_<board>.c.
 */
#ifndef CYCLEIQ_CORE_PIN_ROLES_H
#define CYCLEIQ_CORE_PIN_ROLES_H

#include <stdbool.h>
#include <stdint.h>

#include "params.h"

#define PIN_ROLES_MAX_PINS (sizeof(((params_t *)0)->pin_role))

typedef enum {
	PIN_CAP_ANALOG = 1 << 0,
	PIN_CAP_DIGITAL = 1 << 1,
	PIN_CAP_PULSE_DIGITAL = 1 << 2,
	PIN_CAP_PULSE_ANALOG = 1 << 3, // ADC value below a threshold
} pin_cap_t;

// Upstream VESC peripherals that can own a pin; enabled_upstream uses the same bits.
typedef enum {
	PIN_UPSTREAM_UART3 = 1 << 0,
	PIN_UPSTREAM_I2C2 = 1 << 1,
	PIN_UPSTREAM_SPI = 1 << 2,
	PIN_UPSTREAM_SERVO_ICU = 1 << 3,
	PIN_UPSTREAM_ADC2_KILL_SW = 1 << 4,
	PIN_UPSTREAM_PPM_KILL_SW = 1 << 5,
} pin_upstream_t;

// Owners that only read the pin and don't set its mode: a pin they take back
// from the app gets its mode and pull restored.
#define PIN_UPSTREAM_READ_ONLY (PIN_UPSTREAM_ADC2_KILL_SW | PIN_UPSTREAM_PPM_KILL_SW)

typedef struct {
	const char *name; // "PB11"
	char port;        // 'A', 'B', ...
	uint8_t pin;
	int8_t adc_index; // index into VESC's ADC_Value[], -1 if none
	uint8_t caps;     // pin_cap_t bits
	uint8_t upstream; // pin_upstream_t bits
	bool motor_temp;
} pin_desc_t;

typedef struct {
	const char *name;
	const pin_desc_t *pins;
	uint8_t count;
} pin_board_t;

typedef enum {
	PIN_ROLES_OK,
	PIN_ROLES_ERR_BAD_TABLE,      // NULL argument, more pins than PIN_ROLES_MAX_PINS, or an entry input_plan can't read
	PIN_ROLES_ERR_BAD_VALUE,      // role or pull out of range
	PIN_ROLES_ERR_NO_PIN,         // a role on an index the board doesn't have
	PIN_ROLES_ERR_CAPABILITY,     // the pin can't read this role
	PIN_ROLES_ERR_NOT_MOTOR_TEMP, // motor_ntc_wheel off the motor-temperature pin
	PIN_ROLES_ERR_UPSTREAM,       // an enabled upstream peripheral owns the pin
	PIN_ROLES_ERR_SHARED_PIN,     // another table entry with a role is the same physical pin
	PIN_ROLES_ERR_DUPLICATE_ROLE, // a single-instance role is already on an earlier pin
	PIN_ROLES_ERR_PAS_B_ALONE,    // 2-wire PAS needs pas_a too
} pin_roles_error_t;

typedef struct {
	pin_roles_error_t error;
	uint8_t pin; // index of the rejected pin; 0 for a BAD_TABLE that names none
} pin_roles_result_t;

// True if the whole assignment is valid. Otherwise false, and *result names
// the first pin the per-pin checks reject, in table order, and why; the 2-wire
// PAS check runs after them. Nothing is applied either way.
bool pin_roles_validate(const pin_board_t *board, const uint8_t role[PIN_ROLES_MAX_PINS],
		const uint8_t pull[PIN_ROLES_MAX_PINS], uint32_t enabled_upstream, pin_roles_result_t *result);

const char *pin_roles_error_name(pin_roles_error_t error);

#endif
