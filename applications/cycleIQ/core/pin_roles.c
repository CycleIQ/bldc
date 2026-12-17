#include "pin_roles.h"

#include <stddef.h>

enum {
	GROUP_PAS_A = 1 << 0,
	GROUP_PAS_B = 1 << 1,
	GROUP_WHEEL = 1 << 2,
	GROUP_NTC = 1 << 3,
	GROUP_TORQUE = 1 << 4,
	GROUP_BRAKE_ANALOG = 1 << 5,
};

// Roles that would read the same sensor twice share a group. Digital brakes are
// in none: one per lever is allowed.
static uint8_t role_groups(uint8_t role) {
	switch (role) {
	case PARAMS_PIN_ROLE_PAS_A: return GROUP_PAS_A;
	case PARAMS_PIN_ROLE_PAS_B: return GROUP_PAS_B;
	case PARAMS_PIN_ROLE_WHEEL: return GROUP_WHEEL;
	case PARAMS_PIN_ROLE_MOTOR_NTC: return GROUP_NTC;
	case PARAMS_PIN_ROLE_MOTOR_NTC_WHEEL: return GROUP_NTC | GROUP_WHEEL;
	case PARAMS_PIN_ROLE_TORQUE_ANALOG: return GROUP_TORQUE;
	case PARAMS_PIN_ROLE_BRAKE_ANALOG: return GROUP_BRAKE_ANALOG;
	default: return 0;
	}
}

static bool has_caps(uint8_t caps, uint8_t role) {
	switch (role) {
	case PARAMS_PIN_ROLE_PAS_A:
	case PARAMS_PIN_ROLE_PAS_B:
	case PARAMS_PIN_ROLE_WHEEL: return (caps & (PIN_CAP_PULSE_DIGITAL | PIN_CAP_PULSE_ANALOG)) != 0;
	case PARAMS_PIN_ROLE_BRAKE_DIGITAL: return (caps & PIN_CAP_DIGITAL) != 0;
	case PARAMS_PIN_ROLE_BRAKE_ANALOG:
	case PARAMS_PIN_ROLE_TORQUE_ANALOG:
	case PARAMS_PIN_ROLE_MOTOR_NTC: return (caps & PIN_CAP_ANALOG) != 0;
	case PARAMS_PIN_ROLE_MOTOR_NTC_WHEEL:
		return (caps & (PIN_CAP_ANALOG | PIN_CAP_PULSE_ANALOG)) == (PIN_CAP_ANALOG | PIN_CAP_PULSE_ANALOG);
	default: return false;
	}
}

static bool reject(pin_roles_result_t *result, pin_roles_error_t error, size_t pin) {
	if (result) {
		result->error = error;
		result->pin = (uint8_t)pin;
	}
	return false;
}

static pin_roles_error_t check_pin(const pin_board_t *board, const uint8_t *role, size_t i, uint32_t enabled_upstream) {
	if (i >= board->count) {
		return PIN_ROLES_ERR_NO_PIN;
	}

	const pin_desc_t *pin = &board->pins[i];
	if (!has_caps(pin->caps, role[i])) {
		return PIN_ROLES_ERR_CAPABILITY;
	}
	if (role[i] == PARAMS_PIN_ROLE_MOTOR_NTC_WHEEL && !pin->motor_temp) {
		return PIN_ROLES_ERR_NOT_MOTOR_TEMP;
	}
	if ((pin->upstream & enabled_upstream) != 0) {
		return PIN_ROLES_ERR_UPSTREAM;
	}

	for (size_t j = 0; j < i; j++) {
		if (role[j] == PARAMS_PIN_ROLE_NONE) {
			continue;
		}
		const pin_desc_t *other = &board->pins[j];
		if (other->port == pin->port && other->pin == pin->pin) {
			return PIN_ROLES_ERR_SHARED_PIN;
		}
		if ((role_groups(role[j]) & role_groups(role[i])) != 0) {
			return PIN_ROLES_ERR_DUPLICATE_ROLE;
		}
	}
	return PIN_ROLES_OK;
}

bool pin_roles_validate(const pin_board_t *board, const uint8_t role[PIN_ROLES_MAX_PINS],
		const uint8_t pull[PIN_ROLES_MAX_PINS], uint32_t enabled_upstream, pin_roles_result_t *result) {
	if (!board || !role || !pull || (board->count > 0 && !board->pins) || board->count > PIN_ROLES_MAX_PINS) {
		return reject(result, PIN_ROLES_ERR_BAD_TABLE, 0);
	}

	size_t pas_a = PIN_ROLES_MAX_PINS;
	size_t pas_b = PIN_ROLES_MAX_PINS;

	for (size_t i = 0; i < PIN_ROLES_MAX_PINS; i++) {
		if (role[i] > PARAMS_PIN_ROLE_MOTOR_NTC_WHEEL || pull[i] > PARAMS_PIN_PULL_NONE) {
			return reject(result, PIN_ROLES_ERR_BAD_VALUE, i);
		}
		if (role[i] == PARAMS_PIN_ROLE_NONE) {
			continue;
		}

		pin_roles_error_t error = check_pin(board, role, i, enabled_upstream);
		if (error != PIN_ROLES_OK) {
			return reject(result, error, i);
		}

		if (role[i] == PARAMS_PIN_ROLE_PAS_A) {
			pas_a = i;
		} else if (role[i] == PARAMS_PIN_ROLE_PAS_B) {
			pas_b = i;
		}
	}

	if (pas_b < PIN_ROLES_MAX_PINS && pas_a == PIN_ROLES_MAX_PINS) {
		return reject(result, PIN_ROLES_ERR_PAS_B_ALONE, pas_b);
	}

	if (result) {
		result->error = PIN_ROLES_OK;
		result->pin = 0;
	}
	return true;
}

const char *pin_roles_error_name(pin_roles_error_t error) {
	switch (error) {
	case PIN_ROLES_OK: return "ok";
	case PIN_ROLES_ERR_BAD_TABLE: return "bad table";
	case PIN_ROLES_ERR_BAD_VALUE: return "role or pull out of range";
	case PIN_ROLES_ERR_NO_PIN: return "no such pin on this board";
	case PIN_ROLES_ERR_CAPABILITY: return "pin can't read this role";
	case PIN_ROLES_ERR_NOT_MOTOR_TEMP: return "NTC + wheel pulse only on the motor-temperature pin";
	case PIN_ROLES_ERR_UPSTREAM: return "pin owned by an enabled upstream peripheral";
	case PIN_ROLES_ERR_SHARED_PIN: return "pin already has a role";
	case PIN_ROLES_ERR_DUPLICATE_ROLE: return "role already assigned";
	case PIN_ROLES_ERR_PAS_B_ALONE: return "2-wire PAS needs pas_a";
	}
	return "unknown";
}
