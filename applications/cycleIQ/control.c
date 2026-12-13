#include "control.h"

#include "data.h"
#include "mc_interface.h"
#include "pas.h"
#include "utils_math.h"
#include "walk.h"

#include <math.h>

#define CYCLEIQ_BATTERY_LIMIT_START_DUTY 0.25f
#define CYCLEIQ_MIN_DUTY_FOR_CURRENT_ESTIMATE 0.02f
#define CYCLEIQ_SERVICE_PERIOD_S 0.01f
#define CYCLEIQ_SPEED_TAPER_WINDOW_KPH 2.0f
#define CYCLEIQ_PHASE_RAMP_UP_PAS_A_PER_S 40.0f
#define CYCLEIQ_PHASE_RAMP_DOWN_PAS_A_PER_S 40.0f
#define CYCLEIQ_PHASE_RELEASE_PAS_A_PER_S 80.0f
#define CYCLEIQ_PHASE_RAMP_UP_TORQUE_A_PER_S 150.0f
#define CYCLEIQ_PHASE_RAMP_DOWN_TORQUE_A_PER_S 60.0f
#define CYCLEIQ_PHASE_RELEASE_TORQUE_A_PER_S 300.0f
#define CYCLEIQ_BATTERY_OVERCURRENT_PHASE_GAIN 2.0f
#define CYCLEIQ_MPS_TO_KPH 3.6f

// Walk Mode: a PI speed controller toward CYCLEIQ_WALK_TARGET_SPEED_KPH. It
// works in newtons of push at the wheel, so the gains and the force cap mean
// the same thing on every motor, and converts to phase current through the
// detected torque constant. Gains and force are to be tuned on the bike.
#define CYCLEIQ_WALK_TARGET_SPEED_KPH 5.0f
#define CYCLEIQ_WALK_CUTOFF_SPEED_KPH 6.0f // 0 A at or above, whatever the PI says
#define CYCLEIQ_WALK_FORCE_N 40.0f         // push at the wheel that caps phase current
#define CYCLEIQ_WALK_KP_N_PER_KPH 10.0f
#define CYCLEIQ_WALK_KI_N_PER_KPH_S 10.0f
#define CYCLEIQ_WALK_BATTERY_CURRENT_A 2.0f
// Stall guard: more than half the force cap below this speed for this long
// latches 0 A until Walk Mode is released and started again.
#define CYCLEIQ_WALK_STALL_SPEED_KPH 0.5f
#define CYCLEIQ_WALK_STALL_CURRENT_FRACTION 0.5f
#define CYCLEIQ_WALK_STALL_TICKS 200u // 2 s of 10 ms service ticks

typedef struct {
	float battery_current_limit_a;
	float phase_current_limit_a;
} cycleiq_gear_limits_t;

static const float gear_currents_normal_a[] = {
	0.0f,
	2.0f,
	3.125f,
	5.0f,
};

static const float gear_currents_mountain_a[] = {
	0.0f,
	2.5f,
	5.0f,
	9.0f,
	15.0f,
	30.0f,
	40.0f,
};

static float phase_current_output_a;
static bool walk_was_active;
static float walk_integral_n;
static uint32_t walk_stall_ticks;
static bool walk_stalled;

static uint8_t clamp_gear_index(uint8_t gear, uint8_t max_index) {
	if (gear > max_index) {
		return max_index;
	}

	return gear;
}

static float battery_current_for_gear(uint8_t gear, cycleiq_ride_mode_t ride_mode) {
	if (ride_mode == CYCLEIQ_RIDE_MODE_MOUNTAIN) {
		uint8_t index = clamp_gear_index(
				gear, (uint8_t)(sizeof(gear_currents_mountain_a) / sizeof(gear_currents_mountain_a[0]) - 1u));
		return gear_currents_mountain_a[index];
	}

	uint8_t index =
			clamp_gear_index(gear, (uint8_t)(sizeof(gear_currents_normal_a) / sizeof(gear_currents_normal_a[0]) - 1u));
	return gear_currents_normal_a[index];
}

static cycleiq_gear_limits_t gear_limits_for_current(float battery_current_a) {
	cycleiq_gear_limits_t limits = {
		.battery_current_limit_a = battery_current_a,
		.phase_current_limit_a = battery_current_a / CYCLEIQ_BATTERY_LIMIT_START_DUTY,
	};

	return limits;
}

static cycleiq_gear_limits_t gear_limits_for_gear(uint8_t gear, cycleiq_ride_mode_t ride_mode) {
	return gear_limits_for_current(battery_current_for_gear(gear, ride_mode));
}

/*
 * Wheel speed from motor ERPM. ERPM / wheel RPM = poles / 2, with the poles per
 * wheel revolution in VESC Tool's convention (hub reduction included). Returns
 * a negative value when ERPM or the configuration can't give a speed.
 */
static float erpm_to_speed_mps(float erpm) {
	float pole_pairs = (float)cycleiq_config.motor_poles_per_wheel_rev / 2.0f;
	float wheel_diameter_m = cycleiq_config.wheel_diameter_m;
	if (!isfinite(erpm) || pole_pairs < 1.0f || !isfinite(wheel_diameter_m) || wheel_diameter_m <= 0.0f) {
		return -1.0f;
	}

	float wheel_rpm = fabsf(erpm) / pole_pairs;
	float speed_mps = wheel_rpm * (float)M_PI * wheel_diameter_m / 60.0f;
	return isfinite(speed_mps) ? speed_mps : -1.0f;
}

/*
 * The speed every application limit uses: the higher of the ERPM speed and the
 * wheel-sensor speed. A freewheeling geared hub reads 0 ERPM while coasting,
 * so the wheel sensor still counts; a stale or slow wheel sensor can only
 * lower assist. Returns a negative value when neither speed is valid.
 */
static float limit_speed_mps(void) {
	float erpm_speed_mps = erpm_to_speed_mps(mc_interface_get_rpm());
	float wheel_speed_mps = cycleiq_data.speed_mps;
	if (!isfinite(wheel_speed_mps) || wheel_speed_mps < 0.0f) {
		wheel_speed_mps = -1.0f;
	}

	return erpm_speed_mps > wheel_speed_mps ? erpm_speed_mps : wheel_speed_mps;
}

static float speed_taper_factor(void) {
	float speed_mps = limit_speed_mps();
	if (speed_mps < 0.0f) {
		// No valid speed at all: no assist, in every ride mode.
		return 0.0f;
	}

	if (cycleiq_data.ride_mode == CYCLEIQ_RIDE_MODE_MOUNTAIN) {
		return 1.0f;
	}

	float max_speed_kph = cycleiq_config.max_speed_kph;
	if (max_speed_kph <= 0.0f) {
		return 0.0f;
	}

	float speed_kph = speed_mps * CYCLEIQ_MPS_TO_KPH;
	if (speed_kph >= max_speed_kph) {
		return 0.0f;
	}

	float taper_start_kph = max_speed_kph - CYCLEIQ_SPEED_TAPER_WINDOW_KPH;
	if (speed_kph <= taper_start_kph) {
		return 1.0f;
	}

	float factor = (max_speed_kph - speed_kph) / CYCLEIQ_SPEED_TAPER_WINDOW_KPH;
	utils_truncate_number(&factor, 0.0f, 1.0f);
	return factor;
}

static float support_factor(bool controller_enabled) {
	if (!controller_enabled) {
		return 0.0f;
	}

	switch (cycleiq_data.support_mode) {
	case CYCLEIQ_SUPPORT_MODE_PAS: return cycleiq_pas_is_pedaling() ? 1.0f : 0.0f;

	case CYCLEIQ_SUPPORT_MODE_TORQUE:
		if (cycleiq_ts_should_release_fast()) {
			return 0.0f;
		}
		return cycleiq_ts_get_percentage();

	default: return 0.0f;
	}
}

static float positive_phase_current_limit(void) {
	const volatile mc_configuration *mcconf = mc_interface_get_configuration();
	float max_current_a = mcconf->lo_current_max;

	if (max_current_a <= 0.0f) {
		max_current_a = mcconf->l_current_max;
	}
	if (max_current_a < 0.0f) {
		max_current_a = 0.0f;
	}

	return max_current_a;
}

/*
 * Caps a phase-current target so the battery current stays near
 * target_battery_current_a: by the duty estimate (battery ~ phase * duty), then
 * by trimming down while the measured battery current is above the target.
 */
static float battery_limited_phase_current(float target_battery_current_a, float target_phase_current_a) {
	if (target_battery_current_a <= 0.0f) {
		return target_phase_current_a;
	}

	float duty = fabsf(mc_interface_get_duty_cycle_now());
	if (!isfinite(duty) || duty < CYCLEIQ_MIN_DUTY_FOR_CURRENT_ESTIMATE) {
		duty = CYCLEIQ_MIN_DUTY_FOR_CURRENT_ESTIMATE;
	}

	float battery_limited_phase_current_a = target_battery_current_a / duty;
	if (battery_limited_phase_current_a < target_phase_current_a) {
		target_phase_current_a = battery_limited_phase_current_a;
	}

	float measured_battery_current_a = cycleiq_data.battery_current_a;
	if (!isfinite(measured_battery_current_a) || measured_battery_current_a < 0.0f) {
		measured_battery_current_a = 0.0f;
	}

	float battery_overcurrent_a = measured_battery_current_a - target_battery_current_a;
	if (battery_overcurrent_a > 0.0f) {
		float corrected_phase_current_a =
				phase_current_output_a - battery_overcurrent_a * CYCLEIQ_BATTERY_OVERCURRENT_PHASE_GAIN;
		if (corrected_phase_current_a < target_phase_current_a) {
			target_phase_current_a = corrected_phase_current_a;
		}
	}

	return target_phase_current_a;
}

/*
 * Phase amps per newton of push at the wheel:
 *   F = 1.5 * pole_pairs * flux_linkage * I / r_wheel
 * with pole pairs per wheel revolution (hub reduction included) and the
 * flux linkage from VESC motor detection (foc_motor_flux_linkage, Wb).
 * Returns 0 when the motor or wheel parameters are not usable.
 */
static float walk_amps_per_newton(void) {
	const volatile mc_configuration *mcconf = mc_interface_get_configuration();
	float flux_linkage_wb = mcconf->foc_motor_flux_linkage;
	float pole_pairs = (float)cycleiq_config.motor_poles_per_wheel_rev / 2.0f;
	float wheel_radius_m = cycleiq_config.wheel_diameter_m / 2.0f;

	if (!isfinite(flux_linkage_wb) || flux_linkage_wb <= 0.0f || pole_pairs < 1.0f || !isfinite(wheel_radius_m) ||
			wheel_radius_m <= 0.0f) {
		return 0.0f;
	}

	float amps_per_newton = wheel_radius_m / (1.5f * pole_pairs * flux_linkage_wb);
	if (!isfinite(amps_per_newton) || amps_per_newton <= 0.0f) {
		return 0.0f;
	}

	return amps_per_newton;
}

static void walk_controller_reset(void) {
	walk_integral_n = 0.0f;
	walk_stall_ticks = 0u;
	walk_stalled = false;
}

/*
 * Walk Mode phase-current target, before the output ramp. A PI controller in
 * newtons drives the limit speed toward 5 km/h. Its output is capped at the
 * walk force, the 2 A battery budget and the live VESC limit; the integrator
 * is clamped to the same ceiling (anti-windup).
 */
static float walk_phase_current_target(float max_current_a) {
	float amps_per_newton = walk_amps_per_newton();
	float speed_mps = limit_speed_mps();
	if (walk_stalled || amps_per_newton <= 0.0f || speed_mps < 0.0f) {
		walk_integral_n = 0.0f;
		return 0.0f;
	}

	float speed_kph = speed_mps * CYCLEIQ_MPS_TO_KPH;
	if (speed_kph >= CYCLEIQ_WALK_CUTOFF_SPEED_KPH) {
		walk_integral_n = 0.0f;
		walk_stall_ticks = 0u;
		return 0.0f;
	}

	float force_cap_a = CYCLEIQ_WALK_FORCE_N * amps_per_newton;

	// Stall guard, on the current commanded last tick.
	if (speed_kph < CYCLEIQ_WALK_STALL_SPEED_KPH &&
			phase_current_output_a > force_cap_a * CYCLEIQ_WALK_STALL_CURRENT_FRACTION) {
		walk_stall_ticks++;
		if (walk_stall_ticks >= CYCLEIQ_WALK_STALL_TICKS) {
			walk_stalled = true;
			walk_integral_n = 0.0f;
			return 0.0f;
		}
	} else {
		walk_stall_ticks = 0u;
	}

	float ceiling_a = battery_limited_phase_current(CYCLEIQ_WALK_BATTERY_CURRENT_A, force_cap_a);
	if (ceiling_a > max_current_a) {
		ceiling_a = max_current_a;
	}
	if (!(ceiling_a > 0.0f)) {
		walk_integral_n = 0.0f;
		return 0.0f;
	}
	float ceiling_n = ceiling_a / amps_per_newton;

	float error_kph = CYCLEIQ_WALK_TARGET_SPEED_KPH - speed_kph;
	float proportional_n = CYCLEIQ_WALK_KP_N_PER_KPH * error_kph;
	float integral_n = walk_integral_n + CYCLEIQ_WALK_KI_N_PER_KPH_S * error_kph * CYCLEIQ_SERVICE_PERIOD_S;
	// Anti-windup: don't integrate further into a saturated output, and keep the
	// integrator inside the current ceiling.
	if (!(proportional_n + integral_n > ceiling_n && error_kph > 0.0f)) {
		walk_integral_n = integral_n;
	}
	utils_truncate_number(&walk_integral_n, 0.0f, ceiling_n);

	float force_n = proportional_n + walk_integral_n;
	utils_truncate_number(&force_n, 0.0f, ceiling_n);
	return force_n * amps_per_newton;
}

static float ramp_up_rate_for_mode(bool walk_active) {
	if (walk_active) {
		return CYCLEIQ_PHASE_RAMP_UP_PAS_A_PER_S;
	}

	if (cycleiq_data.support_mode == CYCLEIQ_SUPPORT_MODE_TORQUE) {
		return CYCLEIQ_PHASE_RAMP_UP_TORQUE_A_PER_S;
	}

	return CYCLEIQ_PHASE_RAMP_UP_PAS_A_PER_S;
}

static float ramp_down_rate_for_mode(bool release_fast, bool walk_active) {
	if (walk_active) {
		return release_fast ? CYCLEIQ_PHASE_RELEASE_PAS_A_PER_S : CYCLEIQ_PHASE_RAMP_DOWN_PAS_A_PER_S;
	}

	if (cycleiq_data.support_mode == CYCLEIQ_SUPPORT_MODE_TORQUE) {
		return release_fast ? CYCLEIQ_PHASE_RELEASE_TORQUE_A_PER_S : CYCLEIQ_PHASE_RAMP_DOWN_TORQUE_A_PER_S;
	}

	return release_fast ? CYCLEIQ_PHASE_RELEASE_PAS_A_PER_S : CYCLEIQ_PHASE_RAMP_DOWN_PAS_A_PER_S;
}

static float ramped_phase_current(float target_phase_current_a, bool release_fast, bool walk_active) {
	float delta_a = target_phase_current_a - phase_current_output_a;
	float ramp_limit_a = ramp_up_rate_for_mode(walk_active) * CYCLEIQ_SERVICE_PERIOD_S;

	if (delta_a < 0.0f) {
		ramp_limit_a = ramp_down_rate_for_mode(release_fast, walk_active) * CYCLEIQ_SERVICE_PERIOD_S;
	}

	utils_truncate_number(&delta_a, -ramp_limit_a, ramp_limit_a);
	return phase_current_output_a + delta_a;
}

void cycleiq_control_init(void) {
	phase_current_output_a = 0.0f;
	walk_was_active = false;
	walk_controller_reset();
	mc_interface_set_current(0.0f);
}

void cycleiq_control_stop(void) {
	phase_current_output_a = 0.0f;
	walk_was_active = false;
	walk_controller_reset();
	mc_interface_set_current(0.0f);
}

void cycleiq_control_loop(void) {
	bool controller_enabled = cycleiq_data_is_motor_enabled();
	if (!controller_enabled) {
		/*
     * A display OFF command is a safety action. Do not ramp down a prior
     * request: clear the controller output at the next 10 ms service tick.
     */
		phase_current_output_a = 0.0f;
		walk_was_active = false;
		walk_controller_reset();
		mc_interface_set_current(0.0f);
		return;
	}

	bool walk_active = cycleiq_walk_is_active();
	if (!walk_active && walk_was_active) {
		walk_was_active = false;
		walk_controller_reset();
		phase_current_output_a = 0.0f;
		mc_interface_set_current(0.0f);
		return;
	}
	walk_was_active = walk_active;

	float max_current_a = positive_phase_current_limit();
	float target_phase_current_a;
	bool release_fast;
	if (walk_active) {
		target_phase_current_a = walk_phase_current_target(max_current_a);
		release_fast = target_phase_current_a <= 0.0f;
	} else {
		cycleiq_gear_limits_t gear_limits = gear_limits_for_gear(cycleiq_data.current_gear, cycleiq_data.ride_mode);
		float torque_support_factor = support_factor(controller_enabled);
		float torque_speed_taper_factor = speed_taper_factor();
		float demand_factor = torque_support_factor * torque_speed_taper_factor;
		utils_truncate_number(&demand_factor, 0.0f, 1.0f);

		float target_battery_current_a = gear_limits.battery_current_limit_a * demand_factor;
		target_phase_current_a = gear_limits.phase_current_limit_a * demand_factor;
		release_fast = target_battery_current_a <= 0.0f;
		if (cycleiq_data.support_mode == CYCLEIQ_SUPPORT_MODE_TORQUE && !cycleiq_ts_should_release_fast() &&
				torque_support_factor <= 0.0f && torque_speed_taper_factor > 0.0f) {
			/*
       * A momentary zero torque request is part of normal pedaling. Fast release
       * is reserved for a confirmed stop, invalid sensor, or other safety path.
       */
			release_fast = false;
		}

		target_phase_current_a = battery_limited_phase_current(target_battery_current_a, target_phase_current_a);
	}
	utils_truncate_number(&target_phase_current_a, 0.0f, max_current_a);

	if (walk_active && target_phase_current_a <= 0.0f) {
		phase_current_output_a = 0.0f;
		mc_interface_set_current(0.0f);
		return;
	}
	if (walk_active && phase_current_output_a > target_phase_current_a) {
		phase_current_output_a = target_phase_current_a;
	}

	phase_current_output_a = ramped_phase_current(target_phase_current_a, release_fast, walk_active);
	utils_truncate_number(&phase_current_output_a, 0.0f, max_current_a);
	mc_interface_set_current(phase_current_output_a);
}
