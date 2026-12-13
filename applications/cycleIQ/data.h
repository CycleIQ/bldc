#ifndef CYCLEIQ_DATA_H
#define CYCLEIQ_DATA_H

#include <stdbool.h>
#include <stdint.h>

#include "datatypes.h"

typedef struct CYCLEIQ_CONFIG {
	float max_speed_kph;
	float battery_internal_resistance_ohm;
	float wheel_diameter_m;
	// Motor poles per wheel revolution, in VESC Tool's "Motor Poles" convention:
	// ERPM / wheel RPM = poles / 2, hub reduction included. Even, 2..254.
	uint8_t motor_poles_per_wheel_rev;
} cycleiq_config_t;

typedef struct CYCLEIQ_DATA {
	// Battery data
	uint8_t battery_level_pct;
	float battery_voltage_v;
	float battery_current_a;
	float watt_hours;
	float amp_hours;

	// Motor data
	int8_t motor_temperature_c;
	int8_t controller_temperature_c;
	float motor_current_a;
	int16_t motor_power_w;
	float motor_rpm;

	// Ride configuration
	uint8_t current_gear;
	uint8_t max_gear;
	cycleiq_support_mode_t support_mode;
	cycleiq_ride_mode_t ride_mode;
	bool motor_enabled;

	// Ride data
	float speed_mps;
	float trip_distance_km;
	uint32_t trip_time_s;
	float average_speed_mps;
	float range_km;
} cycleiq_data_t;

void cycleiq_data_init(void);
void cycleiq_data_reset(void);
void cycleiq_config_load(void);
bool cycleiq_config_save(void);
bool cycleiq_config_motor_poles_valid(uint32_t poles);

void cycleiq_data_loop(void);
void cycleiq_data_motor_sensor_update(float rpm, int8_t temperature_c);

bool cycleiq_data_set_gear(uint8_t gear);
bool cycleiq_data_set_support_mode(cycleiq_support_mode_t mode);
bool cycleiq_data_set_ride_mode(cycleiq_ride_mode_t mode);
void cycleiq_data_set_motor_enabled(bool enabled);
bool cycleiq_data_is_motor_enabled(void);
void cycleiq_data_apply_ride_mode_limits(void);

extern cycleiq_config_t cycleiq_config;
extern cycleiq_data_t cycleiq_data;

#endif
