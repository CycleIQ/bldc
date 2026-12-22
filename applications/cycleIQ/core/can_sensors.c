#include "can_sensors.h"

#include <stdbool.h>

#include "bafang_pa232.h"

uint32_t can_sensors_frame_id(const params_t *p) {
	switch (p->can_torque_sensor) {
	case PARAMS_CAN_TORQUE_SENSOR_BAFANG: return BAFANG_PA232_FRAME_ID;
	default: return 0;
	}
}

static bool decode(can_torque_sensor_t *c, const params_t *p, const can_frame_input_t *frame, float *torque_v,
		float *cadence_rpm) {
	switch (p->can_torque_sensor) {
	case PARAMS_CAN_TORQUE_SENSOR_BAFANG:
		c->torque_ref_v = BAFANG_PA232_TORQUE_REF_V;
		return bafang_pa232_decode(frame, torque_v, cadence_rpm);
	default: return false;
	}
}

void can_sensors_step(can_torque_sensor_t *c, const params_t *p, const can_frame_input_t *frame, uint32_t now_ms) {
	if (can_sensors_frame_id(p) == 0) {
		signal_set_absent(&c->torque_v);
		signal_set_absent(&c->cadence_rpm);
		return;
	}
	if (frame->fresh) {
		uint32_t rx_ms = now_ms - frame->age_ms;
		float torque_v, cadence_rpm;
		c->frames++;
		if (decode(c, p, frame, &torque_v, &cadence_rpm)) {
			signal_update(&c->torque_v, torque_v, rx_ms);
			signal_update(&c->cadence_rpm, cadence_rpm, rx_ms);
		} else {
			signal_set_invalid(&c->torque_v, rx_ms);
			signal_set_invalid(&c->cadence_rpm, rx_ms);
		}
	}
	if (c->torque_v.status == SIGNAL_ABSENT || signal_age_ms(&c->torque_v, now_ms) > p->can_sensor_timeout_ms) {
		signal_set_stale(&c->torque_v);
		signal_set_stale(&c->cadence_rpm);
	}
}
