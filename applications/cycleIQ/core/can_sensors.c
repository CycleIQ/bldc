#include "can_sensors.h"

#include <stdbool.h>

#define BAFANG_FRAME_ID 0x01F83100U
#define BAFANG_FRAME_LEN 4

uint32_t can_sensors_frame_id(const params_t *p) {
	return p->can_torque_sensor == PARAMS_CAN_TORQUE_SENSOR_BAFANG ? BAFANG_FRAME_ID : 0;
}

// Torque in mV (little-endian), cadence in rpm, and a byte of unknown meaning.
static bool bafang_decode(const can_frame_input_t *frame, float *torque_v, float *cadence_rpm) {
	if (frame->len != BAFANG_FRAME_LEN) {
		return false;
	}
	*torque_v = (float)(frame->data[0] | (frame->data[1] << 8)) / 1000.0f;
	*cadence_rpm = (float)frame->data[2];
	return true;
}

void can_sensors_step(can_sensors_t *c, const params_t *p, const can_frame_input_t *frame, uint32_t now_ms) {
	if (can_sensors_frame_id(p) == 0) {
		signal_set_absent(&c->torque_v);
		signal_set_absent(&c->cadence_rpm);
		return;
	}
	if (frame->fresh) {
		uint32_t rx_ms = now_ms - frame->age_ms;
		float torque_v, cadence_rpm;
		c->frames++;
		if (bafang_decode(frame, &torque_v, &cadence_rpm)) {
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
