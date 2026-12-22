#include "bafang_pa232.h"

#define FRAME_LEN 4

// Torque in mV (little-endian), cadence in rpm, and a byte of unknown meaning.
bool bafang_pa232_decode(const can_frame_input_t *frame, float *torque_v, float *cadence_rpm) {
	if (frame->len != FRAME_LEN) {
		return false;
	}
	*torque_v = (float)(frame->data[0] | (frame->data[1] << 8)) / 1000.0f;
	*cadence_rpm = (float)frame->data[2];
	return true;
}
