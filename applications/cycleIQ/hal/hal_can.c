#include "hal_can.h"

#include "ch.h"
#include "comm_can.h"

#include <string.h>

#include "core/can_sensors.h"

#define SYSTEM_TICKS_PER_MS (CH_CFG_ST_FREQUENCY / 1000)

// All under chSysLock.
static uint32_t sensor_id; // 0: none
static can_frame_input_t mailbox;
static systime_t mailbox_ticks;

static bool eid_rx(uint32_t id, uint8_t *data, uint8_t len) {
	chSysLock();
	bool ours = sensor_id != 0 && id == sensor_id;
	if (ours) {
		mailbox.fresh = true;
		mailbox.len = len;
		memcpy(mailbox.data, data, sizeof(mailbox.data)); // VESC's frame buffer is always 8 bytes
		mailbox_ticks = chVTGetSystemTimeX();
	}
	chSysUnlock();
	return ours;
}

static void set_sensor(uint32_t id) {
	chSysLock();
	sensor_id = id;
	mailbox = (can_frame_input_t){ 0 };
	chSysUnlock();
}

void hal_can_start(const params_t *p) {
	set_sensor(can_sensors_frame_id(p));
	comm_can_set_eid_rx_callback(eid_rx);
}

// The callback stays registered and ignores every frame: VESC tests the pointer
// and then calls it, so clearing it here could crash its CAN thread.
void hal_can_stop(void) {
	set_sensor(0);
}

void hal_can_take(can_frame_input_t *frame) {
	chSysLock();
	*frame = mailbox;
	mailbox.fresh = false;
	systime_t age_ticks = chVTGetSystemTimeX() - mailbox_ticks;
	chSysUnlock();
	frame->age_ms = age_ticks / SYSTEM_TICKS_PER_MS;
}
