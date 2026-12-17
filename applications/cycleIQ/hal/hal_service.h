/*
 * hal_service: the low-priority service thread for blocking work.
 *
 * The control thread never blocks. Work that can (EEPROM and fault-log
 * writes, CycleIQ/bldc#54 and #56) is handed to the service thread as a
 * hal_service_item_t copied by value: hal_service_post() copies the item into
 * one of HAL_SERVICE_SLOTS static slots and queues it through a ChibiOS
 * mailbox, without waiting. When every slot is in use it drops the item and
 * returns false; the caller decides whether to retry next tick. Items run in
 * the order posted. No item kinds exist yet.
 *
 * hal_service_start() creates the thread (LOWPRIO); hal_service_stop() asks it
 * to exit, waits until it has, and drops items still queued. Start and stop
 * are called only from app_custom_start() and app_custom_stop(); posting is
 * allowed only between them, from the control thread.
 */
#ifndef CYCLEIQ_HAL_SERVICE_H
#define CYCLEIQ_HAL_SERVICE_H

#include <stdbool.h>
#include <stdint.h>

#define HAL_SERVICE_SLOTS 4

typedef enum {
	HAL_SERVICE_NONE = 0, // does nothing; kinds are added by the issues that need them
} hal_service_kind_t;

typedef struct {
	uint8_t kind; // hal_service_kind_t
} hal_service_item_t;

void hal_service_start(void);
void hal_service_stop(void);
bool hal_service_post(const hal_service_item_t *item);

#endif
