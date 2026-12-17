/*
 * hal_service: a low-priority thread for blocking work (EEPROM, fault log),
 * so the control thread never blocks. hal_service_post() copies the item and
 * never waits; it returns false when all slots are in use.
 */
#ifndef CYCLEIQ_HAL_SERVICE_H
#define CYCLEIQ_HAL_SERVICE_H

#include <stdbool.h>
#include <stdint.h>

#define HAL_SERVICE_SLOTS 4

typedef enum {
	HAL_SERVICE_NONE = 0,
} hal_service_kind_t;

typedef struct {
	uint8_t kind; // hal_service_kind_t
} hal_service_item_t;

void hal_service_start(void);
void hal_service_stop(void);
bool hal_service_post(const hal_service_item_t *item);

#endif
