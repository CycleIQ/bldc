#include "hal_service.h"

#include "ch.h"

// How long the thread waits for an item before checking for stop. Stop also
// resets the mailbox, which wakes it at once; this only bounds a race.
#define SERVICE_POLL_MS 50

static THD_FUNCTION(service_thread, arg);
static THD_WORKING_AREA(service_thread_wa, 1024);
static thread_t *service_tp;

// Slots are handed out through free_mb and queued through queued_mb, so the
// control thread and the service thread never touch the same slot at once.
static hal_service_item_t slots[HAL_SERVICE_SLOTS];
static msg_t free_buf[HAL_SERVICE_SLOTS];
static msg_t queued_buf[HAL_SERVICE_SLOTS];
static mailbox_t free_mb;
static mailbox_t queued_mb;

void hal_service_start(void) {
	chMBObjectInit(&free_mb, free_buf, HAL_SERVICE_SLOTS);
	chMBObjectInit(&queued_mb, queued_buf, HAL_SERVICE_SLOTS);
	for (int i = 0; i < HAL_SERVICE_SLOTS; i++) {
		(void)chMBPost(&free_mb, (msg_t)&slots[i], TIME_IMMEDIATE);
	}
	service_tp = chThdCreateStatic(service_thread_wa, sizeof(service_thread_wa), LOWPRIO, service_thread, NULL);
}

void hal_service_stop(void) {
	if (service_tp == NULL) {
		return;
	}
	chThdTerminate(service_tp);
	chMBReset(&queued_mb);
	(void)chThdWait(service_tp);
	service_tp = NULL;
}

bool hal_service_post(const hal_service_item_t *item) {
	msg_t slot;
	if (item == NULL || chMBFetch(&free_mb, &slot, TIME_IMMEDIATE) != MSG_OK) {
		return false;
	}
	*(hal_service_item_t *)slot = *item;
	if (chMBPost(&queued_mb, slot, TIME_IMMEDIATE) != MSG_OK) {
		(void)chMBPost(&free_mb, slot, TIME_IMMEDIATE);
		return false;
	}
	return true;
}

static void run_item(const hal_service_item_t *item) {
	switch (item->kind) {
	case HAL_SERVICE_NONE:
	default: break;
	}
}

static THD_FUNCTION(service_thread, arg) {
	(void)arg;
	chRegSetThreadName("CYCLEIQ_SVC");

	while (!chThdShouldTerminateX()) {
		msg_t slot;
		if (chMBFetch(&queued_mb, &slot, MS2ST(SERVICE_POLL_MS)) != MSG_OK) {
			continue;
		}
		hal_service_item_t item = *(const hal_service_item_t *)slot;
		(void)chMBPost(&free_mb, slot, TIME_IMMEDIATE);
		run_item(&item);
	}
}
