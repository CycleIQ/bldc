#include "hal_pins.h"

#include "hw.h"

#include <stddef.h>

#ifdef CYCLEIQ_PINS_HEADER
#include CYCLEIQ_PINS_HEADER
#endif

const pin_board_t *hal_pins_board(void) {
#ifdef CYCLEIQ_PINS
	return &CYCLEIQ_PINS;
#else
	return NULL;
#endif
}
