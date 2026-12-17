#ifndef CYCLEIQ_HAL_PINS_H
#define CYCLEIQ_HAL_PINS_H

#include "core/pin_roles.h"

// The board's pin capability table; NULL on a board without one.
const pin_board_t *hal_pins_board(void);

#endif
