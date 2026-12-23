    /*
    Copyright 2018 Benjamin Vedder	benjamin@vedder.se

    This file is part of the VESC firmware.

    The VESC firmware is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    The VESC firmware is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <http://www.gnu.org/licenses/>.
*/

#ifndef HW_CYCLEIQ_75_100_H_
#define HW_CYCLEIQ_75_100_H_

#include "hw_cycleiq_75_100_core.h"

// The custom application (applications/app_custom.c includes it). Set here, not
// in conf_general.h, so the fork edits no upstream file.
#define APP_CUSTOM_TO_USE "app_cycleiq.c"

// Drop the Black Magic SWD programmer to leave room in flash (conf_general.h
// defaults it to 1 only if the board header didn't define it).
#define HAS_BLACKMAGIC 0

// Board wiring for the cycleIQ app: a 2-wire (quadrature) PAS sensor on PB11
// and PB10, and the torque sensor on the ADC_IND_EXT2 input.
#define CYCLEIQ_HAS_2_WIRE_PAS

#define PAS_WIRE_A_BANK GPIOB
#define PAS_WIRE_A_PIN 11
#define PAS_WIRE_B_BANK GPIOB
#define PAS_WIRE_B_PIN 10

#define TS_INDEX ADC_IND_EXT2

// The pin capability table (hal/hal_pins.c).
#define CYCLEIQ_PINS_HEADER "cycleiq_pins_cycleiq_75_100.h"
#define CYCLEIQ_PINS cycleiq_pins_cycleiq_75_100

// Board defaults exported from VESC Tool. Included last, so the hw defines
// above win; mcconf_default.h and appconf_default.h then fill in any field
// these exports predate.
#include "mcconf_cycleiq_75_100.h"
#include "appconf_cycleiq_75_100.h"

#endif /* HW_CYCLEIQ_75_100_H_ */
