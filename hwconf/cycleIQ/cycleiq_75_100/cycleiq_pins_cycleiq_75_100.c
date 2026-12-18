// The pins the cycleIQ app can give a role, from hw_cycleiq_75_100_core.h. Their order
// is the order of params_t.pin_role and pin_pull.

#include "cycleiq_pins_cycleiq_75_100.h"

static const pin_desc_t pins[] = {
	// HW_ADC_EXT_GPIO/PIN, ADC_IND_EXT; HW_SPI_PIN_SCK
	{ "PA5", 'A', 5, 6, PIN_CAP_ANALOG | PIN_CAP_DIGITAL | PIN_CAP_PULSE_DIGITAL | PIN_CAP_PULSE_ANALOG,
			PIN_UPSTREAM_SPI, false },
	// HW_ADC_EXT2_GPIO/PIN, ADC_IND_EXT2; HW_SPI_PIN_MISO; the ADC2 kill switch modes read it
	{ "PA6", 'A', 6, 7, PIN_CAP_ANALOG | PIN_CAP_DIGITAL | PIN_CAP_PULSE_DIGITAL | PIN_CAP_PULSE_ANALOG,
			PIN_UPSTREAM_SPI | PIN_UPSTREAM_ADC2_KILL_SW, false },
	// HW_ICU_GPIO/PIN (servo input, servo output when servo_out_enable is set, PPM kill switch, PWM encoder)
	{ "PB6", 'B', 6, -1, PIN_CAP_DIGITAL | PIN_CAP_PULSE_DIGITAL, PIN_UPSTREAM_SERVO_ICU | PIN_UPSTREAM_PPM_KILL_SW,
			false },
	// HW_UART_TX_PORT/PIN, HW_I2C_SCL_PORT/PIN
	{ "PB10", 'B', 10, -1, PIN_CAP_DIGITAL | PIN_CAP_PULSE_DIGITAL, PIN_UPSTREAM_UART3 | PIN_UPSTREAM_I2C2, false },
	// HW_UART_RX_PORT/PIN, HW_I2C_SDA_PORT/PIN
	{ "PB11", 'B', 11, -1, PIN_CAP_DIGITAL | PIN_CAP_PULSE_DIGITAL, PIN_UPSTREAM_UART3 | PIN_UPSTREAM_I2C2, false },
	// ADC_IND_TEMP_MOTOR (IN14). It carries the motor NTC's pull-up (NTC_RES_MOTOR), so it is read through the ADC.
	{ "PC4", 'C', 4, 9, PIN_CAP_ANALOG | PIN_CAP_PULSE_ANALOG, 0, true },
};

const pin_board_t cycleiq_pins_cycleiq_75_100 = {
	.name = "cycleiq_75_100",
	.pins = pins,
	.count = sizeof(pins) / sizeof(pins[0]),
};
