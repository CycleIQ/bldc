#include "hal_sampler.h"

#include "app.h"
#include "ch.h"
#include "datatypes.h"
#include "hal.h"
#include "hw.h"
#include "isr_vector_table.h"
#include "mc_interface.h"

#include "core/input_plan.h"
#include "hal_pins.h"

#include <string.h>

// Below the FOC interrupts (DMA2 stream 4 at 5, TIM2 at 6) and above CAN (11).
// chSysLock() masks every interrupt (CORTEX_SIMPLIFIED_PRIORITY), so it keeps this one out of the hand-off.
#define SAMPLER_IRQ_PRIO 7
#define SAMPLER_HZ (1000000 / SAMPLER_TICK_US)
#define SAMPLER_ARR (STM32_TIMCLK1 / SAMPLER_HZ - 1)

_Static_assert(SAMPLER_ARR <= 0xFFFF && STM32_TIMCLK1 % SAMPLER_HZ == 0, "TIM7 can't run at the sample rate");

typedef union {
	sampler_pulse_t pulse;
	sampler_quad_t quad;
	sampler_analog_t analog;
	sampler_ntc_pulse_t ntc;
} channel_t;

typedef struct {
	stm32_gpio_t *port;
	uint16_t mask;
	uint8_t adc;
	bool restore; // start changed the mode; stop puts these fields back
	uint8_t moder;
	uint8_t pupdr;
	uint8_t otyper;
	uint8_t ospeedr;
	uint8_t afr;
} pin_io_t;

static const pin_board_t *board;
static input_ch_t plan[PIN_ROLES_MAX_PINS];
static pin_io_t io[PIN_ROLES_MAX_PINS];
static channel_t chan[PIN_ROLES_MAX_PINS];
static uint8_t pin_count;
static uint32_t role_upstream;
static pin_roles_result_t roles;
static bool running;

static uint32_t sample_tick;
static hal_sampler_stats_t stats;

static inline bool read_line(const pin_io_t *pin, const input_ch_t *c) {
	if (c->digital) {
		return (pin->port->IDR & pin->mask) != 0;
	}
	return ADC_Value[pin->adc] >= c->cfg.threshold_adc;
}

CH_IRQ_HANDLER(TIM7_IRQHandler) {
	CH_IRQ_PROLOGUE();
	uint32_t start = DWT->CYCCNT;
	TIM7->SR = ~TIM_SR_UIF;

	uint32_t tick = ++sample_tick;
	for (uint8_t i = 0; i < pin_count; i++) {
		const input_ch_t *c = &plan[i];
		const pin_io_t *pin = &io[i];
		switch (c->kind) {
		case INPUT_CH_PULSE:
			if (c->digital) {
				sampler_digital_step(&chan[i].pulse, &c->cfg, read_line(pin, c), tick);
			} else {
				sampler_analog_threshold_step(&chan[i].pulse, &c->cfg, ADC_Value[pin->adc], tick);
			}
			break;
		case INPUT_CH_LEVEL: sampler_digital_step(&chan[i].pulse, &c->cfg, read_line(pin, c), tick); break;
		case INPUT_CH_QUAD:
			sampler_quad_step(
					&chan[i].quad, &c->cfg, read_line(pin, c), read_line(&io[c->pin_b], &plan[c->pin_b]), tick);
			break;
		case INPUT_CH_ANALOG: sampler_analog_step(&chan[i].analog, ADC_Value[pin->adc]); break;
		case INPUT_CH_NTC_PULSE: sampler_ntc_pulse_step(&chan[i].ntc, &c->cfg, ADC_Value[pin->adc], tick); break;
		default: break;
		}
	}

	uint32_t cycles = DWT->CYCCNT - start;
	if (cycles > stats.max_cycles) {
		stats.max_cycles = cycles;
	}
	stats.total_cycles += cycles;
	stats.samples++;
	CH_IRQ_EPILOGUE();
}

uint32_t hal_sampler_enabled_upstream(void) {
	const app_configuration *app = app_get_configuration();
	const volatile mc_configuration *mc = mc_interface_get_configuration();
	uint32_t m = 0;

	if (app->servo_out_enable) {
		m |= PIN_UPSTREAM_SERVO_ICU;
	}
	if (app->kill_sw_mode == KILL_SW_MODE_PPM_LOW || app->kill_sw_mode == KILL_SW_MODE_PPM_HIGH) {
		m |= PIN_UPSTREAM_PPM_KILL_SW;
	}
	if (app->kill_sw_mode == KILL_SW_MODE_ADC2_LOW || app->kill_sw_mode == KILL_SW_MODE_ADC2_HIGH) {
		m |= PIN_UPSTREAM_ADC2_KILL_SW;
	}
	switch (app->imu_conf.type) {
	case IMU_TYPE_EXTERNAL_MPU9X50:
	case IMU_TYPE_EXTERNAL_ICM20948:
	case IMU_TYPE_EXTERNAL_BMI160:
	case IMU_TYPE_EXTERNAL_LSM6DS3: m |= PIN_UPSTREAM_I2C2; break;
	default: break;
	}

	// encoder_init() (encoder/encoder_cfg.c): which modes take the SPI pins
	// (sin/cos reads them as ADC), the UART (with PA5 as its DE pin) or the ICU pin.
	switch (mc->m_sensor_port_mode) {
	case SENSOR_PORT_MODE_AD2S1205:
	case SENSOR_PORT_MODE_SINCOS:
	case SENSOR_PORT_MODE_MT6816_SPI_HW:
	case SENSOR_PORT_MODE_AS5x47U_SPI:
	case SENSOR_PORT_MODE_BISSC:
	case SENSOR_PORT_MODE_TLE5012_SSC_HW:
	case SENSOR_PORT_MODE_MA782: m |= PIN_UPSTREAM_SPI; break;
	case SENSOR_PORT_MODE_TS5700N8501:
	case SENSOR_PORT_MODE_TS5700N8501_MULTITURN: m |= PIN_UPSTREAM_UART3 | PIN_UPSTREAM_SPI; break;
	case SENSOR_PORT_MODE_PWM:
	case SENSOR_PORT_MODE_PWM_ABI: m |= PIN_UPSTREAM_SERVO_ICU; break;
	default: break;
	}
	return m;
}

static void setup_io(void) {
	for (uint8_t i = 0; i < board->count; i++) {
		const pin_desc_t *d = &board->pins[i];
		pin_io_t *pin = &io[i];
		if (plan[i].kind == INPUT_CH_NONE) {
			continue;
		}
		pin->port = (stm32_gpio_t *)(GPIOA_BASE + (uint32_t)(d->port - 'A') * (GPIOB_BASE - GPIOA_BASE));
		pin->mask = (uint16_t)(1U << d->pin);
		pin->adc = (uint8_t)(d->adc_index < 0 ? 0 : d->adc_index);
		// palSetPadMode() rewrites all of these.
		pin->moder = (uint8_t)((pin->port->MODER >> (2 * d->pin)) & 3U);
		pin->pupdr = (uint8_t)((pin->port->PUPDR >> (2 * d->pin)) & 3U);
		pin->otyper = (uint8_t)((pin->port->OTYPER >> d->pin) & 1U);
		pin->ospeedr = (uint8_t)((pin->port->OSPEEDR >> (2 * d->pin)) & 3U);
		pin->afr = (uint8_t)(((d->pin < 8 ? pin->port->AFRL : pin->port->AFRH) >> (4 * (d->pin % 8))) & 0xFU);
		pin->restore = true;

		iomode_t mode = PAL_MODE_INPUT_ANALOG;
		if (plan[i].digital) {
			mode = plan[i].pull == PARAMS_PIN_PULL_UP      ? PAL_MODE_INPUT_PULLUP
					: plan[i].pull == PARAMS_PIN_PULL_DOWN ? PAL_MODE_INPUT_PULLDOWN
														   : PAL_MODE_INPUT;
		}
		palSetPadMode(pin->port, d->pin, mode);
		role_upstream |= d->upstream;
	}
}

static void set_field(volatile uint32_t *reg, unsigned shift, uint32_t mask, uint32_t value) {
	*reg = (*reg & ~(mask << shift)) | (value << shift);
}

static void restore_io(void) {
	for (uint8_t i = 0; i < PIN_ROLES_MAX_PINS; i++) {
		pin_io_t *pin = &io[i];
		if (!pin->restore) {
			continue;
		}
		unsigned n = board->pins[i].pin;
		chSysLock();
		set_field(n < 8 ? &pin->port->AFRL : &pin->port->AFRH, 4 * (n % 8), 0xFU, pin->afr);
		set_field(&pin->port->OSPEEDR, 2 * n, 3U, pin->ospeedr);
		set_field(&pin->port->OTYPER, n, 1U, pin->otyper);
		set_field(&pin->port->PUPDR, 2 * n, 3U, pin->pupdr);
		set_field(&pin->port->MODER, 2 * n, 3U, pin->moder);
		chSysUnlock();
		pin->restore = false;
	}
}

static void init_channels(void) {
	for (uint8_t i = 0; i < PIN_ROLES_MAX_PINS; i++) {
		switch (plan[i].kind) {
		case INPUT_CH_PULSE:
		case INPUT_CH_LEVEL: sampler_pulse_init(&chan[i].pulse); break;
		case INPUT_CH_QUAD: sampler_quad_init(&chan[i].quad); break;
		case INPUT_CH_ANALOG: sampler_analog_init(&chan[i].analog); break;
		case INPUT_CH_NTC_PULSE: sampler_ntc_pulse_init(&chan[i].ntc); break;
		default: memset(&chan[i], 0, sizeof(chan[i])); break;
		}
	}
}

void hal_sampler_start(const params_t *p) {
	if (running) {
		return;
	}
	board = hal_pins_board();
	pin_count = 0;
	role_upstream = 0;
	sample_tick = 0;
	memset(&stats, 0, sizeof(stats));
	memset(io, 0, sizeof(io));

	if (!input_plan_build(board, p, hal_sampler_enabled_upstream(), (float)V_REG, plan, &roles)) {
		return;
	}
	setup_io();
	init_channels();
	pin_count = board->count;

	rccEnableTIM7(FALSE);
	rccResetTIM7();
	TIM7->PSC = 0;
	TIM7->ARR = SAMPLER_ARR;
	TIM7->EGR = TIM_EGR_UG;
	TIM7->SR = 0;
	TIM7->DIER = TIM_DIER_UIE;
	nvicEnableVector(TIM7_IRQn, SAMPLER_IRQ_PRIO);
	TIM7->CR1 = TIM_CR1_CEN;
	running = true;
}

static void halt_timer(void) {
	TIM7->CR1 = 0;
	TIM7->DIER = 0;
	TIM7->SR = 0;
	NVIC_ClearPendingIRQ(TIM7_IRQn);
}

void hal_sampler_stop(void) {
	if (running) {
		halt_timer();
		nvicDisableVector(TIM7_IRQn);
		rccDisableTIM7(FALSE);
		running = false;
	}
	restore_io();
	pin_count = 0;
}

static void take_pin(uint8_t i, core_pin_input_t *dst) {
	dst->role = plan[i].role;
	switch (plan[i].kind) {
	case INPUT_CH_PULSE: sampler_pulse_take(&chan[i].pulse.out, &dst->pulse); break;
	case INPUT_CH_LEVEL: dst->level = chan[i].pulse.db.level; break;
	case INPUT_CH_QUAD: sampler_pulse_take(&chan[i].quad.out, &dst->pulse); break;
	case INPUT_CH_ANALOG: sampler_analog_take(&chan[i].analog, &dst->analog); break;
	case INPUT_CH_NTC_PULSE:
		sampler_pulse_take(&chan[i].ntc.pulse.out, &dst->pulse);
		sampler_analog_take(&chan[i].ntc.temp, &dst->analog);
		break;
	default: break;
	}
}

void hal_sampler_take(core_inputs_t *inputs) {
	uint32_t upstream = hal_sampler_enabled_upstream();
	memset(inputs->pins, 0, sizeof(inputs->pins));
	bool conflict = false;

	chSysLock();
	// imu_init(), encoder_init() and timeout_configure() run on config writes
	// without restarting the app, so an owner can appear while sampling.
	uint32_t taken = 0;
	if (pin_count > 0 && input_plan_upstream_conflict(board, plan, upstream, &roles, &taken)) {
		halt_timer();
		pin_count = 0;
		conflict = true;
	}
	inputs->sample_tick = sample_tick;
	inputs->pin_roles = roles;
	for (uint8_t i = 0; i < pin_count; i++) {
		take_pin(i, &inputs->pins[i]);
	}
	chSysUnlock();

	if (conflict) {
		for (uint8_t i = 0; i < PIN_ROLES_MAX_PINS; i++) {
			if (taken & (1UL << i)) {
				io[i].restore = false;
			}
		}
		restore_io();
	}
}

void hal_sampler_get_stats(hal_sampler_stats_t *out) {
	chSysLock();
	*out = stats;
	chSysUnlock();
}
