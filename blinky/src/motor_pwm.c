/*
 * TIM1 3-phase PWM for the IRS2003 gate drivers, written with STM32 LL.
 *
 * Settings match MotorCode_rev8 (SYSCLK 150 MHz):
 *   prescaler 4  -> 150 MHz / 5 = 30 MHz counter clock
 *   period 1499  -> 30 MHz / 1500 = 20 kHz, edge-aligned (count up)
 *   dead time 90 -> 90 / 150 MHz = 600 ns
 *
 * How the two pins of one phase behave (CHx polarity high, CHxN polarity
 * low, OSSR = OSSI = 1):
 *
 *   state      CCxE CCxNE  OC mode          HIN      LIN-bar   MOSFETs
 *   PHASE_OFF   0    1     forced inactive  low      high      both off
 *   PHASE_LOW   0    1     forced active    low      low       low on
 *   PHASE_PWM   1    1     PWM mode 1       PWM      PWM       complementary
 *   MOE = 0     -    1     -                low      high      both off (idle)
 *
 * HIN is active high, LIN-bar is active low (IRS2003). A phase shoots
 * through if HIN is high while LIN-bar is low.
 *
 * Zephyr does not use TIM1: the &timers1 node stays disabled in the
 * devicetree, so this file owns the timer completely.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/irq.h>
#include <zephyr/sys/printk.h>
#include <zephyr/devicetree.h>

/* STM32 LL headers, provided by the hal_stm32 module */
#include <stm32_ll_bus.h>
#include <stm32_ll_gpio.h>
#include <stm32_ll_tim.h>

#include "motor_pwm.h"
#include "sixstep.h"

/* ---- Timing (all in timer counts) ---- */
#define PWM_PSC_FAST   4U       /* 20 kHz: 150 MHz / (4+1) / (1499+1)      */
#define PWM_ARR_FAST   1499U
#define PWM_PSC_SLOW   14999U   /* 1 Hz:  150 MHz / 15000 / 10000          */
#define PWM_ARR_SLOW   9999U
#define PWM_DEAD_TIME  90U      /* DTG value: 90 / 150 MHz = 600 ns        */

/* Highest duty allowed. Below 100 % the low MOSFET turns on every period,
 * which recharges the IRS2003 bootstrap capacitor for the high side. */
#define PWM_DUTY_MAX   95U

/* TIM1 update interrupt number, taken from the devicetree ("up" of timers1) */
#define TIM1_UP_IRQ    DT_IRQ_BY_NAME(DT_NODELABEL(timers1), up, irq)
BUILD_ASSERT(TIM1_UP_IRQ == TIM1_UP_TIM16_IRQn, "TIM1 update IRQ mismatch");

/* Channel numbers in LL terms, indexed by phase 0..2 */
static const uint32_t ch_high[MOTOR_PHASES] = {
	LL_TIM_CHANNEL_CH1, LL_TIM_CHANNEL_CH2, LL_TIM_CHANNEL_CH3,
};
static const uint32_t ch_low[MOTOR_PHASES] = {
	LL_TIM_CHANNEL_CH1N, LL_TIM_CHANNEL_CH2N, LL_TIM_CHANNEL_CH3N,
};

/* Pins: HIN on PA8..PA10, LIN-bar on PB13..PB15 */
static const uint32_t pin_high[MOTOR_PHASES] = {
	LL_GPIO_PIN_8, LL_GPIO_PIN_9, LL_GPIO_PIN_10,
};
static const uint32_t pin_low[MOTOR_PHASES] = {
	LL_GPIO_PIN_13, LL_GPIO_PIN_14, LL_GPIO_PIN_15,
};

/* Alternate function of each pin, from stm32g431c(6-8-b)tx-pinctrl.dtsi:
 *   tim1_ch1_pa8, tim1_ch2_pa9, tim1_ch3_pa10      = AF6
 *   tim1_ch1n_pb13, tim1_ch2n_pb14                 = AF6
 *   tim1_ch3n_pb15                                 = AF4  (not AF6!)
 * With AF6, PB15 belongs to another peripheral and is held low. */
static const uint32_t af_high[MOTOR_PHASES] = {
	LL_GPIO_AF_6, LL_GPIO_AF_6, LL_GPIO_AF_6,
};
static const uint32_t af_low[MOTOR_PHASES] = {
	LL_GPIO_AF_6, LL_GPIO_AF_6, LL_GPIO_AF_4,
};

static enum phase_state phase_state[MOTOR_PHASES];
static uint32_t duty_percent;
/* compare value used for every PWM phase (CCR1..3) */
static uint32_t compare_value;
static bool slow_mode;

/* volatile: changed in the interrupt, read by threads */
static volatile uint32_t isr_count;

/* ---------------------------------------------------------------
 * TIM1 update interrupt: runs at the PWM frequency (20 kHz).
 * Later the six-step commutation goes here. Rules: short, no printk,
 * no sleeping, no mutexes.
 * --------------------------------------------------------------- */
static void tim1_up_isr(const void *arg)
{
	ARG_UNUSED(arg);

	if (LL_TIM_IsActiveFlag_UPDATE(TIM1)) {
		LL_TIM_ClearFlag_UPDATE(TIM1);   /* clear first, or it fires again */
		isr_count++;
		sixstep_on_pwm_update();   /* six-step commutation (sixstep.c) */
	}
}

/* Write the compare value of one phase */
static void set_compare(int phase, uint32_t value)
{
	switch (phase) {
	case 0: LL_TIM_OC_SetCompareCH1(TIM1, value); break;
	case 1: LL_TIM_OC_SetCompareCH2(TIM1, value); break;
	default: LL_TIM_OC_SetCompareCH3(TIM1, value); break;
	}
}

/* duty % -> compare value for the current period */
static uint32_t duty_to_compare(uint32_t percent)
{
	uint32_t period = LL_TIM_GetAutoReload(TIM1) + 1U;

	return (percent * period) / 100U;
}

/* ---------------------------------------------------------------
 * Change the state of one phase.
 * Order matters: HIN (CCxE) is switched off FIRST and switched on LAST,
 * so the high side is never enabled while the mode is being changed.
 * --------------------------------------------------------------- */
void motor_pwm_set_phase(int phase, enum phase_state state)
{
	if (phase < 0 || phase >= MOTOR_PHASES) {
		return;
	}

	unsigned int key = irq_lock();   /* no interrupt between these writes */

	LL_TIM_CC_DisableChannel(TIM1, ch_high[phase]);   /* HIN -> low */

	switch (state) {
	case PHASE_LOW:
		LL_TIM_OC_SetMode(TIM1, ch_high[phase], LL_TIM_OCMODE_FORCED_ACTIVE);
		LL_TIM_CC_EnableChannel(TIM1, ch_low[phase]);
		break;
	case PHASE_PWM:
		set_compare(phase, compare_value);
		LL_TIM_OC_SetMode(TIM1, ch_high[phase], LL_TIM_OCMODE_PWM1);
		LL_TIM_CC_EnableChannel(TIM1, ch_low[phase]);
		LL_TIM_CC_EnableChannel(TIM1, ch_high[phase]);   /* HIN last */
		break;
	case PHASE_OFF:
	default:
		LL_TIM_OC_SetMode(TIM1, ch_high[phase], LL_TIM_OCMODE_FORCED_INACTIVE);
		LL_TIM_CC_EnableChannel(TIM1, ch_low[phase]);    /* keeps LIN-bar driven high */
		state = PHASE_OFF;
		break;
	}

	phase_state[phase] = state;
	irq_unlock(key);
}

enum phase_state motor_pwm_get_phase(int phase)
{
	return phase_state[phase];
}

void motor_pwm_set_duty(uint32_t percent)
{
	if (percent > PWM_DUTY_MAX) {
		percent = PWM_DUTY_MAX;
	}
	duty_percent = percent;
	compare_value = duty_to_compare(percent);

	/* Compare registers are preloaded: the new value starts at the next
	 * period, so a period is never cut short. */
	for (int p = 0; p < MOTOR_PHASES; p++) {
		set_compare(p, compare_value);
	}
}

/* Duty in timer counts (0..ARR), as rev8 sixSectorSetDuty() uses.
 * Capped at PWM_DUTY_MAX percent of the period. Safe in interrupts. */
void motor_pwm_set_duty_counts(uint32_t counts)
{
	uint32_t period = LL_TIM_GetAutoReload(TIM1) + 1U;
	uint32_t max = period * PWM_DUTY_MAX / 100U;

	if (counts > max) {
		counts = max;
	}
	compare_value = counts;
	duty_percent = counts * 100U / period;
	for (int p = 0; p < MOTOR_PHASES; p++) {
		set_compare(p, counts);
	}
}

uint32_t motor_pwm_get_duty(void)
{
	return duty_percent;
}

void motor_pwm_set_slow(bool slow)
{
	slow_mode = slow;
	LL_TIM_SetPrescaler(TIM1, slow ? PWM_PSC_SLOW : PWM_PSC_FAST);
	LL_TIM_SetAutoReload(TIM1, slow ? PWM_ARR_SLOW : PWM_ARR_FAST);
	motor_pwm_set_duty(duty_percent);    /* rescale compare values */
	LL_TIM_GenerateEvent_UPDATE(TIM1);   /* load the new values now */
}

bool motor_pwm_is_slow(void)
{
	return slow_mode;
}

void motor_pwm_outputs(bool enable)
{
	if (enable) {
		LL_TIM_EnableAllOutputs(TIM1);    /* MOE = 1 */
	} else {
		LL_TIM_DisableAllOutputs(TIM1);   /* MOE = 0: pins to idle levels */
	}
}

bool motor_pwm_outputs_enabled(void)
{
	return LL_TIM_IsEnabledAllOutputs(TIM1) != 0U;
}

void motor_pwm_stop(void)
{
	motor_pwm_outputs(false);
	for (int p = 0; p < MOTOR_PHASES; p++) {
		motor_pwm_set_phase(p, PHASE_OFF);
	}
}

uint32_t motor_pwm_isr_count(void)
{
	return isr_count;
}

uint32_t motor_pwm_read_pins(void)
{
	/* Read both ports back to back with interrupts blocked: an interrupt
	 * between the two reads would make them microseconds apart (longer
	 * than the 600 ns dead time) and show an overlap that never happened. */
	unsigned int key = irq_lock();
	uint32_t a = LL_GPIO_ReadInputPort(GPIOA);
	uint32_t b = LL_GPIO_ReadInputPort(GPIOB);

	irq_unlock(key);
	uint32_t bits = 0U;

	for (int p = 0; p < MOTOR_PHASES; p++) {
		if (a & pin_high[p]) {
			bits |= BIT(p);
		}
		if (b & pin_low[p]) {
			bits |= BIT(3 + p);
		}
	}
	return bits;
}

void motor_pwm_print_regs(void)
{
	printk("TIM1 CR1   0x%08x  CR2  0x%08x\n", TIM1->CR1, TIM1->CR2);
	printk("TIM1 CCMR1 0x%08x  CCMR2 0x%08x\n", TIM1->CCMR1, TIM1->CCMR2);
	printk("TIM1 CCER  0x%08x  BDTR 0x%08x\n", TIM1->CCER, TIM1->BDTR);
	printk("TIM1 PSC %u  ARR %u  CNT %u\n", TIM1->PSC, TIM1->ARR, TIM1->CNT);
	printk("TIM1 CCR1 %u  CCR2 %u  CCR3 %u\n", TIM1->CCR1, TIM1->CCR2, TIM1->CCR3);
	printk("GPIOA MODER 0x%08x  AFRH 0x%08x\n", GPIOA->MODER, GPIOA->AFR[1]);
	printk("GPIOB MODER 0x%08x  AFRH 0x%08x\n", GPIOB->MODER, GPIOB->AFR[1]);
}

/* Hand one pin to TIM1 using its alternate function (see af_high/af_low) */
static void pin_to_tim1(GPIO_TypeDef *port, uint32_t pin, uint32_t af)
{
	LL_GPIO_SetAFPin_8_15(port, pin, af);             /* AF first ...      */
	LL_GPIO_SetPinOutputType(port, pin, LL_GPIO_OUTPUT_PUSHPULL);
	LL_GPIO_SetPinSpeed(port, pin, LL_GPIO_SPEED_FREQ_MEDIUM);
	LL_GPIO_SetPinPull(port, pin, LL_GPIO_PULL_NO);
	LL_GPIO_SetPinMode(port, pin, LL_GPIO_MODE_ALTERNATE);   /* ... mode last */
}

/* ---------------------------------------------------------------
 * Diagnostic: what is connected to each LIN-bar pin (PB13..PB15)?
 * Each pin is briefly taken away from TIM1 and read three ways:
 *   bit 0: input, no pull      -> level set by the board alone
 *   bit 1: input, pull-up      -> 0 means something pulls down harder
 *                                 than the ~40 kOhm internal pull-up
 *   bit 2: output, driven high -> 0 means a very strong load / short
 * LIN-bar high = low MOSFET off, so none of these can turn a MOSFET on.
 * HIN pins are never touched. Refused while outputs are enabled.
 * --------------------------------------------------------------- */
int motor_pwm_lin_pintest(uint8_t result[MOTOR_PHASES])
{
	if (motor_pwm_outputs_enabled()) {
		return -EBUSY;
	}

	for (int p = 0; p < MOTOR_PHASES; p++) {
		uint32_t pin = pin_low[p];
		uint8_t r = 0U;

		LL_GPIO_SetPinPull(GPIOB, pin, LL_GPIO_PULL_NO);
		LL_GPIO_SetPinMode(GPIOB, pin, LL_GPIO_MODE_INPUT);
		k_busy_wait(200);
		if (LL_GPIO_IsInputPinSet(GPIOB, pin)) {
			r |= BIT(0);
		}

		LL_GPIO_SetPinPull(GPIOB, pin, LL_GPIO_PULL_UP);
		k_busy_wait(200);
		if (LL_GPIO_IsInputPinSet(GPIOB, pin)) {
			r |= BIT(1);
		}

		LL_GPIO_SetPinPull(GPIOB, pin, LL_GPIO_PULL_NO);
		LL_GPIO_SetOutputPin(GPIOB, pin);                  /* ODR = 1 first */
		LL_GPIO_SetPinMode(GPIOB, pin, LL_GPIO_MODE_OUTPUT);
		k_busy_wait(200);
		if (LL_GPIO_IsInputPinSet(GPIOB, pin)) {
			r |= BIT(2);
		}

		pin_to_tim1(GPIOB, pin, af_low[p]);   /* back to TIM1 (idle: driven high) */
		result[p] = r;
	}
	return 0;
}

int motor_pwm_init(void)
{
	/* 1. Clocks on, and TIM1 back to its reset state */
	LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_TIM1);
	LL_APB2_GRP1_ForceReset(LL_APB2_GRP1_PERIPH_TIM1);
	LL_APB2_GRP1_ReleaseReset(LL_APB2_GRP1_PERIPH_TIM1);
	LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA | LL_AHB2_GRP1_PERIPH_GPIOB);

	/* 2. Time base: 20 kHz */
	LL_TIM_SetPrescaler(TIM1, PWM_PSC_FAST);
	LL_TIM_SetAutoReload(TIM1, PWM_ARR_FAST);
	LL_TIM_SetCounterMode(TIM1, LL_TIM_COUNTERMODE_UP);
	LL_TIM_SetClockDivision(TIM1, LL_TIM_CLOCKDIVISION_DIV1);
	LL_TIM_EnableARRPreload(TIM1);

	/* 3. Output polarity and idle level of each pin */
	for (int p = 0; p < MOTOR_PHASES; p++) {
		/* HIN: active high, idle low */
		LL_TIM_OC_ConfigOutput(TIM1, ch_high[p],
				       LL_TIM_OCPOLARITY_HIGH | LL_TIM_OCIDLESTATE_LOW);
		/* LIN-bar: active low, idle high (= low MOSFET off) */
		LL_TIM_OC_ConfigOutput(TIM1, ch_low[p],
				       LL_TIM_OCPOLARITY_LOW | LL_TIM_OCIDLESTATE_HIGH);
		LL_TIM_OC_EnablePreload(TIM1, ch_high[p]);   /* CCR takes effect next period */
	}

	/* 4. Dead time, safe off-states, no break input (not wired yet) */
	LL_TIM_OC_SetDeadTime(TIM1, PWM_DEAD_TIME);
	LL_TIM_SetOffStates(TIM1, LL_TIM_OSSI_ENABLE, LL_TIM_OSSR_ENABLE);
	LL_TIM_DisableBRK(TIM1);
	LL_TIM_DisableBRK2(TIM1);
	LL_TIM_DisableAutomaticOutput(TIM1);   /* MOE only set by software */

	/* 5. Every phase OFF, duty 0 */
	duty_percent = 0U;
	for (int p = 0; p < MOTOR_PHASES; p++) {
		motor_pwm_set_phase(p, PHASE_OFF);
	}

	/* 6. Load the preloaded registers, then start counting */
	LL_TIM_GenerateEvent_UPDATE(TIM1);
	LL_TIM_ClearFlag_UPDATE(TIM1);
	LL_TIM_EnableCounter(TIM1);

	/* 7. Pins: only now (timer already in its safe state) hand them to TIM1.
	 * With MOE = 0 and OSSI = 1 they are driven to the idle levels:
	 * HIN low, LIN-bar high. Before this line they were analog (floating). */
	for (int p = 0; p < MOTOR_PHASES; p++) {
		pin_to_tim1(GPIOA, pin_high[p], af_high[p]);
		pin_to_tim1(GPIOB, pin_low[p], af_low[p]);
	}

	/* 8. Update interrupt. IRQ_CONNECT registers the handler at build time;
	 * priority 0 = the highest Zephyr priority. */
	IRQ_CONNECT(TIM1_UP_IRQ, 0, tim1_up_isr, NULL, 0);
	LL_TIM_EnableIT_UPDATE(TIM1);
	irq_enable(TIM1_UP_IRQ);

	/* MOE stays 0: outputs are enabled only by the "pwm on" command */
	return 0;
}
