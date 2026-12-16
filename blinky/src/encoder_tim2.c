/*
 * TIM2 encoder interface, written with STM32 LL.
 *
 * Same settings as MotorCode_rev8 MX_TIM2_Init():
 *   encoder mode TI12 (x4: counts every edge of A and B)
 *   prescaler 0, auto-reload 2048, no input filter, rising polarity
 *   pins PA0 = TIM2_CH1 (A), PA1 = TIM2_CH2 (B), both AF1, no pull
 *
 * Index (PA2, AS5047D "I"): rising edge -> counter = 0, as rev8's
 * EXTI2_IRQHandler does. Here it goes through Zephyr's GPIO driver
 * (gpio_pin_interrupt_configure_dt + a callback) instead of a CubeMX
 * IRQ handler.
 *
 * Note on ARR = 2048: the AS5047D gives 2048 counts per turn, so a full
 * turn without an index would be counted 0..2047 with ARR = 2047. rev8
 * uses 2048 (one extra state); the index pulse resets the count every
 * turn, so it has no visible effect. Kept as in rev8.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>

#include <stm32_ll_bus.h>
#include <stm32_ll_gpio.h>
#include <stm32_ll_tim.h>

#include "encoder_tim2.h"

#define ENC_ARR 2048U   /* rev8 htim2.Init.Period */

/* Index pin from the devicetree: zephyr,user { enc-index-gpios = ...; }
 * (blinky/boards/gen4_inverter_rev3.overlay) */
static const struct gpio_dt_spec enc_index =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), enc_index_gpios);

static struct gpio_callback index_cb;
static volatile uint32_t index_count;

/* Runs in interrupt context on every rising edge of the index pin */
static void index_isr(const struct device *port, struct gpio_callback *cb,
		      uint32_t pins)
{
	ARG_UNUSED(port);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);

	LL_TIM_SetCounter(TIM2, 0);   /* rev8: __HAL_TIM_SET_COUNTER(&htim2, 0) */
	index_count++;
}

/* PA0/PA1 to TIM2: AF1, from stm32g431c(6-8-b)tx-pinctrl.dtsi
 * (tim2_ch1_pa0 = AF1, tim2_ch2_pa1 = AF1) and rev8 GPIO_AF1_TIM2 */
static void pin_to_tim2(uint32_t pin)
{
	LL_GPIO_SetAFPin_0_7(GPIOA, pin, LL_GPIO_AF_1);
	LL_GPIO_SetPinPull(GPIOA, pin, LL_GPIO_PULL_NO);
	LL_GPIO_SetPinMode(GPIOA, pin, LL_GPIO_MODE_ALTERNATE);
}

int enc_tim2_init(uint32_t start_count)
{
	/* 1. Clock on, TIM2 to its reset state */
	LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM2);
	LL_APB1_GRP1_ForceReset(LL_APB1_GRP1_PERIPH_TIM2);
	LL_APB1_GRP1_ReleaseReset(LL_APB1_GRP1_PERIPH_TIM2);
	LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA);

	/* 2. Time base */
	LL_TIM_SetPrescaler(TIM2, 0);
	LL_TIM_SetAutoReload(TIM2, ENC_ARR);
	LL_TIM_DisableARRPreload(TIM2);     /* rev8: AutoReloadPreload disabled */

	/* 3. Both channels: direct input, rising, no prescaler, no filter */
	static const uint32_t ch[2] = { LL_TIM_CHANNEL_CH1, LL_TIM_CHANNEL_CH2 };

	for (int i = 0; i < 2; i++) {
		LL_TIM_IC_SetActiveInput(TIM2, ch[i], LL_TIM_ACTIVEINPUT_DIRECTTI);
		LL_TIM_IC_SetPolarity(TIM2, ch[i], LL_TIM_IC_POLARITY_RISING);
		LL_TIM_IC_SetPrescaler(TIM2, ch[i], LL_TIM_ICPSC_DIV1);
		LL_TIM_IC_SetFilter(TIM2, ch[i], LL_TIM_IC_FILTER_FDIV1);
	}

	/* 4. Encoder mode: count on both edges of both inputs (x4) */
	LL_TIM_SetEncoderMode(TIM2, LL_TIM_ENCODERMODE_X4_TI12);
	LL_TIM_CC_EnableChannel(TIM2, LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH2);

	/* 5. Start position, then start counting */
	LL_TIM_SetCounter(TIM2, start_count);
	LL_TIM_EnableCounter(TIM2);

	/* 6. Pins (inputs, so the order is not critical here) */
	pin_to_tim2(LL_GPIO_PIN_0);
	pin_to_tim2(LL_GPIO_PIN_1);

	/* 7. Index pin PA2: input, interrupt on the rising edge */
	if (!gpio_is_ready_dt(&enc_index)) {
		return -ENODEV;
	}
	int ret = gpio_pin_configure_dt(&enc_index, GPIO_INPUT);

	if (ret == 0) {
		ret = gpio_pin_interrupt_configure_dt(&enc_index, GPIO_INT_EDGE_RISING);
	}
	if (ret == 0) {
		gpio_init_callback(&index_cb, index_isr, BIT(enc_index.pin));
		ret = gpio_add_callback_dt(&enc_index, &index_cb);
	}
	return ret;
}

uint32_t enc_tim2_count(void)
{
	return LL_TIM_GetCounter(TIM2);
}

void enc_tim2_set(uint32_t count)
{
	LL_TIM_SetCounter(TIM2, count);
}

int enc_tim2_dir_down(void)
{
	return LL_TIM_GetDirection(TIM2) == LL_TIM_COUNTERDIRECTION_DOWN;
}

uint32_t enc_tim2_index_count(void)
{
	return index_count;
}
