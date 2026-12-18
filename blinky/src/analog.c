/*
 * Analog inputs and protection, written with STM32 LL (like the TIM1 code).
 *
 * Why LL and not Zephyr's ADC driver: Zephyr's driver converts only when
 * the app asks (adc_read), so nothing would watch the bus between two
 * reads. Here both ADCs convert all the time and their hardware "analog
 * watchdogs" compare every bus voltage / current sample with the limits.
 * Out of limits -> interrupt -> TIM1 outputs off, within microseconds,
 * like MotorCode_rev8's HAL_ADC_LevelOutOfWindowCallback().
 *
 * Channels (same pins as rev8):
 *   ADC1  regular  : IN11  PB12  bus voltage   <- watchdog 1 (window UV..OV)
 *         injected : IN15  PB0   motor thermistor
 *                    IN16        MCU temperature sensor (internal)
 *                    IN18        VREFINT (internal, gives the real VDDA)
 *   ADC2  regular  : IN4   PA7   bus current   <- watchdog 1 (above OC)
 *         injected : IN12  PB2   MOSFET thermistor
 *
 * How the conversions run without DMA or interrupts:
 *   - a timer starts each conversion, like rev8 (TIM4 -> ADC1, TIM15 -> ADC2);
 *   - regular group: one channel, "overwrite" on overrun, so the data
 *     register DR always holds the newest sample;
 *   - injected group: JAUTO = converted automatically after every regular
 *     conversion; each injected channel has its own register JDR1..JDR3.
 *   So any value can be read at any time just by reading a register.
 *
 * Rates: ADC2 (bus current) 1 kHz, as rev8 TIM15. Converting much faster
 * is wrong here: every conversion takes a little charge from the input,
 * and the current-sense input sits behind a 100 kOhm filter resistor, so
 * at ~1 MHz (first try, continuous mode) it read 0.49 A with no current.
 * ADC1 (bus voltage, low-impedance divider) runs at 10 kHz instead of
 * rev8's 500 Hz so the voltage limits react within 0.4 ms.
 *
 * Watchdog thresholds can only be written while the ADC is stopped
 * (ADSTART = 0), so set_thresholds() stops, writes and restarts.
 *
 * Differences from rev8 (on purpose):
 *   - (none for noise: like rev8, each trigger averages 4 samples of the
 *     regular channel before the watchdog compares them)
 *     Same noise immunity, and the threshold is then a plain 12-bit value.
 *   - rev8 flags a thermistor fault above raw 2300. With the 10k pull-up
 *     and 10k NTC on this board, 2300 is reached at about 20 C, so rev8
 *     would report a broken sensor in a cold room. Here "open" is above
 *     raw 4000 (sensor disconnected) and "short" below raw 50 (as rev8).
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <math.h>
#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/irq.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/atomic.h>

#include <stm32_ll_bus.h>
#include <stm32_ll_gpio.h>
#include <stm32_ll_adc.h>
#include <stm32_ll_tim.h>

#include "analog.h"

/* ---- board scaling (schematic + BOM, see README) ---- */
#define VBUS_DIVIDER     21      /* 100k / 5k divider                       */
#define IBUS_MV_PER_A    120     /* 6 mOhm shunt x INA180A1 gain 20         */
#define NTC_PULLUP_OHMS  10000U  /* R32 (MOSFET), R69 (motor)               */
#define NTC_R25          10000.0f
#define NTC_BETA         3434.0f /* NCP18XH103F03RB B25/85                  */
#define FULL_SCALE       4095U

/* ---- thermistor fault detection ---- */
#define NTC_RAW_SHORT    50U     /* rev8: below 50 = fault                  */
#define NTC_RAW_OPEN     4000U   /* see the note above                      */
#define NTC_FILTER       10      /* rev8: 10 consecutive checks             */
#define OT_FILTER        3       /* over-temperature: 3 consecutive checks  */
#define CHECK_PERIOD_MS  10      /* software checks every 10 ms             */

#define ADC_IRQ          ADC1_2_IRQn   /* ADC1 and ADC2 share one interrupt */

/* Trigger timers: 150 MHz / (PSC+1) / (ARR+1) */
#define TIM4_PSC  1499U   /* ADC1: 150 MHz / 1500 / 10  = 10 kHz */
#define TIM4_ARR  9U
#define TIM15_PSC 1499U   /* ADC2: 150 MHz / 1500 / 100 = 1 kHz (rev8) */
#define TIM15_ARR 99U

static struct prot_limits limits = {
	.uv_mv = 40000, .ov_mv = 50000, .oc_ma = 12000,    /* rev8 Constants.h */
	.fet_ot_c = 110, .mot_ot_c = 125,                  /* rev8 main.c     */
};

static atomic_t faults;
static atomic_t trips;
static volatile uint32_t vdda_mv = 3300U;
/* raw thresholds for the software temperature checks (computed in a thread) */
static volatile uint16_t raw_fet_ot, raw_mot_ot;

/* ---------------------------------------------------------------
 * Conversions
 * --------------------------------------------------------------- */
static uint32_t mv_to_raw(uint32_t mv)
{
	uint32_t raw = (mv * FULL_SCALE + vdda_mv / 2U) / vdda_mv;

	return raw > FULL_SCALE ? FULL_SCALE : raw;
}

static int32_t raw_to_mv(uint32_t raw)
{
	return (int32_t)((raw * vdda_mv + FULL_SCALE / 2U) / FULL_SCALE);
}

uint32_t analog_ntc_ohms(uint16_t raw)
{
	if (raw >= FULL_SCALE) {
		return UINT32_MAX;
	}
	return (NTC_PULLUP_OHMS * (uint32_t)raw) / (FULL_SCALE - (uint32_t)raw);
}

int32_t analog_ntc_milli_c(uint32_t ohms)
{
	if (ohms == 0U) {
		ohms = 1U;
	}
	float inv_t = (1.0f / 298.15f) + logf((float)ohms / NTC_R25) / NTC_BETA;

	return (int32_t)(((1.0f / inv_t) - 273.15f) * 1000.0f);
}

/* Inverse: temperature (C) -> raw ADC value of the NTC divider */
static uint16_t ntc_raw_at(int32_t c)
{
	float ohms = NTC_R25 * expf(NTC_BETA * (1.0f / ((float)c + 273.15f) -
						 1.0f / 298.15f));

	return (uint16_t)((float)FULL_SCALE * ohms / (ohms + (float)NTC_PULLUP_OHMS));
}

/* ---------------------------------------------------------------
 * Fault action: same as rev8 TurnOffAllChannels() + errorFlag = 1,
 * but with MOE = 0 so the pins are DRIVEN to "both MOSFETs off"
 * (TIM1 idle levels) instead of floating.
 * Safe to call from any context: one register write.
 * --------------------------------------------------------------- */
static void trip(uint32_t bits)
{
	LL_TIM_DisableAllOutputs(TIM1);
	atomic_or(&faults, (atomic_val_t)bits);
}

/* ---------------------------------------------------------------
 * Watchdog interrupt (ADC1 and ADC2 share it)
 * --------------------------------------------------------------- */
static void adc_isr(const void *arg)
{
	ARG_UNUSED(arg);

	if (LL_ADC_IsEnabledIT_AWD1(ADC1) && LL_ADC_IsActiveFlag_AWD1(ADC1)) {
		/* which side? rev8 compares with the middle (raw 2940); here the
		 * sample is compared with the middle of the window */
		uint32_t raw = LL_ADC_REG_ReadConversionData12(ADC1);
		uint32_t mid = (mv_to_raw(limits.uv_mv / VBUS_DIVIDER) +
				mv_to_raw(limits.ov_mv / VBUS_DIVIDER)) / 2U;

		trip(raw > mid ? FAULT_OV : FAULT_UV);
		LL_ADC_DisableIT_AWD1(ADC1);   /* or it fires on every sample */
		LL_ADC_ClearFlag_AWD1(ADC1);
		atomic_inc(&trips);
	}
	if (LL_ADC_IsEnabledIT_AWD1(ADC2) && LL_ADC_IsActiveFlag_AWD1(ADC2)) {
		trip(FAULT_OC);
		LL_ADC_DisableIT_AWD1(ADC2);
		LL_ADC_ClearFlag_AWD1(ADC2);
		atomic_inc(&trips);
	}
}

/* Stop / restart conversions (needed to change the thresholds) */
static void adc_stop(ADC_TypeDef *adc)
{
	if (LL_ADC_REG_IsConversionOngoing(adc)) {
		LL_ADC_REG_StopConversion(adc);
	}
	if (LL_ADC_INJ_IsConversionOngoing(adc)) {
		LL_ADC_INJ_StopConversion(adc);
	}
	while (LL_ADC_REG_IsConversionOngoing(adc) || LL_ADC_INJ_IsConversionOngoing(adc)) {
	}
}

/* With oversampling on, the watchdog compares its 12-bit thresholds with
 * the 12 most significant bits of the 16-bit data field, i.e. the 12-bit
 * result divided by 16 (found on the board: a 40 V limit = raw 2370 made
 * a 48 V bus = raw 2859 trip as "below"). rev8's values fit the same rule:
 * 154 x 16 = 41.9 V, 198 x 16 = 53.9 V, 111 x 16 = 11.9 A.
 * Upper limit rounds down, lower limit rounds up: trips within 1/16 of
 * the 12-bit range (about 0.27 V on Vbus, 0.11 A on Ibus). */
static uint32_t awd_high(uint32_t raw)
{
	return raw >> 4;
}

static uint32_t awd_low(uint32_t raw)
{
	return (raw + 15U) >> 4;
}

/* Program the watchdog thresholds from the limits */
static void set_thresholds(void)
{
	adc_stop(ADC1);
	adc_stop(ADC2);

	/* ADC1: window UV..OV on the divided bus voltage */
	LL_ADC_ConfigAnalogWDThresholds(ADC1, LL_ADC_AWD1,
					awd_high(mv_to_raw(limits.ov_mv / VBUS_DIVIDER)),
					awd_low(mv_to_raw(limits.uv_mv / VBUS_DIVIDER)));
	/* ADC2: only an upper limit (lower = 0, like rev8) */
	LL_ADC_ConfigAnalogWDThresholds(ADC2, LL_ADC_AWD1,
					awd_high(mv_to_raw(limits.oc_ma * IBUS_MV_PER_A / 1000U)), 0U);
	raw_fet_ot = ntc_raw_at(limits.fet_ot_c);
	raw_mot_ot = ntc_raw_at(limits.mot_ot_c);
	/* re-arm: the next timer trigger starts a conversion again */
	LL_ADC_REG_StartConversion(ADC1);
	LL_ADC_REG_StartConversion(ADC2);
}

/* A timer whose update event (TRGO) starts an ADC conversion */
static void trigger_timer(TIM_TypeDef *tim, uint32_t psc, uint32_t arr)
{
	LL_TIM_SetPrescaler(tim, psc);
	LL_TIM_SetAutoReload(tim, arr);
	LL_TIM_SetTriggerOutput(tim, LL_TIM_TRGO_UPDATE);
	LL_TIM_EnableCounter(tim);
}

/* ---------------------------------------------------------------
 * Software checks every 10 ms (rev8 HAL_ADC_ConvCpltCallback):
 * over-temperature and broken thermistors. Runs in the system timer
 * interrupt, so only integer compares (thresholds precomputed).
 * NTC: hotter -> lower resistance -> lower raw value.
 * --------------------------------------------------------------- */
static void check_one(uint16_t raw, uint16_t raw_ot, uint32_t ot_bit,
		      uint32_t ntc_bit, uint8_t *ot_n, uint8_t *ntc_n)
{
	if (raw < NTC_RAW_SHORT || raw > NTC_RAW_OPEN) {
		*ot_n = 0;
		if (++*ntc_n >= NTC_FILTER) {
			*ntc_n = NTC_FILTER;
			trip(ntc_bit);
		}
		return;
	}
	*ntc_n = 0;
	if (raw < raw_ot) {
		if (++*ot_n >= OT_FILTER) {
			*ot_n = OT_FILTER;
			trip(ot_bit);
		}
	} else {
		*ot_n = 0;
	}
}

/* Temporary bench option: skip the motor thermistor checks (open/short
 * and over-temperature) until the next reset. Default: checked. */
static volatile bool mot_check_off;

void analog_set_motor_temp_check(bool on)
{
	mot_check_off = !on;
}

bool analog_motor_temp_check(void)
{
	return !mot_check_off;
}

static void check_timer_fn(struct k_timer *t)
{
	static uint8_t fet_ot_n, mot_ot_n, fet_ntc_n, mot_ntc_n;

	ARG_UNUSED(t);
	check_one((uint16_t)LL_ADC_INJ_ReadConversionData12(ADC2, LL_ADC_INJ_RANK_1),
		  raw_fet_ot, FAULT_FET_OT, FAULT_FET_NTC, &fet_ot_n, &fet_ntc_n);
	if (mot_check_off) {
		mot_ot_n = 0;
		mot_ntc_n = 0;
		return;
	}
	check_one((uint16_t)LL_ADC_INJ_ReadConversionData12(ADC1, LL_ADC_INJ_RANK_1),
		  raw_mot_ot, FAULT_MOT_OT, FAULT_MOT_NTC, &mot_ot_n, &mot_ntc_n);
}

K_TIMER_DEFINE(check_timer, check_timer_fn, NULL);

/* ---------------------------------------------------------------
 * ADC start-up (same steps as the HAL does inside HAL_ADC_Init and
 * HAL_ADCEx_Calibration_Start)
 * --------------------------------------------------------------- */
static void adc_power_up(ADC_TypeDef *adc)
{
	LL_ADC_DisableDeepPowerDown(adc);
	LL_ADC_EnableInternalRegulator(adc);
	k_busy_wait(LL_ADC_DELAY_INTERNAL_REGUL_STAB_US);

	LL_ADC_StartCalibration(adc, LL_ADC_SINGLE_ENDED);
	while (LL_ADC_IsCalibrationOnGoing(adc)) {
	}
	k_busy_wait(1);   /* > 4 ADC clock cycles before enabling */
}

static void adc_enable(ADC_TypeDef *adc)
{
	LL_ADC_ClearFlag_ADRDY(adc);
	LL_ADC_Enable(adc);
	while (!LL_ADC_IsActiveFlag_ADRDY(adc)) {
	}
}

static void pin_analog(GPIO_TypeDef *port, uint32_t pin)
{
	LL_GPIO_SetPinPull(port, pin, LL_GPIO_PULL_NO);
	LL_GPIO_SetPinMode(port, pin, LL_GPIO_MODE_ANALOG);
}

int analog_init(void)
{
	/* 1. Clocks, pins, common settings */
	LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_ADC12);
	LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA | LL_AHB2_GRP1_PERIPH_GPIOB);
	pin_analog(GPIOB, LL_GPIO_PIN_12);   /* Vbus    */
	pin_analog(GPIOB, LL_GPIO_PIN_0);    /* T_motor */
	pin_analog(GPIOA, LL_GPIO_PIN_7);    /* Ibus    */
	pin_analog(GPIOB, LL_GPIO_PIN_2);    /* T_fet   */

	/* rev8: ADC_CLOCK_SYNC_PCLK_DIV4 -> 150 MHz / 4 = 37.5 MHz */
	LL_ADC_SetCommonClock(ADC12_COMMON, LL_ADC_CLOCK_SYNC_PCLK_DIV4);
	LL_ADC_SetCommonPathInternalCh(ADC12_COMMON, LL_ADC_PATH_INTERNAL_VREFINT |
				       LL_ADC_PATH_INTERNAL_TEMPSENSOR);
	k_busy_wait(LL_ADC_DELAY_TEMPSENSOR_STAB_US);

	adc_power_up(ADC1);
	adc_power_up(ADC2);

	/* 2. ADC1: Vbus regular + 3 injected */
	LL_ADC_SetResolution(ADC1, LL_ADC_RESOLUTION_12B);
	LL_ADC_REG_SetTriggerSource(ADC1, LL_ADC_REG_TRIG_EXT_TIM4_TRGO);
	LL_ADC_REG_SetTriggerEdge(ADC1, LL_ADC_REG_TRIG_EXT_RISING);
	LL_ADC_REG_SetContinuousMode(ADC1, LL_ADC_REG_CONV_SINGLE);
	LL_ADC_REG_SetOverrun(ADC1, LL_ADC_REG_OVR_DATA_OVERWRITTEN);
	LL_ADC_REG_SetSequencerLength(ADC1, LL_ADC_REG_SEQ_SCAN_DISABLE);
	LL_ADC_REG_SetSequencerRanks(ADC1, LL_ADC_REG_RANK_1, LL_ADC_CHANNEL_11);
	LL_ADC_INJ_SetTriggerSource(ADC1, LL_ADC_INJ_TRIG_SOFTWARE);
	LL_ADC_INJ_SetTrigAuto(ADC1, LL_ADC_INJ_TRIG_FROM_GRP_REGULAR);
	LL_ADC_INJ_SetSequencerLength(ADC1, LL_ADC_INJ_SEQ_SCAN_ENABLE_3RANKS);
	LL_ADC_INJ_SetSequencerRanks(ADC1, LL_ADC_INJ_RANK_1, LL_ADC_CHANNEL_15);
	LL_ADC_INJ_SetSequencerRanks(ADC1, LL_ADC_INJ_RANK_2, LL_ADC_CHANNEL_TEMPSENSOR_ADC1);
	LL_ADC_INJ_SetSequencerRanks(ADC1, LL_ADC_INJ_RANK_3, LL_ADC_CHANNEL_VREFINT);
	LL_ADC_SetChannelSamplingTime(ADC1, LL_ADC_CHANNEL_11, LL_ADC_SAMPLINGTIME_24CYCLES_5);
	LL_ADC_SetChannelSamplingTime(ADC1, LL_ADC_CHANNEL_15, LL_ADC_SAMPLINGTIME_92CYCLES_5);
	/* internal sensors need >= 5 us: 247.5 / 37.5 MHz = 6.6 us */
	LL_ADC_SetChannelSamplingTime(ADC1, LL_ADC_CHANNEL_TEMPSENSOR_ADC1,
				      LL_ADC_SAMPLINGTIME_247CYCLES_5);
	LL_ADC_SetChannelSamplingTime(ADC1, LL_ADC_CHANNEL_VREFINT,
				      LL_ADC_SAMPLINGTIME_247CYCLES_5);

	/* 3. ADC2: Ibus regular + 1 injected */
	LL_ADC_SetResolution(ADC2, LL_ADC_RESOLUTION_12B);
	LL_ADC_REG_SetTriggerSource(ADC2, LL_ADC_REG_TRIG_EXT_TIM15_TRGO);
	LL_ADC_REG_SetTriggerEdge(ADC2, LL_ADC_REG_TRIG_EXT_RISING);
	LL_ADC_REG_SetContinuousMode(ADC2, LL_ADC_REG_CONV_SINGLE);
	LL_ADC_REG_SetOverrun(ADC2, LL_ADC_REG_OVR_DATA_OVERWRITTEN);
	LL_ADC_REG_SetSequencerLength(ADC2, LL_ADC_REG_SEQ_SCAN_DISABLE);
	LL_ADC_REG_SetSequencerRanks(ADC2, LL_ADC_REG_RANK_1, LL_ADC_CHANNEL_4);
	LL_ADC_INJ_SetTriggerSource(ADC2, LL_ADC_INJ_TRIG_SOFTWARE);
	LL_ADC_INJ_SetTrigAuto(ADC2, LL_ADC_INJ_TRIG_FROM_GRP_REGULAR);
	LL_ADC_INJ_SetSequencerLength(ADC2, LL_ADC_INJ_SEQ_SCAN_DISABLE);
	LL_ADC_INJ_SetSequencerRanks(ADC2, LL_ADC_INJ_RANK_1, LL_ADC_CHANNEL_12);
	LL_ADC_SetChannelSamplingTime(ADC2, LL_ADC_CHANNEL_4, LL_ADC_SAMPLINGTIME_24CYCLES_5);
	LL_ADC_SetChannelSamplingTime(ADC2, LL_ADC_CHANNEL_12, LL_ADC_SAMPLINGTIME_92CYCLES_5);

	/* 4. Watchdogs: which channel, filter (4 samples in a row) */
	LL_ADC_SetAnalogWDMonitChannels(ADC1, LL_ADC_AWD1, LL_ADC_AWD_CHANNEL_11_REG);
	LL_ADC_SetAnalogWDMonitChannels(ADC2, LL_ADC_AWD1, LL_ADC_AWD_CHANNEL_4_REG);
	/* No watchdog filter: tested on the board, with the injected group
	 * converting between regular samples the 4-sample filter never fired.
	 * Noise is handled as in rev8 instead: each trigger converts the
	 * regular channel 4 times and the watchdog sees the average
	 * (oversampling ratio 4, shift 2 = still a 12-bit value). */
	LL_ADC_SetAWDFilteringConfiguration(ADC1, LL_ADC_AWD1, LL_ADC_AWD_FILTERING_NONE);
	LL_ADC_SetAWDFilteringConfiguration(ADC2, LL_ADC_AWD1, LL_ADC_AWD_FILTERING_NONE);
	for (int i = 0; i < 2; i++) {
		ADC_TypeDef *adc = (i == 0) ? ADC1 : ADC2;

		LL_ADC_SetOverSamplingScope(adc, LL_ADC_OVS_GRP_REGULAR_CONTINUED);
		LL_ADC_ConfigOverSamplingRatioShift(adc, LL_ADC_OVS_RATIO_4,
						    LL_ADC_OVS_SHIFT_RIGHT_2);
		LL_ADC_SetOverSamplingDiscont(adc, LL_ADC_OVS_REG_CONT);   /* 4 per trigger */
	}

	/* 5. Enable, arm, and start the trigger timers */
	adc_enable(ADC1);
	adc_enable(ADC2);
	LL_ADC_REG_StartConversion(ADC1);   /* waits for the timer trigger */
	LL_ADC_REG_StartConversion(ADC2);
	LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM4);
	LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_TIM15);
	trigger_timer(TIM4, TIM4_PSC, TIM4_ARR);
	trigger_timer(TIM15, TIM15_PSC, TIM15_ARR);

	/* 6. Measure the real VDDA first, then set the limits in raw units */
	k_msleep(5);
	uint32_t vref_raw = LL_ADC_INJ_ReadConversionData12(ADC1, LL_ADC_INJ_RANK_3);

	if (vref_raw > 0U) {
		vdda_mv = __LL_ADC_CALC_VREFANALOG_VOLTAGE(vref_raw, LL_ADC_RESOLUTION_12B);
	}
	set_thresholds();

	/* 7. Arm the watchdog interrupts and the 10 ms checks */
	IRQ_CONNECT(ADC_IRQ, 0, adc_isr, NULL, 0);
	LL_ADC_ClearFlag_AWD1(ADC1);
	LL_ADC_ClearFlag_AWD1(ADC2);
	LL_ADC_EnableIT_AWD1(ADC1);
	LL_ADC_EnableIT_AWD1(ADC2);
	irq_enable(ADC_IRQ);
	k_timer_start(&check_timer, K_MSEC(CHECK_PERIOD_MS), K_MSEC(CHECK_PERIOD_MS));
	return 0;
}

void analog_get(struct analog_values *v)
{
	uint32_t vref_raw = LL_ADC_INJ_ReadConversionData12(ADC1, LL_ADC_INJ_RANK_3);

	if (vref_raw > 0U) {   /* keep VDDA up to date */
		vdda_mv = __LL_ADC_CALC_VREFANALOG_VOLTAGE(vref_raw, LL_ADC_RESOLUTION_12B);
	}
	v->vdda_mv = vdda_mv;
	v->raw_vbus = (uint16_t)LL_ADC_REG_ReadConversionData12(ADC1);
	v->raw_ibus = (uint16_t)LL_ADC_REG_ReadConversionData12(ADC2);
	v->raw_tmot = (uint16_t)LL_ADC_INJ_ReadConversionData12(ADC1, LL_ADC_INJ_RANK_1);
	v->raw_tfet = (uint16_t)LL_ADC_INJ_ReadConversionData12(ADC2, LL_ADC_INJ_RANK_1);
	v->vbus_mv = raw_to_mv(v->raw_vbus) * VBUS_DIVIDER;
	v->ibus_ma = raw_to_mv(v->raw_ibus) * 1000 / IBUS_MV_PER_A;

	/* MCU temperature from the factory calibration (TS_CAL1 at 30 C and
	 * TS_CAL2 at 130 C, both measured with VDDA = 3.0 V), in milli-C */
	int32_t ts = (int32_t)LL_ADC_INJ_ReadConversionData12(ADC1, LL_ADC_INJ_RANK_2);
	int32_t ts_3v0 = ts * (int32_t)vdda_mv / (int32_t)TEMPSENSOR_CAL_VREFANALOG;
	int32_t c1 = *TEMPSENSOR_CAL1_ADDR, c2 = *TEMPSENSOR_CAL2_ADDR;

	v->mcu_mc = (ts_3v0 - c1) * (TEMPSENSOR_CAL2_TEMP - TEMPSENSOR_CAL1_TEMP) * 1000 /
		    (c2 - c1) + TEMPSENSOR_CAL1_TEMP * 1000;
}

uint32_t analog_faults(void)
{
	return (uint32_t)atomic_get(&faults);
}

uint32_t analog_fault_clear(void)
{
	atomic_clear(&faults);
	/* re-arm the watchdogs; if the cause is still there they trip again
	 * within a few microseconds */
	LL_ADC_ClearFlag_AWD1(ADC1);
	LL_ADC_ClearFlag_AWD1(ADC2);
	LL_ADC_EnableIT_AWD1(ADC1);
	LL_ADC_EnableIT_AWD1(ADC2);
	k_msleep(CHECK_PERIOD_MS * (NTC_FILTER + 2));   /* let the checks run */
	return analog_faults();
}

void analog_raise_fault(uint32_t bits)
{
	trip(bits);
}

uint32_t analog_trip_count(void)
{
	return (uint32_t)atomic_get(&trips);
}

void analog_get_limits(struct prot_limits *l)
{
	*l = limits;
}

int analog_set_limits(const struct prot_limits *l)
{
	/* sensor ranges: Vbus up to 3.3 V x 21 = 69 V, Ibus up to 27 A */
	if (l->uv_mv >= l->ov_mv || l->ov_mv > 65000U || l->oc_ma > 25000U ||
	    l->fet_ot_c < 20 || l->fet_ot_c > 150 ||
	    l->mot_ot_c < 20 || l->mot_ot_c > 150) {
		return -EINVAL;
	}
	unsigned int key = irq_lock();

	limits = *l;
	set_thresholds();
	irq_unlock(key);
	return 0;
}

const char *analog_fault_text(uint32_t bits, char *buf, size_t len)
{
	static const char *const names[] = {
		"over-voltage", "under-voltage", "over-current", "MOSFET over-temp",
		"motor over-temp", "MOSFET thermistor open/short",
		"motor thermistor open/short", "speed tracking error",
		"bad rev8 EEPROM values", "EEPROM write failed", "encoder setup failed",
	};
	size_t n = 0;

	buf[0] = '\0';
	if (bits == 0U) {
		return "none";
	}
	for (int i = 0; i < (int)ARRAY_SIZE(names) && n < len; i++) {
		if (bits & BIT(i)) {
			n += snprintk(buf + n, len - n, "%s%s", n ? ", " : "", names[i]);
		}
	}
	return buf;
}

void analog_print_faults(uint32_t bits)
{
	static const char *const names[] = {
		"over-voltage", "under-voltage", "over-current", "MOSFET over-temp",
		"motor over-temp", "MOSFET thermistor open/short",
		"motor thermistor open/short", "speed tracking error",
		"bad rev8 EEPROM values", "EEPROM write failed", "encoder setup failed",
	};

	if (bits == 0U) {
		printk("none");
		return;
	}
	bool first = true;

	for (int i = 0; i < (int)ARRAY_SIZE(names); i++) {
		if (bits & BIT(i)) {
			printk("%s%s", first ? "" : ", ", names[i]);
			first = false;
		}
	}
}

void analog_print_regs(void)
{
	ADC_TypeDef *const adc[2] = { ADC1, ADC2 };

	for (int i = 0; i < 2; i++) {
		printk("ADC%d CR 0x%08x CFGR 0x%08x TR1 0x%08x IER 0x%08x ISR 0x%08x DR %u\n",
		       i + 1, adc[i]->CR, adc[i]->CFGR, adc[i]->TR1, adc[i]->IER, adc[i]->ISR,
		       adc[i]->DR);
	}
	printk("CCR 0x%08x  NVIC ADC1_2 enabled %d pending %d\n", ADC12_COMMON->CCR,
	       irq_is_enabled(ADC_IRQ), NVIC_GetPendingIRQ(ADC_IRQ));
}
