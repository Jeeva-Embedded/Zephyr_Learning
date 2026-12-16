/*
 * Analog monitoring for the Gen4 inverter REV3.
 *
 * Measurement circuits (schematic REV3):
 *   Vbus   PB12 ADC1_IN11 48V -> 100k -> node -> 10k||10k (5k) -> GND
 *                         V_bus = V_pin * (100k + 5k) / 5k = V_pin * 21
 *   Ibus   PA7 ADC2_IN4   6 mOhm shunt -> INA180A1 (gain 20) -> 100k/100nF
 *                         V_pin = I * 0.006 * 20 = I * 0.12
 *                         I = V_pin / 0.12  (full scale 3.3 V = 27.5 A)
 *   T_fet  PB2 ADC2_IN12  3.3V -> 10k (R32) -> pin -> RT1 -> GND
 *                         RT1 = Murata NCP18XH103F03RB (BOM line 41):
 *                         NTC, 10 kOhm at 25 C, B25/85 = 3434 K +-1 %
 *   T_mot  PB0 ADC1_IN15  3.3V -> 10k (R69) -> pin -> J12 sensor -> GND
 *                         rev8 converts it with the MOSFET table ("beta
 *                         value is almost the same"), so the same NTC
 *                         maths is used here.
 *
 * The ADCs themselves are run by analog.c (LL drivers, continuous
 * conversion + hardware watchdogs). This file only formats the values.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/atomic.h>

#include "analog.h"
#include "monitor.h"

/* A mutex so two "mon" lines (shell + stream thread) never interleave */
K_MUTEX_DEFINE(monitor_lock);

/* Streaming period in ms (0 = off), shared between shell and thread */
static atomic_t stream_ms = ATOMIC_INIT(0);
K_SEM_DEFINE(stream_wake, 0, 1);

/* Print milli-units as "12.34" (two decimals, integer maths) */
static void print_milli(int32_t milli)
{
	if (milli < 0) {
		printk("-");
		milli = -milli;
	}
	printk("%d.%02d", milli / 1000, (milli % 1000) / 10);
}

static void print_ntc(const char *label, uint16_t raw)
{
	uint32_t ohms = analog_ntc_ohms(raw);

	printk(" | %s ", label);
	if (raw >= 4000U) {
		printk("open");
	} else if (raw < 50U) {
		printk("short");
	} else {
		print_milli(analog_ntc_milli_c(ohms));
		printk(" C (%u ohm)", ohms);
	}
}

void monitor_init(void)
{
	/* nothing to do: analog_init() (called from main) starts the ADCs */
}

void monitor_print(void)
{
	struct analog_values v;

	k_mutex_lock(&monitor_lock, K_FOREVER);
	analog_get(&v);
	printk("MON: Vbus ");
	print_milli(v.vbus_mv);
	printk(" V | Ibus ");
	print_milli(v.ibus_ma);
	printk(" A");
	print_ntc("T_fet", v.raw_tfet);
	print_ntc("T_motor", v.raw_tmot);
	printk(" | MCU ");
	print_milli(v.mcu_mc);
	printk(" C | VDDA ");
	print_milli((int32_t)v.vdda_mv);
	printk(" V");
	uint32_t f = analog_faults();

	if (f != 0U) {
		printk(" | FAULT: ");
		analog_print_faults(f);
	}
	printk("\n");
	k_mutex_unlock(&monitor_lock);
}

void monitor_stream_set(uint32_t ms)
{
	atomic_set(&stream_ms, (atomic_val_t)ms);
	k_sem_give(&stream_wake);   /* wake the thread so the change applies now */
}

uint32_t monitor_stream_get(void)
{
	return (uint32_t)atomic_get(&stream_ms);
}

/* The stream thread: prints a line every stream_ms milliseconds.
 * When streaming is off it sleeps until monitor_stream_set() wakes it.
 * k_sem_take(&sem, timeout) waits until the semaphore is given OR the
 * timeout runs out, so it doubles as an interruptible sleep. */
static void stream_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);   /* thread functions always get 3 parameters; */
	ARG_UNUSED(p2);   /* ARG_UNUSED says "deliberately not used"   */
	ARG_UNUSED(p3);

	while (1) {
		uint32_t period = monitor_stream_get();

		if (period == 0U) {
			k_sem_take(&stream_wake, K_FOREVER);   /* off: wait for a change */
			continue;
		}

		monitor_print();
		k_sem_take(&stream_wake, K_MSEC(period));
	}
}

/* ---------------------------------------------------------------
 * K_THREAD_DEFINE creates and starts a thread at boot:
 *   (name, stack size in bytes, function, p1, p2, p3,
 *    priority, options, start delay in ms)
 *   K_LOWEST_APPLICATION_THREAD_PRIO = same priority as the shell
 *                 thread: the lowest, so the LED loop (main) and
 *                 drivers always run first. Lower number = higher
 *                 priority in Zephyr.
 *   K_FP_REGS   = this thread uses the FPU (NTC maths), so its
 *                 floating-point registers are saved on thread switches
 *                 (needs CONFIG_FPU_SHARING)
 * --------------------------------------------------------------- */
K_THREAD_DEFINE(monitor_stream, 1536, stream_thread, NULL, NULL, NULL,
		K_LOWEST_APPLICATION_THREAD_PRIO, K_FP_REGS, 0);
