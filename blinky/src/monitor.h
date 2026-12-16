/*
 * Analog monitoring for the Gen4 inverter REV3:
 * DC bus voltage, DC bus current, MOSFET and motor thermistors,
 * MCU die temperature and VDDA.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef MONITOR_H_
#define MONITOR_H_

#include <stdint.h>

/* Set up the ADC channels and check the sensors. Call once at start-up. */
void monitor_init(void);

/* Read every measurement once and print one line on the console. */
void monitor_print(void);

/* Lowest and highest allowed streaming period, in milliseconds */
#define MONITOR_STREAM_MS_MIN   100U
#define MONITOR_STREAM_MS_MAX   60000U

/* Print a line every "ms" milliseconds in the background; 0 = stop. */
void monitor_stream_set(uint32_t ms);
uint32_t monitor_stream_get(void);

#endif /* MONITOR_H_ */
