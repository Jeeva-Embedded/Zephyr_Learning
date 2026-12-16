/*
 * Functions main.c offers to the rest of the app (used by the shell).
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef APP_H_
#define APP_H_

#include <stdint.h>

/* Lowest and highest allowed LED blink delay, in milliseconds */
#define BLINK_MS_MIN   50U
#define BLINK_MS_MAX   60000U

/* Set / read the LED blink delay (time each LED stays on or off). */
void blink_set_ms(uint32_t ms);
uint32_t blink_get_ms(void);

/* How many times the LEDs have toggled since boot. */
uint32_t blink_get_toggles(void);

#endif /* APP_H_ */
