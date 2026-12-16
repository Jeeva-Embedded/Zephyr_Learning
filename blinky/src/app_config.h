/*
 * Saved settings in the M24C02 EEPROM (survive power-off).
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef APP_CONFIG_H_
#define APP_CONFIG_H_

/* Read the settings from EEPROM at boot and apply them.
 * If none are stored (or they are damaged), the defaults stay. */
void config_load(void);

/* Store the current settings (blink delay, stream period).
 * Returns 0 on success, or a negative error code. */
int config_save(void);

/* Wipe the stored settings: defaults are used from the next boot. */
int config_erase(void);

/* Print the current and the stored settings. */
void config_show(void);

#include <stdbool.h>
#include <stdint.h>

/* MotorCode_rev8's own settings, stored at EEPROM 0x02..0x15 */
struct rev8_settings {
	float kp, ki;
	uint16_t start_offset, ff_percent, motor_id, zero_offset, direction;
	bool motor_ok;   /* motor ID, zero offset, direction within rev8 limits */
	bool pid_ok;     /* Kp, Ki, start offset, feed-forward within limits    */
};

/* Read rev8's settings (never writes). Returns 0 or a negative error. */
int config_rev8_read(struct rev8_settings *r);

/* Print rev8's settings */
void config_rev8_show(void);

/* Write rev8's PID block (0x02..0x0D); returns 0 or a negative error */
int config_rev8_write_pid(float kp, float ki, uint16_t ff_percent, uint16_t start_offset);

/* Write rev8's motor block (ID 0x10, offset 0x12, direction 0x14);
 * a negative value leaves that field unchanged */
int config_rev8_write_motor(int32_t motor_id, int32_t offset, int32_t direction);

#endif /* APP_CONFIG_H_ */
