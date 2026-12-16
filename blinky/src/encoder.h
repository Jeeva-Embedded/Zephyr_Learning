/*
 * AS5047D encoder on SPI1: start-up check and printing.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ENCODER_H_
#define ENCODER_H_

/* Check the SPI bus and print the magnet diagnostics once (at boot). */
void encoder_init(void);

/* Read and print the angle once. */
void encoder_print(void);

/* Read and print the DIAAGC diagnostic register (magnet status). */
void encoder_print_diag(void);

#include <stdbool.h>
#include <stdint.h>

/* Result of encoder_abi_setup() */
struct encoder_setup_result {
	bool settings_ok;     /* SETTINGS1/2 read back as rev8 expects   */
	bool zero_ok;         /* ZPOS reads back the requested value      */
	bool mag_err_ok;      /* magnet errors enabled in ZPOSL           */
	uint16_t settings1;   /* values read back                         */
	uint16_t settings2;
	uint16_t zero_pos;
};

/* Put the AS5047D in rev8's ABI mode (2048 steps/turn), set the zero
 * position (skipped if zero_pos > 16383) and enable magnet errors. */
int encoder_abi_setup(uint16_t zero_pos, struct encoder_setup_result *res);

/* Averaged SPI angle (0..16383) over n readings, wrap-safe */
int encoder_angle_avg(int n);

/* One SPI angle reading (ANGLEUNC, 0..16383) */
int encoder_read_angle(uint16_t *raw);

/* true if the AS5047D answered at boot */
bool encoder_is_ok(void);

#endif /* ENCODER_H_ */
