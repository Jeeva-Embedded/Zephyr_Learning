/*
 * AS5047D encoder on SPI1: start-up check and printing.
 * (Moved here from main.c so both main() and the shell can use it.)
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/drivers/spi.h>

#include "as5047d.h"
#include "encoder.h"

/* DT_NODELABEL(encoder) -> the devicetree node labelled "encoder:"
 * (encoder: as5047d@0 { ... } in the .dts) */
#define ENCODER_NODE DT_NODELABEL(encoder)

/* ---------------------------------------------------------------
 * Global variable describing the encoder on the SPI bus.
 *    struct spi_dt_spec holds: which SPI bus (SPI1), the chip-select
 *    pin (PB6), the max clock (10 MHz) and the "operation" flags.
 *
 *    SPI_DT_SPEC_GET(node, flags) reads the node from the devicetree
 *    and combines it with the flags given here.
 *    The | symbol is "bitwise OR": it merges several flag bits into one
 *    number, e.g. 0b0001 | 0b0100 = 0b0101.
 *      SPI_OP_MODE_CONTROLLER -> the STM32 drives the clock (master)
 *      SPI_WORD_SET(16)       -> each transfer word is 16 bits
 *      SPI_TRANSFER_MSB       -> send the most significant bit first
 *    SPI mode 1 (CPHA) is NOT written here: it comes from the
 *    "spi-cpha;" line in the devicetree.
 * --------------------------------------------------------------- */
static const struct spi_dt_spec encoder =
	SPI_DT_SPEC_GET(ENCODER_NODE, SPI_OP_MODE_CONTROLLER | SPI_WORD_SET(16) |
				      SPI_TRANSFER_MSB);

/* true once the encoder answered correctly at start-up */
static bool encoder_ok;

/* ---------------------------------------------------------------
 * A mutex ("mutual exclusion") is a lock. Only one thread can hold it.
 * The AS5047D needs TWO SPI frames per read; if the shell thread and
 * another thread read at the same time, their frames would mix.
 * K_MUTEX_DEFINE creates the lock at compile time.
 *   k_mutex_lock(&m, K_FOREVER) -> wait until free, then take it
 *   k_mutex_unlock(&m)          -> give it back
 * --------------------------------------------------------------- */
K_MUTEX_DEFINE(encoder_lock);

/* Thread-safe register read: holds the lock for both SPI frames. */
static int encoder_read(uint16_t reg, uint16_t *val)
{
	k_mutex_lock(&encoder_lock, K_FOREVER);
	int ret = as5047d_read(&encoder, reg, val);
	k_mutex_unlock(&encoder_lock);
	return ret;
}

void encoder_print_diag(void)
{
	uint16_t diag = 0;
	int ret = encoder_read(AS5047D_REG_DIAAGC, &diag);

	if (ret < 0) {
		/* %d -> signed decimal (ret, e.g. -5)
		 * %04x -> hex, at least 4 digits, padded with 0 */
		printk("AS5047D: DIAAGC read failed (%d, 0x%04x)\n", ret, diag);
		return;
	}

	/* diag & BIT -> keeps only that bit;  !!(x) -> 0 or 1 */
	printk("AS5047D: DIAAGC 0x%04x LF=%d COF=%d MAGH=%d MAGL=%d AGC=%u\n",
	       diag, !!(diag & AS5047D_DIAAGC_LF), !!(diag & AS5047D_DIAAGC_COF),
	       !!(diag & AS5047D_DIAAGC_MAGH), !!(diag & AS5047D_DIAAGC_MAGL),
	       diag & AS5047D_DIAAGC_AGC);
}

void encoder_init(void)
{
	uint16_t diag;

	/* spi_is_ready_dt() returns true if the SPI1 driver started OK */
	if (!spi_is_ready_dt(&encoder)) {
		printk("AS5047D: SPI1 not ready\n");
		return;
	}

	/* One test read: if it works, the encoder is usable */
	if (encoder_read(AS5047D_REG_DIAAGC, &diag) == 0) {
		encoder_ok = true;
	}
	encoder_print_diag();
}

void encoder_print(void)
{
	uint16_t raw = 0;   /* raw angle from the sensor: 0..16383 (14 bits) */

	if (!encoder_ok) {
		printk("AS5047D: not available\n");
		return;
	}

	/* Read ANGLECOM (0x3FFF) = the compensated angle register */
	int ret = encoder_read(AS5047D_REG_ANGLECOM, &raw);

	if (ret < 0) {
		printk("AS5047D: angle read failed (%d, 0x%04x)\n", ret, raw);
		return;
	}

	/* 0..16383 -> hundredths of a degree:
	 *   one turn = 16384 steps = 360.00 deg = 36000 hundredths
	 *   (uint32_t)raw is a "cast" so raw * 36000 cannot overflow
	 * Integers are used because printk float support (%f) is not enabled. */
	uint32_t cdeg = ((uint32_t)raw * 36000U) / 16384U;

	/* %5u -> width 5;  %3u -> whole degrees;  %02u -> 2 digits, leading 0 */
	printk("AS5047D: angle raw %5u = %3u.%02u deg\n", raw, cdeg / 100U,
	       cdeg % 100U);
}

/* ===============================================================
 * ABI mode setup, ported from MotorCode_rev8 EncoderFns.c
 * =============================================================== */

/* SETTINGS1 as rev8 writes it (SetupABIwithoutPWM):
 *   bit0 factory setting = 1, DIR = 0 (A leads B for CW seen from front),
 *   UVW_ABI = 0 (ABI), DAECDIS = 0, ABIBIN = 1, DATASELECT = 0, PWMON = 0 */
#define REV8_SETTINGS1  (BIT(0) | AS5047D_S1_ABIBIN)          /* 0x0021 */
/* SETTINGS2: UVWPP = 4 (5 pole pairs), HYS = 0, ABIRES = 0
 * -> with ABIBIN = 1: 2048 steps per turn on A/B */
#define REV8_SETTINGS2  0x0004U

/* Thread-safe register write (3 frames under one lock) */
static int encoder_write(uint16_t reg, uint16_t val, uint16_t *readback)
{
	k_mutex_lock(&encoder_lock, K_FOREVER);
	int ret = as5047d_write(&encoder, reg, val, readback);
	k_mutex_unlock(&encoder_lock);
	return ret;
}

/* rev8 Check_ABI_SetCorrectly(): only these fields must match */
static bool abi_settings_ok(uint16_t s1, uint16_t s2)
{
	return !(s1 & AS5047D_S1_UVW_ABI) && (s1 & AS5047D_S1_ABIBIN) &&
	       !(s1 & AS5047D_S1_PWMON) && !(s1 & AS5047D_S1_DIR) &&
	       ((s2 & AS5047D_S2_ABIRES_MASK) == 0U) &&
	       ((s2 & AS5047D_S2_UVWPP_MASK) == 4U);
}

int encoder_abi_setup(uint16_t zero_pos, struct encoder_setup_result *res)
{
	uint16_t s1 = 0, s2 = 0, hi = 0, lo = 0;

	*res = (struct encoder_setup_result){ 0 };
	if (!encoder_ok) {
		return -ENODEV;
	}

	/* 1. ABI mode (rev8 setupMotorEncoder_inABI_Mode) */
	(void)encoder_write(AS5047D_REG_SETTINGS1, REV8_SETTINGS1, NULL);
	(void)encoder_write(AS5047D_REG_SETTINGS2, REV8_SETTINGS2, NULL);
	if (encoder_read(AS5047D_REG_SETTINGS1, &s1) == 0 &&
	    encoder_read(AS5047D_REG_SETTINGS2, &s2) == 0) {
		res->settings_ok = abi_settings_ok(s1, s2);
	}
	res->settings1 = s1;
	res->settings2 = s2;

	/* 2. Zero position (rev8 updateEncoderZeroPosition): only if a valid
	 *    value was given; written only when different, then read back.
	 *    ZPOS = ZPOSM[7:0] << 6 | ZPOSL[5:0] */
	if (zero_pos <= AS5047D_DATA_MASK) {
		if (encoder_read(AS5047D_REG_ZPOSM, &hi) == 0 &&
		    encoder_read(AS5047D_REG_ZPOSL, &lo) == 0) {
			uint16_t now = ((hi & 0xFFU) << 6) | (lo & 0x3FU);

			if (now != zero_pos) {
				(void)encoder_write(AS5047D_REG_ZPOSM, (zero_pos >> 6) & 0xFFU, NULL);
				/* keep the two error-enable bits of ZPOSL as they are */
				(void)encoder_write(AS5047D_REG_ZPOSL,
						    (lo & 0xC0U) | (zero_pos & 0x3FU), NULL);
				(void)encoder_read(AS5047D_REG_ZPOSM, &hi);
				(void)encoder_read(AS5047D_REG_ZPOSL, &lo);
				now = ((hi & 0xFFU) << 6) | (lo & 0x3FU);
			}
			res->zero_pos = now;
			res->zero_ok = (now == zero_pos);
		}
	}

	/* 3. Magnet errors into the error flag (rev8 AS5047_EnableMagErrors) */
	if (encoder_read(AS5047D_REG_ZPOSL, &lo) == 0) {
		uint16_t want = AS5047D_ZPOSL_COMP_L_ERR | AS5047D_ZPOSL_COMP_H_ERR;

		if ((lo & want) != want) {
			(void)encoder_write(AS5047D_REG_ZPOSL, lo | want, NULL);
			(void)encoder_read(AS5047D_REG_ZPOSL, &lo);
		}
		res->mag_err_ok = (lo & want) == want;
	}
	return 0;
}

/* Average n angle readings (ANGLEUNC 0x3FFE, the register rev8 uses),
 * 1 ms apart. Unlike a plain average this handles the 16383 -> 0 wrap:
 * each reading is taken relative to the first one, so e.g. 16380 and 3
 * average to 16383.5 instead of ~8191. Zero readings are skipped, as rev8
 * does. Returns 0..16383, or a negative error. */
int encoder_angle_avg(int n)
{
	int32_t first = -1, sum = 0;
	int count = 0;

	for (int i = 0; i < n; i++) {
		uint16_t raw;

		if (encoder_read(AS5047D_REG_ANGLEUNC, &raw) == 0 && raw != 0U) {
			if (first < 0) {
				first = raw;
			}
			int32_t d = (int32_t)raw - first;   /* -16383..16383 */

			if (d > 8192) {
				d -= 16384;
			} else if (d < -8192) {
				d += 16384;
			}
			sum += d;
			count++;
		}
		k_msleep(1);
	}
	if (count == 0) {
		return -EIO;
	}
	int32_t avg = first + (sum + count / 2) / count;

	return (int)((avg % 16384 + 16384) % 16384);
}

int encoder_read_angle(uint16_t *raw)
{
	return encoder_read(AS5047D_REG_ANGLEUNC, raw);
}

bool encoder_is_ok(void)
{
	return encoder_ok;
}
