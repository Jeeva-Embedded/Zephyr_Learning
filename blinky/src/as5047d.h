/*
 * Minimal ams AS5047D SPI access.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* ---------------------------------------------------------------
 * A ".h" file (header) holds DECLARATIONS: names, constants and
 * function prototypes that other .c files can use with #include.
 * The real code (the function body) is in as5047d.c.
 *
 * "Include guard": the 3 lines #ifndef / #define / #endif make sure
 * this file's contents are only included ONCE, even if several files
 * #include it.
 *   #ifndef AS5047D_H_  -> "if AS5047D_H_ is not defined yet..."
 *   #define AS5047D_H_  -> "...define it now and read the rest"
 *   #endif              -> end of the guarded part (last line)
 * --------------------------------------------------------------- */
#ifndef AS5047D_H_
#define AS5047D_H_

#include <stdint.h>              /* fixed-size types: uint16_t, uint32_t ... */
#include <zephyr/drivers/spi.h>  /* struct spi_dt_spec, BIT() macro          */

/* ---------------------------------------------------------------
 * Register addresses inside the AS5047D (from its datasheet).
 * 0x... = hexadecimal number (base 16). 0x3FFF = 16383.
 * --------------------------------------------------------------- */
#define AS5047D_REG_NOP     0x0000  /* "no operation": used to clock out answers */
#define AS5047D_REG_ERRFL   0x0001  /* error flags (reading it clears them)      */
#define AS5047D_REG_DIAAGC  0x3FFC  /* diagnostics + automatic gain control      */
#define AS5047D_REG_ANGLEUNC 0x3FFE /* angle without compensation                */
#define AS5047D_REG_ANGLECOM 0x3FFF /* angle with dynamic compensation (we use)  */

/* Non-volatile settings registers. Writes go to "shadow" registers that
 * are lost at power-off (unless burned into OTP), so they are written
 * again at every boot, as MotorCode_rev8 does. */
#define AS5047D_REG_ZPOSM     0x0016 /* zero position, upper 8 bits             */
#define AS5047D_REG_ZPOSL     0x0017 /* zero position, lower 6 bits + 2 flags   */
#define AS5047D_REG_SETTINGS1 0x0018
#define AS5047D_REG_SETTINGS2 0x0019

/* ZPOSL bits 6/7: include "magnet too weak/strong" in the error flag */
#define AS5047D_ZPOSL_COMP_L_ERR BIT(6)
#define AS5047D_ZPOSL_COMP_H_ERR BIT(7)

/* SETTINGS1 bits (datasheet names) */
#define AS5047D_S1_DIR      BIT(2)   /* rotation direction                 */
#define AS5047D_S1_UVW_ABI  BIT(3)   /* 0 = ABI outputs (+ PWM on W)       */
#define AS5047D_S1_ABIBIN   BIT(5)   /* 1 = binary ABI resolution          */
#define AS5047D_S1_PWMON    BIT(7)   /* 1 = PWM output on W                */

/* SETTINGS2 fields */
#define AS5047D_S2_UVWPP_MASK  0x07  /* bits 2:0 = UVW pole pairs - 1      */
#define AS5047D_S2_ABIRES_MASK 0xE0  /* bits 7:5 = ABI resolution          */

/* ---------------------------------------------------------------
 * Bits inside the DIAAGC register.
 * BIT(n) is a Zephyr macro = a number with only bit n set:
 *   BIT(8) = 0x0100, BIT(11) = 0x0800
 * --------------------------------------------------------------- */
#define AS5047D_DIAAGC_MAGL BIT(11)  /* 1 = magnetic field too WEAK (magnet missing/far) */
#define AS5047D_DIAAGC_MAGH BIT(10)  /* 1 = magnetic field too STRONG (magnet too close) */
#define AS5047D_DIAAGC_COF  BIT(9)   /* 1 = CORDIC overflow (angle math invalid)         */
#define AS5047D_DIAAGC_LF   BIT(8)   /* 1 = internal loop locked = angle valid           */
#define AS5047D_DIAAGC_AGC  0x00FF   /* low 8 bits = gain value 0..255                   */

/* Mask for the 14 data bits (bits 13..0) of every answer. */
#define AS5047D_DATA_MASK   0x3FFF

/*
 * Function PROTOTYPE (declaration only, ends with ';', no body here).
 * Syntax: return_type name(type param, type param, ...);
 *
 *   const struct spi_dt_spec *spi -> pointer (*) to the SPI description;
 *                                    const = the function will not change it
 *   uint16_t reg                  -> which register to read (a value)
 *   uint16_t *val                 -> pointer to the caller's variable,
 *                                    the result is WRITTEN there
 *
 * Returns 0 and the 14-bit value in *val on success,
 * -EIO if the sensor set its error flag (cleared by reading ERRFL; the
 * ERRFL value is returned in *val), -EBADMSG on a response parity error,
 * or a negative SPI error.
 */
int as5047d_read(const struct spi_dt_spec *spi, uint16_t reg, uint16_t *val);

/*
 * Write a register, then read back what the chip now holds (into *readback,
 * may be NULL). Three frames, as in MotorCode_rev8 AS5047_SPI_Write():
 *   1. write command   2. data   3. NOP (its answer = new register content)
 * Returns 0, -EBADMSG on a parity error in the answer, or a negative SPI
 * error. The caller compares *readback with what it wanted.
 */
int as5047d_write(const struct spi_dt_spec *spi, uint16_t reg, uint16_t val,
		  uint16_t *readback);

#endif /* AS5047D_H_ */
