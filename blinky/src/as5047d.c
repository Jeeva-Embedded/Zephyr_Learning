/*
 * Minimal ams AS5047D SPI access.
 *
 * Frame format (16 bit, MSB first, SPI mode 1):
 *   command:  [15] even parity  [14] R/W (1 = read)  [13:0] address
 *   response: [15] even parity  [14] error flag      [13:0] data
 * The response to a command is clocked out in the *next* frame, and CSn
 * must go high between frames, so every frame is a separate transfer.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>      /* error code names: EIO, EBADMSG ...            */
#include "as5047d.h"    /* our own declarations (register addresses etc.) */

/* Bit positions inside a 16-bit frame (see the table above).
 * Defined here, not in the .h, because only this file needs them. */
#define AS5047D_RW_READ   BIT(14)   /* in a command: 1 = read            */
#define AS5047D_PARITY    BIT(15)   /* parity bit, both directions       */
#define AS5047D_ERROR     BIT(14)   /* in an answer: 1 = error happened  */

/* ---------------------------------------------------------------
 * Build the 16-bit "read register" command.
 *   static   -> private to this file
 *   uint16_t -> the function returns a 16-bit number
 * --------------------------------------------------------------- */
static uint16_t read_cmd(uint16_t reg)
{
	/* reg & AS5047D_DATA_MASK -> keep only the 14 address bits
	 * | AS5047D_RW_READ       -> and set bit 14 (= "read")          */
	uint16_t cmd = (reg & AS5047D_DATA_MASK) | AS5047D_RW_READ;

	/* Even parity: the total number of 1-bits in the frame must be even.
	 * __builtin_parity(x) is a GCC built-in: returns 1 if x has an ODD
	 * number of 1-bits. If odd, set bit 15 to make it even.
	 *   cmd |= X  is short for  cmd = cmd | X  */
	if (__builtin_parity(cmd)) {
		cmd |= AS5047D_PARITY;
	}
	return cmd;   /* give the finished command back to the caller */
}

/* Add the even-parity bit (bit 15) to a frame */
static uint16_t with_parity(uint16_t frame)
{
	if (__builtin_parity(frame)) {
		frame |= AS5047D_PARITY;
	}
	return frame;
}

/* ---------------------------------------------------------------
 * Do ONE 16-bit SPI transfer: send "tx", receive into "*rx".
 * Zephyr pulls CS (PB6) low before and high after each call, which
 * is exactly one AS5047D "frame".
 * --------------------------------------------------------------- */
static int xfer16(const struct spi_dt_spec *spi, uint16_t tx, uint16_t *rx)
{
	/* Zephyr's SPI API works with "buffer descriptors":
	 *   struct spi_buf     = { where the data is (.buf), how many bytes (.len) }
	 *   struct spi_buf_set = { list of spi_buf (.buffers), how many (.count) }
	 * "{ .field = value }" is a "designated initializer": it fills the
	 * struct fields by name.
	 * sizeof(tx) = size in bytes of the variable tx = 2 bytes.        */
	struct spi_buf txb = { .buf = &tx, .len = sizeof(tx) };
	struct spi_buf rxb = { .buf = rx, .len = sizeof(*rx) };
	const struct spi_buf_set txs = { .buffers = &txb, .count = 1 };
	const struct spi_buf_set rxs = { .buffers = &rxb, .count = 1 };

	/* Send and receive at the same time (SPI is full duplex).
	 * Returns 0 on success or a negative error code. */
	return spi_transceive_dt(spi, &txs, &rxs);
}

/* ---------------------------------------------------------------
 * Public function (no "static"): declared in as5047d.h, used by main.c.
 * Reads one register using 2 frames.
 * --------------------------------------------------------------- */
int as5047d_read(const struct spi_dt_spec *spi, uint16_t reg, uint16_t *val)
{
	uint16_t rx;   /* what we receive in each frame */
	int ret;       /* result of each SPI call       */

	/* Frame 1: send the read command (response is stale, ignore it) */
	ret = xfer16(spi, read_cmd(reg), &rx);
	if (ret < 0) {
		return ret;   /* SPI failed: pass the error up to the caller */
	}

	/* Frame 2: NOP, clocks out the response to frame 1 */
	ret = xfer16(spi, read_cmd(AS5047D_REG_NOP), &rx);
	if (ret < 0) {
		return ret;
	}

	/* Check the answer's parity: a correct frame has an EVEN number of
	 * 1-bits, so __builtin_parity() must return 0. If not, the data was
	 * corrupted on the wires. -EBADMSG = "bad message" (prints as -74). */
	if (__builtin_parity(rx)) {
		return -EBADMSG;
	}

	/* rx & AS5047D_ERROR -> non-zero if bit 14 (error flag) is set */
	if (rx & AS5047D_ERROR) {
		/* Reading ERRFL clears the error flag; report its content */
		uint16_t err;

		/* (void) in front = "we deliberately ignore the return value" */
		(void)xfer16(spi, read_cmd(AS5047D_REG_ERRFL), &err);
		(void)xfer16(spi, read_cmd(AS5047D_REG_NOP), &err);
		*val = err & AS5047D_DATA_MASK;   /* *val = write into caller's variable */
		return -EIO;                      /* -EIO = input/output error (-5)      */
	}

	/* Success: keep only the 14 data bits and hand them to the caller.
	 * "*val = ..." writes through the pointer, so main.c's variable
	 * (raw or diag) receives the value. */
	*val = rx & AS5047D_DATA_MASK;
	return 0;   /* 0 = success */
}

/* ---------------------------------------------------------------
 * Write one register (3 frames).
 *   command frame: [15] parity [14] 0 = write [13:0] address
 *   data frame:    [15] parity [14] 0 (always) [13:0] value
 * --------------------------------------------------------------- */
int as5047d_write(const struct spi_dt_spec *spi, uint16_t reg, uint16_t val,
		  uint16_t *readback)
{
	uint16_t rx;
	int ret;

	/* Frame 1: "write register <reg>" (bit 14 stays 0 = write) */
	ret = xfer16(spi, with_parity(reg & AS5047D_DATA_MASK), &rx);
	if (ret < 0) {
		return ret;
	}

	/* Frame 2: the value. The answer is the register's OLD content. */
	ret = xfer16(spi, with_parity(val & AS5047D_DATA_MASK), &rx);
	if (ret < 0) {
		return ret;
	}

	/* Frame 3: NOP. The answer is the register's NEW content. */
	ret = xfer16(spi, read_cmd(AS5047D_REG_NOP), &rx);
	if (ret < 0) {
		return ret;
	}
	if (__builtin_parity(rx)) {
		return -EBADMSG;
	}
	if (readback != NULL) {
		*readback = rx & AS5047D_DATA_MASK;
	}
	return 0;
}
