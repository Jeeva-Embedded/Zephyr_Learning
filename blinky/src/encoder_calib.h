/*
 * encoder_calib.h - encoder zero-offset calibration, ported from
 * MotorCode_rev8 Drivers/EncoderCalibration/EncoderCalibration.c
 */
#ifndef ENCODER_CALIB_H_
#define ENCODER_CALIB_H_

#include <stdbool.h>
#include <stdint.h>

#define CALIB_STEPS 30   /* 6 sectors x 5 pole pairs = one mechanical turn */

struct enc_calib_result {
	uint16_t angle[CALIB_STEPS];   /* averaged SPI angle after each step     */
	int16_t delta_err[CALIB_STEPS];/* step size minus 546 (60 deg electrical) */
	int16_t min_err, max_err, avg_err;
	int16_t enc_index;             /* first angle + average error            */
	uint16_t zero_offset;          /* enc_index + 1748: the value to save     */
	int16_t worst_err;             /* largest |delta_err|                     */
	bool ok;                       /* every step moved about 60 deg forward   */
	bool done;                     /* a calibration has run since boot        */
};

/* Run rev8's RunCalibration(): blocks for about 32 s.
 * Returns 0, -EBUSY (motor running), -EIO (fault before or during),
 * or a negative SPI error. The encoder's ZPOS is restored afterwards. */
int enc_calib_run(struct enc_calib_result *r);

/* Last result (r->done false if none) */
const struct enc_calib_result *enc_calib_last(void);

/* Write a zero offset to rev8's EEPROM slot (0x12) and to the encoder,
 * then re-align TIM2. */
int enc_calib_save(uint16_t zero_offset);

#endif /* ENCODER_CALIB_H_ */
