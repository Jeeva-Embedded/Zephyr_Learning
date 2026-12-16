/*
 * encoder_calib.c - encoder zero-offset calibration
 *
 * Port of MotorCode_rev8 EncoderCalibration.c (RunCalibration):
 *   1. Set the AS5047D zero position (ZPOS) to 0.
 *   2. 30 times, stepping through rev8's six "principal axes":
 *        drive 10 % PWM on one or two phases for 50 ms (the other phases'
 *        low MOSFETs on), so the rotor pulls to that electrical angle;
 *        all low MOSFETs on, wait 1 s for vibrations to settle;
 *        read the SPI angle (average of 5).
 *      Six axes x 5 pole pairs = 30 steps = one mechanical turn.
 *   3. Each step should move 16384 / 5 / 6 = 546 counts. The zero is the
 *      first angle plus the middle of the smallest and largest step error,
 *      plus rev8's EMPIRICAL_OFFSET of 1748.
 *
 * Differences from rev8:
 *   - The result is checked: if any step did not move or went backwards,
 *     it is reported as failed (rev8 accepts any result).
 *   - ZPOS is restored afterwards and TIM2 re-aligned, so the motor can
 *     run again without a reset. Nothing is saved until 'enc calibrate save'.
 *   - Wrap-around uses >= 16384 (rev8 uses > 16384, which can give 16384,
 *     not a valid 14-bit ZPOS).
 *   - It stops at once if a protection fault trips.
 */
#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/drivers/eeprom.h>

#include "encoder_calib.h"
#include "encoder.h"
#include "encoder_tim2.h"
#include "motor_pwm.h"
#include "sixstep.h"
#include "analog.h"
#include "app_config.h"

#define ANGLE_COUNTS          16384
#define ENC_60_ELEC           546     /* rev8 ENC_COUNTS_60_ELEC_DEGREES */
#define EMPIRICAL_OFFSET      1748    /* rev8 EMPIRICAL_OFFSET           */
#define CALIB_DUTY_COUNTS     149U    /* rev8: 10 % of ARR 1499          */
#define CALIB_PULSE_MS        50      /* rev8 setupCalibration(10, 50)   */
#define CALIB_SETTLE_MS       1000    /* rev8: "vibrations to settle"    */
/* Pass/fail: the step errors repeat the same pattern on every pole pair
 * (measured on the board: about -110, +10, +200, -210, +110, -10 for axes
 * 2..6, 1), because the motor pulls unevenly to the single-phase and
 * two-phase axes. rev8's (min + max) / 2 averages that out. So the check
 * only catches a rotor that did not move (error -546) or went backwards
 * (huge error): every step must be 546 +/- 400 counts. */
#define STEP_ERR_LIMIT        400

static struct enc_calib_result last;

/* rev8 voltageOnPrincipalAxis(): which phases get PWM on each axis */
static const uint8_t axis_pwm[6][3] = {
	{ 1, 0, 0 },   /* 1: U       */
	{ 1, 1, 0 },   /* 2: U + V   */
	{ 0, 1, 0 },   /* 3: V       */
	{ 0, 1, 1 },   /* 4: V + W   */
	{ 0, 0, 1 },   /* 5: W       */
	{ 1, 0, 1 },   /* 6: U + W   */
};

static void all_phases(enum phase_state st)
{
	for (int p = 0; p < 3; p++) {
		motor_pwm_set_phase(p, st);
	}
}

static int wrap14(int v)
{
	while (v < 0) {
		v += ANGLE_COUNTS;
	}
	while (v >= ANGLE_COUNTS) {
		v -= ANGLE_COUNTS;
	}
	return v;
}

/* Put ZPOS back to rev8's stored value (or leave it at 'fallback') and
 * re-align TIM2 with the SPI angle. */
static void restore_encoder(uint16_t zpos)
{
	struct encoder_setup_result res;

	(void)encoder_abi_setup(zpos, &res);
	int a = encoder_angle_avg(10);

	if (a >= 0) {
		enc_tim2_set(((uint32_t)a * 2048U + 8192U) / 16384U);
	}
}

static uint16_t stored_zero(void)
{
	struct rev8_settings r;

	if (config_rev8_read(&r) == 0 && r.motor_ok) {
		return r.zero_offset;
	}
	return 0xFFFFU;   /* "leave ZPOS as it is" */
}

int enc_calib_run(struct enc_calib_result *r)
{
	struct encoder_setup_result res;
	int ret = 0;
	int prev = 0;

	if (sixstep_running()) {
		return -EBUSY;
	}
	if (analog_faults() != 0U) {
		return -EIO;
	}

	/* 1. ZPOS = 0 (rev8 updateEncoderZeroPosition(0)) */
	(void)encoder_abi_setup(0U, &res);
	if (!res.zero_ok) {
		restore_encoder(stored_zero());
		return -EIO;
	}

	*r = (struct enc_calib_result){ 0 };

	motor_pwm_set_slow(false);
	all_phases(PHASE_OFF);
	motor_pwm_set_duty_counts(CALIB_DUTY_COUNTS);
	all_phases(PHASE_LOW);          /* rev8: CCR = 0 -> low MOSFETs on */
	motor_pwm_outputs(true);

	for (int i = 0; i < CALIB_STEPS; i++) {
		const uint8_t *ax = axis_pwm[i % 6];

		/* 2a. 50 ms on this axis */
		for (int p = 0; p < 3; p++) {
			motor_pwm_set_phase(p, ax[p] ? PHASE_PWM : PHASE_LOW);
		}
		k_msleep(CALIB_PULSE_MS);
		all_phases(PHASE_LOW);

		/* 2b. settle, then read */
		k_msleep(CALIB_SETTLE_MS);
		if (analog_faults() != 0U) {
			ret = -EIO;
			break;
		}
		int a = encoder_angle_avg(5);

		if (a < 0) {
			ret = a;
			break;
		}
		r->angle[i] = (uint16_t)a;

		if (i == 0) {
			r->delta_err[i] = 0;
		} else {
			int d = a - prev;

			if (d < 0) {
				d += ANGLE_COUNTS;          /* rev8: forward wrap */
			}
			r->delta_err[i] = (int16_t)(d - ENC_60_ELEC);
		}
		prev = a;
		/* rev8 includes step 0 (error 0) in min/max */
		if (r->delta_err[i] > r->max_err) {
			r->max_err = r->delta_err[i];
		}
		if (r->delta_err[i] < r->min_err) {
			r->min_err = r->delta_err[i];
		}
		printk("  step %2d  axis %d  angle %5d  step error %+5d\n", i, (i % 6) + 1, a,
		       r->delta_err[i]);
	}

	/* 3. outputs off (rev8 TurnOffAllChannels) */
	motor_pwm_outputs(false);
	all_phases(PHASE_OFF);
	motor_pwm_set_duty_counts(0U);

	if (ret == 0) {
		r->avg_err = (int16_t)((r->max_err + r->min_err) / 2);
		r->enc_index = (int16_t)wrap14(r->angle[0] + r->avg_err);
		r->zero_offset = (uint16_t)wrap14(r->enc_index + EMPIRICAL_OFFSET);
		r->worst_err = (int16_t)MAX(r->max_err, -r->min_err);
		r->ok = r->worst_err <= STEP_ERR_LIMIT;
		r->done = true;
		last = *r;
	}

	restore_encoder(stored_zero());
	return ret;
}

const struct enc_calib_result *enc_calib_last(void)
{
	return &last;
}

int enc_calib_save(uint16_t zero_offset)
{
	const struct device *const eeprom = DEVICE_DT_GET(DT_ALIAS(eeprom_0));
	uint8_t b[2] = { (uint8_t)(zero_offset >> 8), (uint8_t)zero_offset };   /* big-endian, as rev8 */
	uint8_t back[2];

	if (zero_offset >= ANGLE_COUNTS) {
		return -EINVAL;
	}
	if (sixstep_running()) {
		return -EBUSY;
	}
	int ret = eeprom_write(eeprom, 0x12, b, sizeof(b));   /* rev8 zero-offset address */

	if (ret == 0) {
		ret = eeprom_read(eeprom, 0x12, back, sizeof(back));
	}
	if (ret == 0 && (back[0] != b[0] || back[1] != b[1])) {
		ret = -EIO;
	}
	if (ret == 0) {
		restore_encoder(zero_offset);
	}
	return ret;
}
