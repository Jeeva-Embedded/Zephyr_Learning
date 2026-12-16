/*
 * Six-step (trapezoidal) commutation from the encoder, open-loop duty
 * ramp. Ported from MotorCode_rev8 sixSector.c and RampDuty.c.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef SIXSTEP_H_
#define SIXSTEP_H_

#include <stdbool.h>
#include <stdint.h>

#define DIR_CW   0   /* rev8 Constants.h: CW = 0  */
#define DIR_CCW  1   /*                   CCW = 1 */

enum ramp_phase { RAMP_IDLE, RAMP_UP, RAMP_STEADY, RAMP_DOWN };

struct sixstep_status {
	bool running;
	enum ramp_phase phase;
	int dir;
	uint32_t duty_counts;      /* applied compare value, 0..1499       */
	uint32_t target_counts;
	uint8_t sector;            /* 1..6 (from the encoder)              */
	uint16_t enc_count;        /* TIM2 count                           */
	int32_t rpm;               /* measured speed, + = counting up      */
	uint32_t run_left_ms;      /* time left in the steady phase        */
	uint32_t commutations;     /* sector changes applied while running */
	bool closed;               /* closed-loop speed control active     */
};

void sixstep_init(void);

/* Called by the TIM1 update interrupt (20 kHz), from motor_pwm.c */
void sixstep_on_pwm_update(void);

/* Start: ramp duty from 0 to duty_pct in ramp_ms, hold for run_ms
 * (0 = until stopped), then ramp down in ramp_ms and stop.
 * Refused (-EBUSY / -EIO) if already running or a fault is active. */
int sixstep_start(int dir, uint32_t duty_pct, uint32_t ramp_ms, uint32_t run_ms);

/* Ramp down and stop */
void sixstep_stop(void);

/* Immediate stop: outputs off now */
void sixstep_kill(void);

bool sixstep_running(void);

void sixstep_get_status(struct sixstep_status *s);

/* Sector (1..6) for a TIM2 count, rev8 CalcSector_fromEncoder() */
uint8_t sixstep_sector_of(uint16_t enc_count);

/* ---- closed-loop speed control (rev8 RampRPM.c + PID.c + EncSpeed.c) ---- */

#define SPEED_MAX_RPM 2000   /* rev8 MAXRPM */

/* rev8 PID settings (EEPROM 0x02.. or rev8 defaults) */
struct speed_gains {
	float kp, ki;              /* per rpm x 32 ("s16") error         */
	uint16_t ff_percent;       /* feed-forward, % (rev8 FF_percent)  */
	uint16_t start_offset;     /* added to the duty (rev8 startOffset) */
};

struct speed_status {
	float target_rpm;          /* ramped target (rev8 instTargetRPM_F) */
	uint32_t final_rpm;
	float speed_rpm;           /* rev8 speedRPM (16 ms window)        */
	float err_rpm;
	float kp_term, ki_term;
	uint16_t ff_term;
	int32_t pwm;               /* PID output, 0..1425 counts          */
	bool anti_windup;
};

/* Start closed loop: ramp the target from 0 to rpm in ramp_ms, hold for
 * run_ms (0 = until stopped), ramp down in down_ms, stop. */
int sixstep_start_speed(int dir, uint32_t rpm, uint32_t ramp_ms, uint32_t down_ms,
			uint32_t run_ms);

/* Change the target while running (ramps there in ramp_ms).
 * Returns 0, or -ENOTCONN (not running), -EPERM (open-loop run),
 * -EAGAIN (still ramping up), -ETIMEDOUT (hold time over, ramping down). */
int sixstep_change_speed(uint32_t rpm, uint32_t ramp_ms, bool any_phase);

/* any_phase = true (CAN, as rev8): also during ramp up or ramp down.
 * Open loop: change the duty (counts 0..1425) over ramp_ms (rev8 ChangeDuty).
 * Returns 0, -ENOTCONN (not running), -EPERM (closed-loop run). */
int sixstep_change_duty(uint32_t counts, uint32_t ramp_ms);

void sixstep_get_gains(struct speed_gains *g);
void sixstep_set_gains(const struct speed_gains *g);
void sixstep_get_speed_status(struct speed_status *s);

#endif /* SIXSTEP_H_ */
