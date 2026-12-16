/*
 * Six-step commutation, ported from MotorCode_rev8.
 *
 *   rev8                               here
 *   HAL_TIM_PeriodElapsedCallback      sixstep_on_pwm_update() (TIM1 update,
 *     (TIM1, 20 kHz)                     20 kHz, called from motor_pwm.c)
 *   CalcSector_fromEncoder()           sixstep_sector_of()
 *   sixSectorCommutateCW / CCW()       apply_sector() with the same tables
 *   TIM16 20 ms ramp, ExecRampDuty()   ramp_timer, ramp_step()
 *   sixSectorSetDuty() (0..1499)       motor_pwm_set_duty_counts()
 *
 * Sector boundaries (rev8 sixSector.h):
 *   2048 counts/turn, 5 pole pairs -> 409 counts per electrical turn,
 *   68 counts per sector, sector 1 starts at count 34 (both directions).
 *
 * Phase states (rev8 -> motor_pwm.c):
 *   setCHx(ON)+setCHxN(ON)+PwmMode        = PHASE_PWM (high side switching)
 *   setCHx(OFF)+setCHxN(ON)+ForcedActive  = PHASE_LOW (low side on)
 *   CHx_Off()                             = PHASE_OFF (both off)
 *
 * Like rev8, the phases are only switched while running AND duty > 14
 * counts (about 1 %); otherwise everything is off.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

#include <stm32_ll_tim.h>

#include "sixstep.h"
#include "motor_pwm.h"
#include "analog.h"
#include "app_config.h"

#define ENC_CNTS               2048U
#define ENC_CNTS_PER_POLE_PAIR 409U   /* 2048 / 5 */
#define SECTOR_CNT             68U    /* 409 / 6  */
#define SECTOR1_START          34U    /* rev8 ORIG_SECTOR_START */
#define DUTY_MIN_COUNTS        14U    /* rev8: duty > 14 to commutate */
#define PWM_PERIOD_COUNTS      1500U  /* ARR 1499 + 1 */
#define DUTY_MAX_PCT           95U    /* bootstrap needs some low-side time */
#define RAMP_STEP_MS           20U    /* rev8 ramp_callingTime_ms */

/* Commutation table, rev8 sixSectorCommutateCW(), index = sector 1..6:
 *              phase A     phase B     phase C                      */
static const enum phase_state cw_table[7][MOTOR_PHASES] = {
	[1] = { PHASE_PWM, PHASE_LOW, PHASE_OFF },
	[2] = { PHASE_PWM, PHASE_OFF, PHASE_LOW },
	[3] = { PHASE_OFF, PHASE_PWM, PHASE_LOW },
	[4] = { PHASE_LOW, PHASE_PWM, PHASE_OFF },
	[5] = { PHASE_LOW, PHASE_OFF, PHASE_PWM },
	[6] = { PHASE_OFF, PHASE_LOW, PHASE_PWM },
};
/* rev8 sixSectorCommutateCCW() uses the same 6 patterns shifted by 3
 * sectors: CCW sector 6 = CW 3, 1 = CW 4, 2 = CW 5, 3 = CW 6, 4 = CW 1,
 * 5 = CW 2. */
static uint8_t ccw_to_cw(uint8_t s)
{
	return (uint8_t)(((s + 2U) % 6U) + 1U);
}

/* ---- state shared between the ISR, the ramp timer and the shell ---- */
static volatile bool running;
static volatile int direction;
static volatile uint32_t duty_counts;      /* applied */
static volatile uint8_t sector, prev_sector;
static volatile bool phases_off = true;    /* everything is OFF now */
static volatile uint32_t commutations;

/* ramp (rev8 RampDuty), in counts x 1000 for fractional steps */
static volatile enum ramp_phase ramp_phase = RAMP_IDLE;
static uint32_t target_counts, step_up_x1000, step_down_x1000, duty_x1000;
static uint32_t run_ms_total, run_ms_left;
/* open-loop duty change (rev8 RampDuty RAMP_CHANGE) */
static bool duty_changing;
static uint32_t duty_change_x1000, duty_change_step_x1000, ol_down_steps = 1U;

/* closed loop (rev8 RampRPM + PID), see the end of this file */
static volatile bool closed;
static void speed_sample_1khz(void);
static uint32_t isr_div;

/* speed */
static volatile int32_t rpm;
static uint16_t last_cnt;
static int32_t speed_acc[5];
static int speed_i;

uint8_t sixstep_sector_of(uint16_t enc_count)
{
	uint16_t c = enc_count % ENC_CNTS_PER_POLE_PAIR;

	if (c < SECTOR1_START) {
		return 6;
	}
	uint32_t s = 1U + (c - SECTOR1_START) / SECTOR_CNT;

	return (uint8_t)(s > 6U ? 6U : s);   /* c >= 34 + 5*68 = 374 -> 6 */
}

static void all_off(void)
{
	for (int p = 0; p < MOTOR_PHASES; p++) {
		motor_pwm_set_phase(p, PHASE_OFF);
	}
	phases_off = true;
}

static void apply_sector(uint8_t s)
{
	uint8_t row = (direction == DIR_CW) ? s : ccw_to_cw(s);

	/* the phase that goes OFF first, then LOW, then PWM: a phase never
	 * gets its high side switched on before the others are set */
	for (int pass = 0; pass < 3; pass++) {
		static const enum phase_state order[3] = { PHASE_OFF, PHASE_LOW, PHASE_PWM };

		for (int p = 0; p < MOTOR_PHASES; p++) {
			if (cw_table[row][p] == order[pass]) {
				motor_pwm_set_phase(p, order[pass]);
			}
		}
	}
	phases_off = false;
}

/* Internal stop: outputs off, state reset. Any context. */
static void stop_now(void)
{
	running = false;
	ramp_phase = RAMP_IDLE;
	duty_counts = 0U;
	motor_pwm_outputs(false);
	motor_pwm_set_duty_counts(0U);
	all_off();
}

/* ---------------------------------------------------------------
 * 20 kHz, TIM1 update interrupt (rev8 TIM1 part of
 * HAL_TIM_PeriodElapsedCallback)
 * --------------------------------------------------------------- */
void sixstep_on_pwm_update(void)
{
	uint8_t s = sixstep_sector_of((uint16_t)LL_TIM_GetCounter(TIM2));

	sector = s;
	if (++isr_div >= 20U) {   /* 20 kHz / 20 = 1 kHz, rev8 TIM7 */
		isr_div = 0U;
		speed_sample_1khz();
	}
	if (!running) {
		return;   /* not ours: leave manual "pwm" tests alone */
	}
	if (analog_faults() != 0U) {   /* rev8: errorFlag -> all off */
		stop_now();
		return;
	}
	if (duty_counts <= DUTY_MIN_COUNTS) {
		if (!phases_off) {
			all_off();
			prev_sector = 0;
		}
		return;
	}
	if (s != prev_sector) {
		apply_sector(s);
		prev_sector = s;
		commutations++;
	}
}

/* ---------------------------------------------------------------
 * 20 ms: duty ramp (rev8 ExecRampDuty) and speed measurement
 * --------------------------------------------------------------- */
static void ramp_step(void)
{
	switch (ramp_phase) {
	case RAMP_UP:
		duty_x1000 += step_up_x1000;
		if (duty_x1000 >= target_counts * 1000U) {
			duty_x1000 = target_counts * 1000U;
			ramp_phase = RAMP_STEADY;
			run_ms_left = run_ms_total;
		}
		break;
	case RAMP_STEADY:
		if (duty_changing) {   /* rev8 RAMP_CHANGE */
			if (duty_x1000 < duty_change_x1000) {
				duty_x1000 = MIN(duty_x1000 + duty_change_step_x1000, duty_change_x1000);
			} else {
				duty_x1000 = (duty_x1000 > duty_change_x1000 + duty_change_step_x1000) ?
					     duty_x1000 - duty_change_step_x1000 : duty_change_x1000;
			}
			if (duty_x1000 == duty_change_x1000) {
				duty_changing = false;
				run_ms_left = run_ms_total;   /* rev8 resets the run timer */
			}
		} else if (run_ms_total != 0U) {   /* 0 = run until stopped */
			if (run_ms_left <= RAMP_STEP_MS) {
				run_ms_left = 0U;
				ramp_phase = RAMP_DOWN;
			} else {
				run_ms_left -= RAMP_STEP_MS;
			}
		}
		break;
	case RAMP_DOWN:
		if (duty_x1000 <= step_down_x1000) {
			stop_now();   /* rev8 RAMP_OVER -> StopSixSectorObj */
			return;
		}
		duty_x1000 -= step_down_x1000;
		break;
	default:
		return;
	}
	duty_counts = duty_x1000 / 1000U;
	motor_pwm_set_duty_counts(duty_counts);
}

static void measure_speed(void)
{
	uint16_t cnt = (uint16_t)LL_TIM_GetCounter(TIM2);
	int32_t d = (int32_t)cnt - (int32_t)last_cnt;

	last_cnt = cnt;
	/* the index pulse resets the count every turn: wrap to -1024..1023 */
	d = ((d % (int32_t)ENC_CNTS) + (int32_t)ENC_CNTS + 1024) % (int32_t)ENC_CNTS - 1024;
	speed_acc[speed_i] = d;
	speed_i = (speed_i + 1) % (int)ARRAY_SIZE(speed_acc);

	int32_t sum = 0;

	for (int i = 0; i < (int)ARRAY_SIZE(speed_acc); i++) {
		sum += speed_acc[i];
	}
	/* counts per 100 ms -> rpm: x 10 per s x 60 / 2048 */
	rpm = sum * 600 / (int32_t)ENC_CNTS;
}

static void ramp_timer_fn(struct k_timer *t)
{
	ARG_UNUSED(t);
	measure_speed();
	if (running && !closed) {
		ramp_step();          /* open loop: duty ramp (rev8 OPEN_LOOP) */
	} else if (running && closed) {
		extern struct k_sem ctrl_sem;

		k_sem_give(&ctrl_sem);   /* closed loop runs in a thread (float maths) */
	}
}

K_TIMER_DEFINE(ramp_timer, ramp_timer_fn, NULL);

/* ---------------------------------------------------------------
 * Commands
 * --------------------------------------------------------------- */
void sixstep_init(void)
{
	last_cnt = (uint16_t)LL_TIM_GetCounter(TIM2);
	k_timer_start(&ramp_timer, K_MSEC(RAMP_STEP_MS), K_MSEC(RAMP_STEP_MS));
}

int sixstep_start(int dir, uint32_t duty_pct, uint32_t ramp_ms, uint32_t run_ms)
{
	if (running) {
		return -EBUSY;
	}
	if (analog_faults() != 0U) {
		return -EIO;
	}
	if (duty_pct > DUTY_MAX_PCT) {
		duty_pct = DUTY_MAX_PCT;
	}
	uint32_t steps = ramp_ms / RAMP_STEP_MS;

	if (steps == 0U) {
		steps = 1U;   /* rev8: totalSteps = 1 if 0 */
	}

	unsigned int key = irq_lock();

	motor_pwm_set_slow(false);                   /* 20 kHz */
	motor_pwm_outputs(false);
	all_off();
	target_counts = duty_pct * PWM_PERIOD_COUNTS / 100U;
	step_up_x1000 = target_counts * 1000U / steps;
	step_down_x1000 = step_up_x1000;
	ol_down_steps = steps;
	duty_changing = false;
	duty_x1000 = 0U;
	duty_counts = 0U;
	motor_pwm_set_duty_counts(0U);
	run_ms_total = run_ms;
	run_ms_left = run_ms;
	direction = dir;
	prev_sector = 0;                             /* rev8: forces the first sector */
	commutations = 0U;
	closed = false;
	ramp_phase = RAMP_UP;
	running = true;
	motor_pwm_outputs(true);                     /* MOE: phases are all OFF now */
	irq_unlock(key);
	return 0;
}

void sixstep_stop(void)
{
	unsigned int key = irq_lock();

	if (running && ramp_phase != RAMP_DOWN) {
		step_down_x1000 = (step_down_x1000 == 0U) ? 1000U : step_down_x1000;
		ramp_phase = RAMP_DOWN;
	}
	irq_unlock(key);
}

void sixstep_kill(void)
{
	unsigned int key = irq_lock();

	stop_now();
	irq_unlock(key);
}

bool sixstep_running(void)
{
	return running;
}

void sixstep_get_status(struct sixstep_status *s)
{
	s->running = running;
	s->phase = ramp_phase;
	s->dir = direction;
	s->duty_counts = duty_counts;
	s->target_counts = target_counts;
	s->sector = sector;
	s->enc_count = (uint16_t)LL_TIM_GetCounter(TIM2);
	s->rpm = rpm;
	s->run_left_ms = run_ms_left;
	s->commutations = commutations;
	s->closed = closed;
}

/* ===============================================================
 * Closed-loop speed control, ported from MotorCode_rev8
 * =============================================================== */

/* ---- speed measurement, rev8 EncSpeed.c ----
 * Every 1 ms: encoder counts moved in the commanded direction; the sum
 * over the last 16 ms gives the speed.
 *   rpm = counts_16ms x 60 / (2048 x 0.016 s) = counts x 1.83
 *   s16 = rpm x 32 = counts x 58.59 (rev8 CNTS_TO_RPM / CNTS_TO_S16)  */
#define SPEED_BUF 16
static uint16_t spd_prev;
static uint16_t spd_buf[SPEED_BUF];
static uint8_t spd_idx;
static volatile uint32_t spd_total;   /* counts in the last 16 ms */

static void speed_sample_1khz(void)
{
	uint16_t cnt = (uint16_t)LL_TIM_GetCounter(TIM2);
	int32_t d = (int32_t)cnt - (int32_t)spd_prev;

	spd_prev = cnt;
	d = ((d % (int32_t)ENC_CNTS) + (int32_t)ENC_CNTS + 1024) % (int32_t)ENC_CNTS - 1024;
	if (direction == DIR_CCW) {
		d = -d;
	}
	if (d < 0) {
		d = 0;   /* moving against the command: rev8 counts it as 0 */
	}
	spd_total = spd_total - spd_buf[spd_idx] + (uint32_t)d;
	spd_buf[spd_idx] = (uint16_t)d;
	spd_idx = (uint8_t)((spd_idx + 1U) % SPEED_BUF);
}

/* ---- PID, rev8 PID.c ---- */
#define RPM_TO_S16      32.0f   /* rev8 RPM_TO_S16M */
#define TRACK_ERR_RPM   100.0f  /* rev8: fabs(PID.errorF) > 100 -> error */
#define KI_LIMIT        32000.0f

static struct speed_gains gains;
static float ff_constant;            /* rev8 FF_constant */
static struct speed_status sst;      /* written by the control thread */
static float rpm_step_up, rpm_step_down, rpm_step_change, rpm_change_target;
static bool changing;
static uint32_t ramp_steps;   /* ramp-up/down length in 20 ms steps */

static void pid_reset(void)
{
	sst.ki_term = 0.0f;
	sst.kp_term = 0.0f;
	sst.ff_term = 0U;
	sst.pwm = 0;
	sst.anti_windup = false;
	sst.err_rpm = 0.0f;
}

void sixstep_get_gains(struct speed_gains *g)
{
	*g = gains;
}

void sixstep_set_gains(const struct speed_gains *g)
{
	gains = *g;
	/* rev8 setupPID: FF_constant = FF_percent x 10 / 32000 */
	ff_constant = (float)gains.ff_percent * 10.0f / 32000.0f;
}

static void load_gains(void)
{
	struct rev8_settings r;
	struct speed_gains g;

	if (config_rev8_read(&r) == 0 && r.pid_ok) {
		g.kp = r.kp;
		g.ki = r.ki;
		g.ff_percent = r.ff_percent;
		g.start_offset = r.start_offset;
	} else {
		/* rev8 main(): invalid PID block -> these defaults (also written
		 * to the EEPROM by main.c, as rev8 does) */
		g.kp = 0.023f;
		g.ki = 0.001f;
		g.ff_percent = 60U;
		g.start_offset = 0U;
	}
	sixstep_set_gains(&g);
}

/* One 20 ms step: rev8 ExecRampRPM() + ExecPID() + sixSectorSetDuty() */
static void control_step(void)
{
	uint32_t max_pwm = PWM_PERIOD_COUNTS * DUTY_MAX_PCT / 100U;

	/* 1. ramp the target */
	switch (ramp_phase) {
	case RAMP_UP:
		sst.target_rpm += rpm_step_up;
		if (sst.target_rpm >= (float)sst.final_rpm) {
			sst.target_rpm = (float)sst.final_rpm;
			ramp_phase = RAMP_STEADY;
			run_ms_left = run_ms_total;
		}
		break;
	case RAMP_STEADY:
		if (changing) {   /* rev8 RAMP_CHANGE */
			if (sst.target_rpm < rpm_change_target) {
				sst.target_rpm += rpm_step_change;
				if (sst.target_rpm >= rpm_change_target) {
					sst.target_rpm = rpm_change_target;
					changing = false;
					run_ms_left = run_ms_total;   /* rev8 resets the run timer */
				}
			} else {
				sst.target_rpm -= rpm_step_change;
				if (sst.target_rpm <= rpm_change_target) {
					sst.target_rpm = rpm_change_target;
					changing = false;
					run_ms_left = run_ms_total;   /* rev8 resets the run timer */
				}
			}
		} else if (run_ms_total != 0U) {
			if (run_ms_left <= RAMP_STEP_MS) {
				run_ms_left = 0U;
				ramp_phase = RAMP_DOWN;
			} else {
				run_ms_left -= RAMP_STEP_MS;
			}
		}
		break;
	case RAMP_DOWN:
		sst.target_rpm -= rpm_step_down;
		if (sst.target_rpm <= 0.0f) {
			unsigned int key = irq_lock();

			stop_now();          /* rev8 RAMP_OVER -> StopSixSectorObj */
			irq_unlock(key);
			sst.target_rpm = 0.0f;
			pid_reset();
			return;
		}
		break;
	default:
		return;
	}

	/* 2. PID (same maths and units as rev8) */
	uint32_t total = spd_total;
	int32_t speed_s16 = (int32_t)(total * 5859U / 100U);
	int32_t target_s16 = (int32_t)(sst.target_rpm * RPM_TO_S16);
	int16_t err_s16 = (int16_t)(target_s16 - speed_s16);

	sst.speed_rpm = (float)total * 1.83f;
	sst.err_rpm = sst.target_rpm - sst.speed_rpm;
	sst.kp_term = (float)err_s16 * gains.kp;

	float ki_new = sst.ki_term + (float)err_s16 * gains.ki;

	if (ki_new > KI_LIMIT || ki_new < -KI_LIMIT || sst.pwm >= (int32_t)max_pwm) {
		sst.anti_windup = true;     /* stop integrating */
	} else {
		sst.ki_term = ki_new;
		sst.anti_windup = false;
	}
	sst.ff_term = (uint16_t)((float)target_s16 * ff_constant);

	int32_t pwm = (int32_t)sst.ff_term + (int32_t)sst.kp_term + (int32_t)(int16_t)sst.ki_term +
		      (int32_t)gains.start_offset;

	if (pwm > (int32_t)max_pwm) {
		pwm = (int32_t)max_pwm;
	}
	if (pwm < 0) {
		pwm = 0;
	}
	sst.pwm = pwm;

	/* rev8: tracking error -> error flag (all PWM off) */
	if (sst.err_rpm > TRACK_ERR_RPM || sst.err_rpm < -TRACK_ERR_RPM) {
		analog_raise_fault(FAULT_TRACK);
		return;   /* the TIM1 interrupt stops everything */
	}

	/* 3. apply (rev8 sixSectorSetDuty) */
	duty_counts = (uint32_t)pwm;
	motor_pwm_set_duty_counts((uint32_t)pwm);
}

K_SEM_DEFINE(ctrl_sem, 0, 1);

static void control_thread(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);

	load_gains();
	while (1) {
		k_sem_take(&ctrl_sem, K_FOREVER);
		if (running && closed) {
			control_step();
		}
	}
}

/* High priority (2): the 20 ms loop must not wait behind the shell */
K_THREAD_DEFINE(speed_ctrl, 1024, control_thread, NULL, NULL, NULL, 2, K_FP_REGS, 0);

int sixstep_start_speed(int dir, uint32_t target, uint32_t ramp_ms, uint32_t down_ms,
			uint32_t run_ms)
{
	if (running) {
		return -EBUSY;
	}
	if (analog_faults() != 0U) {
		return -EIO;
	}
	if (target > SPEED_MAX_RPM) {
		target = SPEED_MAX_RPM;
	}
	uint32_t steps = ramp_ms / RAMP_STEP_MS;

	if (steps == 0U) {
		steps = 1U;
	}
	uint32_t down_steps = down_ms / RAMP_STEP_MS;

	if (down_steps == 0U) {
		down_steps = 1U;
	}

	unsigned int key = irq_lock();

	motor_pwm_set_slow(false);
	motor_pwm_outputs(false);
	all_off();
	pid_reset();
	sst.final_rpm = target;
	sst.target_rpm = 0.0f;
	rpm_step_up = (float)target / (float)steps;     /* rev8 dRPM_F_RU */
	rpm_step_down = (float)target / (float)down_steps;   /* rev8 dRPM_F_RD */
	ramp_steps = down_steps;
	changing = false;
	duty_counts = 0U;
	motor_pwm_set_duty_counts(0U);
	run_ms_total = run_ms;
	run_ms_left = run_ms;
	direction = dir;
	memset(spd_buf, 0, sizeof(spd_buf));
	spd_total = 0U;
	spd_prev = (uint16_t)LL_TIM_GetCounter(TIM2);
	prev_sector = 0;
	commutations = 0U;
	closed = true;
	ramp_phase = RAMP_UP;
	running = true;
	motor_pwm_outputs(true);
	irq_unlock(key);
	return 0;
}

int sixstep_change_speed(uint32_t target, uint32_t ramp_ms, bool any_phase)
{
	if (!running) {
		return -ENOTCONN;      /* motor is not running            */
	}
	if (!closed) {
		return -EPERM;         /* open-loop (duty) run            */
	}
	if (ramp_phase == RAMP_UP && !any_phase) {
		return -EAGAIN;        /* still ramping up to the target  */
	}
	if (ramp_phase != RAMP_STEADY && ramp_phase != RAMP_UP && !any_phase) {
		return -ETIMEDOUT;     /* hold time over, ramping down    */
	}
	if (target > SPEED_MAX_RPM) {
		target = SPEED_MAX_RPM;
	}
	uint32_t steps = ramp_ms / RAMP_STEP_MS;

	if (steps == 0U) {
		steps = 1U;
	}
	float delta = (float)target - sst.target_rpm;

	if (delta < 0.0f) {
		delta = -delta;
	}
	unsigned int key = irq_lock();

	rpm_change_target = (float)target;      /* rev8 ChangeRPM() */
	rpm_step_change = delta / (float)steps;
	sst.final_rpm = target;
	/* rev8 Recalculate_RampRPM_RampRates: same ramp-down time, new target */
	rpm_step_down = (float)(target ? target : 1U) / (float)ramp_steps;
	changing = true;
	ramp_phase = RAMP_STEADY;   /* rev8: rampPhase = RAMP_CHANGE from any phase */
	irq_unlock(key);
	return 0;
}

/* rev8 ChangeDuty() + Recalculate_RampDuty_RampRates(), open loop */
int sixstep_change_duty(uint32_t counts, uint32_t ramp_ms)
{
	if (!running) {
		return -ENOTCONN;
	}
	if (closed) {
		return -EPERM;
	}
	counts = MIN(counts, PWM_PERIOD_COUNTS * DUTY_MAX_PCT / 100U);
	uint32_t steps = MAX(ramp_ms / RAMP_STEP_MS, 1U);
	uint32_t now = duty_x1000;
	uint32_t want = counts * 1000U;
	uint32_t delta = (want > now) ? want - now : now - want;

	unsigned int key = irq_lock();

	duty_change_x1000 = want;
	duty_change_step_x1000 = MAX(delta / steps, 1U);
	target_counts = counts;
	step_up_x1000 = counts * 1000U / ol_down_steps;
	step_down_x1000 = MAX(step_up_x1000, 1U);
	duty_changing = true;
	ramp_phase = RAMP_STEADY;
	irq_unlock(key);
	return 0;
}

void sixstep_get_speed_status(struct speed_status *s)
{
	*s = sst;
	if (!running || !closed) {
		/* Not in closed loop: the PID values are left over from the last
		 * run (they reset at the next start), so show zeros instead. */
		memset(s, 0, sizeof(*s));
		s->speed_rpm = (float)spd_total * 1.83f;
	}
}
