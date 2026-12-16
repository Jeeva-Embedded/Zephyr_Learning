/*
 * TIM1 3-phase PWM for the IRS2003 gate drivers (LL drivers, no Zephyr PWM API).
 *
 *   Phase A = TIM1_CH1 (PA8, HIN) + TIM1_CH1N (PB13, LIN-bar)
 *   Phase B = TIM1_CH2 (PA9, HIN) + TIM1_CH2N (PB14, LIN-bar)
 *   Phase C = TIM1_CH3 (PA10, HIN) + TIM1_CH3N (PB15, LIN-bar)
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef MOTOR_PWM_H_
#define MOTOR_PWM_H_

#include <stdbool.h>
#include <stdint.h>

#define MOTOR_PHASES 3

/* What one half-bridge does */
enum phase_state {
	PHASE_OFF,   /* both MOSFETs off  (HIN low, LIN-bar high)          */
	PHASE_LOW,   /* low MOSFET on     (HIN low, LIN-bar low)           */
	PHASE_PWM,   /* high/low complementary PWM with 600 ns dead time   */
};

/* Set up TIM1 and the six pins. Outputs start disabled (MOE = 0),
 * every phase OFF, all six pins actively driven to "MOSFETs off". */
int motor_pwm_init(void);

/* Main output enable (MOE). false = every pin to its safe idle level
 * at once, whatever the phases are set to. */
void motor_pwm_outputs(bool enable);
bool motor_pwm_outputs_enabled(void);

/* Emergency stop: outputs off and every phase back to OFF */
void motor_pwm_stop(void);

void motor_pwm_set_phase(int phase, enum phase_state state);
enum phase_state motor_pwm_get_phase(int phase);

/* Duty cycle of the PWM phases, 0..100 % */
void motor_pwm_set_duty(uint32_t percent);

/* Duty in timer counts (0..1499 at 20 kHz), capped at 95 %; ISR-safe */
void motor_pwm_set_duty_counts(uint32_t counts);
uint32_t motor_pwm_get_duty(void);

/* false = 20 kHz (normal), true = 1 Hz (test: slow enough for a multimeter) */
void motor_pwm_set_slow(bool slow);
bool motor_pwm_is_slow(void);

/* Number of TIM1 update interrupts since boot */
uint32_t motor_pwm_isr_count(void);

/* Read the six gate-driver input pins: bit 0..2 = HIN A..C, bit 3..5 = LIN-bar A..C */
uint32_t motor_pwm_read_pins(void);

/* Diagnostic for the LIN-bar pins PB13..PB15, outputs must be off.
 * result bit 0 = reads high floating, bit 1 = high with internal pull-up,
 * bit 2 = high when driven high. Returns 0 or -EBUSY. */
int motor_pwm_lin_pintest(uint8_t result[MOTOR_PHASES]);

/* Print the TIM1 and GPIO registers */
void motor_pwm_print_regs(void);

#endif /* MOTOR_PWM_H_ */
