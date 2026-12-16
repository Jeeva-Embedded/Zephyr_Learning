/*
 * TIM2 in encoder mode: counts the AS5047D A/B pulses (PA0/PA1),
 * index pulse on PA2 resets the count. Ported from MotorCode_rev8.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ENCODER_TIM2_H_
#define ENCODER_TIM2_H_

#include <stdint.h>

/* Counts per mechanical turn on A/B (AS5047D ABIBIN=1, ABIRES=0, x4) */
#define ENC_COUNTS 2048U

/* Set up TIM2 + the index interrupt, counter preset to start_count */
int enc_tim2_init(uint32_t start_count);

/* Current count (0..2048, see ARR note in encoder_tim2.c) */
uint32_t enc_tim2_count(void);

/* Load a new count (e.g. from an averaged SPI angle) */
void enc_tim2_set(uint32_t count);

/* 1 if the last movement counted down, 0 if up */
int enc_tim2_dir_down(void);

/* Number of index pulses since boot */
uint32_t enc_tim2_index_count(void);

#endif /* ENCODER_TIM2_H_ */
