/*
 * Copyright (c) 2026 Abram Daniels
 * SPDX-License-Identifier: MIT
 */
#ifndef CS_STEP_TIME_H
#define CS_STEP_TIME_H

#include <stdint.h>

/* 16 MHz, 32 bits
 * compare channel 0 is taken, src/phase_sync.c uses the others
 */
#define STEP_TIMER NRF_TIMER21
#define STEP_TIMER_IRQN TIMER21_IRQn

int cs_step_time_init(void);

/* when the latest Channel Sounding tone ended, in ticks of 62.5 ns */
uint32_t cs_step_time_get(void);

#endif
