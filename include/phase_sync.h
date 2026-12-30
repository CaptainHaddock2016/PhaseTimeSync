/*
 * Copyright (c) 2026 Abram Daniels
 * SPDX-License-Identifier: MIT
 */
#ifndef PHASE_SYNC_H
#define PHASE_SYNC_H

#include <zephyr/bluetooth/conn.h>

#include "cs_phase_log.h"

/* master only: open the data channel that sends its phases to the receiver */
int phase_sync_connect(struct bt_conn *conn);

/* both boards: a sweep has ended, last tone at `ticks` (see cs_step_time.h) */
void phase_sync_sweep(const struct cs_phase_log_record *rec, uint32_t ticks);

void phase_sync_disconnected(void);

/* master only: milliseconds until its next pulse */
int32_t phase_sync_pulse_ms(void);

#endif
