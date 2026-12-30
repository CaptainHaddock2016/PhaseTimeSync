/*
 * Copyright (c) 2026 Abram Daniels
 * SPDX-License-Identifier: MIT
 */
/* experimental timing math. units are picoseconds */
/* quick experimental unit test */

#ifndef PRECISION_TIME_H
#define PRECISION_TIME_H
#include <stdint.h>

#define PRECISION_PS_PER_US 1000000LL
#define PRECISION_DELAY_UNKNOWN UINT32_MAX

/* relative epochs keep double precision below a picosecond over a 30 s fit
 * hardware backends supply calibrated TX/RX timestamps in picoseconds */
struct precision_clock {
    int64_t master_origin_ps;
    int64_t local_origin_ps;
    int64_t master_anchor_ps;
    int64_t local_anchor_ps;
    double local_per_master;
    int valid;
};

static inline void precision_clock_update(struct precision_clock *clock,
                                         int64_t master_ps, int64_t local_ps)
{
    if (!clock->valid) {
        clock->master_origin_ps = master_ps;
        clock->local_origin_ps = local_ps;
        clock->local_per_master = 1.0;
        clock->valid = 1;
    } else {
        int64_t dm = master_ps - clock->master_origin_ps;
        int64_t dl = local_ps - clock->local_origin_ps;
        if (dm >= 1000000000000LL && dl > 0) {
            clock->local_per_master = (double)dl / (double)dm;
        }
        if (dm >= 30000000000000LL) {
            clock->master_origin_ps = master_ps;
            clock->local_origin_ps = local_ps;
        }
    }
    clock->master_anchor_ps = master_ps;
    clock->local_anchor_ps = local_ps;
}

static inline int64_t precision_clock_predict(const struct precision_clock *clock,
                                            int64_t local_ps)
{
    if (!clock->valid) return local_ps;
    double delta = (double)(local_ps - clock->local_anchor_ps) / clock->local_per_master;
    return clock->master_anchor_ps + (int64_t)(delta >= 0 ? delta + 0.5 : delta - 0.5);
}

static inline int64_t precision_clock_local_deadline(const struct precision_clock *clock,
                                                   int64_t master_ps)
{
    double delta = (double)(master_ps - clock->master_anchor_ps) * clock->local_per_master;
    return clock->local_anchor_ps + (int64_t)(delta >= 0 ? delta + 0.5 : delta - 0.5);
}

/* local receive anchor = master transmit anchor + path delay
 * only use this when the timestamp backend keeps that path delay */
static inline int64_t precision_master_at_receive(int64_t master_tx_ps,
                                                 uint32_t propagation_ps)
{
    return master_tx_ps + (propagation_ps == PRECISION_DELAY_UNKNOWN ?
                          0 : propagation_ps);
}

/* output latency is positive when the pin changes after the compare */
static inline int64_t precision_compare_ps(int64_t receive_anchor_ps,
                                         int64_t presentation_ps,
                                         uint32_t propagation_ps,
                                         int64_t output_latency_ps)
{
    return receive_anchor_ps + presentation_ps - output_latency_ps -
           (propagation_ps == PRECISION_DELAY_UNKNOWN ? 0 : propagation_ps);
}

static inline int64_t precision_round_us(int64_t ps)
{
    return ps >= 0 ? (ps + 500000) / PRECISION_PS_PER_US :
                    -((-ps + 500000) / PRECISION_PS_PER_US);
}
#endif
