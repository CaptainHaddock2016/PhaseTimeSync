/*
 * Copyright (c) 2026 Abram Daniels
 * SPDX-License-Identifier: MIT
 */
/* host model tests, same compensation functions as the firmware
 * cc -std=c11 -Wall -Wextra -Werror -Iinclude tests/precision_sim.c -o /tmp/precision_sim
 */
#include <assert.h>
#include <stdio.h>
#include "precision_time.h"

int main(void)
{
    const int64_t tx = 1000000000000LL;
    const int64_t offset = 2000000000000LL;
    const uint32_t flight = 3336;
    const int64_t presentation = 5000000000LL;
    const int64_t output_latency = 175;
    const int64_t rx = tx + offset + flight;
    int64_t compare = precision_compare_ps(rx, presentation, flight, output_latency);
    int64_t physical_edge = compare - offset + output_latency;
    assert(physical_edge == tx + presentation);
    assert(precision_master_at_receive(tx, flight) == tx + flight);
    assert(precision_compare_ps(rx, presentation, PRECISION_DELAY_UNKNOWN, 0)
           == rx + presentation);
    assert(precision_round_us(1499999) == 1);
    assert(precision_round_us(1500000) == 2);
    assert(precision_round_us(-1500000) == -2);

    /* a known ranging bias has to show up as timing error, not disappear in the fit */
    int64_t biased = precision_compare_ps(rx, presentation, flight + 2000, output_latency);
    assert(biased - compare == -2000);

    /* calibrate a 5~ ppm clock, then predict through 10s*/
    struct precision_clock clock = {0};
    for (int64_t i = 0; i <= 1000; ++i) {
        int64_t master = i * 10000000000LL;
        int64_t local = offset + master + master / 200000;
        precision_clock_update(&clock, master, local);
    }
    int64_t future_master = 20000000000000LL;
    int64_t future_local = offset + future_master + future_master / 200000;
    int64_t prediction = precision_clock_predict(&clock, future_local);
    assert(prediction >= future_master - 1 && prediction <= future_master + 1);
    int64_t scheduled = precision_clock_local_deadline(&clock, future_master);
    assert(scheduled >= future_local - 1 && scheduled <= future_local + 1);
    /* if the oscillator rate changes after calibration, the error is real */
    assert(precision_clock_predict(&clock, future_local + 10000000) > future_master + 9990000);

    /* sweep the timer phase. rounding alone allows half a timer tick of error */
    int64_t worst = 0;
    for (int64_t phase = 0; phase < 1000000; ++phase) {
        int64_t target = compare + phase;
        int64_t error = precision_round_us(target) * 1000000 - target;
        if (error < 0) error = -error;
        if (error > worst) worst = error;
    }
    assert(worst == 500000);
    printf("Ideal calibrated path: 0 ps residual (assumed exact timestamps)\n");
    printf("2 ns ranging bias: 2000 ps residual\n");
    printf("1 us compare quantization: worst single-output error %lld ps\n", (long long)worst);
    puts("PASS. Numerical tests are not hardware accuracy measurements.");
    return 0;
}
