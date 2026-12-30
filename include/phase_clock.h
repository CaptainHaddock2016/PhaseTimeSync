/*
 * Copyright (c) 2026 Abram Daniels
 * SPDX-License-Identifier: MIT
 */
/* lock the receiver's crystal to the master's using Channel Sounding phases
 *
 *  ticks of a free-running 16 MHz timer on each board (62.5 ns). the timers
 * run from the crystals, so moving the receiver's crystal moves its timer along with it
 *
 */
#ifndef PHASE_CLOCK_H
#define PHASE_CLOCK_H

#include <stdbool.h>
#include <stdint.h>

#define PHASE_TICKS_PER_MS 16000
#define PHASE_TICK_NS 62.5
#define PHASE_SWEEP_TICKS (200 * PHASE_TICKS_PER_MS) /* from one sweep to the next */
#define PHASE_MAX_POINTS 80
#define PHASE_NUM_CODES 64 /* crystal load capacitor settings */
#define PHASE_HISTORY 64
#define PHASE_SETTLED 10

/* the master starts this many sweeps, then swaps roles after every few */
#define PHASE_FIRST_SWEEPS 24
#define PHASE_SWEEPS_PER_ROLE 9
#define PHASE_ROLE_SWAPS 4 /* even, so the master ends as the initiator */

/* then it gives the receiver time to lock, and after that swaps roles after this many */
#define PHASE_LOCK_SWEEPS 100
#define PHASE_SWEEPS_PER_CHECK 25

struct phase_point {
	uint8_t step;
	uint8_t channel;
	uint16_t turns; /* reflector's phase minus the initiator's, in 1/65536 turn */
};

struct phase_sweep {
	bool master_initiated;
	uint8_t count;
	uint32_t master_ticks; /* when the last tone ended, on each board's timer */
	uint32_t local_ticks;
	struct phase_point points[PHASE_MAX_POINTS];
};

struct phase_measurement {
	bool master_initiated;
	uint32_t local_ticks;
	double raw_ns;   /* initiator's clock minus the reflector's, plus the fixed delay */
	float rate_ppm;  /* master's clock rate minus the receiver's */
	float coherence; /* 1 = perfect fit */
};

enum phase_stage {
	PHASE_ROLES,
	PHASE_CODES,
	PHASE_LOCKED,
};

struct phase_clock {
	enum phase_stage stage;
	uint8_t code; /* load capacitor setting to apply */
	uint32_t code_at; /* when it was last changed, while calibrating */
	bool code_changed;
	uint8_t misfits;

	/* what to expect from the next sweep */
	bool rate_known;
	float rate_ppm;
	float rate_span;
	bool centred; /* the crystals are roughly matched */
	bool coarse_valid;
	bool coarse_role;
	int32_t coarse_ticks;
	uint32_t coarse_at;

	/* calibration */
	struct phase_measurement history[PHASE_HISTORY];
	uint8_t history_count;
	uint8_t swaps;
	double delay_ns;                  /* fixed delay, swapping roles cancels it */
	float code_rate[PHASE_NUM_CODES]; /* ppm at each setting */
	uint8_t code_low;                 /* measured settings: code_low to code_high */
	uint8_t code_high;

	/* before the lock: a rough estimate for an early pulse */
	struct {
		bool valid;
		double offset_ns; /* master minus receiver, at `at` */
		float rate_ppm;
		uint32_t at;
	} rough;

	/* locked: master ticks = local ticks + tick_offset, off by error_ns */
	int32_t tick_offset;
	float error_ns;
	float rate_trim; /* ppm, added to every code_rate */
	float bias_ns;   /* error on purpose, for tests */
	uint32_t updated_at;
	uint8_t previous_code;
	uint32_t pulse_at;
	uint32_t hold_start; /* don't touch the crystal during a sweep */
	uint32_t hold_end;
	bool second_half;
	uint8_t second_code;
	uint32_t second_wake;
	struct {
		uint32_t at;
		float error_ns;
		float rate_ppm;
	} held;
	float residual_ns; /* latest measurement minus prediction */
	float last_residual_ns; /* the one before, for the PID's D term */
	uint32_t residual_at;
	bool residual_known;
	bool master_initiated; /* the latest sweep that was used */
	uint32_t delay_checks; /* role swaps since the lock, each corrects delay_ns */
	uint8_t rejected;
	uint8_t settled; /* good predictions in a row, at most PHASE_SETTLED */
};

void phase_clock_init(struct phase_clock *clock, uint8_t base_code);

/* slow (up to about 0.1 s). returns false if the sweep is unusable */
bool phase_clock_measure(struct phase_clock *clock, const struct phase_sweep *sweep,
			 struct phase_measurement *out);

/* fast. `now` is the local time a new setting is applied at
 * once locked, interrupts that call the functions below must be off
 * returns true if the measurement was used */
bool phase_clock_update(struct phase_clock *clock, const struct phase_measurement *m, uint32_t now);

/* fast. improves the rough estimate
 * call after every sweep and before phase_clock_update
 * m = NULL if the sweep was unusable, the timers alone still help */
void phase_clock_rough(struct phase_clock *clock, const struct phase_sweep *sweep,
		       const struct phase_measurement *m);

/* the local tick closest to a tick of the master's timer. needs the lock or rough.valid */
uint32_t phase_clock_local(const struct phase_clock *clock, uint32_t master_ticks);

/* expected error of a pulse at local_ticks that belongs at master_ticks */
float phase_clock_pulse_error(const struct phase_clock *clock, uint32_t master_ticks,
			      uint32_t local_ticks);

/* call when a sweep has just ended, so it knows when to expect the next one */
void phase_clock_sweep_ended(struct phase_clock *clock, uint32_t local_ticks);

/* while locked: returns the capacitor setting to apply now and when to call again */
uint8_t phase_clock_step(struct phase_clock *clock, uint32_t now, uint32_t *wake);

/* call when that setting has been applied, a little later than `now`
 * the delay isn't the same each time, and ignoring it would look like extra drift */
void phase_clock_applied(struct phase_clock *clock, uint32_t at);

/* while locked: expected clock error at `at`, if the setting stays as it is */
float phase_clock_error_at(const struct phase_clock *clock, uint32_t at);

#endif /* PHASE_CLOCK_H */
