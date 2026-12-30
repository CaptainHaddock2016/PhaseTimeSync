/*
 * Copyright (c) 2026 Abram Daniels
 * SPDX-License-Identifier: MIT
 */
/* the phase math. see phase_clock.h for how it works */

#include <math.h>
#include <string.h>

#include "phase_clock.h"

#define TWO_PI 6.28318531f
#define STEP_S 130e-6f        /* seconds, one tone exchange to the next */
#define BAND_START_MHZ 2402
#define MID_CHANNEL 40
#define MIN_POINTS 40
#define MIN_COHERENCE 0.8f /* real sweeps get 0.97 or more */
#define MAX_MISFITS 3

#define SLOPE_GRID 256        /* offsets to try, covers one phase period (500 ns) */
#define RATE_GRID_PPM 0.012f
#define COARSE_SPAN_PPM 0.3f  /* how far off a drift rate from the timers can be */
#define FINE_SPAN_PPM 0.05f
#define PPM_PER_CODE 1.65f    /* typical, only used to pick which settings to measure */
#define CENTRED_PPM 1.0f

#define SWEEPS_PER_CODE 8
#define SWEEPS_AFTER_LAST_SWAP 8

#define SLOT_TICKS PHASE_TICKS_PER_MS
#define MIN_SWITCH_TICKS 320                           /* 20 us */
#define SWEEP_LEAD_TICKS (12 * PHASE_TICKS_PER_MS)     /* a sweep lasts about 10 ms */
#define SWEEP_TAIL_TICKS (PHASE_TICKS_PER_MS / 2)
#define HOLD_TICKS (SWEEP_LEAD_TICKS + SWEEP_TAIL_TICKS)
#define RECOVERY_TICKS (12 * PHASE_TICKS_PER_MS)
#define NS_PER_PPM_TICK 62.5e-6f

/* PID gains, per sweep
 * residual: how far a sweep's reading is from what the clock predicted
 * P corrects the offset, I corrects the drift rate, D reacts to the change in residual
 *
 * picked with tools/phase_pid_tune.py on three recordings. D is 0 because it didn't
 * help on any of them, it mostly amplifies the noise in the readings
 */
#define GAIN_P 0.6f
#define GAIN_I 0.12f
#define GAIN_D 0.0f
#define DELAY_START_SWAPS 5  /* the first calibration is worth about this many swaps */
#define DELAY_GAIN_MIN 0.05f /* follows a changing delay within a few minutes */
#define MAX_RESIDUAL_NS 5.0f
#define MAX_REJECTED 5
#define SETTLED_NS 1.0f
#define SLIP_NS 10.0 /* way above the noise, way below the 31 and 500 ns slips */
#define MAX_SLIPS 5

/* typical fixed delay of two nRF54L15 DKs with this sweep, used until it's measured
 * varied by less than 0.5 ns between starts. other sweep settings may change it */
#define TYPICAL_DELAY_NS 44937.4
#define TIMERS_NS 150.0 /* the timers alone are rarely off by more than this */

static float clampf(float value, float low, float high)
{
	return value < low ? low : value > high ? high : value;
}

/* least squares: add one row to the normal equations in a[n][n + 1] */
static void normal_add(double a[4][5], int n, const double *row, double y)
{
	for (int i = 0; i < n; i++) {
		for (int j = 0; j < n; j++) {
			a[i][j] += row[i] * row[j];
		}
		a[i][n] += row[i] * y;
	}
}

static bool normal_solve(double a[4][5], int n, double *x)
{
	for (int i = 0; i < n; i++) {
		int pivot = i;

		for (int r = i + 1; r < n; r++) {
			if (fabs(a[r][i]) > fabs(a[pivot][i])) {
				pivot = r;
			}
		}
		if (fabs(a[pivot][i]) < 1e-12) {
			return false;
		}
		for (int c = 0; c <= n; c++) {
			double swap = a[i][c];

			a[i][c] = a[pivot][c];
			a[pivot][c] = swap;
		}
		for (int r = 0; r < n; r++) {
			double factor = a[r][i] / a[i][i];

			for (int c = i; r != i && c <= n; c++) {
				a[r][c] -= factor * a[i][c];
			}
		}
	}
	for (int i = 0; i < n; i++) {
		x[i] = a[i][n] / a[i][i];
	}
	return true;
}

/*
 * if the initiator's clock leads the reflector's by d microseconds, the phase
 * difference is 2 * f * d turns (f in MHz)
 * d = offset + rate * time, so this gives both the slope across channels and
 * the change from step to step
 */
struct fit {
	float middle_step;
	float slope; /* turns per MHz at the middle step */
	float rate;  /* ppm */
	float coherence;
};

/* turns per ppm of drift, relative to the middle step */
static float drift_turns(const struct phase_point *p, float middle_step)
{
	return 2 * STEP_S * (BAND_START_MHZ + p->channel) * (p->step - middle_step);
}

static void fit_phases(const struct phase_point *points, int count, float rate, float span,
		       struct fit *fit)
{
	static float re[PHASE_MAX_POINTS], im[PHASE_MAX_POINTS];
	static float turn_re[PHASE_MAX_POINTS], turn_im[PHASE_MAX_POINTS];
	float best = -1;
	int middle = 0;

	for (int i = 0; i < count; i++) {
		float angle = TWO_PI / SLOPE_GRID * (points[i].channel - MID_CHANNEL);

		middle += points[i].step;
		turn_re[i] = cosf(angle);
		turn_im[i] = -sinf(angle);
	}
	fit->middle_step = (float)middle / count;

	int rates = (int)(span / RATE_GRID_PPM) + 1;

	for (int r = -rates; r <= rates; r++) {
		float try_rate = rate + r * RATE_GRID_PPM;

		for (int i = 0; i < count; i++) {
			float turns = points[i].turns / 65536.0f -
				      try_rate * drift_turns(&points[i], fit->middle_step) +
				      0.5f * (points[i].channel - MID_CHANNEL);
			float angle = TWO_PI * (turns - floorf(turns));

			re[i] = cosf(angle);
			im[i] = sinf(angle);
		}
		for (int s = 0; s < SLOPE_GRID; s++) {
			float sum_re = 0;
			float sum_im = 0;

			for (int i = 0; i < count; i++) {
				float x = re[i];

				sum_re += x;
				sum_im += im[i];
				re[i] = x * turn_re[i] - im[i] * turn_im[i];
				im[i] = x * turn_im[i] + im[i] * turn_re[i];
			}

			float power = sum_re * sum_re + sum_im * sum_im;

			if (power > best) {
				best = power;
				fit->rate = try_rate;
				fit->slope = (float)s / SLOPE_GRID - 0.5f;
			}
		}
	}

	/* refine with least squares on the small phases that are left */
	for (int pass = 0; pass < 5; pass++) {
		double a[4][5] = {0};
		double x[3];
		float sum_re = 0;
		float sum_im = 0;

		for (int i = 0; i < count; i++) {
			float turns = points[i].turns / 65536.0f -
				      fit->slope * (points[i].channel - MID_CHANNEL) -
				      fit->rate * drift_turns(&points[i], fit->middle_step);
			float angle = TWO_PI * (turns - floorf(turns));

			re[i] = cosf(angle);
			im[i] = sinf(angle);
			sum_re += re[i];
			sum_im += im[i];
		}

		float size = sqrtf(sum_re * sum_re + sum_im * sum_im);

		fit->coherence = size / count;
		if (size <= 0) {
			return;
		}
		for (int i = 0; i < count; i++) {
			float left = atan2f(im[i] * sum_re - re[i] * sum_im,
					    re[i] * sum_re + im[i] * sum_im) / TWO_PI;
			double row[3] = {1, points[i].channel - MID_CHANNEL,
					 drift_turns(&points[i], fit->middle_step)};

			normal_add(a, 3, row, left);
		}
		if (normal_solve(a, 3, x)) {
			fit->slope += (float)x[1];
			fit->rate += (float)x[2];
		}
	}
}

void phase_clock_init(struct phase_clock *clock, uint8_t base_code)
{
	memset(clock, 0, sizeof(*clock));
	clock->code = base_code;
	clock->delay_ns = TYPICAL_DELAY_NS;
}

bool phase_clock_measure(struct phase_clock *clock, const struct phase_sweep *sweep,
			 struct phase_measurement *out)
{
	int32_t ticks = (int32_t)(sweep->master_ticks - sweep->local_ticks);
	int sign = sweep->master_initiated ? 1 : -1;
	struct fit fit = {0};

	if (sweep->count < MIN_POINTS) {
		return false;
	}

	/* the crystal setting can't have changed since before the sweep */
	if (clock->code_changed) {
		if ((int32_t)(sweep->local_ticks - SWEEP_LEAD_TICKS - clock->code_at) < 0) {
			return false;
		}
		clock->code_changed = false;
	}

	/* first rough drift rate, from the timers alone over about a second */
	if (!clock->rate_known) {
		if (!clock->coarse_valid || clock->coarse_role != sweep->master_initiated) {
			clock->coarse_valid = true;
			clock->coarse_role = sweep->master_initiated;
			clock->coarse_ticks = ticks;
			clock->coarse_at = sweep->local_ticks;
			return false;
		}

		uint32_t elapsed = sweep->local_ticks - clock->coarse_at;

		if (elapsed < 4 * PHASE_SWEEP_TICKS) {
			return false;
		}
		clock->rate_ppm = 1e6f * (ticks - clock->coarse_ticks) / elapsed;
		clock->rate_span = COARSE_SPAN_PPM;
	}

	fit_phases(sweep->points, sweep->count, sign * clock->rate_ppm, clock->rate_span, &fit);
	out->coherence = fit.coherence;
	if (fit.coherence < MIN_COHERENCE) {
		if (clock->stage != PHASE_LOCKED && ++clock->misfits >= MAX_MISFITS) {
			/* our drift rate is wrong, start again from the timers */
			clock->misfits = 0;
			clock->rate_known = false;
			clock->coarse_valid = false;
		}
		return false;
	}
	clock->misfits = 0;

	/* offset at the last tone, since that's the one with a recorded end time */
	float last = sweep->points[sweep->count - 1].step - fit.middle_step;
	float turns = fit.slope + 2 * STEP_S * fit.rate * last;

	/* phases lose the whole turns, so put them back
	 * the radios start within about 100 ns, then drift apart */
	turns -= roundf(turns - 2 * STEP_S * fit.rate * sweep->points[sweep->count - 1].step);
	out->master_initiated = sweep->master_initiated;
	out->local_ticks = sweep->local_ticks;
	out->raw_ns = sign * ticks * PHASE_TICK_NS + (double)turns * 500;
	out->rate_ppm = sign * fit.rate;

	clock->rate_known = true;
	clock->rate_ppm = out->rate_ppm;
	clock->rate_span = FINE_SPAN_PPM;
	return true;
}

static double fit_rows[PHASE_HISTORY][5]; /* the terms, then the value */

/*
 * fit x to fit_rows, but drop the sweeps that came out wrong. otherwise they shift the
 * result without us noticing
 *
 * 500 ns error: the two radios started more than 250 ns apart (rare)
 * 31 ns error (half a tick): on the boards, one of the first sweeps after each start
 */
static bool fit_history(int count, int terms, double *x)
{
	for (int slips = 0; slips <= MAX_SLIPS; slips++) {
		double a[4][5] = {0};
		double worst = 0;
		int worst_at = 0;

		for (int i = 0; i < count; i++) {
			normal_add(a, terms, fit_rows[i], fit_rows[i][terms]);
		}
		if (!normal_solve(a, terms, x)) {
			return false;
		}
		for (int i = 0; i < count; i++) {
			double left = fit_rows[i][terms];

			for (int k = 0; k < terms; k++) {
				left -= fit_rows[i][k] * x[k];
			}
			if (fabs(left) > worst) {
				worst = fabs(left);
				worst_at = i;
			}
		}
		if (worst < SLIP_NS) {
			return true;
		}
		count--;
		memmove(fit_rows[worst_at], fit_rows[count], sizeof(fit_rows[0]));
	}
	return false;
}

/* clock offset, master minus receiver. only rough until the fixed delay is measured */
static double offset_ns(const struct phase_clock *clock, const struct phase_measurement *m)
{
	return m->master_initiated ? m->raw_ns - clock->delay_ns : clock->delay_ns - m->raw_ns;
}

static float seconds_since(const struct phase_measurement *m, const struct phase_measurement *from)
{
	return (int32_t)(m->local_ticks - from->local_ticks) / (1000.0f * PHASE_TICKS_PER_MS);
}

static void set_code(struct phase_clock *clock, int code)
{
	int change;

	code = code < 0 ? 0 : code > PHASE_NUM_CODES - 1 ? PHASE_NUM_CODES - 1 : code;
	change = code - clock->code;
	clock->rate_ppm += PPM_PER_CODE * change;
	clock->rate_span = COARSE_SPAN_PPM;
	/* after a large change, the timers have to find the drift rate again */
	clock->rate_known = change >= -1 && change <= 1;
	clock->coarse_valid = false;
	clock->code = code;
	clock->code_changed = true;
	clock->history_count = 0;
}

static bool roles_update(struct phase_clock *clock, const struct phase_measurement *m)
{
	const struct phase_measurement *first = &clock->history[0];
	int after_swap = 0;

	if (!clock->centred) {
		int change = (int)lroundf(m->rate_ppm / PPM_PER_CODE);

		clock->centred = fabsf(m->rate_ppm) < CENTRED_PPM || change == 0;
		if (!clock->centred) {
			set_code(clock, clock->code - change);
			return true;
		}
	}

	if (clock->history_count == PHASE_HISTORY) {
		clock->history_count = 0;
		clock->swaps = 0;
	}
	if (clock->history_count &&
	    clock->history[clock->history_count - 1].master_initiated != m->master_initiated) {
		clock->swaps++;
	}
	clock->history[clock->history_count++] = *m;
	for (int i = clock->history_count - 1;
	     i >= 0 && clock->history[i].master_initiated == m->master_initiated; i--) {
		after_swap++;
	}
	if (clock->swaps < PHASE_ROLE_SWAPS || after_swap < SWEEPS_AFTER_LAST_SWAP) {
		return true;
	}

	/* raw = +-(offset + rate * t + bend * t^2) + delay */
	double reference = first->master_initiated ? first->raw_ns : -first->raw_ns;
	double x[4];

	for (int i = 0; i < clock->history_count; i++) {
		const struct phase_measurement *h = &clock->history[i];
		double sign = h->master_initiated ? 1 : -1;
		double t = seconds_since(h, first);
		double row[5] = {sign, sign * t, sign * t * t, 1, h->raw_ns - sign * reference};

		memcpy(fit_rows[i], row, sizeof(row));
	}
	if (!fit_history(clock->history_count, 4, x)) {
		clock->history_count = 0;
		clock->swaps = 0;
		return false;
	}
	clock->delay_ns = x[3];

	/* start where the drift should be just below zero */
	clock->stage = PHASE_CODES;
	set_code(clock, clock->rate_ppm > 0 ? clock->code - 1 : clock->code);
	clock->code_low = clock->code_high = clock->code;
	return true;
}

static void lock(struct phase_clock *clock, const struct phase_measurement *m)
{
	double offset = offset_ns(clock, m);

	clock->tick_offset = (int32_t)llround(offset / PHASE_TICK_NS);
	clock->error_ns = (float)(offset - clock->tick_offset * PHASE_TICK_NS);
	clock->updated_at = m->local_ticks;
	clock->rate_trim = 0;
	clock->residual_ns = 0;
	clock->residual_known = false;
	clock->master_initiated = m->master_initiated;
	clock->delay_checks = 0;
	clock->rejected = 0;
	clock->settled = 0;
	clock->second_half = false;
	clock->held.at = m->local_ticks - PHASE_SWEEP_TICKS;
	phase_clock_sweep_ended(clock, m->local_ticks);
	clock->stage = PHASE_LOCKED;
}

static bool codes_update(struct phase_clock *clock, const struct phase_measurement *m)
{
	clock->history[clock->history_count++] = *m;
	if (clock->history_count < SWEEPS_PER_CODE) {
		return true;
	}

	double x[2];
	double reference = offset_ns(clock, &clock->history[0]);

	for (int i = 0; i < clock->history_count; i++) {
		double row[3] = {1, seconds_since(&clock->history[i], &clock->history[0]),
				 offset_ns(clock, &clock->history[i]) - reference};

		memcpy(fit_rows[i], row, sizeof(row));
	}
	if (!fit_history(clock->history_count, 2, x)) {
		clock->history_count = 0;
		return false;
	}
	clock->code_rate[clock->code] = (float)(x[1] / 1000); /* 1 ppm = 1000 ns/s */

	/* measure outwards until we have two settings on each side of zero drift */
	if (clock->code < clock->code_low) {
		clock->code_low = clock->code;
	} else if (clock->code > clock->code_high) {
		clock->code_high = clock->code;
	}

	int below = 0;
	int above = 0;

	for (int code = clock->code_low; code <= clock->code_high; code++) {
		below += clock->code_rate[code] <= 0;
		above += clock->code_rate[code] > 0;
	}
	if (above < 2 && clock->code_high < PHASE_NUM_CODES - 1) {
		set_code(clock, clock->code_high + 1);
	} else if (below < 2 && clock->code_low > 1) {
		set_code(clock, clock->code_low - 1);
	} else if (above && below) {
		lock(clock, m);
	} else {
		return false; /* crystals are too far apart */
	}
	return true;
}

/*
 * the roles just swapped. if delay_ns is wrong by d, readings were off by d one way and
 * are now off by d the other way, so the first residual has 2 * d in it. it also has
 * noise, mostly from the pause in the sweeps, so average over many swaps
 * returns what is left of the residual
 */
static float delay_update(struct phase_clock *clock)
{
	float gain = fmaxf(1.0f / (++clock->delay_checks + DELAY_START_SWAPS), DELAY_GAIN_MIN);
	float share = gain * clock->residual_ns / 2;

	clock->delay_ns += (double)(clock->master_initiated ? share : -share);
	clock->error_ns += share;
	return clock->residual_ns - 2 * share;
}

/* correct the clock's offset and drift rate from a residual */
static void pid_update(struct phase_clock *clock, float residual, uint32_t at)
{
	/* the change only means something from one sweep to the very next */
	bool consecutive = clock->residual_known &&
			   at - clock->residual_at < PHASE_SWEEP_TICKS * 3 / 2;
	float change = consecutive ? residual - clock->last_residual_ns : 0;

	clock->error_ns += GAIN_P * residual + GAIN_D * change;
	clock->rate_trim += GAIN_I * residual / (PHASE_SWEEP_TICKS * NS_PER_PPM_TICK);

	clock->last_residual_ns = residual;
	clock->residual_at = at;
	clock->residual_known = true;
}

static bool locked_update(struct phase_clock *clock, const struct phase_measurement *m)
{
	uint32_t since_hold = m->local_ticks - clock->held.at;

	/* we can only compare with the prediction if the crystal wasn't touched */
	if (since_hold < SWEEP_LEAD_TICKS * 9 / 10 || since_hold > HOLD_TICKS) {
		return false;
	}

	double error = offset_ns(clock, m) - clock->tick_offset * PHASE_TICK_NS;
	float expected = clock->held.error_ns + clock->held.rate_ppm * since_hold * NS_PER_PPM_TICK;

	clock->residual_ns = (float)(error - (double)expected);
	if (fabsf(clock->residual_ns) > SETTLED_NS) {
		clock->settled = 0;
	} else if (clock->settled < PHASE_SETTLED) {
		clock->settled++;
	}
	if (fabsf(clock->residual_ns) > MAX_RESIDUAL_NS) {
		if (++clock->rejected < MAX_REJECTED) {
			return false;
		}
		/* the model is wrong, so believe the measurements */
		clock->error_ns += clock->residual_ns;
		clock->residual_known = false;
		clock->rejected = 0;
		clock->master_initiated = m->master_initiated;
		return true;
	}
	clock->rejected = 0;

	float residual = clock->residual_ns;

	if (m->master_initiated != clock->master_initiated) {
		clock->master_initiated = m->master_initiated;
		residual = delay_update(clock);
	}
	pid_update(clock, residual, m->local_ticks);
	return true;
}

static double rough_offset_at(const struct phase_clock *clock, uint32_t at)
{
	return clock->rough.offset_ns + (double)(clock->rough.rate_ppm * NS_PER_PPM_TICK) *
						(int32_t)(at - clock->rough.at);
}

void phase_clock_rough(struct phase_clock *clock, const struct phase_sweep *sweep,
		       const struct phase_measurement *m)
{
	int32_t ticks = (int32_t)(sweep->master_ticks - sweep->local_ticks);
	const struct phase_measurement timers = {
		.master_initiated = sweep->master_initiated,
		.raw_ns = (sweep->master_initiated ? 1 : -1) * ticks * PHASE_TICK_NS,
	};
	double offset = offset_ns(clock, m ? m : &timers);

	if (clock->stage == PHASE_LOCKED || (!m && !clock->rough.valid)) {
		return; /* a useful guess also needs the drift rate */
	}
	if (clock->rough.valid) {
		double expected = rough_offset_at(clock, sweep->local_ticks);

		if ((int32_t)(sweep->local_ticks - clock->rough.at) < 0) {
			return; /* the crystal setting has changed since */
		}
		if (!m && fabs(offset - expected) < TIMERS_NS) {
			offset = (offset + expected) / 2;
		}
	}
	clock->rough.valid = true;
	clock->rough.offset_ns = offset;
	clock->rough.at = sweep->local_ticks;
	if (m) {
		clock->rough.rate_ppm = m->rate_ppm;
	}
}

uint32_t phase_clock_local(const struct phase_clock *clock, uint32_t master_ticks)
{
	if (clock->stage == PHASE_LOCKED) {
		return master_ticks - (uint32_t)clock->tick_offset;
	}

	uint32_t local = master_ticks -
			 (uint32_t)(int64_t)llround(clock->rough.offset_ns / PHASE_TICK_NS);

	return master_ticks -
	       (uint32_t)(int64_t)llround(rough_offset_at(clock, local) / PHASE_TICK_NS);
}

float phase_clock_pulse_error(const struct phase_clock *clock, uint32_t master_ticks,
			      uint32_t local_ticks)
{
	int32_t applied = (int32_t)(master_ticks - local_ticks);

	if (clock->stage == PHASE_LOCKED) {
		return phase_clock_error_at(clock, local_ticks) +
		       (float)((clock->tick_offset - applied) * PHASE_TICK_NS);
	}
	return (float)(rough_offset_at(clock, local_ticks) - applied * PHASE_TICK_NS);
}

bool phase_clock_update(struct phase_clock *clock, const struct phase_measurement *m, uint32_t now)
{
	if (clock->stage == PHASE_LOCKED) {
		return locked_update(clock, m);
	}

	uint8_t code = clock->code;
	bool used = clock->stage == PHASE_ROLES ? roles_update(clock, m) : codes_update(clock, m);

	if (clock->code != code) {
		clock->code_at = now;
		clock->rough.offset_ns = rough_offset_at(clock, now);
		clock->rough.at = now;
		clock->rough.rate_ppm += PPM_PER_CODE * (clock->code - code);
	}
	return used;
}

void phase_clock_sweep_ended(struct phase_clock *clock, uint32_t local_ticks)
{
	clock->hold_start = local_ticks + PHASE_SWEEP_TICKS - SWEEP_LEAD_TICKS;
	clock->hold_end = local_ticks + PHASE_SWEEP_TICKS + SWEEP_TAIL_TICKS;
}

static float rate_at(const struct phase_clock *clock, uint8_t code)
{
	return clock->code_rate[code] + clock->rate_trim;
}

float phase_clock_error_at(const struct phase_clock *clock, uint32_t at)
{
	return clock->error_ns + rate_at(clock, clock->code) *
				 (int32_t)(at - clock->updated_at) * NS_PER_PPM_TICK;
}

static uint8_t quietest_code(const struct phase_clock *clock)
{
	uint8_t best = clock->code_low;

	for (int code = clock->code_low; code <= clock->code_high; code++) {
		if (fabsf(rate_at(clock, code)) < fabsf(rate_at(clock, best))) {
			best = code;
		}
	}
	return best;
}

void phase_clock_applied(struct phase_clock *clock, uint32_t at)
{
	bool holding = clock->held.at == clock->updated_at;

	clock->error_ns += rate_at(clock, clock->previous_code) *
			   (int32_t)(at - clock->updated_at) * NS_PER_PPM_TICK;
	clock->updated_at = at;
	if (holding) {
		clock->held.at = at;
		clock->held.error_ns = clock->error_ns;
	}
}

uint8_t phase_clock_step(struct phase_clock *clock, uint32_t now, uint32_t *wake)
{
	clock->error_ns = phase_clock_error_at(clock, now);
	clock->updated_at = now;
	clock->previous_code = clock->code;

	while ((int32_t)(now - clock->hold_end) >= 0) { /* also when a sweep was missed */
		clock->hold_start += PHASE_SWEEP_TICKS;
		clock->hold_end += PHASE_SWEEP_TICKS;
	}

	int32_t to_hold = (int32_t)(clock->hold_start - now);
	uint8_t quiet = quietest_code(clock);

	if (to_hold <= MIN_SWITCH_TICKS) {
		clock->second_half = false;
		clock->code = quiet;
		clock->held.at = now;
		clock->held.error_ns = clock->error_ns;
		clock->held.rate_ppm = rate_at(clock, quiet);
		/* what the next sweep should show */
		clock->rate_ppm = clock->held.rate_ppm;
		clock->rate_span = FINE_SPAN_PPM;
		*wake = clock->hold_end;
		return clock->code;
	}

	if (clock->second_half) {
		clock->second_half = false;
		clock->code = clock->second_code;
		*wake = clock->second_wake;
		return clock->code;
	}

	int32_t slot = to_hold < SLOT_TICKS * 3 / 2 ? to_hold : SLOT_TICKS;
	int32_t to_pulse = (int32_t)(clock->pulse_at - now);
	int32_t pulse_after_hold = (int32_t)(clock->pulse_at - clock->hold_start);
	float target = clock->bias_ns;

	/* the clock drifts freely during a sweep. if the pulse lands there, or before the
	 * clock has recovered, start off target so the drift ends at the target */
	if (to_hold < 6 * SLOT_TICKS && pulse_after_hold >= 0 &&
	    pulse_after_hold < HOLD_TICKS + RECOVERY_TICKS) {
		target -= rate_at(clock, quiet) * NS_PER_PPM_TICK *
			  (pulse_after_hold < HOLD_TICKS ? pulse_after_hold : HOLD_TICKS);
	}

	/* the error is only on target at the end of a slot. in between it dips by up to
	 * about 0.4 ns, always to the same side, so end a slot exactly at the pulse */
	if (to_pulse >= MIN_SWITCH_TICKS && to_pulse < SLOT_TICKS * 3 / 2 && to_pulse <= to_hold) {
		slot = to_pulse;
	}

	/* split the slot between two neighbouring settings so it ends on target */
	float wanted = (target - clock->error_ns) / (slot * NS_PER_PPM_TICK) - clock->rate_trim;
	uint8_t low = clock->code_low;

	while (low + 1 < clock->code_high && clock->code_rate[low + 1] < wanted) {
		low++;
	}

	float share = clampf((wanted - clock->code_rate[low]) /
			     (clock->code_rate[low + 1] - clock->code_rate[low]), 0, 1);
	int32_t low_ticks = (int32_t)((1 - share) * slot);

	*wake = now + slot;
	if (low_ticks < MIN_SWITCH_TICKS) {
		clock->code = low + 1;
	} else if (slot - low_ticks < MIN_SWITCH_TICKS) {
		clock->code = low;
	} else {
		clock->code = low;
		clock->second_half = true;
		clock->second_code = low + 1;
		clock->second_wake = *wake;
		*wake = now + low_ticks;
	}
	return clock->code;
}
