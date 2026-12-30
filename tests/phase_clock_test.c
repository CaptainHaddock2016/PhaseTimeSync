/*
 * Copyright (c) 2026 Abram Daniels
 * SPDX-License-Identifier: MIT
 */
/* host test for src/phase_clock.c: two simulated boards, closed loop
 *
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "phase_clock.h"

struct scenario {
	const char *name;
	double drift_ppm;
	double phase_noise_turns;
	double wander_ppm; /* random walk of the drift, per root second */
	double latency_us; /* largest interrupt delay */
	double lost;       /* share of sweeps lost */
	double delay_ns;
	double limit_ns;   /* largest RMS error allowed */
	bool slow_search;  /* a wide search for the drift takes longer than a sweep */
	double slips;      /* share of sweeps whose radios start over 250 ns apart */
	double warming;    /* growth of the fixed delay after two minutes, ns */
};

static double uniform(void)
{
	return rand() / (RAND_MAX + 1.0);
}

static double gauss(void)
{
	return sqrt(-2 * log(1 - uniform())) * cos(6.283185307 * uniform());
}

struct world {
	double now;     /* seconds of master time */
	double theta;   /* master minus receiver, ns */
	double drift;
	uint8_t code;
	double rates[PHASE_NUM_CODES];
	const struct scenario *s;
	struct phase_clock *clock;
	double wake; /* next control interrupt and pulse, or NEVER */
	double pulse;
	double applied; /* master minus receiver tick that the next pulse is set to */
	double score_from;
	double sum;
	double total; /* with its sign, for the average */
	double delay; /* the true fixed delay */
	double glitch; /* error of the current sweep, ns */
	double worst;
	int pulses;
	bool settled;
	double rough_from;
	double rough_sum;
	double rough_worst;
	int rough_pulses;
};

#define NEVER 1e9

#define MASTER_START 123456789.0 /* ticks */
#define LOCAL_START 3999000000.0 /* wraps during the test */

static double rate(const struct world *w)
{
	return w->drift + w->rates[w->code];
}

static void run_to(struct world *w, double until)
{
	while (w->now < until) {
		double left = until - w->now;
		double dt = fmin(left, 1e-3);

		w->theta += rate(w) * dt * 1000;
		w->drift += w->s->wander_ppm * sqrt(dt) * gauss();
		w->now = left <= 1e-3 ? until : w->now + dt;
	}
}

static double local_exact(const struct world *w)
{
	return LOCAL_START + w->now * 16e6 - w->theta / 62.5;
}

static uint32_t wrap(double ticks)
{
	return (uint32_t)(uint64_t)floor(ticks);
}

/* sets the receiver's next pulse to the latest estimate, like pulse_aim() */
static void aim(struct world *w)
{
	uint32_t master = wrap(MASTER_START + w->pulse * 16e6 + 0.5);
	uint32_t local = phase_clock_local(w->clock, master);

	w->applied = (int32_t)(master - local);
	w->clock->pulse_at = local;
}

/* moves time forward, with control interrupts and pulses on the way */
static void advance(struct world *w, double until)
{
	while (fmin(w->wake, w->pulse) <= until) {
		if (w->pulse <= w->wake) {
			run_to(w, w->pulse);
			double error = w->theta - w->applied * 62.5 +
				       (MASTER_START - LOCAL_START) * 62.5;

			error = remainder(error, 4294967296.0 * 62.5);
			if (!w->settled) {
				w->rough_sum += error * error;
				w->rough_worst = fmax(w->rough_worst, fabs(error));
				w->rough_pulses++;
			}
			if (w->now > w->score_from) {
				w->sum += error * error;
				/* a wrong delay moves the pulse, one way or the other by role */
				w->total += error - (w->clock->master_initiated ? 1 : -1) *
							    (w->clock->delay_ns - w->delay);
				w->worst = fmax(w->worst, fabs(error));
				w->pulses++;
			}
			w->pulse += 1;
			aim(w);
		} else {
			uint32_t at;

			run_to(w, w->wake + uniform() * w->s->latency_us * 1e-6);
			uint32_t local = wrap(local_exact(w));

			uint8_t code = phase_clock_step(w->clock, local, &at);

			/* choosing between two settings takes longer than switching to the second */
			run_to(w, w->now + (w->clock->second_half ? 9e-6 : 3e-6));
			phase_clock_applied(w->clock, wrap(local_exact(w)));
			w->code = code;
			w->wake = w->now + fmax((int32_t)(at - local), 1) / 16e6;
		}
	}
	run_to(w, until);
}

static bool sweep(struct world *w, bool master_initiated, struct phase_sweep *out)
{
	int sign = master_initiated ? 1 : -1;
	int order[72];
	/* both radios start at a whole tick, up to about 100 ns apart */
	double restart = (round(sign * w->theta / 62.5) + floor(uniform() * 4 - 1.5)) * 62.5;
	double c = uniform();

	if (w->s->slips && uniform() < w->s->slips) {
		restart += (uniform() < 0.5 ? 7 : -7) * 62.5;
	}
	for (int i = 0; i < 72; i++) {
		int j = (int)(uniform() * (i + 1));

		order[i] = order[j];
		order[j] = i + (i > 20 ? 3 : 0);
	}
	out->master_initiated = master_initiated;
	out->count = 0;
	double base = sign * (MASTER_START * 62.5 - LOCAL_START * 62.5);

	for (int i = 0; i < 72; i++) {
		/* initiator minus reflector, ns. the delay's change is analogue, so only phases show it */
		double apart = sign * w->theta - restart + w->delay - w->s->delay_ns +
			       w->glitch;
		double turns = 2 * (2402 + order[i]) * apart / 1000 + c +
			       w->s->phase_noise_turns * gauss();

		if (uniform() > 0.02 || i == 71) {
			out->points[out->count++] = (struct phase_point){
				i + 3, order[i], (uint16_t)(int64_t)floor((turns - floor(turns)) * 65536)};
		}
		if (i < 71) {
			advance(w, w->now + 130e-6);
		}
	}
	/* the recorded tick difference holds the restart, the delay and whole ticks only */
	double difference = base + restart + w->s->delay_ns;
	double reflector = floor(master_initiated ? local_exact(w) : MASTER_START + w->now * 16e6);
	double initiator = reflector + round(difference / 62.5);
	uint32_t i_ticks = (uint32_t)(int64_t)initiator;
	uint32_t r_ticks = (uint32_t)(int64_t)reflector;

	out->master_ticks = master_initiated ? i_ticks : r_ticks;
	out->local_ticks = master_initiated ? r_ticks : i_ticks;
	return uniform() >= w->s->lost;
}

/* the master's schedule, like roles_alternate(). returns when the next sweep starts */
struct schedule {
	bool master_initiates;
	int swaps;
	int sweeps; /* since the last swap */
};

static double next_sweep(struct schedule *plan, double last)
{
	int wait = plan->swaps == 0 ? PHASE_FIRST_SWEEPS :
		   plan->swaps < PHASE_ROLE_SWAPS ? PHASE_SWEEPS_PER_ROLE :
		   plan->swaps == PHASE_ROLE_SWAPS ? PHASE_SWEEPS_PER_ROLE + PHASE_LOCK_SWEEPS :
		   PHASE_SWEEPS_PER_CHECK;
	/* the sweeps slip slowly against the pulses, so they meet at some point */
	double next = last + 0.20012;
	double stop = last;

	if (++plan->sweeps < wait) {
		return next;
	}
	if (plan->swaps >= PHASE_ROLE_SWAPS) { /* right after a pulse */
		stop = ceil(last) + 0.005;
		if (stop > next) {
			return next;
		}
	}
	plan->swaps++;
	plan->sweeps = 0;
	plan->master_initiates = !plan->master_initiates;
	return stop + 0.4 + 0.02 * floor(uniform() * 5);
}

static int run(const struct scenario *s, unsigned int seed)
{
	static struct phase_clock clock;
	static struct phase_sweep queue[8];
	int waiting = 0;
	bool delayed = false;
	struct world w = {.drift = s->drift_ppm, .code = 45, .s = s, .clock = &clock,
			  .wake = NEVER, .pulse = NEVER, .score_from = NEVER};
	double lock_time = 0;
	double next = 0.05;
	struct schedule plan = {.master_initiates = true};

	srand(seed);
	for (int c = 0; c < PHASE_NUM_CODES; c++) {
		w.rates[c] = 1.68 * (c - 45) - 0.012 * (c - 45) * abs(c - 45) + 0.03 * gauss();
	}
	w.rates[45] = 0;
	w.theta = uniform() * 1000;
	w.delay = s->delay_ns;
	phase_clock_init(&clock, 45);

	for (int n = 0; n < 900; n++) {
		bool master_initiates = plan.master_initiates;

		w.glitch = n == 7 ? 31.25 : 0; /* seen on the boards after every start */

		advance(&w, next);
		next = next_sweep(&plan, next);
		w.delay = s->delay_ns + s->warming * fmin(w.now / 120, 1);

		struct phase_sweep *latest = &queue[waiting];
		struct phase_measurement m;

		waiting += sweep(&w, master_initiates, latest);
		phase_clock_sweep_ended(&clock, latest->local_ticks);
		advance(&w, w.now + 0.04); /* the other board's phases take a while to arrive */
		if (s->slow_search && waiting == 1 && !delayed &&
		    (!clock.rate_known || clock.rate_span > 0.1f)) {
			delayed = true;
			continue;
		}

process_next:
		if (!waiting) {
			continue;
		}
		delayed = false;

		struct phase_sweep sweep_now = queue[0];
		bool usable = phase_clock_measure(&clock, &sweep_now, &m);
		bool was_locked = clock.stage == PHASE_LOCKED;

		memmove(&queue[0], &queue[1], --waiting * sizeof(queue[0]));
		phase_clock_rough(&clock, &sweep_now, usable ? &m : NULL);
		if (usable) {
			phase_clock_update(&clock, &m, wrap(local_exact(&w)));
			w.settled |= clock.settled == PHASE_SETTLED;
		}
		if (w.pulse == NEVER && clock.rough.valid) {
			w.pulse = floor(w.now) + 1;
			w.rough_from = w.now;
			aim(&w);
		} else if (w.pulse - w.now > 1e-3) {
			aim(&w);
		}
		if (!usable) {
			goto process_next;
		}
		if (getenv("TRACE")) {
			printf("%d stage %d code %d coherence %.2f rate %.3f true %.3f residual %.3f "
			       "error %.2f delay %.2f\n", n, clock.stage, clock.code, m.coherence,
			       m.rate_ppm, rate(&w), clock.residual_ns, clock.error_ns, clock.delay_ns);
		}
		if (clock.stage != PHASE_LOCKED) {
			w.code = clock.code;
		} else if (!was_locked) {
			lock_time = w.now;
			w.score_from = w.now + 3;
			w.wake = w.now;
		}
		goto process_next;
	}

	double rms = w.pulses ? sqrt(w.sum / w.pulses) : 1e9;
	double rough_rms = w.rough_pulses ? sqrt(w.rough_sum / w.rough_pulses) : 1e9;
	/* the average error should only come from the measured delay, not the steering */
	double bias = w.pulses ? w.total / w.pulses : 1e9;
	bool ok = clock.stage == PHASE_LOCKED && w.pulses > 50 && rms < s->limit_ns &&
		  fabs(bias) < 0.1 + 0.001 * s->latency_us &&
		  w.rough_pulses > 10 && rough_rms < (s->slips ? 300 : 100) &&
		  w.rough_worst < (s->slips ? 1000 : 400);

	printf("%-5s %-14s seed %u: locked after %4.1f s, %3d pulses, error %.3f ns RMS, worst %.2f, "
	       "delay error %+.2f, steering bias %+.3f; rough from %.1f s, %d pulses, %.0f ns RMS, worst %.0f\n",
	       ok ? "ok" : "FAIL", s->name, seed, lock_time, w.pulses, rms, w.worst,
	       clock.delay_ns - w.delay, bias, w.rough_from, w.rough_pulses, rough_rms,
	       w.rough_worst);
	return !ok;
}

int main(int argc, char **argv)
{
	static const struct scenario scenarios[] = {
		{"like the boards", 1.26, 0.03, 0.0003, 10, 0.02, 44937.5, 0.5, false, 0, 0},
		{"receiver fast", -7.3, 0.03, 0.0003, 10, 0.02, 44937.5, 0.5, false, 0, 0},
		{"far apart", 18.0, 0.03, 0.0003, 10, 0.02, 44937.5, 0.5, false, 0, 0},
		{"noisy phases", 1.26, 0.08, 0.0003, 10, 0.02, 44937.5, 0.8, false, 0, 0},
		{"late interrupts", 1.26, 0.03, 0.0003, 150, 0.02, 44937.5, 0.6, false, 0, 0},
		{"many lost", 1.26, 0.03, 0.0003, 10, 0.3, 44937.5, 0.8, false, 0, 0},
		{"slow search", 1.26, 0.03, 0.0003, 10, 0.02, 44937.5, 0.5, true, 0, 0},
		{"slow, far", -14.0, 0.03, 0.0003, 10, 0.1, 44937.5, 0.6, true, 0, 0},
		{"late starts", 1.26, 0.03, 0.0003, 10, 0.02, 44937.5, 0.5, false, 0.02, 0},
		{"warming up", 1.26, 0.03, 0.0003, 10, 0.02, 44937.5, 0.5, false, 0, 1.0},
	};
	int failed = 0;
	unsigned int seeds = argc > 2 ? atoi(argv[2]) : 3;

	/* optional argument: run one scenario, so several can run side by side */
	int only = argc > 1 ? atoi(argv[1]) : -1;

	for (int i = 0; i < (int)(sizeof(scenarios) / sizeof(scenarios[0])); i++) {
		if (only >= 0 && i != only) {
			continue;
		}
		for (unsigned int seed = 1; seed <= seeds; seed++) {
			failed += run(&scenarios[i], seed);
		}
	}
	printf(failed ? "%d FAILED\n" : "All passed\n", failed);
	return failed != 0;
}
