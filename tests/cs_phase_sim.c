/*
 * Copyright (c) 2026 Abram Daniels
 * SPDX-License-Identifier: MIT
 */
/* simulated radio pair for tools/cs_phase_analyze.py, uses the firmware's own log */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "cs_phase_log.h"

#define SWEEPS 60
#define SWEEP_PERIOD_S 0.2
#define STEP_S 130e-6       /* 60 us retune + two 25 us tones + 20 us gap */
#define TONE_GAP_S 65e-6
#define CABLE_S 5e-9        /* about 1 m of coax */
#ifndef RATE_A
#define RATE_A 4.1e-6       /* crystal errors: 7.3 ppm apart */
#endif
#define RATE_B -3.2e-6
#define BOOT_S 5.0
#define OFFSET_S 12.3456789e-3
#define TICK_S 62.5e-9     /* timer that records the end of the last tone */
#ifndef PHASE_NOISE_RAD
#define PHASE_NOISE_RAD 0.07 /* assumed: about 4 degrees per tone */
#endif

static double uniform(void) { return rand() / (RAND_MAX + 1.0); }
static double normal(void)
{
	return sqrt(-2 * log(1 - uniform())) * cos(2 * M_PI * uniform());
}

/* carrier phase in cycles, reduced early to keep double precision */
static double carrier(double f_hz, double clock_s) { return fmod(f_hz * fmod(clock_s, 1e-3), 1.0); }

static void put_phase(struct cs_phase_log_step *step, double cycles)
{
	double angle = 2 * M_PI * cycles + PHASE_NOISE_RAD * normal();
	uint32_t i = (uint32_t)lround(1500 * cos(angle)) & 0xfff;
	uint32_t q = (uint32_t)lround(1500 * sin(angle)) & 0xfff;
	uint32_t pct = i | (q << 12);

	step->pct[0] = pct & 0xff;
	step->pct[1] = (pct >> 8) & 0xff;
	step->pct[2] = pct >> 16;
	step->quality = 0;
}

int main(int argc, char **argv)
{
	assert(argc == 4);
	const char *model = argv[1];
	int channels[72], count = 0;
	double fixed_a[80], fixed_b[80];
	char path[512], line[CS_PHASE_LOG_LINE_MAX];
	FILE *files[2];

	srand((unsigned)atoi(argv[2]));
	for (int side = 0; side < 2; side++) {
		snprintf(path, sizeof(path), "%s/%s_%s.log", argv[3], model,
			 side ? "reflector" : "initiator");
		files[side] = fopen(path, "w");
		assert(files[side]);
		fprintf(files[side], "Bluetooth ISO Time Sync Demo\r\n");
		fprintf(files[side], "CSCFG,%c,inline_pct=0,t_ip2=20,t_fcs=60,t_pm=10\r\n",
			side ? 'R' : 'I');
	}
	for (int ch = 2; ch <= 76; ch++) {
		if (ch < 23 || ch > 25) {
			channels[count++] = ch;
		}
	}
	assert(count == 72);
	for (int ch = 0; ch < 80; ch++) {
		fixed_a[ch] = uniform();
		fixed_b[ch] = uniform();
	}

	for (int sweep = 0; sweep < SWEEPS; sweep++) {
		struct cs_phase_log_record rec[2] = {{.role = 'I'}, {.role = 'R'}};
		/* slow thermal wander on top of the constant rate error */
		double wander = 0.02e-6 * sin(sweep / 9.0);

		for (int n = count - 1; n > 0; n--) {
			int m = (int)(uniform() * (n + 1)), t = channels[n];

			channels[n] = channels[m];
			channels[m] = t;
		}
		for (int side = 0; side < 2; side++) {
			rec[side].procedure = (uint16_t)(65530 + sweep); /* wraps mid-run */
			rec[side].acl_event = (uint16_t)(10 * sweep);
			rec[side].num_steps = (uint8_t)count;
			rec[side].mode0_offset = rec[side].freq_comp =
				CS_PHASE_LOG_OFFSET_UNAVAILABLE;
		}
		/* reported with 0.05 ppm of error, in 0.01 ppm units */
		int offset = (int)lround((RATE_B - RATE_A) * 1e8 + 5 * normal());
		double correction = strcmp(model, "uncorrected") ? offset * 1e-8 : 0;
		double sweep_start = sweep * SWEEP_PERIOD_S;
		/* both radios restart on a tick of their own clock, up to 60 ns apart */
		int late = !strcmp(model, "late"); /* software timestamps: 200 ns of jitter */
		int timed = late || !strcmp(model, "timed");
		double restart[2] = {0};
		double correct_from = strcmp(model, "boot") ? sweep_start : -BOOT_S;

		if (timed) {
			double start = sweep_start + 1e-3;

			correction = 0;
			restart[0] = floor((start * (1 + RATE_A) + wander * SWEEP_PERIOD_S) /
					   TICK_S) * TICK_S;
			start += 120e-9 * (uniform() - 0.5);
			restart[1] = floor((start * (1 + RATE_B) + OFFSET_S) / TICK_S) * TICK_S;
		}

		rec[0].mode0_offset = rec[0].freq_comp = (uint16_t)(offset & 0x7fff);

		for (int n = 0; n < count; n++) {
			int ch = channels[n];
			double f = 2402e6 + 1e6 * ch;
			double t1 = sweep_start + 1e-3 + n * STEP_S;
			double t2 = t1 + TONE_GAP_S;
			double start_a = 0, start_b = 0;

			/* each radio's carrier runs off its own crystal: phase = f * clock */
			#define CLOCK_A(t) ((t) * (1 + RATE_A) + wander * SWEEP_PERIOD_S)
			#define CLOCK_B(t) ((t) * (1 + RATE_B) + OFFSET_S)
			/* the initiator adds its frequency correction on top */
			#define PHASE_A(t) (carrier(f, CLOCK_A(t)) + \
					    f * correction * ((t) - correct_from))
			#define PHASE_B(t) carrier(f, CLOCK_B(t))
			if (!strcmp(model, "fixed")) {
				start_a = fixed_a[ch];
				start_b = fixed_b[ch];
			} else if (!strcmp(model, "restart") || !strcmp(model, "mixed")) {
				int mixed = model[0] == 'm';

				start_a = mixed * fixed_a[ch] - PHASE_A(t1);
				start_b = mixed * fixed_b[ch] - PHASE_B(t1);
			} else if (timed) {
				start_a = -carrier(f, restart[0]);
				start_b = -carrier(f, restart[1]);
			} else if (!strcmp(model, "random") || !strcmp(model, "broken")) {
				start_a = uniform();
				start_b = uniform();
			}
			double a1 = PHASE_A(t1 - CABLE_S) + start_a;
			double b1 = PHASE_B(t1) + start_b;
			double b2 = PHASE_B(t2 - CABLE_S) + start_b;
			double a2 = PHASE_A(t2) + start_a;

			if (!strcmp(model, "broken")) {
				b2 += uniform();
			}
			for (int side = 0; side < 2; side++) {
				rec[side].steps[n].index = (uint8_t)(3 + n);
				rec[side].steps[n].channel = (uint8_t)ch;
			}
			put_phase(&rec[1].steps[n], a1 - b1);
			put_phase(&rec[0].steps[n], b2 - a2);
		}
		for (int side = 0; side < 2; side++) {
			size_t length = cs_phase_log_format(&rec[side], line);

			assert(length < sizeof(line));
			if (sweep == 20 && side) {
				line[200] ^= 1; /* a serial glitch the parser must reject */
			}
			if (sweep != 30 || side) { /* one sweep lost on one side */
				fprintf(files[side], "%s\r\n", line);
			}
			if (timed) {
				double end = restart[side] + (count - 1) * STEP_S +
					     late * 400e-9 * (uniform() - 0.5);

				fprintf(files[side], "CSTIME,%c,%04x,00,%08x\r\n", rec[side].role,
					rec[side].procedure,
					(unsigned)(unsigned long long)llround(end / TICK_S));
			}
		}
	}
	fclose(files[0]);
	fclose(files[1]);
	return 0;
}
