/*
 * Copyright (c) 2026 Abram Daniels
 * SPDX-License-Identifier: MIT
 */
/* log format from the Channel Sounding phase test firmware
 * adapted from a Nordic SDK sample
 * CSLOG,role,procedure,subevent,acl_event,freq_comp,mode0_offset,status,steps,DATA,checksum
 */

#ifndef CS_PHASE_LOG_H
#define CS_PHASE_LOG_H

#include <stddef.h>
#include <stdint.h>

/* timing from Nordic's ras_initiator sample
 * reference for Channel Sounding without Inline PCT Transfer */
#define CS_PHASE_LOG_CONN_INTERVAL_UNITS 16 /* 1.25 ms each, 20 ms */
#define CS_PHASE_LOG_PROCEDURE_INTERVAL 10  /* sweep every 200 ms */
#define CS_PHASE_LOG_SUBEVENT_LEN_US 16000

#define CS_PHASE_LOG_MAX_STEPS 80
#define CS_PHASE_LOG_LINE_MAX (64 + 12 * CS_PHASE_LOG_MAX_STEPS)
#define CS_PHASE_LOG_OFFSET_UNAVAILABLE 0xC000

struct cs_phase_log_step {
	uint8_t index;
	uint8_t channel;
	uint8_t pct[3]; /* as reported over HCI */
	uint8_t quality;
};

struct cs_phase_log_record {
	char role; /* I / R */
	uint8_t subevent;
	uint8_t status; /* procedure abort reason << 4 | subevent abort reason */
	uint8_t num_steps;
	uint16_t procedure;
	uint16_t acl_event;
	uint16_t freq_comp;    /* 0.01 ppm, 15-bit signed */
	uint16_t mode0_offset; /* 0.01 ppm, 15-bit signed */
	struct cs_phase_log_step steps[CS_PHASE_LOG_MAX_STEPS];
};

static inline char *cs_phase_log_hex(char *out, uint32_t value, int digits)
{
	while (digits-- > 0) {
		*out++ = "0123456789abcdef"[(value >> (4 * digits)) & 0xf];
	}
	return out;
}

static inline char *cs_phase_log_field(char *out, uint32_t value, int digits)
{
	*out++ = ',';
	return cs_phase_log_hex(out, value, digits);
}

/* line must hold CS_PHASE_LOG_LINE_MAX bytes. returns the length written */
static inline size_t cs_phase_log_format(const struct cs_phase_log_record *rec, char *line)
{
	char *out = line;

	for (const char *tag = "CSLOG,"; *tag; tag++) {
		*out++ = *tag;
	}
	*out++ = rec->role;
	out = cs_phase_log_field(out, rec->procedure, 4);
	out = cs_phase_log_field(out, rec->subevent, 2);
	out = cs_phase_log_field(out, rec->acl_event, 4);
	out = cs_phase_log_field(out, rec->freq_comp, 4);
	out = cs_phase_log_field(out, rec->mode0_offset, 4);
	out = cs_phase_log_field(out, rec->status, 2);
	out = cs_phase_log_field(out, rec->num_steps, 2);
	*out++ = ',';

	for (uint8_t n = 0; n < rec->num_steps; n++) {
		const struct cs_phase_log_step *step = &rec->steps[n];
		uint32_t pct = step->pct[0] | ((uint32_t)step->pct[1] << 8) |
			       ((uint32_t)step->pct[2] << 16);

		out = cs_phase_log_hex(out, step->index, 2);
		out = cs_phase_log_hex(out, step->channel, 2);
		out = cs_phase_log_hex(out, pct & 0xfff, 3);
		out = cs_phase_log_hex(out, pct >> 12, 3);
		out = cs_phase_log_hex(out, step->quality, 2);
	}

	uint16_t sum1 = 0;
	uint16_t sum2 = 0;

	for (const char *c = line; c < out; c++) {
		sum1 = (sum1 + (uint8_t)*c) % 255;
		sum2 = (sum2 + sum1) % 255;
	}
	out = cs_phase_log_field(out, ((uint32_t)sum2 << 8) | sum1, 4);
	*out = '\0';

	return (size_t)(out - line);
}

#endif /* CS_PHASE_LOG_H */
