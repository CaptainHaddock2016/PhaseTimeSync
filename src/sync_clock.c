/*
 * Copyright (c) 2026 Abram Daniels
 * SPDX-License-Identifier: MIT
 */
#include <zephyr/kernel.h>

#include "iso_time_sync.h"
#include "precision_time.h"

static uint32_t propagation_ps = PRECISION_DELAY_UNKNOWN;
static struct k_spinlock clock_lock;
static struct precision_clock fine_clock;

void sync_clock_propagation_set(uint32_t delay_ps)
{
	k_spinlock_key_t key = k_spin_lock(&clock_lock);
	propagation_ps = delay_ps;
	k_spin_unlock(&clock_lock, key);
}

#define RATE_ESTIMATE_MIN_BASELINE_US 1000000ULL
#define RATE_ESTIMATE_MAX_BASELINE_US 30000000ULL
#define RATE_ERROR_LIMIT_PPB 100000

static bool clock_valid;
static bool rate_valid;
static bool rate_origin_valid;
static uint64_t latest_master_us;
static uint64_t latest_local_us;
static uint64_t rate_origin_master_us;
static uint64_t rate_origin_local_us;
static int32_t rate_error_ppb;

static uint64_t unwrap_near(uint32_t value, uint64_t reference)
{
	uint64_t candidate = (reference & 0xffffffff00000000ULL) | value;

	if (candidate + 0x80000000ULL < reference) {
		candidate += 0x100000000ULL;
	} else if (candidate > reference + 0x80000000ULL &&
		   candidate >= 0x100000000ULL) {
		candidate -= 0x100000000ULL;
	}

	return candidate;
}

void sync_clock_reset(void)
{
	k_spinlock_key_t key = k_spin_lock(&clock_lock);

	clock_valid = false;
	rate_valid = false;
	rate_origin_valid = false;
	rate_error_ppb = 0;
	fine_clock = (struct precision_clock){0};
	propagation_ps = PRECISION_DELAY_UNKNOWN;

	k_spin_unlock(&clock_lock, key);
}

void sync_clock_update(uint32_t master_time_us, uint32_t local_time_us)
{
	uint64_t now_local_us = controller_time_us_get();
	uint64_t local_us = unwrap_near(local_time_us, now_local_us);
	k_spinlock_key_t key = k_spin_lock(&clock_lock);
	uint64_t master_us = clock_valid ?
		unwrap_near(master_time_us, latest_master_us) :
		unwrap_near(master_time_us, local_us);

	if (!clock_valid) {
		/* the first anchor comes after a bootstrap SDU with no timestamp */
	} else if (!rate_origin_valid) {
		rate_origin_master_us = master_us;
		rate_origin_local_us = local_us;
		rate_origin_valid = true;
	} else {
		uint64_t master_span_us = master_us - rate_origin_master_us;
		uint64_t local_span_us = local_us - rate_origin_local_us;

		if (master_span_us >= RATE_ESTIMATE_MIN_BASELINE_US) {
			int64_t span_error_us = (int64_t)local_span_us -
						(int64_t)master_span_us;
			int64_t estimate_ppb =
				(span_error_us * 1000000000LL) / (int64_t)master_span_us;

			estimate_ppb = CLAMP(estimate_ppb, -RATE_ERROR_LIMIT_PPB,
					     RATE_ERROR_LIMIT_PPB);
			rate_error_ppb = (int32_t)estimate_ppb;
			rate_valid = true;
		}

		if (master_span_us >= RATE_ESTIMATE_MAX_BASELINE_US) {
			rate_origin_master_us = master_us;
			rate_origin_local_us = local_us;
		}
	}

	latest_master_us = master_us;
	latest_local_us = local_us;
	/* skip the bootstrap anchor in the fine clock's rate fit too */
	if (clock_valid) {
		precision_clock_update(&fine_clock,
			precision_master_at_receive((int64_t)master_us * PRECISION_PS_PER_US,
				propagation_ps), (int64_t)local_us * PRECISION_PS_PER_US);
	}
	clock_valid = true;

	k_spin_unlock(&clock_lock, key);
}

bool sync_clock_is_valid(void)
{
	k_spinlock_key_t key = k_spin_lock(&clock_lock);
	bool valid = clock_valid;

	k_spin_unlock(&clock_lock, key);
	return valid;
}

uint64_t sync_clock_master_time_us_get(void)
{
	uint64_t local_now_us = controller_time_us_get();
	k_spinlock_key_t key = k_spin_lock(&clock_lock);

	if (!clock_valid) {
		k_spin_unlock(&clock_lock, key);
		return local_now_us;
	}

	int64_t local_delta_us = (int64_t)(local_now_us - latest_local_us);
	int64_t master_delta_us = local_delta_us;

	if (rate_valid) {
		master_delta_us = (local_delta_us * 1000000000LL) /
				  (1000000000LL + rate_error_ppb);
	}

	uint64_t master_now_us = latest_master_us + master_delta_us;
	k_spin_unlock(&clock_lock, key);

	return master_now_us;
}

int64_t sync_clock_master_time_ps_get(void)
{
	uint64_t local_now = controller_time_us_get();
	k_spinlock_key_t key = k_spin_lock(&clock_lock);
	int64_t result = precision_clock_predict(&fine_clock,
		(int64_t)local_now * PRECISION_PS_PER_US);
	k_spin_unlock(&clock_lock, key);
	return result;
}

uint32_t sync_clock_presentation_us(uint32_t fallback_us)
{
	k_spinlock_key_t key = k_spin_lock(&clock_lock);
	uint32_t result = fallback_us;
	if (fine_clock.valid) {
		int64_t target = (int64_t)latest_master_us * PRECISION_PS_PER_US +
			(int64_t)CONFIG_TIMED_LED_PRESENTATION_DELAY_US * PRECISION_PS_PER_US;
		int64_t local = precision_clock_local_deadline(&fine_clock, target) -
			CONFIG_RECEIVER_OUTPUT_LATENCY_PS;
		result = (uint32_t)precision_round_us(local);
	}
	k_spin_unlock(&clock_lock, key);
	return result;
}

int64_t sync_clock_offset_us_get(void)
{
	k_spinlock_key_t key = k_spin_lock(&clock_lock);
	int64_t offset_us = clock_valid ?
		(int64_t)latest_master_us - (int64_t)latest_local_us : 0;

	k_spin_unlock(&clock_lock, key);
	return offset_us;
}

int32_t sync_clock_rate_error_ppb_get(void)
{
	k_spinlock_key_t key = k_spin_lock(&clock_lock);
	int32_t error_ppb = rate_error_ppb;

	k_spin_unlock(&clock_lock, key);
	return error_ppb;
}
