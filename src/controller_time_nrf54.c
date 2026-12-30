/*
 * Copyright (c) 2024 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */

/** This file implements controller time management for 54 Series devices
 */

#include <zephyr/kernel.h>
#include <nrfx_grtc.h>
#include "iso_time_sync.h"

static uint8_t grtc_channel;
static uint8_t grtc_end_channel;
static uint8_t grtc_timepulse_channel;
static uint8_t grtc_timepulse_end_channel;

int controller_time_init(void)
{
	int ret;

	ret = nrfx_grtc_channel_alloc(&grtc_channel);
	if (ret < 0) {
		printk("Failed allocating GRTC channel (ret: %d)\n", ret);
		return ret;
	}

	ret = nrfx_grtc_channel_alloc(&grtc_end_channel);
	if (ret < 0) {
		printk("Failed allocating second GRTC channel (ret: %d)\n", ret);
		return ret;
	}

	ret = nrfx_grtc_channel_alloc(&grtc_timepulse_channel);
	if (ret < 0) {
		printk("Failed allocating timepulse GRTC channel (ret: %d)\n", ret);
		return ret;
	}

	ret = nrfx_grtc_channel_alloc(&grtc_timepulse_end_channel);
	if (ret < 0) {
		printk("Failed allocating timepulse end GRTC channel (ret: %d)\n", ret);
		return ret;
	}

	nrf_grtc_sys_counter_compare_event_enable(NRF_GRTC, grtc_channel);
	nrf_grtc_sys_counter_compare_event_enable(NRF_GRTC, grtc_end_channel);
	nrf_grtc_sys_counter_compare_event_enable(NRF_GRTC, grtc_timepulse_channel);
	nrf_grtc_sys_counter_compare_event_enable(NRF_GRTC, grtc_timepulse_end_channel);

	return 0;
}

void controller_timepulse_trigger_set(uint64_t timestamp_us)
{
	nrfx_grtc_channel_t channel = {
		.channel = grtc_timepulse_channel,
	};
	int ret = nrfx_grtc_syscounter_cc_absolute_set(&channel, timestamp_us, false);

	if (ret) {
		printk("Failed setting timepulse CC (ret: %d)\n", ret);
	}
}

void controller_timepulse_trigger_end_set(uint64_t timestamp_us)
{
	nrfx_grtc_channel_t channel = {
		.channel = grtc_timepulse_end_channel,
	};
	int ret = nrfx_grtc_syscounter_cc_absolute_set(&channel, timestamp_us, false);

	if (ret) {
		printk("Failed setting timepulse end CC (ret: %d)\n", ret);
	}
}

void controller_time_trigger_end_set(uint64_t timestamp_us)
{
	int ret;
	nrfx_grtc_channel_t chan_data = {
		.channel = grtc_end_channel,
	};

	ret = nrfx_grtc_syscounter_cc_absolute_set(&chan_data, timestamp_us, false);
	if (ret != 0) {
		printk("Failed setting end CC (ret: %d)\n", ret);
	}
}

uint64_t controller_time_us_get(void)
{
	return nrfx_grtc_syscounter_get();
}

void controller_time_trigger_set(uint64_t timestamp_us)
{
	int ret;

	nrfx_grtc_channel_t chan_data = {
		.channel = grtc_channel,
	};

	ret = nrfx_grtc_syscounter_cc_absolute_set(&chan_data, timestamp_us, false);
	if (ret != 0) {
		printk("Failed setting CC (ret: %d)\n", ret);
	}
}

uint32_t controller_time_trigger_event_addr_get(void)
{
	return nrf_grtc_event_address_get(NRF_GRTC,
					  nrf_grtc_sys_counter_compare_event_get(grtc_channel));
}

uint32_t controller_time_trigger_end_event_addr_get(void)
{
	return nrf_grtc_event_address_get(
		NRF_GRTC, nrf_grtc_sys_counter_compare_event_get(grtc_end_channel));
}

uint32_t controller_timepulse_trigger_event_addr_get(void)
{
	return nrf_grtc_event_address_get(
		NRF_GRTC, nrf_grtc_sys_counter_compare_event_get(grtc_timepulse_channel));
}

uint32_t controller_timepulse_trigger_end_event_addr_get(void)
{
	return nrf_grtc_event_address_get(
		NRF_GRTC, nrf_grtc_sys_counter_compare_event_get(grtc_timepulse_end_channel));
}

SYS_INIT(controller_time_init, POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT);
