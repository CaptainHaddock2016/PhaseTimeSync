/*
 * Copyright (c) 2026 Abram Daniels
 * SPDX-License-Identifier: MIT
 */
/*
 * record when the radio finishes each Channel Sounding tone, on a timer that runs
 * from the same 32 MHz crystal as the radio's carrier. the event gets to the timer
 * through DPPI, bypassing the software stack
 *
 * the RADIO belongs to Nordic's MPSL library, which has no supported way to do this
 * nRF Connect SDK v3.3.1 leaves this one event output unused, but any SDK update may
 * change that
 */

#include <hal/nrf_radio.h>
#include <hal/nrf_timer.h>
#include <helpers/nrfx_gppi.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <zephyr/kernel.h>

#include "cs_step_time.h"

#define STEP_CC 0

int cs_step_time_init(void)
{
	static struct onoff_client client;
	static bool started;
	nrfx_gppi_handle_t route;
	int err;

	if (started) {
		return 0;
	}

	/* keep the crystal running between radio events, since the timer counts it */
	sys_notify_init_spinwait(&client.notify);
	err = onoff_request(z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF), &client);
	if (err < 0) {
		return err;
	}

	nrf_timer_mode_set(STEP_TIMER, NRF_TIMER_MODE_TIMER);
	nrf_timer_bit_width_set(STEP_TIMER, NRF_TIMER_BIT_WIDTH_32);
	nrf_timer_prescaler_set(STEP_TIMER, 0);

	err = nrfx_gppi_conn_alloc(
		(uint32_t)&NRF_RADIO->EVENTS_CSTONESEND,
		nrf_timer_task_address_get(STEP_TIMER, nrf_timer_capture_task_get(STEP_CC)),
		&route);
	if (err) {
		return err;
	}
	nrfx_gppi_conn_enable(route);
	nrf_timer_task_trigger(STEP_TIMER, NRF_TIMER_TASK_START);
	started = true;
	return 0;
}

uint32_t cs_step_time_get(void)
{
	return nrf_timer_cc_get(STEP_TIMER, STEP_CC);
}
