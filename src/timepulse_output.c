/*
 * Copyright (c) 2026 Abram Daniels
 * SPDX-License-Identifier: MIT
 */
/* GPS-style timepulse output, timed in hardware, to measure on an oscilloscope */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>

#include "iso_time_sync.h"

#if DT_NODE_HAS_STATUS(DT_ALIAS(timepulse0), okay)

#include <soc.h>
#include <nrfx_gpiote.h>
#include <gpiote_nrfx.h>
#include <helpers/nrfx_gppi.h>

#define TIMEPULSE_NODE DT_ALIAS(timepulse0)
#define TIMEPULSE_GPIOTE_NODE NRF_DT_GPIOTE_NODE(TIMEPULSE_NODE, gpios)
#define TIMEPULSE_PIN NRF_DT_GPIOS_TO_PSEL(TIMEPULSE_NODE, gpios)

static const struct gpio_dt_spec timepulse = GPIO_DT_SPEC_GET(TIMEPULSE_NODE, gpios);

int timepulse_output_init(void)
{
	int err;
	uint8_t gpiote_channel;
	nrfx_gppi_handle_t timepulse_route;
	nrfx_gpiote_t *gpiote = &GPIOTE_NRFX_INST_BY_NODE(TIMEPULSE_GPIOTE_NODE);
	const nrfx_gpiote_output_config_t output_config = {
		/* strong drive makes the edge sharper where the oscilloscope triggers */
		.drive = NRF_GPIO_PIN_H0H1,
		.input_connect = NRF_GPIO_PIN_INPUT_CONNECT,
		.pull = NRF_GPIO_PIN_NOPULL,
	};
	const nrfx_gpiote_task_config_t task_config = {
		.task_ch = 0,
		.polarity = NRF_GPIOTE_POLARITY_TOGGLE,
		.init_val = NRF_GPIOTE_INITIAL_VALUE_LOW,
	};

	err = gpio_pin_configure_dt(&timepulse, GPIO_OUTPUT_INACTIVE);
	if (err) {
		printk("Failed configuring timepulse GPIO (%d)\n", err);
		return err;
	}

	err = nrfx_gpiote_channel_alloc(gpiote, &gpiote_channel);
	if (err) {
		printk("Failed allocating timepulse GPIOTE channel (%d)\n", err);
		return -ENOMEM;
	}

	nrfx_gpiote_task_config_t configured_task = task_config;
	configured_task.task_ch = gpiote_channel;
	err = nrfx_gpiote_output_configure(gpiote, TIMEPULSE_PIN, &output_config,
					   &configured_task);
	if (err) {
		printk("Failed configuring timepulse GPIOTE task (%d)\n", err);
		return -ENOMEM;
	}

	err = nrfx_gppi_conn_alloc(controller_timepulse_trigger_event_addr_get(),
				   nrfx_gpiote_out_task_address_get(gpiote, TIMEPULSE_PIN),
				   &timepulse_route);
	if (err) {
		printk("Failed allocating timepulse DPPI route (%d)\n", err);
		return -ENOMEM;
	}

	/* rising and falling compare events share the pin's one toggle route */
	err = nrfx_gppi_ep_attach(controller_timepulse_trigger_end_event_addr_get(),
				  timepulse_route);
	if (err) {
		printk("Failed attaching timepulse falling-edge event (%d)\n", err);
		return -ENOMEM;
	}

	nrfx_gppi_conn_enable(timepulse_route);
	nrfx_gpiote_out_task_enable(gpiote, TIMEPULSE_PIN);

	printk("TIMEPULSE ready: P%d.%02d, 1 PPS, %u us high\n",
	       DT_PROP(DT_GPIO_CTLR(TIMEPULSE_NODE, gpios), port),
	       DT_GPIO_PIN(TIMEPULSE_NODE, gpios), CONFIG_TIMEPULSE_WIDTH_US);
	return 0;
}

void timepulse_output_schedule_at(uint32_t timestamp_us)
{
	uint64_t now_us = controller_time_us_get();
	uint64_t start_us = (now_us & 0xffffffff00000000ULL) | timestamp_us;

	if (timestamp_us < (uint32_t)now_us) {
		start_us += 0x100000000ULL;
	}

	/* arm falling first so the whole pulse is timed in hardware */
	controller_timepulse_trigger_end_set(start_us + CONFIG_TIMEPULSE_WIDTH_US);
	controller_timepulse_trigger_set(start_us);
}

#else

int timepulse_output_init(void)
{
	return 0;
}

void timepulse_output_schedule_at(uint32_t timestamp_us)
{
	ARG_UNUSED(timestamp_us);
}

#endif
