/*
 * Copyright (c) 2024 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */

#ifndef ISO_TIME_SYNC_H__
#define ISO_TIME_SYNC_H__

/** Definitions for the ISO time sync sample.
 *
 * This file contains common definitions and API declarations
 * used by the sample.
 */

#include <stdint.h>
#include <stdbool.h>
#include <zephyr/bluetooth/iso.h>

/* SDU = four LE32 fields: pulse ID, master reference (us), counter,
 * propagation (ps; UINT32_MAX means unavailable). Incompatible with 12-byte peers. */
#define SDU_SIZE_BYTES 16

uint32_t channel_sounding_delay_ps_get(void);
void sync_clock_propagation_set(uint32_t delay_ps);
int64_t sync_clock_master_time_ps_get(void);
uint32_t sync_clock_presentation_us(uint32_t fallback_us);

/** Start BIS transmitter demo.
 *
 * @param retransmission_number    Requested retransmission number.
 * @param max_transport_latency_ms Requested maximum transport latency.
 */
void bis_transmitter_start(uint8_t retransmission_number, uint16_t max_transport_latency_ms);

/** Start BIS receiver demo.
 *
 * @param bis_index_to_sync_to BIS index that it will sync to.
 */
void bis_receiver_start(uint8_t bis_index_to_sync_to);

/** Start CIS central demo.
 *
 * @param do_tx Set to true to send SDUs, otherwise it will receive.
 * @param retransmission_number    Requested retransmission number.
 * @param max_transport_latency_ms Requested maximum transport latency.
 */
void cis_central_start(bool do_tx,
		       uint8_t retransmission_number,
		       uint16_t max_transport_latency_ms);

/** Start CIS peripheral demo.
 *
 * @param do_tx Set to true to send SDUs, otherwise it will receive.
 */
void cis_peripheral_start(bool do_tx);

/** Initialize TX path channels.
 *
 * @param retransmission_number Requested retransmission number (if central or broadcaster).
 * @param iso_connected_cb Callback that is triggered when the ISO channel connects.
 *						   This can be set to NULL.
 */
void iso_tx_init(uint8_t retransmission_number, void (*iso_connected_cb)(void));

/** Initialize RX path channel.
 *
 * @param retransmission_number Requested retransmission number (if central).
 * @param Callback that is triggered when an ISO RX channel disconnects.
 *                 This can be set to NULL.
 */
void iso_rx_init(uint8_t retransmission_number, void (*iso_disconnected_cb)(void));

/** Obtain pointer to TX channels.
 *
 * @retval Pointer to the TX channels.
 */
struct bt_iso_chan **iso_tx_channels_get(void);

/** Obtain pointer to RX channels.
 *
 * @retval Pointer to the RX channels.
 */
struct bt_iso_chan **iso_rx_channels_get(void);

/** Print info ISO channel information.
 *
 * @param info ISO channel info.
 * @param role The role of the ISO channel.
 */
void iso_chan_info_print(struct bt_iso_info *info, uint8_t role);

/** Obtain the current Bluetooth controller time.
 *
 * The ISO timestamps are based upon this clock.
 *
 * @retval The current controller time.
 */
uint64_t controller_time_us_get(void);

/** Sets the controller to trigger a PPI event at the given timestamp.
 *
 * @param timestamp_us The timestamp where it will trigger.
 */
void controller_time_trigger_set(uint64_t timestamp_us);

/** Set the second controller-time compare used to end a timed pulse. */
void controller_time_trigger_end_set(uint64_t timestamp_us);

/** Get the address of the event that will trigger.
 *
 * @retval The address of the event that will trigger.
 */
uint32_t controller_time_trigger_event_addr_get(void);

/** Get the address of the compare event used to end a timed pulse. */
uint32_t controller_time_trigger_end_event_addr_get(void);

/** Program the two dedicated timepulse compare channels. */
void controller_timepulse_trigger_set(uint64_t timestamp_us);
void controller_timepulse_trigger_end_set(uint64_t timestamp_us);

/** Get the dedicated timepulse compare event addresses. */
uint32_t controller_timepulse_trigger_event_addr_get(void);
uint32_t controller_timepulse_trigger_end_event_addr_get(void);

/** Initialize the module handling timed toggling of an LED.
 *
 * @retval 0 on success, failure otherwise.
 */
int timed_led_toggle_init(void);

/** Toggle the led to the give value at the given timestamp.
 *
 * @param value The LED value.
 * @param timestamp_us The time when the led will be set.
 *                     The time is specified in controller clock units.
 */
void timed_led_toggle_trigger_at(uint8_t value, uint32_t timestamp_us);

/** Pulse the timed LED at a controller timestamp. */
void timed_led_pulse_trigger_at(uint32_t timestamp_us, uint32_t duration_us);

/** Initialize and schedule the dedicated oscilloscope timepulse output. */
int timepulse_output_init(void);
void timepulse_output_schedule_at(uint32_t timestamp_us);

/** Receiver-side logical clock disciplined to the master's ISO timestamps. */
void sync_clock_reset(void);
void sync_clock_update(uint32_t master_time_us, uint32_t local_time_us);
bool sync_clock_is_valid(void);
uint64_t sync_clock_master_time_us_get(void);
int64_t sync_clock_offset_us_get(void);
int32_t sync_clock_rate_error_ppb_get(void);

/** Called when Channel Sounding calibration has finished. */
typedef void (*channel_sounding_ready_cb_t)(float distance_m);

/** Start Channel Sounding setup for an existing ACL connection. */
int channel_sounding_start(struct bt_conn *conn, bool initiator,
			   channel_sounding_ready_cb_t ready_cb);

#endif
