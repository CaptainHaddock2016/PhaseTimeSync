/*
 * Copyright (c) 2026 Abram Daniels
 * SPDX-License-Identifier: MIT
 */
/*
 * Channel Sounding calibration for the ISO time-sync demo.
 *
 * uses CS Inline PCT Transfer to get a short, real distance calibration burst before
 * the CIS is created. the CIS/controller timestamps still do the event sync, CS just
 * measures the propagation
 */

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/cs.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>

#include <bluetooth/cs_de.h>

#include "iso_time_sync.h"
#include "precision_time.h"

static uint32_t propagation_delay_ps = PRECISION_DELAY_UNKNOWN;

uint32_t channel_sounding_delay_ps_get(void)
{
	return propagation_delay_ps;
}

#define CS_CONFIG_ID 0
#define CS_MODE_0_STEPS 3
#define CS_CALIBRATION_SAMPLES 9
#define CS_WAIT_TIMEOUT K_SECONDS(10)
#define CHANNEL_INDEX_OFFSET 2

static K_SEM_DEFINE(cs_start_sem, 0, 1);
static K_SEM_DEFINE(cs_security_sem, 0, 1);
static K_SEM_DEFINE(cs_capabilities_sem, 0, 1);
static K_SEM_DEFINE(cs_config_sem, 0, 1);
static K_SEM_DEFINE(cs_enable_sem, 0, 1);
static K_SEM_DEFINE(cs_result_sem, 0, 1);

static struct bt_conn *cs_connection;
static channel_sounding_ready_cb_t cs_ready_cb;
static bool cs_cancelled;
static uint16_t current_procedure_counter = UINT16_MAX;

static union {
	struct {
		float i;
		float q;
	} values[CS_DE_NUM_CHANNELS];
	float scratch[2 * CONFIG_BT_CS_DE_NFFT_SIZE];
} cs_iq, cs_iq_complete;

static int float_compare(const void *a, const void *b)
{
	float lhs = *(const float *)a;
	float rhs = *(const float *)b;

	return (lhs > rhs) - (lhs < rhs);
}

static void cs_complete(float distance_m)
{
	double delay_ps = (double)distance_m * 1.0e12 / 299792458.0;
	propagation_delay_ps = isfinite(delay_ps) && delay_ps >= 0 &&
		delay_ps < UINT32_MAX - 0.5 ? (uint32_t)(delay_ps + 0.5) :
		PRECISION_DELAY_UNKNOWN;
	channel_sounding_ready_cb_t ready_cb = cs_ready_cb;

	if (isfinite(distance_m)) {
		printk("Channel Sounding calibration complete: median distance %.3f m "
		       "(one-way propagation %.1f ns)\n",
		       (double)distance_m,
		       (double)(distance_m * 1.0e9f / 299792458.0f));
	} else {
		printk("Channel Sounding calibration unavailable; continuing with "
		       "controller timestamp synchronization\n");
	}

	cs_ready_cb = NULL;
	if (cs_connection) {
		bt_conn_unref(cs_connection);
		cs_connection = NULL;
	}

	if (ready_cb) {
		ready_cb(distance_m);
	}
}

static void cs_step_data_parse(struct bt_conn_le_cs_subevent_result *result)
{
	struct net_buf_simple steps = *result->step_data_buf;

	for (uint8_t i = 0; i < result->header.num_steps_reported; i++) {
		if (steps.len < 3) {
			return;
		}

		struct bt_le_cs_subevent_step step = {
			.mode = net_buf_simple_pull_u8(&steps),
			.channel = net_buf_simple_pull_u8(&steps),
			.data_len = net_buf_simple_pull_u8(&steps),
		};

		if (step.data_len == 0 || step.data_len > steps.len) {
			return;
		}

		step.data = steps.data;
		if (step.mode == BT_HCI_OP_LE_CS_MAIN_MODE_2 &&
		    step.channel >= CHANNEL_INDEX_OFFSET &&
		    step.channel - CHANNEL_INDEX_OFFSET < CS_DE_NUM_CHANNELS) {
			struct bt_hci_le_cs_step_data_mode_2 *mode_2 =
				(struct bt_hci_le_cs_step_data_mode_2 *)step.data;
			struct bt_le_cs_iq_sample iq =
				bt_le_cs_parse_pct(mode_2->tone_info[0].phase_correction_term);
			uint8_t index = step.channel - CHANNEL_INDEX_OFFSET;

			cs_iq.values[index].i = iq.i;
			cs_iq.values[index].q = iq.q;
		}

		net_buf_simple_pull(&steps, step.data_len);
	}
}

static void cs_subevent_result_cb(struct bt_conn *conn,
				  struct bt_conn_le_cs_subevent_result *result)
{
	if (conn != cs_connection || cs_cancelled || !result->step_data_buf) {
		return;
	}

	if (result->header.procedure_counter != current_procedure_counter) {
		current_procedure_counter = result->header.procedure_counter;
		memset(&cs_iq, 0, sizeof(cs_iq));
	}

	if (result->header.procedure_abort_reason !=
		    BT_HCI_LE_CS_PROCEDURE_ABORT_REASON_NO_ABORT ||
	    result->header.subevent_abort_reason !=
		    BT_HCI_LE_CS_SUBEVENT_ABORT_REASON_NO_ABORT) {
		return;
	}

	cs_step_data_parse(result);

	if (result->header.procedure_done_status == BT_CONN_LE_CS_PROCEDURE_COMPLETE &&
	    k_sem_count_get(&cs_result_sem) == 0) {
		memcpy(&cs_iq_complete, &cs_iq, sizeof(cs_iq_complete));
		k_sem_give(&cs_result_sem);
	}
}

static void cs_security_changed_cb(struct bt_conn *conn, bt_security_t level,
				   enum bt_security_err err)
{
	if (conn != cs_connection) {
		return;
	}

	if (err) {
		printk("Channel Sounding ACL security failed (err %d)\n", err);
		cs_cancelled = true;
	} else if (level >= BT_SECURITY_L2) {
		k_sem_give(&cs_security_sem);
	}
}

static void cs_capabilities_cb(struct bt_conn *conn, uint8_t status,
			       struct bt_conn_le_cs_capabilities *params)
{
	ARG_UNUSED(params);
	if (conn == cs_connection && status == BT_HCI_ERR_SUCCESS) {
		k_sem_give(&cs_capabilities_sem);
	}
}

static void cs_config_cb(struct bt_conn *conn, uint8_t status,
			 struct bt_conn_le_cs_config *config)
{
	ARG_UNUSED(config);
	if (conn == cs_connection && status == BT_HCI_ERR_SUCCESS) {
		k_sem_give(&cs_config_sem);
	}
}

static void cs_security_enable_cb(struct bt_conn *conn, uint8_t status)
{
	if (conn == cs_connection && status == BT_HCI_ERR_SUCCESS) {
		k_sem_give(&cs_security_sem);
	}
}

static void cs_procedure_enable_cb(
	struct bt_conn *conn, uint8_t status,
	struct bt_conn_le_cs_procedure_enable_complete *params)
{
	ARG_UNUSED(params);
	if (conn == cs_connection && status == BT_HCI_ERR_SUCCESS) {
		k_sem_give(&cs_enable_sem);
	}
}

static void cs_disconnected_cb(struct bt_conn *conn, uint8_t reason)
{
	ARG_UNUSED(reason);
	if (conn != cs_connection) {
		return;
	}

	cs_cancelled = true;
	k_sem_give(&cs_security_sem);
	k_sem_give(&cs_capabilities_sem);
	k_sem_give(&cs_config_sem);
	k_sem_give(&cs_enable_sem);
	k_sem_give(&cs_result_sem);
}

BT_CONN_CB_DEFINE(channel_sounding_conn_callbacks) = {
	.disconnected = cs_disconnected_cb,
	.security_changed = cs_security_changed_cb,
	.le_cs_read_remote_capabilities_complete = cs_capabilities_cb,
	.le_cs_config_complete = cs_config_cb,
	.le_cs_security_enable_complete = cs_security_enable_cb,
	.le_cs_procedure_enable_complete = cs_procedure_enable_cb,
	.le_cs_subevent_data_available = cs_subevent_result_cb,
};

static bool cs_wait(struct k_sem *sem, const char *stage)
{
	if (k_sem_take(sem, CS_WAIT_TIMEOUT) != 0 || cs_cancelled) {
		printk("Channel Sounding %s timed out\n", stage);
		return false;
	}
	return true;
}

static bool cs_call_ok(int err, const char *stage)
{
	if (err) {
		printk("Channel Sounding %s failed (err %d)\n", stage, err);
		return false;
	}
	return true;
}

static void cs_initiator_thread(void *unused1, void *unused2, void *unused3)
{
	ARG_UNUSED(unused1);
	ARG_UNUSED(unused2);
	ARG_UNUSED(unused3);

	while (true) {
		k_sem_take(&cs_start_sem, K_FOREVER);

		float estimates[CS_CALIBRATION_SAMPLES];
		uint8_t estimate_count = 0;
		const struct bt_le_cs_set_default_settings_param defaults = {
			.enable_initiator_role = true,
			.enable_reflector_role = false,
			.cs_sync_antenna_selection =
				BT_LE_CS_ANTENNA_SELECTION_OPT_REPETITIVE,
			.max_tx_power = BT_HCI_OP_LE_CS_MAX_MAX_TX_POWER,
		};

		printk("Starting Channel Sounding calibration\n");

		if (!cs_call_ok(bt_conn_set_security(cs_connection, BT_SECURITY_L2),
				"link encryption") ||
		    !cs_wait(&cs_security_sem, "link encryption") ||
		    !cs_call_ok(bt_le_cs_set_default_settings(cs_connection, &defaults),
				"default settings") ||
		    !cs_call_ok(bt_le_cs_read_remote_supported_capabilities(cs_connection),
				"capability exchange") ||
		    !cs_wait(&cs_capabilities_sem, "capability exchange")) {
			cs_complete(NAN);
			continue;
		}

		struct bt_le_cs_create_config_params config = {
			.id = CS_CONFIG_ID,
			.mode = BT_CONN_LE_CS_MAIN_MODE_2_NO_SUB_MODE,
			.min_main_mode_steps = 2,
			.max_main_mode_steps = 5,
			.main_mode_repetition = 0,
			.mode_0_steps = CS_MODE_0_STEPS,
			.role = BT_CONN_LE_CS_ROLE_INITIATOR,
			.rtt_type = BT_CONN_LE_CS_RTT_TYPE_AA_ONLY,
			.cs_sync_phy = BT_CONN_LE_CS_SYNC_1M_PHY,
			.channel_map_repetition = 1,
			.channel_selection_type = BT_CONN_LE_CS_CHSEL_TYPE_3B,
			.ch3c_shape = BT_CONN_LE_CS_CH3C_SHAPE_HAT,
			.ch3c_jump = 2,
			.cs_enhancements_1 = 1,
		};

		bt_le_cs_set_valid_chmap_bits(config.channel_map);
		if (!cs_call_ok(bt_le_cs_create_config(
				cs_connection, &config,
				BT_LE_CS_CREATE_CONFIG_CONTEXT_LOCAL_AND_REMOTE),
				"configuration") ||
		    !cs_wait(&cs_config_sem, "configuration") ||
		    !cs_call_ok(bt_le_cs_security_enable(cs_connection), "security") ||
		    !cs_wait(&cs_security_sem, "security")) {
			cs_complete(NAN);
			continue;
		}

			const struct bt_le_cs_set_procedure_parameters_param procedure = {
				.config_id = CS_CONFIG_ID,
				/* 7.5 ms ACL interval, one procedure every two events */
				.max_procedure_len = 12,
				.min_procedure_interval = 2,
				.max_procedure_interval = 2,
				.max_procedure_count = 0,
				.min_subevent_len = 11000,
				.max_subevent_len = 11000,
			.tone_antenna_config_selection =
				BT_LE_CS_TONE_ANTENNA_CONFIGURATION_A1_B1,
			.phy = BT_LE_CS_PROCEDURE_PHY_2M,
			.tx_power_delta = 0x80,
			.preferred_peer_antenna =
				BT_LE_CS_PROCEDURE_PREFERRED_PEER_ANTENNA_1,
			.snr_control_initiator = BT_LE_CS_SNR_CONTROL_NOT_USED,
			.snr_control_reflector = BT_LE_CS_SNR_CONTROL_NOT_USED,
		};
		struct bt_le_cs_procedure_enable_param enable = {
			.config_id = CS_CONFIG_ID,
			.enable = 1,
		};

		if (!cs_call_ok(bt_le_cs_set_procedure_parameters(cs_connection, &procedure),
				"procedure parameters") ||
		    !cs_call_ok(bt_le_cs_procedure_enable(cs_connection, &enable),
				"procedure enable") ||
		    !cs_wait(&cs_enable_sem, "procedure enable")) {
			cs_complete(NAN);
			continue;
		}

			while (estimate_count < CS_CALIBRATION_SAMPLES &&
			       cs_wait(&cs_result_sem, "measurement")) {
			float estimate = cs_de_ifft(cs_iq_complete.scratch);

			if (isfinite(estimate)) {
				estimates[estimate_count++] = estimate;
				printk("Channel Sounding sample %u/%u: %.3f m\n",
				       estimate_count, CS_CALIBRATION_SAMPLES,
				       (double)estimate);
				}
			}

			/* stop the calibration sweeps before creating the CIS */
			enable.enable = 0;
			k_sem_reset(&cs_enable_sem);
			if (!cs_call_ok(bt_le_cs_procedure_enable(cs_connection, &enable),
					"procedure disable") ||
			    !cs_wait(&cs_enable_sem, "procedure disable")) {
				printk("Continuing after Channel Sounding stop failure\n");
			}

			if (estimate_count > 0) {
			qsort(estimates, estimate_count, sizeof(estimates[0]), float_compare);
			cs_complete(estimates[estimate_count / 2]);
		} else {
			cs_complete(NAN);
		}
	}
}

K_THREAD_DEFINE(cs_thread_id, 6144, cs_initiator_thread, NULL, NULL, NULL,
		K_PRIO_PREEMPT(7), 0, 0);

int channel_sounding_start(struct bt_conn *conn, bool initiator,
			   channel_sounding_ready_cb_t ready_cb)
{
	if (!initiator) {
		const struct bt_le_cs_set_default_settings_param defaults = {
			.enable_initiator_role = false,
			.enable_reflector_role = true,
			.cs_sync_antenna_selection =
				BT_LE_CS_ANTENNA_SELECTION_OPT_REPETITIVE,
			.max_tx_power = BT_HCI_OP_LE_CS_MAX_MAX_TX_POWER,
		};
		int err = bt_le_cs_set_default_settings(conn, &defaults);

		if (!err) {
			printk("Channel Sounding reflector ready\n");
		}
		return err;
	}

	if (cs_connection) {
		return -EBUSY;
	}

	cs_connection = bt_conn_ref(conn);
	propagation_delay_ps = PRECISION_DELAY_UNKNOWN;
	cs_ready_cb = ready_cb;
	cs_cancelled = false;
	current_procedure_counter = UINT16_MAX;
	k_sem_reset(&cs_security_sem);
	k_sem_reset(&cs_capabilities_sem);
	k_sem_reset(&cs_config_sem);
	k_sem_reset(&cs_enable_sem);
	k_sem_reset(&cs_result_sem);
	k_sem_give(&cs_start_sem);

	return 0;
}
