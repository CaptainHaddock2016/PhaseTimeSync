/*
 * Copyright (c) 2026 Abram Daniels
 * SPDX-License-Identifier: MIT
 */
/*
 * Channel Sounding sweeps for the phase test (CONFIG_CS_PHASE_LOG) and for
 * phase sync (CONFIG_PHASE_SYNC).
 *
 * replaces channel_sounding.c. sweeps the band continuously with Inline PCT Transfer
 * off, so each board keeps its own phase measurement
 * phase test: prints it on the console, tools/cs_phase_analyze.py pairs the two logs
 * phase sync: passes it to phase_sync.c
 * the CIS is never created, so these builds have no ISO time sync
 */

#include <string.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/cs.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>

#include "cs_phase_log.h"
#include "cs_step_time.h"
#include "iso_time_sync.h"
#include "phase_clock.h"
#include "phase_sync.h"
#include "precision_time.h"

#define CS_CONFIG_ID 0
#define CS_MODE_0_STEPS 3
#define CS_WAIT_TIMEOUT K_SECONDS(10)
#define SWEEP_TIMEOUT_MS 5000 /* normally one arrives every 200 ms */

static K_SEM_DEFINE(start_sem, 0, 1);
static K_SEM_DEFINE(encryption_sem, 0, 1);
static K_SEM_DEFINE(capabilities_sem, 0, 1);
static K_SEM_DEFINE(config_sem, 0, 1);
static K_SEM_DEFINE(cs_security_sem, 0, 1);
static K_SEM_DEFINE(enable_sem, 0, 1);

/* when a sweep's last tone ended, on the timer in cs_step_time.c */
struct sweep_time {
	uint32_t ticks;
	uint16_t procedure;
	uint8_t subevent;
};

K_MSGQ_DEFINE(record_queue, sizeof(struct cs_phase_log_record), 6, 4);
K_MSGQ_DEFINE(time_queue, sizeof(struct sweep_time), 8, 4);

static const struct device *const console_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));

static struct bt_conn *cs_connection;
static bool initiator_role;
static bool cancelled;
static atomic_t dropped_records;
static atomic_t sweeps_seen;

/* this build doesn't compute distance */
uint32_t channel_sounding_delay_ps_get(void)
{
	return PRECISION_DELAY_UNKNOWN;
}

struct step_context {
	struct cs_phase_log_record *rec;
	uint8_t index;
};

static bool step_collect(struct bt_le_cs_subevent_step *step, void *user_data)
{
	struct step_context *ctx = user_data;
	struct cs_phase_log_record *rec = ctx->rec;
	uint8_t index = ctx->index++;

	if (step->mode == 0 && initiator_role &&
	    step->data_len == sizeof(struct bt_hci_le_cs_step_data_mode_0_initiator)) {
		const struct bt_hci_le_cs_step_data_mode_0_initiator *mode_0 =
			(const void *)step->data;

		rec->mode0_offset = sys_le16_to_cpu(mode_0->measured_freq_offset);
	}

	if (step->mode == BT_HCI_OP_LE_CS_MAIN_MODE_2 &&
	    step->data_len >= sizeof(struct bt_hci_le_cs_step_data_mode_2) +
				      sizeof(struct bt_hci_le_cs_step_data_tone_info) &&
	    rec->num_steps < CS_PHASE_LOG_MAX_STEPS) {
		const struct bt_hci_le_cs_step_data_mode_2 *mode_2 = (const void *)step->data;
		struct cs_phase_log_step *out = &rec->steps[rec->num_steps++];

		/* one antenna path: tone 0 is the tone, tone 1 is the extension slot */
		out->index = index;
		out->channel = step->channel;
		memcpy(out->pct, mode_2->tone_info[0].phase_correction_term, sizeof(out->pct));
		out->quality = mode_2->tone_info[0].quality_indicator;
	}

	return true;
}

static void subevent_result_cb(struct bt_conn *conn, struct bt_conn_le_cs_subevent_result *result)
{
	static struct cs_phase_log_record rec; /* too large for the RX stack */
	static uint16_t last_procedure;
	static uint8_t subevent;
	struct sweep_time time = {.ticks = cs_step_time_get()};

	if (conn != cs_connection || !result->step_data_buf) {
		return;
	}

	subevent = result->header.procedure_counter == last_procedure ? subevent + 1 : 0;
	last_procedure = result->header.procedure_counter;

	rec.role = initiator_role ? 'I' : 'R';
	rec.procedure = result->header.procedure_counter;
	rec.subevent = subevent;
	rec.acl_event = result->header.start_acl_conn_event;
	rec.freq_comp = result->header.frequency_compensation;
	rec.mode0_offset = CS_PHASE_LOG_OFFSET_UNAVAILABLE;
	rec.status = (result->header.procedure_abort_reason << 4) |
		     result->header.subevent_abort_reason;
	rec.num_steps = 0;

	struct step_context ctx = {.rec = &rec};

	bt_le_cs_step_data_parse(result->step_data_buf, step_collect, &ctx);

	atomic_inc(&sweeps_seen);
	if (IS_ENABLED(CONFIG_PHASE_SYNC)) {
		phase_sync_sweep(&rec, time.ticks);
	}
	if (!IS_ENABLED(CONFIG_CS_PHASE_LOG_RAW)) {
		return;
	}

	time.procedure = rec.procedure;
	time.subevent = rec.subevent;
	(void)k_msgq_put(&time_queue, &time, K_NO_WAIT);

	/* never block the Bluetooth RX thread on the console */
	if (k_msgq_put(&record_queue, &rec, K_NO_WAIT)) {
		atomic_inc(&dropped_records);
	}
}

/* printk may hold a lock for a whole line, so write long lines directly */
static void console_line(const char *line)
{
	while (*line) {
		uart_poll_out(console_dev, *line++);
	}
	uart_poll_out(console_dev, '\r');
	uart_poll_out(console_dev, '\n');
}

static void logger_thread(void *unused1, void *unused2, void *unused3)
{
	static struct cs_phase_log_record rec;
	static char line[CS_PHASE_LOG_LINE_MAX];

	ARG_UNUSED(unused1);
	ARG_UNUSED(unused2);
	ARG_UNUSED(unused3);

	while (true) {
		k_msgq_get(&record_queue, &rec, K_FOREVER);
		cs_phase_log_format(&rec, line);
		console_line(line);

		struct sweep_time time;

		while (k_msgq_get(&time_queue, &time, K_NO_WAIT) == 0) {
			printk("CSTIME,%c,%04x,%02x,%08x\n", rec.role, time.procedure,
			       time.subevent, time.ticks);
		}

		atomic_val_t dropped = atomic_clear(&dropped_records);

		if (dropped) {
			printk("Phase log: %ld sweeps dropped, console too slow\n", (long)dropped);
		}
	}
}

K_THREAD_DEFINE(phase_logger_id, 2048, logger_thread, NULL, NULL, NULL,
		K_PRIO_PREEMPT(10), 0, 0);

static void security_changed_cb(struct bt_conn *conn, bt_security_t level, enum bt_security_err err)
{
	if (conn != cs_connection) {
		return;
	}
	if (err) {
		printk("Phase log: link encryption failed (err %d)\n", err);
	} else if (level >= BT_SECURITY_L2) {
		k_sem_give(&encryption_sem);
	}
}

static void capabilities_cb(struct bt_conn *conn, uint8_t status,
			    struct bt_conn_le_cs_capabilities *params)
{
	ARG_UNUSED(params);
	if (conn == cs_connection && status == BT_HCI_ERR_SUCCESS) {
		k_sem_give(&capabilities_sem);
	}
}

static void config_cb(struct bt_conn *conn, uint8_t status, struct bt_conn_le_cs_config *config)
{
	if (conn != cs_connection || status != BT_HCI_ERR_SUCCESS) {
		return;
	}
	initiator_role = config->role == BT_CONN_LE_CS_ROLE_INITIATOR;
	if (IS_ENABLED(CONFIG_PHASE_SYNC)) {
		k_sem_give(&config_sem);
		return; /* otherwise it prints at every role swap */
	}
	printk("CSCFG,%c,inline_pct=%u,t_ip2=%u,t_fcs=%u,t_pm=%u\n",
	       initiator_role ? 'I' : 'R', config->cs_enhancements_1 & 1,
	       config->t_ip2_time_us, config->t_fcs_time_us, config->t_pm_time_us);
	k_sem_give(&config_sem);
}

static void cs_security_cb(struct bt_conn *conn, uint8_t status)
{
	if (conn == cs_connection && status == BT_HCI_ERR_SUCCESS) {
		k_sem_give(&cs_security_sem);
	}
}

static void procedure_enable_cb(struct bt_conn *conn, uint8_t status,
				struct bt_conn_le_cs_procedure_enable_complete *params)
{
	if (conn != cs_connection || status != BT_HCI_ERR_SUCCESS) {
		return;
	}
	if (IS_ENABLED(CONFIG_PHASE_SYNC)) {
		k_sem_give(&enable_sem);
		return;
	}
	printk("CSPROC,%c,subevent_len=%u,subevents_per_event=%u,procedure_interval=%u\n",
	       initiator_role ? 'I' : 'R', params->subevent_len, params->subevents_per_event,
	       params->procedure_interval);
	k_sem_give(&enable_sem);
}

static void disconnected_cb(struct bt_conn *conn, uint8_t reason)
{
	ARG_UNUSED(reason);
	if (conn != cs_connection) {
		return;
	}

	/* let the setup thread go if it's waiting for a reply */
	cancelled = true;
	k_sem_give(&encryption_sem);
	k_sem_give(&capabilities_sem);
	k_sem_give(&config_sem);
	k_sem_give(&cs_security_sem);
	k_sem_give(&enable_sem);

	bt_conn_unref(cs_connection);
	cs_connection = NULL;
	if (IS_ENABLED(CONFIG_PHASE_SYNC)) {
		phase_sync_disconnected();
	}
}

BT_CONN_CB_DEFINE(phase_log_conn_callbacks) = {
	.disconnected = disconnected_cb,
	.security_changed = security_changed_cb,
	.le_cs_read_remote_capabilities_complete = capabilities_cb,
	.le_cs_config_complete = config_cb,
	.le_cs_security_enable_complete = cs_security_cb,
	.le_cs_procedure_enable_complete = procedure_enable_cb,
	.le_cs_subevent_data_available = subevent_result_cb,
};

static bool stage_done(int err, struct k_sem *reply, const char *stage)
{
	if (err) {
		printk("Phase log: %s failed (err %d)\n", stage, err);
		return false;
	}
	if (reply && (k_sem_take(reply, CS_WAIT_TIMEOUT) || cancelled)) {
		printk("Phase log: %s got no reply\n", stage);
		return false;
	}
	return true;
}

static bool sweeps_wait(int count)
{
	int64_t last_at = k_uptime_get();
	int seen = 0;

	atomic_set(&sweeps_seen, 0);
	while (seen < count) {
		int now_seen = atomic_get(&sweeps_seen);

		if (cancelled) {
			return false;
		}
		if (now_seen != seen) {
			seen = now_seen;
			last_at = k_uptime_get();
		} else if (k_uptime_get() - last_at > SWEEP_TIMEOUT_MS) {
			printk("Phase log: the sweeps have stopped\n");
			return false;
		}
		k_sleep(K_MSEC(20));
	}
	return true;
}

/* let the other board start the sweeps. the controller only allows one configuration
 * at a time, so this one has to go first. takes about 0.4 s
 */
static bool roles_swap(struct bt_conn *conn, struct bt_le_cs_create_config_params *config,
		       const struct bt_le_cs_set_procedure_parameters_param *procedure)
{
	const struct bt_le_cs_procedure_enable_param disable = {.config_id = CS_CONFIG_ID};
	const struct bt_le_cs_procedure_enable_param enable = {.config_id = CS_CONFIG_ID,
							       .enable = 1};

	config->role = config->role == BT_CONN_LE_CS_ROLE_INITIATOR ?
		BT_CONN_LE_CS_ROLE_REFLECTOR : BT_CONN_LE_CS_ROLE_INITIATOR;

	if (!stage_done(bt_le_cs_procedure_enable(conn, &disable), NULL, "procedure stop")) {
		return false;
	}
	k_sleep(K_MSEC(150));
	if (!stage_done(bt_le_cs_remove_config(conn, CS_CONFIG_ID), NULL, "remove configuration")) {
		return false;
	}
	k_sleep(K_MSEC(150));
	k_sem_reset(&config_sem);
	k_sem_reset(&enable_sem);
	return stage_done(bt_le_cs_create_config(conn, config,
						 BT_LE_CS_CREATE_CONFIG_CONTEXT_LOCAL_AND_REMOTE),
			  &config_sem, "configuration") &&
	       stage_done(bt_le_cs_set_procedure_parameters(conn, procedure), NULL,
			  "procedure parameters") &&
	       stage_done(bt_le_cs_procedure_enable(conn, &enable), &enable_sem,
			  "procedure enable");
}

/* phase sync only. swap roles to calibrate, then every few seconds for as long as the
 * link lasts, so the receiver can keep correcting the fixed delay. returns on failure */
static void roles_alternate(struct bt_conn *conn, struct bt_le_cs_create_config_params *config,
			    const struct bt_le_cs_set_procedure_parameters_param *procedure)
{
	if (!sweeps_wait(PHASE_FIRST_SWEEPS)) {
		return;
	}
	for (int swap = 0; swap < PHASE_ROLE_SWAPS; swap++) {
		if (!roles_swap(conn, config, procedure) || !sweeps_wait(PHASE_SWEEPS_PER_ROLE)) {
			return;
		}
	}
	if (!sweeps_wait(PHASE_LOCK_SWEEPS)) {
		return;
	}
	while (true) {
		/* right after a pulse, so sweeps are back well before the next one */
		k_sleep(K_MSEC(MAX(phase_sync_pulse_ms(), 0) + 5));
		if (!roles_swap(conn, config, procedure) || !sweeps_wait(PHASE_SWEEPS_PER_CHECK)) {
			return;
		}
	}
}

static void sweeps_start(struct bt_conn *conn)
{
	const struct bt_le_cs_set_default_settings_param defaults = {
		.enable_initiator_role = true,
		.enable_reflector_role = IS_ENABLED(CONFIG_PHASE_SYNC),
		.cs_sync_antenna_selection = BT_LE_CS_ANTENNA_SELECTION_OPT_REPETITIVE,
		.max_tx_power = 0, /* dBm: the boards are cabled or close together */
	};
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
		/* bit 0 clear: the reflector must not fold its phase into its reply */
		.cs_enhancements_1 = 0,
	};
	const struct bt_le_cs_set_procedure_parameters_param procedure = {
		.config_id = CS_CONFIG_ID,
		/* 0.625 ms units, so two per connection interval unit */
		.max_procedure_len = CS_PHASE_LOG_CONN_INTERVAL_UNITS * 2 *
				     (CS_PHASE_LOG_PROCEDURE_INTERVAL - 1),
		.min_procedure_interval = CS_PHASE_LOG_PROCEDURE_INTERVAL,
		.max_procedure_interval = CS_PHASE_LOG_PROCEDURE_INTERVAL,
		.max_procedure_count = 0,
		.min_subevent_len = CS_PHASE_LOG_SUBEVENT_LEN_US,
		.max_subevent_len = CS_PHASE_LOG_SUBEVENT_LEN_US,
		.tone_antenna_config_selection = BT_LE_CS_TONE_ANTENNA_CONFIGURATION_A1_B1,
		.phy = BT_LE_CS_PROCEDURE_PHY_2M,
		.tx_power_delta = 0x80,
		.preferred_peer_antenna = BT_LE_CS_PROCEDURE_PREFERRED_PEER_ANTENNA_1,
		.snr_control_initiator = BT_LE_CS_SNR_CONTROL_NOT_USED,
		.snr_control_reflector = BT_LE_CS_SNR_CONTROL_NOT_USED,
	};
	const struct bt_le_cs_procedure_enable_param enable = {
		.config_id = CS_CONFIG_ID,
		.enable = 1,
	};

	bt_le_cs_set_valid_chmap_bits(config.channel_map);

	if (stage_done(bt_conn_set_security(conn, BT_SECURITY_L2), &encryption_sem,
		       "link encryption") &&
	    stage_done(bt_le_cs_set_default_settings(conn, &defaults), NULL, "default settings") &&
	    stage_done(bt_le_cs_read_remote_supported_capabilities(conn), &capabilities_sem,
		       "capability exchange") &&
	    stage_done(bt_le_cs_create_config(conn, &config,
					      BT_LE_CS_CREATE_CONFIG_CONTEXT_LOCAL_AND_REMOTE),
		       &config_sem, "configuration") &&
	    stage_done(bt_le_cs_security_enable(conn), &cs_security_sem, "CS security") &&
	    stage_done(bt_le_cs_set_procedure_parameters(conn, &procedure), NULL,
		       "procedure parameters") &&
	    stage_done(bt_le_cs_procedure_enable(conn, &enable), &enable_sem,
		       "procedure enable")) {
		printk("Phase log: sweeping, one procedure every %u ms\n",
		       CS_PHASE_LOG_CONN_INTERVAL_UNITS * 5 / 4 * CS_PHASE_LOG_PROCEDURE_INTERVAL);
		if (IS_ENABLED(CONFIG_PHASE_SYNC) &&
		    stage_done(phase_sync_connect(conn), NULL, "data channel")) {
			roles_alternate(conn, &config, &procedure);
		}
	}
	if (IS_ENABLED(CONFIG_PHASE_SYNC) && !cancelled) {
		/* without sweeps the receiver would drift away unnoticed, so start over */
		printk("Phase log: reconnecting\n");
		(void)bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
	}
}

static void setup_thread(void *unused1, void *unused2, void *unused3)
{
	ARG_UNUSED(unused1);
	ARG_UNUSED(unused2);
	ARG_UNUSED(unused3);

	while (true) {
		k_sem_take(&start_sem, K_FOREVER);

		/* hold a reference, because a disconnect drops the shared one */
		struct bt_conn *conn = cs_connection ? bt_conn_ref(cs_connection) : NULL;

		if (conn) {
			sweeps_start(conn);
			bt_conn_unref(conn);
		}
	}
}

K_THREAD_DEFINE(phase_setup_id, 3072, setup_thread, NULL, NULL, NULL,
		K_PRIO_PREEMPT(7), 0, 0);

int channel_sounding_start(struct bt_conn *conn, bool initiator,
			   channel_sounding_ready_cb_t ready_cb)
{
	/* never called, the CIS would compete with the sweeps for radio time */
	ARG_UNUSED(ready_cb);

	if (cs_connection) {
		return -EBUSY;
	}

	initiator_role = initiator;
	cancelled = false;
	k_sem_reset(&encryption_sem);
	k_sem_reset(&capabilities_sem);
	k_sem_reset(&config_sem);
	k_sem_reset(&cs_security_sem);
	k_sem_reset(&enable_sem);
	/* the reflector needs this too, subevent results are filtered on it */
	cs_connection = bt_conn_ref(conn);

	int time_err = cs_step_time_init();

	if (time_err) {
		printk("Phase log: step timing unavailable (err %d)\n", time_err);
	}

	if (initiator) {
		k_sem_give(&start_sem);
		return 0;
	}

	const struct bt_le_cs_set_default_settings_param defaults = {
		.enable_initiator_role = IS_ENABLED(CONFIG_PHASE_SYNC),
		.enable_reflector_role = true,
		.cs_sync_antenna_selection = BT_LE_CS_ANTENNA_SELECTION_OPT_REPETITIVE,
		.max_tx_power = 0,
	};
	int err = bt_le_cs_set_default_settings(conn, &defaults);

	if (!err) {
		printk("Phase log: reflector ready\n");
	}
	return err;
}
