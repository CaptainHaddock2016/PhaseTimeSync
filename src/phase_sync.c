/*
 * Copyright (c) 2026 Abram Daniels
 * SPDX-License-Identifier: MIT
 */
/*
 * 1 PPS from Channel Sounding phases (CONFIG_PHASE_SYNC).
 *
 * after every sweep the master sends its phases, the end time of its last tone and
 * the time of its next pulse. the receiver combines them with its own and steers its
 * 32 MHz crystal until both boards' timers tick together (see phase_clock.h)
 * each board's timer then drives P1.14 directly, no software in the path
 *
 * the receiver also pulses before that, to a fraction of a microsecond. its PULSE lines
 * end in "rough" until the clock has settled, then in "locked"
 */

#include <math.h>
#include <string.h>

#include <gpiote_nrfx.h>
#include <hal/nrf_gpio.h>
#include <hal/nrf_oscillators.h>
#include <hal/nrf_timer.h>
#include <helpers/nrfx_gppi.h>
#include <nrfx_gpiote.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/l2cap.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>

#include "cs_step_time.h"
#include "iso_time_sync.h"
#include "phase_clock.h"
#include "phase_sync.h"

#define IS_MASTER IS_ENABLED(CONFIG_ISO_TIME_SYNC_ROLE_MASTER)

#define PULSE_NODE DT_ALIAS(timepulse0)
#define PULSE_PIN NRF_DT_GPIOS_TO_PSEL(PULSE_NODE, gpios)
#define WIRE_PIN NRF_GPIO_PIN_MAP(1, 12) /* other board's P1.14, for CONFIG_PHASE_SYNC_WIRE_CHECK */
#define TICKS_PER_US 16
#define PULSE_TICKS (CONFIG_TIMEPULSE_INTERVAL_US * TICKS_PER_US)
#define PULSE_WIDTH_TICKS (CONFIG_TIMEPULSE_WIDTH_US * TICKS_PER_US)

/* compare channels of STEP_TIMER. channel 0 has the last tone's end time */
#define CC_RISE 1
#define CC_FALL 2
#define CC_CONTROL 3
#define CC_NOW 4
#define CC_WIRE 5

#define MIN_AHEAD_TICKS (4 * TICKS_PER_US)
#define AIM_AHEAD_TICKS PHASE_TICKS_PER_MS /* leave a pulse alone when it's this close */
#define LOCK_TIMEOUT_MS 90000

#define PHASE_PSM 0x0081
#define SCAN_RANGE_NS 35 /* a little over half a tick each way */

struct phase_message {
	uint16_t procedure;
	uint8_t initiator;
	uint8_t count;
	uint32_t end_ticks;
	uint32_t pulse_ticks; /* the master's next pulse */
	uint32_t pulse_number;
	struct {
		uint8_t step;
		uint8_t turns; /* in 1/256 turn */
	} __packed phases[CS_PHASE_LOG_MAX_STEPS];
} __packed;

/* the receiver's half of recent sweeps, kept until the master's half arrives */
struct own_sweep {
	bool valid;
	bool initiator;
	uint8_t count;
	uint16_t procedure;
	uint32_t end_ticks;
	struct phase_point phases[CS_PHASE_LOG_MAX_STEPS];
};

struct pulse_report {
	uint32_t number;
	int32_t error_ps;
	int32_t bias_ps;
	int32_t wire_ticks;
	bool wire_seen;
	bool locked;
	bool pin_rose; /* pin was high just after the rising edge */
	bool pin_fell; /* pin was low just after the falling edge */
};

K_MSGQ_DEFINE(message_queue, sizeof(struct phase_message), 3, 4);
K_MSGQ_DEFINE(pulse_queue, sizeof(struct pulse_report), 4, 4);
NET_BUF_POOL_DEFINE(tx_pool, 2, BT_L2CAP_SDU_BUF_SIZE(sizeof(struct phase_message)),
		    CONFIG_BT_CONN_TX_USER_DATA_SIZE, NULL);
NET_BUF_POOL_DEFINE(rx_pool, 2, BT_L2CAP_SDU_BUF_SIZE(sizeof(struct phase_message)), 8, NULL);

static struct bt_l2cap_le_chan channel;
static bool channel_open;

static struct own_sweep own_sweeps[4];
static struct phase_clock phase_clock;
static uint8_t base_code;
static bool pulsing;
static bool settled;          /* the receiver's pulses aren't rough anymore */
static uint32_t pulse_number; /* the next pulse */
static uint32_t pulse_master; /* its time on the master's timer */
static uint32_t pulse_at;     /* its time on this board's timer */
static uint32_t rose_at;
static bool pulse_high;
static struct pulse_report report;
static int64_t connected_at;
static atomic_t restart;

static nrfx_gppi_handle_t rise_route;
static nrfx_gppi_handle_t fall_route;

static uint32_t ticks_now(void)
{
	nrf_timer_task_trigger(STEP_TIMER, nrf_timer_capture_task_get(CC_NOW));
	return nrf_timer_cc_get(STEP_TIMER, CC_NOW);
}

static bool event_take(uint32_t cc)
{
	nrf_timer_event_t event = nrf_timer_compare_event_get(cc);

	if (!nrf_timer_event_check(STEP_TIMER, event)) {
		return false;
	}
	nrf_timer_event_clear(STEP_TIMER, event);
	return true;
}

static void crystal_set(uint8_t code)
{
	NRF_OSCILLATORS->XOSC32M.CONFIG.INTCAP = code;
}

/* call with interrupts off, or from the timer interrupt */
static void control_run(void)
{
	uint32_t wake;

	do {
		uint8_t code = phase_clock_step(&phase_clock, ticks_now(), &wake);

		phase_clock_applied(&phase_clock, ticks_now());
		crystal_set(code);
		nrf_timer_cc_set(STEP_TIMER, CC_CONTROL, wake);
		/* if the compare value has already passed, it won't match for minutes */
	} while ((int32_t)(wake - ticks_now()) < MIN_AHEAD_TICKS);
}

int32_t phase_sync_pulse_ms(void)
{
	unsigned int key = irq_lock();
	int32_t ticks = (int32_t)(pulse_at - ticks_now());

	irq_unlock(key);
	return ticks / PHASE_TICKS_PER_MS;
}

static uint32_t pulse_local(void)
{
	return IS_MASTER ? pulse_master : phase_clock_local(&phase_clock, pulse_master);
}

/* the falling edge gets set once the pulse has started, because this can move the next
 * pulse while the current one is still high */
static void pulse_set(uint32_t at)
{
	pulse_at = at;
	phase_clock.pulse_at = at;
	nrf_timer_cc_set(STEP_TIMER, CC_RISE, at);
}

static void pulses_enable(bool enable)
{
	if (enable == pulsing) {
		return;
	}
	pulsing = enable;
	pulse_high = false;
	if (enable) {
		(void)event_take(CC_RISE);
		(void)event_take(CC_FALL);
		nrfx_gppi_conn_enable(rise_route);
	} else {
		nrfx_gppi_conn_disable(rise_route); /* the falling edge stays connected */
	}
}

static void timer_isr(const void *unused)
{
	ARG_UNUSED(unused);

	if (event_take(CC_RISE) && pulsing) {
		report.pin_rose = nrf_gpio_pin_read(PULSE_PIN);
		report.number = pulse_number;
		report.bias_ps = (int32_t)(phase_clock.bias_ns * 1000);
		report.locked = settled;
		report.error_ps = IS_MASTER ? 0 :
			(int32_t)(phase_clock_pulse_error(&phase_clock, pulse_master, pulse_at) *
				  1000);
		rose_at = pulse_at;
		pulse_high = true;
		nrf_timer_cc_set(STEP_TIMER, CC_FALL, rose_at + PULSE_WIDTH_TICKS);
		pulse_master += PULSE_TICKS;
		pulse_number++;
		pulse_set(pulse_local());
	}
	if (event_take(CC_FALL) && pulsing && pulse_high) {
		uint32_t wire = nrf_timer_cc_get(STEP_TIMER, CC_WIRE);

		pulse_high = false;
		report.pin_fell = !nrf_gpio_pin_read(PULSE_PIN);

		/* the other board's edge, relative to ours */
		report.wire_ticks = (int32_t)(wire - rose_at);
		report.wire_seen = report.wire_ticks > -PULSE_WIDTH_TICKS &&
				   report.wire_ticks < PULSE_WIDTH_TICKS;
		(void)k_msgq_put(&pulse_queue, &report, K_NO_WAIT);

		if (IS_ENABLED(CONFIG_PHASE_SYNC_WIRE_CHECK) && !IS_MASTER) {
			/* sweep the pulse by 1 ns a second, up and down. the captured tick then
			 * changes at an exact error, which is way finer than one tick */
			int place = pulse_number % (4 * SCAN_RANGE_NS);
			/* eight scans together step by 1/8 ns, so averaging them helps */
			int eighths = pulse_number / (4 * SCAN_RANGE_NS) * 5 % 8;

			place = place < 2 * SCAN_RANGE_NS ? place : 4 * SCAN_RANGE_NS - place;
			phase_clock.bias_ns = place - SCAN_RANGE_NS + eighths / 8.0f;
		}
	}
	if (event_take(CC_CONTROL) && phase_clock.stage == PHASE_LOCKED) {
		control_run();
	}
}

/* replaces timepulse_output.c */
int timepulse_output_init(void)
{
	static nrfx_gppi_handle_t wire_route;
	nrfx_gpiote_t *gpiote = &GPIOTE_NRFX_INST_BY_NODE(NRF_DT_GPIOTE_NODE(PULSE_NODE, gpios));
	const nrfx_gpiote_output_config_t output = {
		.drive = NRF_GPIO_PIN_H0H1,
		.input_connect = NRF_GPIO_PIN_INPUT_CONNECT, /* for pin_rose and pin_fell */
		.pull = NRF_GPIO_PIN_NOPULL,
	};
	nrfx_gpiote_task_config_t task = {
		.polarity = NRF_GPIOTE_POLARITY_LOTOHI,
		.init_val = NRF_GPIOTE_INITIAL_VALUE_LOW,
	};
	int err = cs_step_time_init();

	if (err) {
		return err;
	}
	base_code = NRF_OSCILLATORS->XOSC32M.CONFIG.INTCAP;
	phase_clock_init(&phase_clock, base_code);

	err = nrfx_gpiote_channel_alloc(gpiote, &task.task_ch);
	err = err ? err : nrfx_gpiote_output_configure(gpiote, PULSE_PIN, &output, &task);
	if (err) {
		return err;
	}
	nrfx_gpiote_out_task_enable(gpiote, PULSE_PIN);

	err = nrfx_gppi_conn_alloc(
		nrf_timer_event_address_get(STEP_TIMER, nrf_timer_compare_event_get(CC_RISE)),
		nrfx_gpiote_set_task_address_get(gpiote, PULSE_PIN), &rise_route);
	err = err ? err : nrfx_gppi_conn_alloc(
		nrf_timer_event_address_get(STEP_TIMER, nrf_timer_compare_event_get(CC_FALL)),
		nrfx_gpiote_clr_task_address_get(gpiote, PULSE_PIN), &fall_route);
	if (err) {
		return err;
	}
	nrfx_gppi_conn_enable(fall_route);

	if (IS_ENABLED(CONFIG_PHASE_SYNC_WIRE_CHECK)) {
		static uint8_t wire_channel;
		const nrf_gpio_pin_pull_t pull = NRF_GPIO_PIN_PULLDOWN;
		const nrfx_gpiote_trigger_config_t trigger = {
			.trigger = NRFX_GPIOTE_TRIGGER_LOTOHI,
			.p_in_channel = &wire_channel,
		};
		const nrfx_gpiote_input_pin_config_t input = {
			.p_pull_config = &pull,
			.p_trigger_config = &trigger,
		};

		err = nrfx_gpiote_channel_alloc(gpiote, &wire_channel);
		err = err ? err : nrfx_gpiote_input_configure(gpiote, WIRE_PIN, &input);
		if (err) {
			return err;
		}
		nrfx_gpiote_trigger_enable(gpiote, WIRE_PIN, false);
		err = nrfx_gppi_conn_alloc(
			nrfx_gpiote_in_event_address_get(gpiote, WIRE_PIN),
			nrf_timer_task_address_get(STEP_TIMER, nrf_timer_capture_task_get(CC_WIRE)),
			&wire_route);
		if (err) {
			return err;
		}
		nrfx_gppi_conn_enable(wire_route);
	}

	IRQ_CONNECT(STEP_TIMER_IRQN, 1, timer_isr, NULL, 0);
	nrf_timer_int_enable(STEP_TIMER, nrf_timer_compare_int_get(CC_RISE) |
					 nrf_timer_compare_int_get(CC_FALL) |
					 nrf_timer_compare_int_get(CC_CONTROL));
	if (IS_MASTER) {
		pulse_master = ticks_now() + PULSE_TICKS;
		pulse_number = 1;
		pulse_set(pulse_local());
		pulses_enable(true);
	}
	irq_enable(STEP_TIMER_IRQN);

	printk("Phase sync: 1 PPS on P%d.%02d, crystal setting %u\n",
	       DT_PROP(DT_GPIO_CTLR(PULSE_NODE, gpios), port), DT_GPIO_PIN(PULSE_NODE, gpios),
	       base_code);
	return 0;
}

/* the 1 us timepulse isn't used in this build */
void timepulse_output_schedule_at(uint32_t timestamp_us)
{
	ARG_UNUSED(timestamp_us);
}

static uint16_t pct_turns(const uint8_t pct[3])
{
	uint32_t bits = sys_get_le24(pct);
	int32_t i = (int32_t)(bits << 20) >> 20;
	int32_t q = (int32_t)(bits << 8) >> 20;

	return (uint16_t)(int32_t)lroundf(atan2f(q, i) * (65536.0f / 6.28318531f));
}

static void master_send(const struct cs_phase_log_record *rec, uint32_t ticks)
{
	static struct phase_message msg;
	struct net_buf *buf;
	unsigned int key;

	if (!channel_open) {
		return;
	}
	buf = net_buf_alloc(&tx_pool, K_NO_WAIT);
	if (!buf) {
		return; /* the receiver can miss some sweeps */
	}

	msg.procedure = rec->procedure;
	msg.initiator = rec->role == 'I';
	msg.end_ticks = ticks;
	msg.count = 0;
	key = irq_lock();
	msg.pulse_ticks = pulse_at;
	msg.pulse_number = pulse_number;
	irq_unlock(key);
	for (int n = 0; n < rec->num_steps; n++) {
		if (rec->steps[n].quality == 0) {
			msg.phases[msg.count].step = rec->steps[n].index;
			msg.phases[msg.count++].turns =
				(uint8_t)((pct_turns(rec->steps[n].pct) + 128) >> 8);
		}
	}

	net_buf_reserve(buf, BT_L2CAP_SDU_CHAN_SEND_RESERVE);
	net_buf_add_mem(buf, &msg,
			offsetof(struct phase_message, phases) + msg.count * sizeof(msg.phases[0]));
	if (bt_l2cap_chan_send(&channel.chan, buf) < 0) {
		net_buf_unref(buf);
	}
}

static void receiver_keep(const struct cs_phase_log_record *rec, uint32_t ticks)
{
	struct own_sweep *own = &own_sweeps[rec->procedure % ARRAY_SIZE(own_sweeps)];
	unsigned int key = irq_lock();

	phase_clock_sweep_ended(&phase_clock, ticks);
	own->valid = false;
	irq_unlock(key);

	own->initiator = rec->role == 'I';
	own->procedure = rec->procedure;
	own->end_ticks = ticks;
	own->count = 0;
	for (int n = 0; n < rec->num_steps; n++) {
		if (rec->steps[n].quality == 0) {
			own->phases[own->count++] = (struct phase_point){
				.step = rec->steps[n].index,
				.channel = rec->steps[n].channel,
				.turns = pct_turns(rec->steps[n].pct),
			};
		}
	}
	own->valid = true;
}

void phase_sync_sweep(const struct cs_phase_log_record *rec, uint32_t ticks)
{
	if (rec->status || rec->num_steps == 0) {
		return;
	}
	if (IS_MASTER) {
		master_send(rec, ticks);
	} else {
		receiver_keep(rec, ticks);
	}
}

/* join both halves of a sweep */
static bool sweep_join(const struct phase_message *msg, struct phase_sweep *sweep)
{
	const struct own_sweep *own = &own_sweeps[msg->procedure % ARRAY_SIZE(own_sweeps)];

	if (!own->valid || own->procedure != msg->procedure || own->initiator == msg->initiator) {
		return false;
	}
	sweep->master_initiated = msg->initiator;
	sweep->master_ticks = msg->end_ticks;
	sweep->local_ticks = own->end_ticks;
	sweep->count = 0;
	for (int a = 0, b = 0; a < own->count && b < msg->count;) {
		if (own->phases[a].step < msg->phases[b].step) {
			a++;
		} else if (own->phases[a].step > msg->phases[b].step) {
			b++;
		} else {
			uint16_t master = msg->phases[b].turns << 8;
			struct phase_point *point = &sweep->points[sweep->count++];

			*point = own->phases[a];
			point->turns = msg->initiator ? point->turns - master
						      : master - point->turns;
			a++;
			b++;
		}
	}
	return own->valid;
}

/* call with interrupts off
 * starts the pulses as soon as there is an estimate, or moves the next one to the latest
 * estimate. returns true if they just started */
static bool pulse_aim(const struct phase_message *msg)
{
	uint32_t now = ticks_now();

	if (!pulsing) {
		if (phase_clock.stage != PHASE_LOCKED && !phase_clock.rough.valid) {
			return false;
		}
		pulse_master = msg->pulse_ticks;
		pulse_number = msg->pulse_number;
		while ((int32_t)(pulse_local() - now) < 20 * PHASE_TICKS_PER_MS) {
			pulse_master += PULSE_TICKS;
			pulse_number++;
		}
		pulse_set(pulse_local());
		pulses_enable(true);
		return true;
	}

	uint32_t at = pulse_local();

	if (at != pulse_at && (int32_t)(pulse_at - now) > AIM_AHEAD_TICKS &&
	    (int32_t)(at - now) > AIM_AHEAD_TICKS) {
		pulse_set(at);
	}
	return false;
}

static void receiver_reset(void)
{
	unsigned int key = irq_lock();

	pulses_enable(false);
	settled = false;
	phase_clock_init(&phase_clock, base_code);
	crystal_set(base_code);
	irq_unlock(key);
	k_msgq_purge(&message_queue);
	connected_at = k_uptime_get();
}

static void receiver_thread(void *unused1, void *unused2, void *unused3)
{
	static struct phase_message msg;
	static struct phase_sweep sweep;
	static const char *const stages[] = {"swapping roles", "measuring the crystal", "LOCKED"};

	ARG_UNUSED(unused1);
	ARG_UNUSED(unused2);
	ARG_UNUSED(unused3);

	while (!IS_MASTER) {
		struct phase_measurement m;
		enum phase_stage before;
		uint32_t delay_checks;
		bool usable;
		bool used = false;
		bool started;
		bool now_settled = false;

		k_msgq_get(&message_queue, &msg, K_FOREVER);
		if (atomic_clear(&restart)) {
			receiver_reset();
			continue;
		}

		int64_t began = k_uptime_get();

		if (!sweep_join(&msg, &sweep)) {
			continue;
		}
		usable = phase_clock_measure(&phase_clock, &sweep, &m);

		int32_t took_ms = (int32_t)(k_uptime_get() - began);
		unsigned int key = irq_lock();

		before = phase_clock.stage;
		delay_checks = before == PHASE_LOCKED ? phase_clock.delay_checks : 0;
		phase_clock_rough(&phase_clock, &sweep, usable ? &m : NULL);
		if (usable) {
			used = phase_clock_update(&phase_clock, &m, ticks_now());
			if (phase_clock.stage != PHASE_LOCKED) {
				crystal_set(phase_clock.code);
			} else if (before != PHASE_LOCKED) {
				control_run();
			} else if (!settled && phase_clock.settled == PHASE_SETTLED) {
				settled = true;
				now_settled = true;
			}
		}
		started = pulse_aim(&msg);
		irq_unlock(key);

		if (started) {
			printk("Phase sync: rough pulses on\n");
		}
		if (!usable) {
			continue;
		}

		if (phase_clock.stage != before) {
			printk("Phase sync: %s, fixed delay %d ps\n", stages[phase_clock.stage],
			       (int32_t)(phase_clock.delay_ns * 1000));
		}
		if (phase_clock.stage == PHASE_LOCKED && before != PHASE_LOCKED) {
			for (int c = phase_clock.code_low; c <= phase_clock.code_high; c++) {
				printk("Phase sync: crystal setting %d drifts %d ppb\n", c,
				       (int32_t)(phase_clock.code_rate[c] * 1000));
			}
		}
		if (now_settled) {
			printk("Phase sync: settled, pulses locked\n");
		}
		if (phase_clock.stage == PHASE_LOCKED && phase_clock.delay_checks != delay_checks) {
			/* swap number, fixed delay (ps), residual that corrected it (ps) */
			printk("DELAY,%u,%d,%d\n", phase_clock.delay_checks,
			       (int32_t)(phase_clock.delay_ns * 1000),
			       (int32_t)(phase_clock.residual_ns * 1000));
		}
		printk("PSYNC,%04x,%d,%d,%u,%d,%d,%d,%d,%d\n", msg.procedure, phase_clock.stage,
		       used, phase_clock.code, (int32_t)(m.rate_ppm * 1000),
		       (int32_t)(m.coherence * 1000), (int32_t)(phase_clock.residual_ns * 1000),
		       (int32_t)(phase_clock.rate_trim * 1000000), took_ms);

		if (phase_clock.stage != PHASE_LOCKED &&
		    k_uptime_get() - connected_at > LOCK_TIMEOUT_MS && channel.chan.conn) {
			printk("Phase sync: no lock, reconnecting\n");
			(void)bt_conn_disconnect(channel.chan.conn,
						 BT_HCI_ERR_REMOTE_USER_TERM_CONN);
		}
	}
}

K_THREAD_DEFINE(phase_receiver_id, 4096, receiver_thread, NULL, NULL, NULL,
		K_PRIO_PREEMPT(8), 0, 0);

static void pulse_thread(void *unused1, void *unused2, void *unused3)
{
	struct pulse_report pulse;

	ARG_UNUSED(unused1);
	ARG_UNUSED(unused2);
	ARG_UNUSED(unused3);

	while (true) {
		k_msgq_get(&pulse_queue, &pulse, K_FOREVER);
		k_sched_lock(); /* keep the line in one piece */
		printk("PULSE,%c,%u,%d,%d,", IS_MASTER ? 'M' : 'R', pulse.number, pulse.error_ps,
		       pulse.bias_ps);
		if (IS_ENABLED(CONFIG_PHASE_SYNC_WIRE_CHECK) && pulse.wire_seen) {
			printk("%d", pulse.wire_ticks);
		} else {
			printk("-");
		}
		printk(",%s%s\n", pulse.pin_rose && pulse.pin_fell ? "pin ok" : "PIN STUCK",
		       IS_MASTER ? "" : pulse.locked ? ",locked" : ",rough");
		k_sched_unlock();
	}
}

K_THREAD_DEFINE(phase_pulse_id, 1536, pulse_thread, NULL, NULL, NULL, K_PRIO_PREEMPT(9), 0, 0);

static void channel_connected(struct bt_l2cap_chan *chan)
{
	ARG_UNUSED(chan);
	channel_open = true;
	printk("Phase sync: data channel open\n");
}

static void channel_disconnected(struct bt_l2cap_chan *chan)
{
	ARG_UNUSED(chan);
	channel_open = false;
}

static struct net_buf *channel_alloc(struct bt_l2cap_chan *chan)
{
	ARG_UNUSED(chan);
	return net_buf_alloc(&rx_pool, K_NO_WAIT);
}

static int channel_recv(struct bt_l2cap_chan *chan, struct net_buf *buf)
{
	static struct phase_message msg;
	const size_t header = offsetof(struct phase_message, phases);

	ARG_UNUSED(chan);
	if (buf->len < header || buf->len > sizeof(msg)) {
		return 0;
	}
	memcpy(&msg, buf->data, buf->len);
	if (buf->len == header + msg.count * sizeof(msg.phases[0])) {
		(void)k_msgq_put(&message_queue, &msg, K_NO_WAIT);
	}
	return 0;
}

static const struct bt_l2cap_chan_ops channel_ops = {
	.connected = channel_connected,
	.disconnected = channel_disconnected,
	.alloc_buf = channel_alloc,
	.recv = channel_recv,
};

static void channel_prepare(void)
{
	memset(&channel, 0, sizeof(channel));
	channel.chan.ops = &channel_ops;
	channel.rx.mtu = sizeof(struct phase_message);
}

static int channel_accept(struct bt_conn *conn, struct bt_l2cap_server *server,
			  struct bt_l2cap_chan **chan)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(server);
	if (channel_open) {
		return -ENOMEM;
	}
	channel_prepare();
	*chan = &channel.chan;
	atomic_set(&restart, 1);
	return 0;
}

static struct bt_l2cap_server channel_server = {
	.psm = PHASE_PSM,
	.sec_level = BT_SECURITY_L2,
	.accept = channel_accept,
};

int phase_sync_connect(struct bt_conn *conn)
{
	channel_prepare();
	return bt_l2cap_chan_connect(conn, &channel.chan, PHASE_PSM);
}

/* no sweeps means no correction. no pulse is better than one that slowly walks away */
void phase_sync_disconnected(void)
{
	if (!IS_MASTER) {
		receiver_reset();
	}
}

static int channel_server_init(void)
{
	return IS_MASTER ? 0 : bt_l2cap_server_register(&channel_server);
}

SYS_INIT(channel_server_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
