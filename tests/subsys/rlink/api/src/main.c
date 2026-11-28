/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Basalte bv
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Two reliable links in one image, connected by a test transport that hands the frames of one to
 * the other from a work item. A side can be taken down, which cuts it off the wire both ways.
 */

#include <errno.h>
#include <string.h>

#include <zephyr/irq_offload.h>
#include <zephyr/kernel.h>
#include <zephyr/rlink/rlink.h>
#include <zephyr/rlink/transport.h>
#include <zephyr/ztest.h>

#define MTU             256
#define RETX_MS         100
#define CONNECT_TIMEOUT 1000
#define RX_BUFFERS      CONFIG_RLINK_RX_BUFFERS
#define MAX_RETX        CONFIG_RLINK_MAX_RETRANSMITS
/* Long enough for the retransmissions to end a session */
#define GONE_MS         (2 * (MAX_RETX + 1) * RETX_MS)
/* What the messages are tagged with */
#define TAG             0x5aU

struct pipe_config {
	struct rlink *peer;
};

struct pipe_data {
	struct rlink *link;
	struct k_work work;
	/* On the wire: sends, and takes what the peer sends */
	bool up;
};

static void pipe_work_handler(struct k_work *work)
{
	struct pipe_data *data = CONTAINER_OF(work, struct pipe_data, work);
	const struct pipe_config *cfg = data->link->config->transport_config;
	struct pipe_data *peer = cfg->peer->config->transport_data;

	while (data->up && rlink_pending(data->link)) {
		const uint8_t *frame;
		size_t len;

		frame = rlink_tx_prepare(data->link, &len);

		if (!peer->up) {
			continue;
		}

		memcpy(rlink_rx_buf(cfg->peer), frame, len);
		(void)rlink_rx(cfg->peer, len, true);
	}
}

static int pipe_open(struct rlink *link)
{
	struct pipe_data *data = link->config->transport_data;

	k_work_init(&data->work, pipe_work_handler);
	data->up = true;

	return 0;
}

static void pipe_kick(struct rlink *link)
{
	struct pipe_data *data = link->config->transport_data;

	k_work_submit(&data->work);
}

static const struct rlink_transport_api pipe_api = {
	.open = pipe_open,
	.kick = pipe_kick,
};

static struct rlink pipe_a_link;
static struct rlink pipe_b_link;

#define PIPE_DEFINE(name, peer_name)                                                               \
	static struct pipe_data name##_data = {                                                    \
		.link = &name##_link,                                                              \
	};                                                                                         \
	static const struct pipe_config name##_config = {                                          \
		.peer = &peer_name##_link,                                                         \
	};                                                                                         \
	RLINK_DEFINE(name##_link, #name, &pipe_api, &name##_config, &name##_data, MTU, RETX_MS,    \
		     false)

PIPE_DEFINE(pipe_a, pipe_b);
PIPE_DEFINE(pipe_b, pipe_a);

static struct rlink *const link_a = &pipe_a_link;
static struct rlink *const link_b = &pipe_b_link;

static uint32_t stat_get(struct rlink *link, size_t offset)
{
	struct rlink_stats stats;

	zassert_ok(rlink_stats_get(link, &stats));

	return *(uint32_t *)((uint8_t *)&stats + offset);
}

#define STAT(link, name) stat_get(link, offsetof(struct rlink_stats, name))

/* Waits for a counter to move on */
#define WAIT_STAT_CHANGE(link, name, from, timeout_ms)                                             \
	do {                                                                                       \
		int64_t _end = k_uptime_get() + (timeout_ms);                                      \
                                                                                                   \
		while (STAT(link, name) == (from) && k_uptime_get() < _end) {                      \
			k_sleep(K_MSEC(1));                                                        \
		}                                                                                  \
		zassert_not_equal(STAT(link, name), (from), #name " never changed");               \
	} while (0)

/* The user of a link: logs its callbacks and keeps the last message */
struct side {
	struct k_sem connected;
	struct k_sem disconnected;
	struct k_sem received;
	struct k_sem tx_ready;
	/* The session changes, in the order of their callbacks: 'c' and 'd' */
	char log[8];
	size_t log_len;
	uint8_t last[MTU];
	size_t last_len;
	uint8_t last_tag;
	uint32_t count;
	/* Echo what is received */
	bool echo;
	/* Keep the received messages */
	bool hold;
	const void *held[RX_BUFFERS];
	size_t held_count;
	/* Block in the next received callback until released */
	bool block;
	struct k_sem blocked;
	struct k_sem release;
	/* What sending from the connected and the disconnected callbacks returned */
	int connected_send;
	int disconnected_send;
};

static void side_log(struct side *s, char event)
{
	if (s->log_len < sizeof(s->log)) {
		s->log[s->log_len++] = event;
	}
}

static void side_connected(struct rlink *link, void *user_data)
{
	struct side *s = user_data;

	side_log(s, 'c');
	s->connected_send = rlink_send(link, TAG, NULL, 0);
	k_sem_give(&s->connected);
}

static void side_disconnected(struct rlink *link, void *user_data)
{
	struct side *s = user_data;

	side_log(s, 'd');
	s->disconnected_send = rlink_send(link, TAG, NULL, 0);
	k_sem_give(&s->disconnected);
}

static void side_received(struct rlink *link, uint8_t tag, const void *data, size_t len,
			  void *user_data)
{
	struct side *s = user_data;

	/* What the connected callbacks send to tell that they can */
	if (len == 0) {
		return;
	}

	s->count++;
	memcpy(s->last, data, len);
	s->last_len = len;
	s->last_tag = tag;

	if (s->echo) {
		(void)rlink_send(link, tag, data, len);
	}

	if (s->hold && s->held_count < ARRAY_SIZE(s->held)) {
		if (rlink_rx_hold(link, tag, data) == 0) {
			s->held[s->held_count++] = data;
		}
	}

	if (s->block) {
		s->block = false;
		k_sem_give(&s->blocked);
		(void)k_sem_take(&s->release, K_FOREVER);
	}

	k_sem_give(&s->received);
}

static void side_tx_ready(struct rlink *link, void *user_data)
{
	struct side *s = user_data;

	ARG_UNUSED(link);

	k_sem_give(&s->tx_ready);
}

static const struct rlink_cb side_cb = {
	.connected = side_connected,
	.disconnected = side_disconnected,
	.received = side_received,
	.tx_ready = side_tx_ready,
};

static struct side side_a;
static struct side side_b;

/* Waits until a side has nothing left to send: off the wire, what waits would time out */
static void wait_drained(struct rlink *link)
{
	for (int i = 0; i < 1000; i++) {
		if (link->core.head == link->core.base && link->core.fill_len == 0U) {
			return;
		}
		k_sleep(K_MSEC(1));
	}

	zassert_unreachable("the link never drained");
}

/* Waits until a side has nothing left to deliver */
static void wait_quiet(struct rlink *link)
{
	for (int i = 0; i < 1000; i++) {
		if (link->rx_delivering == 0U && k_msgq_num_used_get(&link->rxq) == 0U &&
		    !k_work_is_pending(&link->rx_work)) {
			return;
		}
		k_sleep(K_MSEC(1));
	}

	zassert_unreachable("the link never went quiet");
}

/* A callback blocking the system work queue blocks the test transport with it */
static void needs_own_queue(void)
{
	if (!IS_ENABLED(CONFIG_RLINK_DEDICATED_WORKQUEUE)) {
		ztest_test_skip();
	}
}

static void *suite_setup(void)
{
	struct side *sides[] = {&side_a, &side_b};

	for (size_t i = 0; i < ARRAY_SIZE(sides); i++) {
		k_sem_init(&sides[i]->connected, 0, 1);
		k_sem_init(&sides[i]->disconnected, 0, 1);
		k_sem_init(&sides[i]->received, 0, K_SEM_MAX_LIMIT);
		k_sem_init(&sides[i]->tx_ready, 0, K_SEM_MAX_LIMIT);
		k_sem_init(&sides[i]->blocked, 0, 1);
		k_sem_init(&sides[i]->release, 0, 1);
	}

	/* Nothing is sent before a session */
	zassert_equal(rlink_open(link_a, NULL, NULL), -EINVAL);
	zassert_ok(rlink_open(link_a, &side_cb, &side_a));
	zassert_equal(rlink_send(link_a, TAG, "x", 1), -ENOTCONN);
	zassert_ok(rlink_open(link_b, &side_cb, &side_b));

	zassert_ok(k_sem_take(&side_a.connected, K_MSEC(CONNECT_TIMEOUT)));
	zassert_ok(k_sem_take(&side_b.connected, K_MSEC(CONNECT_TIMEOUT)));

	return NULL;
}

static void before(void *fixture)
{
	struct side *sides[] = {&side_a, &side_b};

	ARG_UNUSED(fixture);

	for (size_t i = 0; i < ARRAY_SIZE(sides); i++) {
		sides[i]->log_len = 0;
		sides[i]->last_len = 0;
		sides[i]->count = 0;
		sides[i]->echo = false;
		sides[i]->hold = false;
		sides[i]->block = false;
		k_sem_reset(&sides[i]->received);
		k_sem_reset(&sides[i]->tx_ready);
		k_sem_reset(&sides[i]->connected);
		k_sem_reset(&sides[i]->disconnected);
		k_sem_reset(&sides[i]->blocked);
		k_sem_reset(&sides[i]->release);
	}
}

static void after(void *fixture)
{
	struct side *sides[] = {&side_a, &side_b};
	struct rlink *links[] = {link_a, link_b};

	ARG_UNUSED(fixture);

	for (size_t i = 0; i < ARRAY_SIZE(sides); i++) {
		/* A callback left blocked by a failed test */
		k_sem_give(&sides[i]->release);

		while (sides[i]->held_count > 0) {
			(void)rlink_rx_release(links[i], sides[i]->held[--sides[i]->held_count]);
		}
	}

	/* A side taken down by a failed test */
	pipe_a_data.up = true;
	pipe_b_data.up = true;

	/* What this test still had on its way is not for the next */
	wait_drained(&pipe_a_link);
	wait_drained(&pipe_b_link);
	wait_quiet(&pipe_a_link);
	wait_quiet(&pipe_b_link);
}

ZTEST_SUITE(rlink_api, NULL, suite_setup, before, after, NULL);

ZTEST(rlink_api, test_open)
{
	zassert_equal(rlink_open(link_a, &side_cb, &side_a), -EALREADY);

	/* A session takes messages from its connected callback on */
	zexpect_equal(side_a.connected_send, 0);
	zexpect_equal(side_b.connected_send, 0);
}

ZTEST(rlink_api, test_echo)
{
	side_b.echo = true;

	zassert_ok(rlink_send(link_a, TAG, "hello", 5));
	zassert_ok(k_sem_take(&side_a.received, K_MSEC(1000)));
	zexpect_equal(side_a.last_len, 5);
	zexpect_mem_equal(side_a.last, "hello", 5);
	zexpect_equal(side_a.last_tag, TAG);
	zexpect_equal(side_b.count, 1);

	/* The tag is carried along, whatever it is */
	zassert_ok(rlink_send(link_a, UINT8_MAX, "tagged", 6));
	zassert_ok(k_sem_take(&side_a.received, K_MSEC(1000)));
	zexpect_equal(side_a.last_tag, UINT8_MAX);
	zexpect_equal(side_b.last_tag, UINT8_MAX);
}

ZTEST(rlink_api, test_message_sizes)
{
	uint8_t big[MTU];
	size_t max = rlink_max_msg_len(link_a);
	void *room;

	/* The headers of a frame, of its payload and of a message */
	zassert_equal(max, MTU - 20);
	for (size_t i = 0; i < max; i++) {
		big[i] = (uint8_t)i;
	}

	zassert_equal(rlink_tx_reserve(link_a, TAG, max + 1, &room), -EMSGSIZE);
	zassert_equal(rlink_tx_reserve(link_a, TAG, UINT16_MAX + 1, &room), -EMSGSIZE);

	zassert_ok(rlink_tx_reserve(link_a, TAG, max, &room));
	zassert_true(IS_ALIGNED(room, 4));
	memcpy(room, big, max);
	rlink_tx_commit(link_a, room);

	zassert_ok(k_sem_take(&side_b.received, K_MSEC(1000)));
	zexpect_equal(side_b.last_len, max);
	zexpect_mem_equal(side_b.last, big, max);
}

static void send_from_isr(const void *param)
{
	int *ret = (int *)param;

	*ret = rlink_send(link_a, TAG, "isr", 3);
}

ZTEST(rlink_api, test_send_from_isr)
{
	int ret = -1;

	irq_offload(send_from_isr, &ret);
	zassert_ok(ret);
	zassert_ok(k_sem_take(&side_b.received, K_MSEC(1000)));
	zexpect_mem_equal(side_b.last, "isr", 3);
}

ZTEST(rlink_api, test_hold)
{
	const void *held;

	side_b.hold = true;
	zassert_ok(rlink_send(link_a, TAG, "held", 4));
	zassert_ok(k_sem_take(&side_b.received, K_MSEC(1000)));
	zassert_equal(side_b.held_count, 1);
	held = side_b.held[--side_b.held_count];
	side_b.hold = false;
	zassert_mem_equal(held, "held", 4);

	/* A message is held once, by its tag, and is not anything else in the buffer */
	zassert_equal(rlink_rx_hold(link_b, TAG + 1U, held), -EINVAL);
	zassert_equal(rlink_rx_hold(link_b, TAG, held), -EALREADY);
	zassert_equal(rlink_rx_hold(link_b, TAG, (const uint8_t *)held + 1), -EINVAL);
	zassert_equal(rlink_rx_hold(link_b, TAG, "nope"), -EINVAL);
	zassert_equal(rlink_rx_release(link_b, (const uint8_t *)held + 1), -EINVAL);
	zassert_equal(rlink_rx_release(link_b, "nope"), -EINVAL);

	zassert_ok(rlink_rx_release(link_b, held));
	zassert_equal(rlink_rx_release(link_b, held), -EALREADY);

	/* Not held from its callback, a message is gone when the callback returns */
	zassert_ok(rlink_send(link_a, TAG, "gone", 4));
	zassert_ok(k_sem_take(&side_b.received, K_MSEC(1000)));
	zassert_equal(rlink_rx_hold(link_b, TAG, held), -EINVAL);
}

ZTEST(rlink_api, test_tx_ready)
{
	uint8_t big[MTU];
	size_t max = rlink_max_msg_len(link_a);
	size_t count = 0;
	int ret;

	memset(big, 0xa5, sizeof(big));
	side_b.hold = true;

	/* B keeps every message: A runs out of credits, then of room */
	while (true) {
		ret = rlink_send(link_a, TAG, big, max);
		if (ret == -ENOMEM) {
			/* Room may come with an acknowledgment on its way */
			if (k_sem_take(&side_a.tx_ready, K_MSEC(3 * RETX_MS)) == -EAGAIN) {
				break;
			}
			continue;
		}

		zassert_ok(ret);
		count++;
		zassert_true(count < 100, "A never ran out of room");
	}

	zexpect_equal(side_b.held_count, RX_BUFFERS - 1);
	zassert_equal(count, RX_BUFFERS - 1 + RLINK_WINDOW + 1, "%zu messages", count);

	/* Released, B takes what A has, and A is told once that it has room */
	while (side_b.held_count > 0) {
		zassert_ok(rlink_rx_release(link_b, side_b.held[--side_b.held_count]));
	}
	side_b.hold = false;

	zassert_ok(k_sem_take(&side_a.tx_ready, K_MSEC(1000)));
	zassert_ok(rlink_send(link_a, TAG, big, max));
	zassert_equal(k_sem_take(&side_a.tx_ready, K_MSEC(2 * RETX_MS)), -EAGAIN);

	for (size_t i = 0; i < count + 1; i++) {
		zassert_ok(k_sem_take(&side_b.received, K_MSEC(1000)), "message %zu", i);
	}
}

ZTEST(rlink_api, test_peer_gone)
{
	uint32_t resets = STAT(link_b, peer_resets);

	side_b.echo = true;

	/* B goes off the wire: A ends the session after the retransmissions, and takes nothing
	 * until the next one, the disconnected callback included
	 */
	wait_drained(&pipe_b_link);
	pipe_b_data.up = false;
	zassert_ok(rlink_send(link_a, TAG, "anyone", 6));
	zassert_ok(k_sem_take(&side_a.disconnected, K_MSEC(GONE_MS)));
	zexpect_equal(side_a.disconnected_send, -ENOTCONN);
	zassert_equal(rlink_send(link_a, TAG, "x", 1), -ENOTCONN);

	/* Back, A's boot announcement ends the session B was still in */
	pipe_b_data.up = true;
	zassert_ok(k_sem_take(&side_b.disconnected, K_MSEC(1000)));
	zassert_ok(k_sem_take(&side_a.connected, K_MSEC(CONNECT_TIMEOUT)));
	zassert_ok(k_sem_take(&side_b.connected, K_MSEC(CONNECT_TIMEOUT)));
	zexpect_equal(STAT(link_b, peer_resets), resets + 1);
	zexpect_mem_equal(side_a.log, "dc", 2);
	zexpect_mem_equal(side_b.log, "dc", 2);

	/* What A sent to the session that ended is not delivered in the next */
	zexpect_equal(side_b.count, 0);

	zassert_ok(rlink_send(link_a, TAG, "back", 4));
	zassert_ok(k_sem_take(&side_a.received, K_MSEC(1000)));
	zexpect_mem_equal(side_a.last, "back", 4);
}

ZTEST(rlink_api, test_session_change_told_in_order)
{
	uint32_t disconnects = STAT(link_a, disconnects);
	uint32_t resets = STAT(link_b, peer_resets);
	uint32_t payloads;

	needs_own_queue();

	/* A is stuck in a callback, with another message waiting in its queue, while B falls
	 * silent and A's session ends, then comes back and a new one starts
	 */
	side_a.block = true;
	zassert_ok(rlink_send(link_b, TAG, "first", 5));
	zassert_ok(k_sem_take(&side_a.blocked, K_MSEC(1000)));
	payloads = STAT(link_a, rx_payloads);
	zassert_ok(rlink_send(link_b, TAG, "stale", 5));
	WAIT_STAT_CHANGE(link_a, rx_payloads, payloads, 1000);

	wait_drained(&pipe_b_link);
	pipe_b_data.up = false;
	zassert_ok(rlink_send(link_a, TAG, "anyone", 6));
	WAIT_STAT_CHANGE(link_a, disconnects, disconnects, GONE_MS);
	pipe_b_data.up = true;
	WAIT_STAT_CHANGE(link_b, peer_resets, resets, 1000);

	/* A was not told of any of it yet: what it sends belongs to the session it knows, which
	 * is over
	 */
	zassert_equal(side_a.log_len, 0);
	zassert_equal(rlink_send(link_a, TAG, "x", 1), -ENOTCONN);

	/* Told of the end, then of the start, and the message of the old session is dropped */
	k_sem_give(&side_a.release);
	zassert_ok(k_sem_take(&side_a.connected, K_MSEC(CONNECT_TIMEOUT)));
	/* The callbacks of both links come from one work queue, B's waited for A's */
	zassert_ok(k_sem_take(&side_b.connected, K_MSEC(CONNECT_TIMEOUT)));
	zassert_ok(k_sem_take(&side_a.received, K_MSEC(1000)));
	zexpect_mem_equal(side_a.log, "dc", 2);
	zexpect_equal(side_a.log_len, 2);

	/* Its buffer is given back all the same */
	wait_quiet(&pipe_a_link);
	zexpect_equal(side_a.count, 1);
	zexpect_equal(POPCOUNT(pipe_a_link.core.rx_free), RX_BUFFERS - 1);

	side_b.echo = true;
	zassert_ok(rlink_send(link_a, TAG, "back", 4));
	zassert_ok(k_sem_take(&side_a.received, K_MSEC(1000)));
	zexpect_mem_equal(side_a.last, "back", 4);
}
