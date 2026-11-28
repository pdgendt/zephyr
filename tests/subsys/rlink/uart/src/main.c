/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Basalte bv
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Two reliable links over two emulated UARTs, crossed by an emulated link from A to B and by the
 * test's own forwarder from B to A, which can capture a frame on the way.
 */

#include <errno.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/serial/uart_emul.h>
#include <zephyr/kernel.h>
#include <zephyr/rlink/rlink.h>
#include <zephyr/rlink/uart.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/ztest.h>

#define CONNECT_TIMEOUT 1000
/* What the messages are tagged with */
#define TAG             0x5aU
#define STREAM_COUNT    300
#define MTU             256
#define RETX_MS         100

static const struct device *const uart_a = DEVICE_DT_GET(DT_NODELABEL(uart_a));
static const struct device *const uart_b = DEVICE_DT_GET(DT_NODELABEL(uart_b));

RLINK_UART_DEFINE(uart_a_link, DEVICE_DT_GET(DT_NODELABEL(uart_a)), false, MTU, RETX_MS, false);
RLINK_UART_DEFINE(uart_b_link, DEVICE_DT_GET(DT_NODELABEL(uart_b)), false, MTU, RETX_MS, false);

static struct rlink *const link_a = &uart_a_link;
static struct rlink *const link_b = &uart_b_link;

/* The user of a link: counts what it receives and keeps the last message */
struct side {
	struct k_sem connected;
	struct k_sem received;
	uint8_t last[256];
	size_t last_len;
	uint32_t count;
	/* Echo what is received */
	bool echo;
	/* Expect numbered messages in order */
	bool stream;
	uint32_t expected;
	int error;
};

static void side_connected(struct rlink *link, void *user_data)
{
	struct side *s = user_data;

	ARG_UNUSED(link);

	k_sem_give(&s->connected);
}

static void side_received(struct rlink *link, uint8_t tag, const void *data, size_t len,
			  void *user_data)
{
	struct side *s = user_data;

	s->count++;

	if (tag != TAG) {
		s->error = -EBADMSG;
	}

	if (s->stream) {
		if (len != sizeof(uint32_t) || sys_get_le32(data) != s->expected) {
			s->error = -EBADMSG;
		}
		s->expected++;
	}

	if (len <= sizeof(s->last)) {
		memcpy(s->last, data, len);
		s->last_len = len;
	}

	if (s->echo) {
		int ret = rlink_send(link, tag, data, len);

		if (ret < 0) {
			s->error = ret;
		}
	}

	k_sem_give(&s->received);
}

static const struct rlink_cb side_cb = {
	.connected = side_connected,
	.received = side_received,
};

static struct side side_a;
static struct side side_b;

static void side_reset(struct side *s)
{
	s->last_len = 0;
	s->count = 0;
	s->echo = false;
	s->stream = false;
	s->expected = 0;
	s->error = 0;
	k_sem_reset(&s->received);
}

/* Sends, waiting for room up to a timeout: the link itself never waits */
static int send_wait(struct rlink *link, const void *data, size_t len, uint32_t timeout_ms)
{
	int64_t end = k_uptime_get() + timeout_ms;
	int ret;

	while (true) {
		ret = rlink_send(link, TAG, data, len);
		if (ret != -ENOMEM || k_uptime_get() >= end) {
			return ret;
		}

		k_sleep(K_MSEC(1));
	}
}

static uint8_t captured[64];
static size_t captured_len;
static bool capturing;

/* An encoded frame with only a header: the frame captured must carry a payload */
#define HEADER_ONLY_FRAME_MAX 16

/*
 * The link from B to A: forwards B's transmit data to A's receiver, and captures B's next frame
 * with a payload instead while a test asks for it
 */
static void forward_b_to_a(const struct device *sender, size_t size, void *user_data)
{
	const struct device *receiver = user_data;
	uint8_t buf[32];
	size_t len;

	ARG_UNUSED(size);

	len = uart_emul_get_tx_data(sender, buf, sizeof(buf));
	while (len > 0) {
		size_t i = 0;

		while (capturing && i < len) {
			uint8_t byte = buf[i++];

			if (captured_len < sizeof(captured)) {
				captured[captured_len++] = byte;
			}

			/* Up to and including the delimiter */
			if (byte == 0x00) {
				if (captured_len > HEADER_ONLY_FRAME_MAX) {
					capturing = false;
				} else {
					(void)uart_emul_put_rx_data(receiver, captured,
								    captured_len);
					captured_len = 0;
				}
			}
		}

		(void)uart_emul_put_rx_data(receiver, &buf[i], len - i);
		len = uart_emul_get_tx_data(sender, buf, sizeof(buf));
	}
}

static void *suite_setup(void)
{
	/* Takes over the emulated link in this direction, for every test alike */
	uart_emul_callback_tx_data_ready_set(uart_b, forward_b_to_a, (void *)uart_a);

	k_sem_init(&side_a.connected, 0, 1);
	k_sem_init(&side_b.connected, 0, 1);
	k_sem_init(&side_a.received, 0, K_SEM_MAX_LIMIT);
	k_sem_init(&side_b.received, 0, K_SEM_MAX_LIMIT);

	zassert_ok(rlink_open(link_a, &side_cb, &side_a));
	zassert_ok(rlink_open(link_b, &side_cb, &side_b));
	zassert_equal(rlink_open(link_a, &side_cb, &side_a), -EALREADY);

	zassert_ok(k_sem_take(&side_a.connected, K_MSEC(CONNECT_TIMEOUT)));
	zassert_ok(k_sem_take(&side_b.connected, K_MSEC(CONNECT_TIMEOUT)));

	return NULL;
}

static void before(void *fixture)
{
	ARG_UNUSED(fixture);

	side_reset(&side_a);
	side_reset(&side_b);
	side_b.echo = true;
	capturing = false;
	captured_len = 0;
}

static void after(void *fixture)
{
	ARG_UNUSED(fixture);

	capturing = false;
}

ZTEST_SUITE(rlink_uart, NULL, suite_setup, before, after, NULL);

ZTEST(rlink_uart, test_echo)
{
	zassert_ok(rlink_send(link_a, TAG, "hello", 5));
	zassert_ok(k_sem_take(&side_a.received, K_MSEC(1000)));
	zexpect_equal(side_a.last_len, 5);
	zexpect_mem_equal(side_a.last, "hello", 5);
	zexpect_equal(side_b.error, 0);
}

ZTEST(rlink_uart, test_largest_message)
{
	uint8_t big[256];
	size_t max;

	max = rlink_max_msg_len(link_a);
	zassert_true(max > 0 && max < sizeof(big));
	for (size_t i = 0; i < max; i++) {
		big[i] = (uint8_t)i;
	}

	zassert_equal(rlink_send(link_a, TAG, big, max + 1), -EMSGSIZE);

	zassert_ok(send_wait(link_a, big, max, 1000));
	zassert_ok(k_sem_take(&side_a.received, K_MSEC(1000)));
	zexpect_equal(side_a.last_len, max);
	zexpect_mem_equal(side_a.last, big, max);
}

ZTEST(rlink_uart, test_stream_both_ways)
{
	side_b.echo = false;
	side_a.stream = true;
	side_b.stream = true;

	for (uint32_t i = 0; i < STREAM_COUNT; i++) {
		uint8_t data[sizeof(uint32_t)];
		int ret;

		sys_put_le32(i, data);

		ret = send_wait(link_a, data, sizeof(data), 1000);
		zassert_ok(ret, "message %u to B: %d", i, ret);

		ret = send_wait(link_b, data, sizeof(data), 1000);
		zassert_ok(ret, "message %u to A: %d", i, ret);
	}

	for (uint32_t i = 0; i < STREAM_COUNT; i++) {
		zassert_ok(k_sem_take(&side_a.received, K_MSEC(1000)), "message %u", i);
		zassert_ok(k_sem_take(&side_b.received, K_MSEC(1000)), "message %u", i);
	}

	zexpect_equal(side_a.count, STREAM_COUNT);
	zexpect_equal(side_b.count, STREAM_COUNT);
	zexpect_equal(side_a.error, 0);
	zexpect_equal(side_b.error, 0);
}

ZTEST(rlink_uart, test_garbage_on_the_line)
{
	static const uint8_t garbage[] = {0x01, 0x00, 0xff, 0xff, 0x00, 0x7e, 0x05, 0x00, 0x00};

	/* Noise at A's receiver: the next frame is found again and the link recovers */
	(void)uart_emul_put_rx_data(uart_a, garbage, sizeof(garbage));

	zassert_ok(rlink_send(link_a, TAG, "still", 5));
	zassert_ok(k_sem_take(&side_a.received, K_MSEC(1000)));
	zexpect_mem_equal(side_a.last, "still", 5);
}

ZTEST(rlink_uart, test_corrupted_frame_before_a_valid_one)
{
	/* A COBS block that ends before its code says: the decoder fails at the delimiter */
	static const uint8_t corrupted[] = {0x05, 0x01, 0x00};
	uint8_t chunk[sizeof(corrupted) + sizeof(captured)];
	size_t len;
	int64_t took;

	side_b.echo = false;

	/* B's next frame with a message for A is captured instead of delivered */
	captured_len = 0;
	capturing = true;
	zassert_ok(rlink_send(link_b, TAG, "whole", 5));
	for (int i = 0; capturing && i < 10; i++) {
		k_sleep(K_MSEC(5));
	}
	zassert_false(capturing);

	/* Fed to A in one chunk behind a corrupted frame, it is decoded right away rather than
	 * after B sends it again
	 */
	memcpy(chunk, corrupted, sizeof(corrupted));
	memcpy(&chunk[sizeof(corrupted)], captured, captured_len);
	len = sizeof(corrupted) + captured_len;
	took = k_uptime_get();
	zassert_equal(uart_emul_put_rx_data(uart_a, chunk, len), len);
	zassert_ok(k_sem_take(&side_a.received, K_MSEC(1000)));
	took = k_uptime_get() - took;

	zexpect_mem_equal(side_a.last, "whole", 5);
	zassert_true(took < RETX_MS / 2, "%lld ms", took);
}
