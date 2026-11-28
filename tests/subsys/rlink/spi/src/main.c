/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Basalte bv
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * A controller and a peripheral reliable link in one image, over a test SPI bus pair and a test
 * GPIO port, so both transfer threads, RDY and IRQ run as on two MCUs.
 */

#include <errno.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/rlink/rlink.h>
#include <zephyr/rlink/spi.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/ztest.h>

#define CONNECT_TIMEOUT 1000
/* What the messages are tagged with */
#define TAG             0x5aU
#define STREAM_COUNT    300
#define RETX_MS         DT_PROP(DT_NODELABEL(link_controller), retransmit_timeout_ms)
#define MAX_RETX        CONFIG_RLINK_MAX_RETRANSMITS
/* Long enough for the retransmissions to end a session */
#define GONE_MS         (2 * (MAX_RETX + 1) * RETX_MS)

#define RDY_PIN DT_GPIO_PIN(DT_NODELABEL(link_controller), rdy_gpios)

RLINK_SPI_DT_DEFINE(controller_link, DT_NODELABEL(link_controller), true);
RLINK_SPI_DT_DEFINE(peripheral_link, DT_NODELABEL(link_peripheral), false);

static struct rlink *const link_c = &controller_link;
static struct rlink *const link_p = &peripheral_link;

extern atomic_t spi_link_transfers;

/* The user of a link: counts what it receives and keeps the last message */
struct side {
	struct k_sem connected;
	struct k_sem disconnected;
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
	/* Keep the received messages */
	bool hold;
	const void *held[CONFIG_RLINK_RX_BUFFERS];
	size_t held_count;
};

static void side_connected(struct rlink *link, void *user_data)
{
	struct side *s = user_data;

	ARG_UNUSED(link);

	k_sem_give(&s->connected);
}

static void side_disconnected(struct rlink *link, void *user_data)
{
	struct side *s = user_data;

	ARG_UNUSED(link);

	k_sem_give(&s->disconnected);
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

	if (s->hold && s->held_count < ARRAY_SIZE(s->held)) {
		if (rlink_rx_hold(link, tag, data) == 0) {
			s->held[s->held_count++] = data;
		}
	}

	k_sem_give(&s->received);
}

static const struct rlink_cb side_cb = {
	.connected = side_connected,
	.disconnected = side_disconnected,
	.received = side_received,
};

static struct side side_c;
static struct side side_p;

static uint32_t stat_get(struct rlink *link, size_t offset)
{
	struct rlink_stats stats;

	zassert_ok(rlink_stats_get(link, &stats));

	return *(uint32_t *)((uint8_t *)&stats + offset);
}

#define STAT(link, name) stat_get(link, offsetof(struct rlink_stats, name))

static void open_links(void)
{
	struct side *sides[] = {&side_c, &side_p};

	for (size_t i = 0; i < ARRAY_SIZE(sides); i++) {
		k_sem_init(&sides[i]->connected, 0, 1);
		k_sem_init(&sides[i]->disconnected, 0, 1);
		k_sem_init(&sides[i]->received, 0, K_SEM_MAX_LIMIT);
	}

	zassert_ok(rlink_open(link_p, &side_cb, &side_p));
	zassert_ok(rlink_open(link_c, &side_cb, &side_c));
}

#ifdef CONFIG_TEST_RLINK_SPI_MISMATCH

static void *suite_setup(void)
{
	open_links();

	return NULL;
}

ZTEST_SUITE(rlink_spi_mismatch, NULL, suite_setup, NULL, NULL, NULL);

/* The peripheral runs another frame size: each side probes it once per timeout, no more */
ZTEST(rlink_spi_mismatch, test_probed_slowly)
{
	atomic_val_t transfers;

	k_sleep(K_MSEC(3 * RETX_MS));

	transfers = atomic_get(&spi_link_transfers);
	zassert_true(transfers >= 2 && transfers <= 8, "%ld transactions in %d ms", (long)transfers,
		     3 * RETX_MS);
	zexpect_true(STAT(link_c, peer_mismatches) > 0);

	zassert_equal(k_sem_take(&side_c.connected, K_MSEC(RETX_MS)), -EAGAIN);
	zassert_equal(rlink_send(link_c, TAG, "x", 1), -ENOTCONN);
}

#else

static const struct device *const gpio = DEVICE_DT_GET(DT_NODELABEL(gpio_link));

void spi_link_pulse(const struct device *dev);
void spi_link_unplug(bool unplugged);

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

static void *suite_setup(void)
{
	open_links();

	zassert_ok(k_sem_take(&side_c.connected, K_MSEC(CONNECT_TIMEOUT)));
	zassert_ok(k_sem_take(&side_p.connected, K_MSEC(CONNECT_TIMEOUT)));

	return NULL;
}

static void side_reset(struct side *s)
{
	s->last_len = 0;
	s->count = 0;
	s->echo = false;
	s->stream = false;
	s->expected = 0;
	s->error = 0;
	s->hold = false;
	k_sem_reset(&s->received);
	k_sem_reset(&s->disconnected);
}

static void before(void *fixture)
{
	ARG_UNUSED(fixture);

	side_reset(&side_c);
	side_reset(&side_p);
}

static void after(void *fixture)
{
	struct side *sides[] = {&side_c, &side_p};
	struct rlink *links[] = {link_c, link_p};

	ARG_UNUSED(fixture);

	spi_link_unplug(false);

	for (size_t i = 0; i < ARRAY_SIZE(sides); i++) {
		while (sides[i]->held_count > 0) {
			(void)rlink_rx_release(links[i], sides[i]->held[--sides[i]->held_count]);
		}
	}
}

ZTEST_SUITE(rlink_spi, NULL, suite_setup, before, after, NULL);

static void echo(struct rlink *from_link, struct side *from, struct side *to)
{
	to->echo = true;

	zassert_ok(rlink_send(from_link, TAG, "hello", 5));
	zassert_ok(k_sem_take(&from->received, K_MSEC(1000)));
	zassert_equal(from->last_len, 5);
	zassert_mem_equal(from->last, "hello", 5);
	zassert_equal(to->error, 0);
}

ZTEST(rlink_spi, test_echo_from_controller)
{
	echo(link_c, &side_c, &side_p);
}

/* The peripheral starts: its IRQ line makes the controller clock */
ZTEST(rlink_spi, test_echo_from_peripheral)
{
	echo(link_p, &side_p, &side_c);
}

ZTEST(rlink_spi, test_largest_message)
{
	uint8_t big[256];
	size_t max;

	side_p.echo = true;

	max = rlink_max_msg_len(link_c);
	zassert_true(max > 0 && max < sizeof(big));
	for (size_t i = 0; i < max; i++) {
		big[i] = (uint8_t)i;
	}

	zassert_equal(rlink_send(link_c, TAG, big, max + 1), -EMSGSIZE);
	zassert_ok(send_wait(link_c, big, max, 1000));
	zassert_ok(k_sem_take(&side_c.received, K_MSEC(1000)));
	zexpect_equal(side_c.last_len, max);
	zexpect_mem_equal(side_c.last, big, max);
}

ZTEST(rlink_spi, test_stream_both_ways)
{
	side_c.stream = true;
	side_p.stream = true;

	for (uint32_t i = 0; i < STREAM_COUNT; i++) {
		uint8_t data[sizeof(uint32_t)];
		int ret;

		sys_put_le32(i, data);

		ret = send_wait(link_c, data, sizeof(data), 1000);
		zassert_ok(ret, "message %u to the peripheral: %d", i, ret);

		ret = send_wait(link_p, data, sizeof(data), 1000);
		zassert_ok(ret, "message %u to the controller: %d", i, ret);
	}

	for (uint32_t i = 0; i < STREAM_COUNT; i++) {
		zassert_ok(k_sem_take(&side_c.received, K_MSEC(1000)), "message %u", i);
		zassert_ok(k_sem_take(&side_p.received, K_MSEC(1000)), "message %u", i);
	}

	zexpect_equal(side_c.count, STREAM_COUNT);
	zexpect_equal(side_p.count, STREAM_COUNT);
	zexpect_equal(side_c.error, 0);
	zexpect_equal(side_p.error, 0);
}

ZTEST(rlink_spi, test_hold)
{
	size_t count = 0;
	uint8_t big[256];
	size_t max;

	side_p.hold = true;

	/* The peripheral keeps every buffer: the controller runs out of credits, then out of
	 * room. Once they are released, the peripheral has credits to give and nothing else: it
	 * must ask for the transaction that carries them with IRQ
	 */
	max = rlink_max_msg_len(link_c);
	memset(big, 0x5a, sizeof(big));

	while (true) {
		int ret = send_wait(link_c, big, max, 3 * RETX_MS);

		if (ret == -ENOMEM) {
			break;
		}

		zassert_ok(ret);
		count++;
		zassert_true(count < 100, "the controller never ran out of room");
	}

	zexpect_equal(side_p.held_count, CONFIG_RLINK_RX_BUFFERS - 1);

	while (side_p.held_count > 0) {
		zassert_ok(rlink_rx_release(link_p, side_p.held[--side_p.held_count]));
	}
	side_p.hold = false;

	for (size_t i = 0; i < count; i++) {
		zassert_ok(k_sem_take(&side_p.received, K_MSEC(1000)), "message %zu", i);
	}
	zexpect_equal(side_p.count, count);
}

/* Waits until the controller clocks nothing for a while and the peripheral is armed */
static void wait_idle(void)
{
	atomic_val_t transfers;

	for (int i = 0; i < 100; i++) {
		transfers = atomic_get(&spi_link_transfers);
		k_sleep(K_MSEC(20));
		if (atomic_get(&spi_link_transfers) == transfers &&
		    gpio_pin_get(gpio, RDY_PIN) == 1) {
			return;
		}
	}

	zassert_unreachable("the link never went idle");
}

/* A chip select pulse without clocks delivers nothing: the stale receive buffer isn't a frame */
ZTEST(rlink_spi, test_peripheral_pulse)
{
	struct rlink_stats before;
	struct rlink_stats after;

	echo(link_c, &side_c, &side_p);
	wait_idle();

	zassert_ok(rlink_stats_get(link_p, &before));
	spi_link_pulse(DEVICE_DT_GET(DT_NODELABEL(spi_peripheral)));

	for (int i = 0; i < 100; i++) {
		zassert_ok(rlink_stats_get(link_p, &after));
		if (after.header_errors != before.header_errors) {
			break;
		}
		k_sleep(K_MSEC(1));
	}

	zassert_equal(after.header_errors, before.header_errors + 1);
	zassert_equal(after.rx_payloads, before.rx_payloads);
	zassert_equal(after.rx_dropped, before.rx_dropped);
	zassert_equal(side_p.count, 1);

	zassert_ok(rlink_send(link_c, TAG, "again", 5));
	zassert_ok(k_sem_take(&side_c.received, K_MSEC(1000)));
	zexpect_mem_equal(side_c.last, "again", 5);
}

/*
 * The peripheral stops answering: no RDY, no transaction. The controller's timeouts end the
 * session all the same, and the link comes back once the peripheral does
 */
ZTEST(rlink_spi, test_peripheral_gone)
{
	uint32_t disconnects;
	int64_t start;

	side_p.echo = true;
	wait_idle();
	disconnects = STAT(link_c, disconnects);

	/* Unplugged, with its RDY line dead */
	spi_link_unplug(true);
	zassert_ok(gpio_pin_set(gpio, RDY_PIN, 0));

	start = k_uptime_get();
	zassert_ok(rlink_send(link_c, TAG, "anyone", 6));
	zassert_ok(k_sem_take(&side_c.disconnected, K_MSEC(GONE_MS)));
	zassert_true(k_uptime_get() - start >= MAX_RETX * RETX_MS, "gone after %lld ms",
		     k_uptime_get() - start);
	zexpect_equal(STAT(link_c, disconnects), disconnects + 1);
	zassert_equal(rlink_send(link_c, TAG, "x", 1), -ENOTCONN);

	/* Plugged back in, its armed transfer and RDY are as they were */
	spi_link_unplug(false);
	zassert_ok(gpio_pin_set(gpio, RDY_PIN, 1));

	/* The controller's announcement ends the session the peripheral was still in */
	zassert_ok(k_sem_take(&side_p.disconnected, K_MSEC(1000)));
	zassert_ok(k_sem_take(&side_c.connected, K_MSEC(CONNECT_TIMEOUT)));
	zassert_ok(k_sem_take(&side_p.connected, K_MSEC(CONNECT_TIMEOUT)));

	zassert_ok(rlink_send(link_c, TAG, "back", 4));
	zassert_ok(k_sem_take(&side_c.received, K_MSEC(1000)));
	zexpect_mem_equal(side_c.last, "back", 4);
}

#endif /* CONFIG_TEST_RLINK_SPI_MISMATCH */
