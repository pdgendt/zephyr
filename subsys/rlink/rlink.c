/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Basalte bv
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/kernel/dedicated_workq.h>
#include <zephyr/logging/log.h>
#include <zephyr/rlink/rlink.h>
#include <zephyr/rlink/transport.h>
#include <zephyr/sys/slist.h>
#include <zephyr/sys/util.h>

#include "rlink_core.h"
#include "rlink_priv.h"

LOG_MODULE_REGISTER(rlink, CONFIG_RLINK_LOG_LEVEL);

#define RLINK_RX_BUFFERS CONFIG_RLINK_RX_BUFFERS

BUILD_ASSERT(RLINK_RX_BUFFERS <= RLINK_RX_BUFS_MAX);
BUILD_ASSERT(RLINK_WINDOW >= 1 && RLINK_WINDOW <= RLINK_WINDOW_MAX);

/* The work queue the callbacks are called from: the link's own, or the system one */
K_DEDICATED_WORK_QUEUE_DECLARE(rlink, RLINK);
K_DEDICATED_WORK_QUEUE_DEFINE(rlink, RLINK);

/* The open links, for the shell */
static sys_slist_t rlink_list = SYS_SLIST_STATIC_INIT(&rlink_list);
static struct k_spinlock rlink_list_lock;

static void rlink_submit_rx(struct rlink *link)
{
	(void)rlink_work_submit(&link->rx_work);
}

static uint32_t rlink_now(void)
{
	return k_uptime_get_32();
}

/* The timer fires when the core next has a retransmission, a poll or a boot announcement due */
static void rlink_schedule_timer(struct rlink *link)
{
	k_spinlock_key_t key;
	uint32_t timeout;

	key = k_spin_lock(&link->lock);
	timeout = rlink_core_timeout(&link->core, rlink_now());
	k_spin_unlock(&link->lock, key);

	if (timeout != UINT32_MAX) {
		(void)k_work_reschedule(&link->timer, K_MSEC(timeout));
	}
}

/*
 * Something is to be sent: the transport sends it, and the link is timed while it waits for the
 * peer's answer
 */
static void rlink_kick(struct rlink *link)
{
	link->config->api->kick(link);
	rlink_schedule_timer(link);
}

/* With the lock held: whether the user is in the session the core is in */
static bool rlink_user_in_session(const struct rlink *link)
{
	return link->up && link->user_session == rlink_core_session(&link->core);
}

/*
 * With the lock held: whether the user is to be told that a message it found no room for fits
 * now
 */
static bool rlink_tx_room(struct rlink *link)
{
	if (!link->tx_starved || !rlink_core_has_room(&link->core, link->tx_wanted)) {
		return false;
	}

	link->tx_starved = false;
	atomic_set(&link->tx_ready_due, 1);

	return true;
}

/* With the lock held: the frame of rx_idx is delivered once the lock is released */
static void rlink_handle_events(struct rlink *link, uint32_t evt, uint8_t rx_idx,
				struct rlink_rx_item *item)
{
	if ((evt & (RLINK_CORE_EVT_CONNECTED | RLINK_CORE_EVT_DISCONNECTED)) != 0U) {
		/* What found no room belonged to the session that ended */
		link->tx_starved = false;
	}

	if ((evt & RLINK_CORE_EVT_RX) != 0U) {
		item->session = rlink_core_session(&link->core);
		item->idx = rx_idx;
	}
}

/* With the lock held: whether a frame is to be sent */
static bool rlink_pending_locked(struct rlink *link)
{
	return rlink_core_pending(&link->core, rlink_now());
}

/* With the lock held: a receive buffer goes back to the core once neither delivered nor held */
static bool rlink_rx_free(struct rlink *link, uint8_t idx)
{
	if ((link->rx_delivering & BIT(idx)) != 0U || link->rx_holds[idx] > 0U) {
		return false;
	}

	rlink_core_rx_release(&link->core, idx);

	return rlink_pending_locked(link);
}

static void rlink_queue_rx(struct rlink *link, const struct rlink_rx_item *item)
{
	if (k_msgq_put(&link->rxq, item, K_NO_WAIT) < 0) {
		k_spinlock_key_t key = k_spin_lock(&link->lock);

		/* Or the buffer stays taken, and its credit lost */
		rlink_core_rx_release(&link->core, item->idx);
		k_spin_unlock(&link->lock, key);

		LOG_ERR("Receive queue full");
	}
}

static void rlink_timer_handler(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct rlink *link = CONTAINER_OF(dwork, struct rlink, timer);
	struct rlink_rx_item item;
	k_spinlock_key_t key;
	bool pending;
	uint32_t evt;

	key = k_spin_lock(&link->lock);
	evt = rlink_core_check(&link->core, rlink_now());
	rlink_handle_events(link, evt, 0U, &item);
	pending = rlink_pending_locked(link);
	k_spin_unlock(&link->lock, key);

	if ((evt & RLINK_CORE_EVT_DISCONNECTED) != 0U) {
		LOG_WRN("%s: session ended: the peer stopped acknowledging", link->config->name);
		rlink_submit_rx(link);
	}

	if (pending) {
		rlink_kick(link);
	} else {
		rlink_schedule_timer(link);
	}
}

bool rlink_pending(struct rlink *link)
{
	k_spinlock_key_t key;
	bool pending;

	key = k_spin_lock(&link->lock);
	pending = rlink_pending_locked(link);
	k_spin_unlock(&link->lock, key);

	return pending;
}

const uint8_t *rlink_tx_prepare(struct rlink *link, size_t *len)
{
	k_spinlock_key_t key;
	uint8_t *frame;
	bool seal;

	key = k_spin_lock(&link->lock);
	frame = rlink_core_tx_prepare(&link->core, rlink_now(), len, &seal);
	k_spin_unlock(&link->lock, key);

	/* The CRC of a payload, outside the lock: it has a place of its own in the frame, which
	 * only this context writes
	 */
	if (seal) {
		rlink_core_tx_seal(frame);
	}

	/* A payload or an announcement just went out: time its answer */
	rlink_schedule_timer(link);

	return frame;
}

uint8_t *rlink_rx_buf(struct rlink *link)
{
	k_spinlock_key_t key;
	uint8_t *buf;

	key = k_spin_lock(&link->lock);
	buf = rlink_core_rx_buf(&link->core);
	k_spin_unlock(&link->lock, key);

	return buf;
}

int rlink_stats_get(struct rlink *link, struct rlink_stats *stats)
{
#ifdef CONFIG_RLINK_STATS
	k_spinlock_key_t key;

	key = k_spin_lock(&link->lock);
	*stats = link->core.stats;
	k_spin_unlock(&link->lock, key);

	return 0;
#else
	ARG_UNUSED(link);
	ARG_UNUSED(stats);

	return -ENOTSUP;
#endif /* CONFIG_RLINK_STATS */
}

int rlink_stats_reset(struct rlink *link)
{
#ifdef CONFIG_RLINK_STATS
	k_spinlock_key_t key;

	key = k_spin_lock(&link->lock);
	memset(&link->core.stats, 0, sizeof(link->core.stats));
	k_spin_unlock(&link->lock, key);

	return 0;
#else
	ARG_UNUSED(link);

	return -ENOTSUP;
#endif /* CONFIG_RLINK_STATS */
}

uint32_t rlink_rx(struct rlink *link, size_t len, bool ok)
{
	struct rlink_rx_item item;
	k_spinlock_key_t key;
	uint32_t session;
	uint32_t ret = 0U;
	uint32_t evt;
	uint8_t checked;
	bool pending;
	bool room;
	uint8_t idx = 0U;

	/* The CRCs, before the lock: the transport owns the buffer until the frame is processed */
	checked = rlink_core_rx_check(&link->core, len, ok);

	key = k_spin_lock(&link->lock);
	evt = rlink_core_rx(&link->core, checked, rlink_now(), &idx);
	session = rlink_core_session(&link->core);
	rlink_handle_events(link, evt, idx, &item);
	/* An acknowledgment may have made room */
	room = rlink_tx_room(link);
	pending = rlink_pending_locked(link);
	k_spin_unlock(&link->lock, key);

	if ((evt & RLINK_CORE_EVT_HDR_ERR) != 0U) {
		ret |= RLINK_EVT_HDR_ERR;
	}

	if ((evt & RLINK_CORE_EVT_PEER_MISMATCH) != 0U) {
		ret |= RLINK_EVT_PEER_MISMATCH;

		if (!link->mismatch_logged) {
			LOG_ERR("%s: incompatible peer: another protocol version, frame size "
				"(%u B here) or CRC setting",
				link->config->name, link->config->mtu);
			link->mismatch_logged = true;
		}
	}

	if ((evt & RLINK_CORE_EVT_DISCONNECTED) != 0U) {
		LOG_WRN("%s: session ended: the peer %s", link->config->name,
			(evt & RLINK_CORE_EVT_PEER_MISMATCH) != 0U ? "came back incompatible"
								   : "stopped acknowledging");
	}

	if ((evt & RLINK_CORE_EVT_CONNECTED) != 0U) {
		ret |= RLINK_EVT_CONNECTED;
		LOG_INF("%s: session %u started", link->config->name, session);
		link->mismatch_logged = false;
	}

	if ((evt & RLINK_CORE_EVT_RX) != 0U) {
		rlink_queue_rx(link, &item);
	}

	if (room || (evt & (RLINK_CORE_EVT_RX | RLINK_CORE_EVT_CONNECTED |
			    RLINK_CORE_EVT_DISCONNECTED)) != 0U) {
		rlink_submit_rx(link);
	}

	if (pending) {
		rlink_kick(link);
	}

	return ret;
}

/*
 * The delivery: tells the user of the session that ended, then of the one that started. Nothing
 * is taken from the user in between, as the core is in a session the user was not told of.
 */
static void rlink_sync_session(struct rlink *link)
{
	k_spinlock_key_t key;

	key = k_spin_lock(&link->lock);

	if (link->up && !(rlink_core_connected(&link->core) && rlink_user_in_session(link))) {
		link->up = false;
		k_spin_unlock(&link->lock, key);

		if (link->cb->disconnected != NULL) {
			link->cb->disconnected(link, link->user_data);
		}

		key = k_spin_lock(&link->lock);
	}

	if (!link->up && rlink_core_connected(&link->core)) {
		link->up = true;
		link->user_session = rlink_core_session(&link->core);
		k_spin_unlock(&link->lock, key);

		if (link->cb->connected != NULL) {
			link->cb->connected(link, link->user_data);
		}

		return;
	}

	k_spin_unlock(&link->lock, key);
}

static void rlink_rx_delivered(struct rlink *link, uint8_t idx)
{
	k_spinlock_key_t key;
	bool pending;

	key = k_spin_lock(&link->lock);
	link->rx_delivering &= ~BIT(idx);
	pending = rlink_rx_free(link, idx);
	k_spin_unlock(&link->lock, key);

	if (pending) {
		rlink_kick(link);
	}
}

static void rlink_deliver(struct rlink *link, uint8_t idx, uint32_t session)
{
	struct rlink_msg msg;
	k_spinlock_key_t key;
	size_t offset = 0;
	bool current;

	while (rlink_core_msg_next(&link->core, idx, &offset, &msg)) {
		/* Only in the session the message was sent in, and the user was told of */
		key = k_spin_lock(&link->lock);
		current = rlink_user_in_session(link) && link->user_session == session;
		k_spin_unlock(&link->lock, key);

		if (!current) {
			LOG_DBG("%s: message of an earlier session", link->config->name);
			break;
		}

		if (link->cb->received != NULL) {
			link->cb->received(link, msg.tag, msg.data, msg.len, link->user_data);
		}
	}
}

static void rlink_rx_work_handler(struct k_work *work)
{
	struct rlink *link = CONTAINER_OF(work, struct rlink, rx_work);
	struct rlink_rx_item item;
	k_spinlock_key_t key;
	bool queued;

	do {
		queued = k_msgq_get(&link->rxq, &item, K_NO_WAIT) == 0;

		/* A frame of a new session was queued after the session changed: the user is told
		 * of the change first
		 */
		rlink_sync_session(link);

		if (queued) {
			key = k_spin_lock(&link->lock);
			link->rx_delivering |= BIT(item.idx);
			k_spin_unlock(&link->lock, key);

			/* A session change in between: the messages are dropped, the buffer is
			 * given back all the same
			 */
			rlink_deliver(link, item.idx, item.session);
			rlink_rx_delivered(link, item.idx);
		}

		if (atomic_clear(&link->tx_ready_due) != 0 && link->cb->tx_ready != NULL) {
			link->cb->tx_ready(link, link->user_data);
		}
	} while (queued);
}

int rlink_open(struct rlink *link, const struct rlink_cb *cb, void *user_data)
{
	const struct rlink_config *cfg = link->config;
	struct rlink_core_cfg core_cfg = {
		.tx_bufs = cfg->tx_bufs,
		.rx_bufs = cfg->rx_bufs,
		.mtu = cfg->mtu,
		.rx_count = RLINK_RX_BUFFERS,
		.window = RLINK_WINDOW,
		.retx_timeout = cfg->retransmit_timeout_ms,
		.max_retx = CONFIG_RLINK_MAX_RETRANSMITS,
		.no_crc = cfg->no_crc,
	};
	k_spinlock_key_t key;
	int ret;

	if (cb == NULL || cfg->mtu < RLINK_MTU_MIN || cfg->mtu % RLINK_MSG_ALIGN != 0U ||
	    cfg->retransmit_timeout_ms == 0U) {
		return -EINVAL;
	}

	if (link->opened) {
		return -EALREADY;
	}

	link->cb = cb;
	link->user_data = user_data;
	k_msgq_init(&link->rxq, link->rxq_buf, sizeof(struct rlink_rx_item),
		    sizeof(link->rxq_buf) / sizeof(struct rlink_rx_item));
	k_work_init(&link->rx_work, rlink_rx_work_handler);
	k_work_init_delayable(&link->timer, rlink_timer_handler);
	rlink_core_init(&link->core, &core_cfg);

	ret = cfg->api->open(link);
	if (ret < 0) {
		return ret;
	}

	link->opened = true;

	key = k_spin_lock(&rlink_list_lock);
	sys_slist_append(&rlink_list, &link->node);
	k_spin_unlock(&rlink_list_lock, key);

	rlink_kick(link);

	return 0;
}

struct rlink *rlink_next(struct rlink *link)
{
	k_spinlock_key_t key;
	sys_snode_t *node;

	/* Links are added and never removed: one that is in the list stays */
	key = k_spin_lock(&rlink_list_lock);
	node = link == NULL ? sys_slist_peek_head(&rlink_list) : sys_slist_peek_next(&link->node);
	k_spin_unlock(&rlink_list_lock, key);

	return node == NULL ? NULL : CONTAINER_OF(node, struct rlink, node);
}

int rlink_tx_reserve(struct rlink *link, uint8_t tag, size_t len, void **buf)
{
	k_spinlock_key_t key;
	uint8_t *room = NULL;
	int ret;

	if (len > UINT16_MAX) {
		return -EMSGSIZE;
	}

	key = k_spin_lock(&link->lock);

	if (!rlink_user_in_session(link)) {
		/* Not before the user was told of the session: what it sends belongs to the one
		 * it knows
		 */
		ret = -ENOTCONN;
	} else {
		ret = rlink_core_send_reserve(&link->core, tag, (uint16_t)len, &room);
		if (ret == -EAGAIN) {
			/* Room comes with the peer's acknowledgment */
			link->tx_wanted = link->tx_starved ? MIN(link->tx_wanted, (uint16_t)len)
							   : (uint16_t)len;
			link->tx_starved = true;
			ret = -ENOMEM;
		}
	}

	k_spin_unlock(&link->lock, key);

	if (ret == 0) {
		*buf = room;
	}

	return ret;
}

void rlink_tx_commit(struct rlink *link, void *buf)
{
	k_spinlock_key_t key;
	bool room;

	ARG_UNUSED(buf);

	key = k_spin_lock(&link->lock);
	rlink_core_send_done(&link->core);
	/* The last message of a session that ended is written: the next one can be */
	room = rlink_tx_room(link);
	k_spin_unlock(&link->lock, key);

	if (room) {
		rlink_submit_rx(link);
	}

	rlink_kick(link);
}

size_t rlink_max_msg_len(const struct rlink *link)
{
	return RLINK_MSG_LEN_MAX(link->config->mtu);
}

int rlink_rx_hold(struct rlink *link, uint8_t tag, const void *data)
{
	k_spinlock_key_t key;
	int idx;
	int ret;

	idx = rlink_core_rx_idx(&link->core, data);
	if (idx < 0) {
		return -EINVAL;
	}

	key = k_spin_lock(&link->lock);

	if ((link->rx_delivering & BIT(idx)) == 0U && link->rx_holds[idx] == 0U) {
		/* Only in a buffer being delivered, or kept by another hold */
		ret = -EINVAL;
	} else {
		/* A hold is of one message: the buffer may carry several */
		ret = rlink_core_msg_hold(&link->core, (uint8_t)idx, tag, data);
	}

	if (ret == 0) {
		link->rx_holds[idx]++;
	}

	k_spin_unlock(&link->lock, key);

	return ret;
}

int rlink_rx_release(struct rlink *link, const void *data)
{
	k_spinlock_key_t key;
	bool pending = false;
	int idx;
	int ret;

	idx = rlink_core_rx_idx(&link->core, data);
	if (idx < 0) {
		return -EINVAL;
	}

	key = k_spin_lock(&link->lock);

	/* Only a held message: one only delivered is the delivery's to release */
	ret = rlink_core_msg_release(&link->core, (uint8_t)idx, data);
	if (ret == 0) {
		link->rx_holds[idx]--;
		pending = rlink_rx_free(link, (uint8_t)idx);
	}

	k_spin_unlock(&link->lock, key);

	if (pending) {
		rlink_kick(link);
	}

	return ret;
}
