/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Basalte bv
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <string.h>

#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/math_extras.h>
#include <zephyr/sys/util.h>
#include <zephyr/sys/zassert.h>

#include "rlink_core.h"

ZASSERT_MODULE(RLINK);

#define RLINK_HDR_VER     0
#define RLINK_HDR_FLAGS   1
#define RLINK_HDR_SEQ     2
#define RLINK_HDR_ACK     3
#define RLINK_HDR_CREDITS 4
#define RLINK_HDR_RSVD    5
#define RLINK_HDR_LEN     6
#define RLINK_HDR_MTU     8
#define RLINK_HDR_CRC     10

#define RLINK_PHDR_CRC  0
#define RLINK_PHDR_RSVD 2

#define RLINK_MSG_TAG   0
#define RLINK_MSG_FLAGS 1
#define RLINK_MSG_LEN   2

/*
 * The flags of a message are 0 on the wire. In a receive buffer, they keep whether the message
 * is held, or was: a hold is a property of one message, and a frame carries several
 */
#define RLINK_MSG_HELD     BIT(0)
#define RLINK_MSG_RELEASED BIT(1)

#define RLINK_CRC_SEED 0xffffU

#ifdef CONFIG_RLINK_STATS
#define RLINK_STAT_ADD(core, name, n) ((core)->stats.name += (n))
#else
#define RLINK_STAT_ADD(core, name, n) ARG_UNUSED(n)
#endif
#define RLINK_STAT_INC(core, name) RLINK_STAT_ADD(core, name, 1U)

static bool rlink_state(const struct rlink_core *core, uint8_t state)
{
	return (core->state & state) != 0U;
}

/* The peer acknowledged our boot: until then it takes nothing of what we send */
static bool rlink_established(const struct rlink_core *core)
{
	return rlink_state(core, RLINK_STATE_CONNECTED) && !rlink_state(core, RLINK_STATE_BOOTING);
}

static uint8_t rlink_slot_of(const struct rlink_core *core, uint8_t seq)
{
	return (core->base_slot + (uint8_t)(seq - core->base)) % RLINK_TX_SLOTS(core->cfg.window);
}

static uint8_t *rlink_tx_buf_of(const struct rlink_core *core, uint8_t slot)
{
	return &core->cfg.tx_bufs[slot * core->cfg.mtu];
}

static uint8_t *rlink_rx_buf_of(const struct rlink_core *core, uint8_t idx)
{
	return &core->cfg.rx_bufs[idx * core->cfg.mtu];
}

static uint16_t rlink_payload_max(const struct rlink_core *core)
{
	return RLINK_PAYLOAD_MAX(core->cfg.mtu);
}

static uint8_t rlink_credits(const struct rlink_core *core)
{
	return (uint8_t)POPCOUNT(core->rx_free);
}

static uint8_t rlink_in_flight(const struct rlink_core *core)
{
	return (uint8_t)(core->next - core->base);
}

static uint8_t rlink_committed(const struct rlink_core *core)
{
	return (uint8_t)(core->head - core->base);
}

static void rlink_reset_session(struct rlink_core *core)
{
	core->base = 0U;
	core->next = 0U;
	core->head = 0U;
	core->sent = 0U;
	core->base_slot = 0U;
	core->fill_len = 0U;
	/* Messages still being written belong to the session that ends: nothing is reserved
	 * before they are done, as they would write into what the next session sends
	 */
	core->tx_stale = core->tx_writing > 0U;
	core->peer_credits = 0U;
	core->retx_count = 0U;
	core->send_timed = false;
	core->expected = 0U;
}

/* The session ends, however it ends: what the caller still holds of it belongs to the past */
static void rlink_end_session(struct rlink_core *core)
{
	rlink_reset_session(core);
	core->session++;
}

void rlink_core_init(struct rlink_core *core, const struct rlink_core_cfg *cfg)
{
	ZASSERT(cfg->rx_count >= 2U && cfg->rx_count <= RLINK_RX_BUFS_MAX, "%u receive buffers",
		cfg->rx_count);
	ZASSERT(cfg->window >= 1U && cfg->window <= RLINK_WINDOW_MAX, "window of %u", cfg->window);
	ZASSERT(cfg->mtu >= RLINK_MTU_MIN && cfg->mtu % RLINK_MSG_ALIGN == 0U, "frame size of %u",
		cfg->mtu);

	memset(core, 0, sizeof(*core));

	core->cfg = *cfg;

	/* Receive buffer 0 is the one armed */
	core->rx_free = BIT_MASK(cfg->rx_count) & ~BIT(0);
	core->state = RLINK_STATE_BOOTING;
}

static bool rlink_can_send(const struct rlink_core *core)
{
	if (rlink_state(core, RLINK_STATE_BOOTING) || core->peer_credits <= rlink_in_flight(core)) {
		return false;
	}

	/* A message is being written into a payload that never went out: none of those goes
	 * out until it is complete. The ones that did are sent again meanwhile, or a writer
	 * that takes its time would cost the session its retransmissions.
	 */
	if (core->tx_writing > 0U) {
		return core->next != core->sent;
	}

	if (core->next != core->head) {
		return true;
	}

	return core->fill_len > 0U && rlink_committed(core) < core->cfg.window;
}

static bool rlink_boot_due(const struct rlink_core *core, uint32_t now)
{
	return rlink_state(core, RLINK_STATE_BOOTING) &&
	       (!rlink_state(core, RLINK_STATE_BOOT_SENT) ||
		now - core->boot_sent_at >= core->cfg.retx_timeout);
}

bool rlink_core_pending(const struct rlink_core *core, uint32_t now)
{
	/* A lost header may have carried the only update of the peer's credits */
	if (core->owed != 0U) {
		return true;
	}

	if (rlink_boot_due(core, now)) {
		return true;
	}

	return rlink_can_send(core);
}

static void rlink_commit(struct rlink_core *core)
{
	uint8_t slot = rlink_slot_of(core, core->head);

	core->tx_len[slot] = core->fill_len;
	core->head++;
	core->fill_len = 0U;
}

/* The oldest payload was sent, and waits for its acknowledgment or to be sent again */
static bool rlink_waiting_ack(const struct rlink_core *core)
{
	return rlink_committed(core) > 0U && core->base != core->sent;
}

static bool rlink_lost(const struct rlink_core *core, uint32_t now)
{
	return rlink_waiting_ack(core) &&
	       now - core->sent_at[rlink_slot_of(core, core->base)] >= core->cfg.retx_timeout;
}

/* Payloads wait for the peer's credits, with none in flight */
static bool rlink_blocked(const struct rlink_core *core)
{
	return rlink_established(core) && core->next == core->base &&
	       (core->next != core->head || core->fill_len > 0U) && core->peer_credits == 0U;
}

/*
 * A timeout without an answer from the peer, while a payload waits for its acknowledgment or
 * for credits. Every one counts, whether the transport could send again in between or not: a
 * peer that takes no frame is as gone as one that answers none. Any valid header from the peer
 * starts the count over.
 */
static uint32_t rlink_timed_out(struct rlink_core *core)
{
	if (core->cfg.max_retx > 0U && core->retx_count >= core->cfg.max_retx) {
		rlink_end_session(core);
		core->state = RLINK_STATE_BOOTING;
		core->owed &= ~RLINK_OWED_BOOT_ACK;
		RLINK_STAT_INC(core, disconnects);

		return RLINK_CORE_EVT_DISCONNECTED;
	}

	core->retx_count++;

	return 0U;
}

/* A payload found lost is sent again with the ones after it */
static uint32_t rlink_go_back(struct rlink_core *core, uint32_t now)
{
	uint32_t evt = rlink_timed_out(core);

	if (evt != 0U) {
		return evt;
	}

	RLINK_STAT_ADD(core, retransmits, rlink_in_flight(core));

	core->next = core->base;
	core->sent_at[rlink_slot_of(core, core->base)] = now;
	/* What waits to be sent again is timed from here: one timeout per interval, whether the
	 * payload was lost or the transport cannot send it
	 */
	core->send_since = now;

	return 0U;
}

uint8_t *rlink_core_tx_prepare(struct rlink_core *core, uint32_t now, size_t *len, bool *seal)
{
	uint8_t *buf = rlink_tx_buf_of(core, RLINK_TX_SLOTS(core->cfg.window));
	uint16_t payload_len = 0U;
	uint8_t seq = 0U;
	uint8_t flags = 0U;

	*seal = false;

	/* The transport sends: what waited to be sent no longer does */
	core->send_timed = false;

	if (rlink_can_send(core)) {
		uint8_t slot;

		if (core->next == core->head) {
			rlink_commit(core);
		}

		seq = core->next++;
		slot = rlink_slot_of(core, seq);
		buf = rlink_tx_buf_of(core, slot);
		payload_len = core->tx_len[slot];

		if (seq == core->sent) {
			RLINK_STAT_INC(core, tx_payloads);
			core->sent++;
			sys_put_le16(0U, &buf[RLINK_HDR_SIZE + RLINK_PHDR_CRC]);
			sys_put_le16(0U, &buf[RLINK_HDR_SIZE + RLINK_PHDR_RSVD]);
			/* Sent for the first time: its CRC is still to be written */
			*seal = !core->cfg.no_crc;
		}

		core->sent_at[slot] = now;
	}

	if (rlink_state(core, RLINK_STATE_BOOTING)) {
		flags |= RLINK_FLAG_BOOT;
		core->state |= RLINK_STATE_BOOT_SENT;
		core->boot_sent_at = now;
	}

	if ((core->owed & RLINK_OWED_BOOT_ACK) != 0U) {
		flags |= RLINK_FLAG_BOOT_ACK;
	}

	if ((core->owed & RLINK_OWED_HDR_ERR) != 0U) {
		flags |= RLINK_FLAG_HDR_ERR;
	}

	if ((core->owed & RLINK_OWED_POLL) != 0U) {
		flags |= RLINK_FLAG_POLL;
	}

	if (core->cfg.no_crc) {
		flags |= RLINK_FLAG_NO_CRC;
	}

	core->owed = 0U;
	core->credits_sent = rlink_credits(core);

	buf[RLINK_HDR_VER] = RLINK_VERSION;
	buf[RLINK_HDR_FLAGS] = flags;
	buf[RLINK_HDR_SEQ] = seq;
	buf[RLINK_HDR_ACK] = core->expected;
	buf[RLINK_HDR_CREDITS] = core->credits_sent;
	buf[RLINK_HDR_RSVD] = 0U;
	sys_put_le16(payload_len, &buf[RLINK_HDR_LEN]);
	sys_put_le16(core->cfg.mtu, &buf[RLINK_HDR_MTU]);
	sys_put_le16(core->cfg.no_crc ? 0U : crc16_ccitt(RLINK_CRC_SEED, buf, RLINK_HDR_CRC),
		     &buf[RLINK_HDR_CRC]);

	*len = payload_len > 0U ? RLINK_PAYLOAD_OFFSET + payload_len : RLINK_HDR_SIZE;

	return buf;
}

void rlink_core_tx_seal(uint8_t *frame)
{
	uint16_t crc = crc16_ccitt(RLINK_CRC_SEED, &frame[RLINK_PAYLOAD_OFFSET],
				   sys_get_le16(&frame[RLINK_HDR_LEN]));

	sys_put_le16(crc, &frame[RLINK_HDR_SIZE + RLINK_PHDR_CRC]);
}

uint8_t *rlink_core_rx_buf(const struct rlink_core *core)
{
	return rlink_rx_buf_of(core, core->rx_armed);
}

static bool rlink_msg_next(const uint8_t *payload, uint16_t len, size_t *offset,
			   struct rlink_msg *msg)
{
	uint16_t msg_len;

	if (*offset + RLINK_MSG_HDR_SIZE > len) {
		return false;
	}

	msg_len = sys_get_le16(&payload[*offset + RLINK_MSG_LEN]);
	if (*offset + RLINK_MSG_HDR_SIZE + msg_len > len) {
		return false;
	}

	msg->tag = payload[*offset + RLINK_MSG_TAG];
	msg->len = msg_len;
	msg->data = &payload[*offset + RLINK_MSG_HDR_SIZE];

	*offset += ROUND_UP(RLINK_MSG_HDR_SIZE + msg_len, RLINK_MSG_ALIGN);

	return true;
}

static bool rlink_payload_layout_valid(const uint8_t *payload, uint16_t len)
{
	struct rlink_msg msg;
	size_t offset = 0U;
	size_t start = 0U;

	while (rlink_msg_next(payload, len, &offset, &msg)) {
		/* None are defined, and the receiver keeps its own in their place */
		if (payload[start + RLINK_MSG_FLAGS] != 0U) {
			return false;
		}

		start = offset;
	}

	return offset == len;
}

uint8_t rlink_core_rx_check(const struct rlink_core *core, size_t len, bool ok)
{
	const uint8_t *buf = rlink_rx_buf_of(core, core->rx_armed);
	const uint8_t *payload = &buf[RLINK_PAYLOAD_OFFSET];
	uint8_t checked = 0U;
	uint16_t payload_len;
	uint16_t crc;
	bool no_crc;

	if (!ok || len < RLINK_HDR_SIZE || len > core->cfg.mtu) {
		return checked;
	}

	/* The frame tells whether it carries CRCs, so that a peer set up the other way is found
	 * to be one rather than taken for noise: rlink_core_rx() reports it
	 */
	no_crc = (buf[RLINK_HDR_FLAGS] & RLINK_FLAG_NO_CRC) != 0U;
	crc = no_crc ? 0U : crc16_ccitt(RLINK_CRC_SEED, buf, RLINK_HDR_CRC);
	if (crc != sys_get_le16(&buf[RLINK_HDR_CRC])) {
		return checked;
	}

	checked |= RLINK_RX_HDR_OK;

	payload_len = sys_get_le16(&buf[RLINK_HDR_LEN]);
	if (payload_len == 0U) {
		return checked;
	}

	if (payload_len > rlink_payload_max(core) || RLINK_PAYLOAD_OFFSET + payload_len > len) {
		return checked;
	}

	if (!no_crc && crc16_ccitt(RLINK_CRC_SEED, payload, payload_len) !=
			       sys_get_le16(&buf[RLINK_HDR_SIZE + RLINK_PHDR_CRC])) {
		return checked;
	}

	checked |= RLINK_RX_PAYLOAD_OK;

	if (rlink_payload_layout_valid(payload, payload_len)) {
		checked |= RLINK_RX_LAYOUT_OK;
	}

	return checked;
}

static uint32_t rlink_process_ack(struct rlink_core *core, const uint8_t *buf, uint32_t now)
{
	uint8_t acked = buf[RLINK_HDR_ACK] - core->base;
	uint32_t evt = 0U;

	/* Only payloads that went out can be acknowledged: after going back, that is more than
	 * the ones in flight. Beyond them it is from before a session reset, or of a payload
	 * whose buffer is not free to fill again, as a message may still be written into it.
	 */
	if (acked > (uint8_t)(core->sent - core->base)) {
		return 0U;
	}

	if (acked > 0U) {
		if (acked > rlink_in_flight(core)) {
			core->next = buf[RLINK_HDR_ACK];
		}

		core->base_slot = (core->base_slot + acked) % RLINK_TX_SLOTS(core->cfg.window);
		core->base = buf[RLINK_HDR_ACK];
	}

	/* The peer built this header after it had our payload for a while without acknowledging
	 * it: lost, send it and the ones after it again
	 */
	if (rlink_lost(core, now)) {
		evt |= rlink_go_back(core, now);
	}

	return evt;
}

static uint32_t rlink_process_payload(struct rlink_core *core, const uint8_t *buf, uint8_t checked,
				      uint8_t *rx_idx)
{
	if (sys_get_le16(&buf[RLINK_HDR_LEN]) == 0U) {
		return 0U;
	}

	if ((checked & RLINK_RX_PAYLOAD_OK) == 0U) {
		RLINK_STAT_INC(core, payload_errors);
		return 0U;
	}

	/* Any payload asks for an acknowledgment, also a repeated one whose acknowledgment got
	 * lost
	 */
	core->owed |= RLINK_OWED_ACK;

	if (buf[RLINK_HDR_SEQ] != core->expected || core->rx_free == 0U) {
		RLINK_STAT_INC(core, rx_dropped);
		return 0U;
	}

	core->expected++;

	/* Sending it again won't fix it, acknowledge and drop it */
	if ((checked & RLINK_RX_LAYOUT_OK) == 0U) {
		RLINK_STAT_INC(core, payload_errors);
		return 0U;
	}

	RLINK_STAT_INC(core, rx_payloads);

	*rx_idx = core->rx_armed;
	core->rx_armed = (uint8_t)u32_count_trailing_zeros(core->rx_free);
	core->rx_free &= ~BIT(core->rx_armed);

	return RLINK_CORE_EVT_RX;
}

uint32_t rlink_core_rx(struct rlink_core *core, uint8_t checked, uint32_t now, uint8_t *rx_idx)
{
	const uint8_t *buf = rlink_rx_buf_of(core, core->rx_armed);
	uint32_t evt = 0U;
	bool peer_boot;

	RLINK_STAT_INC(core, rx_frames);

	if ((checked & RLINK_RX_HDR_OK) == 0U) {
		RLINK_STAT_INC(core, header_errors);

		/* The peer is asked for its header again, once per timeout: on a link that
		 * corrupts every frame, each request would be answered with another. Not while
		 * announcing a boot, which is repeated anyway.
		 */
		if (!rlink_state(core, RLINK_STATE_BOOTING) &&
		    (!core->hdr_err_timed || now - core->hdr_err_at >= core->cfg.retx_timeout)) {
			core->owed |= RLINK_OWED_HDR_ERR;
			core->hdr_err_at = now;
			core->hdr_err_timed = true;
		}

		return RLINK_CORE_EVT_HDR_ERR;
	}

	/* A sound header from a peer that can't talk to us: retrying won't help. A peer that
	 * came back that way ends the session it was in, as one that fell silent.
	 */
	if (buf[RLINK_HDR_VER] != RLINK_VERSION ||
	    sys_get_le16(&buf[RLINK_HDR_MTU]) != core->cfg.mtu ||
	    ((buf[RLINK_HDR_FLAGS] & RLINK_FLAG_NO_CRC) != 0U) != core->cfg.no_crc) {
		RLINK_STAT_INC(core, peer_mismatches);

		if (rlink_state(core, RLINK_STATE_CONNECTED)) {
			bool established = rlink_established(core);

			rlink_end_session(core);
			core->state = RLINK_STATE_BOOTING;
			core->owed = 0U;

			if (established) {
				RLINK_STAT_INC(core, disconnects);
				evt |= RLINK_CORE_EVT_DISCONNECTED;
			}
		}

		return evt | RLINK_CORE_EVT_PEER_MISMATCH;
	}

	/* The peer answers */
	core->retx_count = 0U;

	peer_boot = (buf[RLINK_HDR_FLAGS] & RLINK_FLAG_BOOT) != 0U;
	if (peer_boot && !rlink_state(core, RLINK_STATE_PEER_BOOTING)) {
		if (rlink_state(core, RLINK_STATE_CONNECTED)) {
			RLINK_STAT_INC(core, peer_resets);
		}

		rlink_end_session(core);
		core->state |= RLINK_STATE_CONNECTED;

		/* While our own boot is not acknowledged, the session starts when it is */
		if (!rlink_state(core, RLINK_STATE_BOOTING)) {
			evt |= RLINK_CORE_EVT_CONNECTED;
		}
	}

	if (peer_boot) {
		core->state |= RLINK_STATE_PEER_BOOTING;
		/* Once per announcement: the peer repeats it until it has the acknowledgment */
		core->owed |= RLINK_OWED_BOOT_ACK;
	} else {
		core->state &= ~RLINK_STATE_PEER_BOOTING;
	}

	if (rlink_state(core, RLINK_STATE_BOOTING)) {
		/* Until the peer acknowledges the boot, its state belongs to an earlier session */
		if ((buf[RLINK_HDR_FLAGS] & RLINK_FLAG_BOOT_ACK) == 0U) {
			return evt;
		}

		core->state &= ~RLINK_STATE_BOOTING;

		if (!rlink_state(core, RLINK_STATE_CONNECTED)) {
			core->state |= RLINK_STATE_CONNECTED;
			core->session++;
		}

		evt |= RLINK_CORE_EVT_CONNECTED;
	}

	/* The peer missed our last header or waits for our credits: give it a header */
	if ((buf[RLINK_HDR_FLAGS] & (RLINK_FLAG_HDR_ERR | RLINK_FLAG_POLL)) != 0U) {
		core->owed |= RLINK_OWED_ACK;
	}

	evt |= rlink_process_ack(core, buf, now);
	if ((evt & RLINK_CORE_EVT_DISCONNECTED) != 0U) {
		/* The rest of the frame belongs to the session that just ended */
		return evt;
	}

	core->peer_credits = buf[RLINK_HDR_CREDITS];
	/* Fresh credits, don't ask for them before a retransmission timeout */
	core->poll_sent_at = now;
	evt |= rlink_process_payload(core, buf, checked, rx_idx);

	return evt;
}

/* Time until the timeout of something that happened at since */
static uint32_t rlink_remaining(const struct rlink_core *core, uint32_t since, uint32_t now)
{
	uint32_t elapsed = now - since;

	return elapsed >= core->cfg.retx_timeout ? 0U : core->cfg.retx_timeout - elapsed;
}

uint32_t rlink_core_timeout(struct rlink_core *core, uint32_t now)
{
	uint32_t timeout = UINT32_MAX;

	/* A payload the transport does not send is as unanswered as one the peer does not take */
	if (rlink_can_send(core)) {
		if (!core->send_timed) {
			core->send_timed = true;
			core->send_since = now;
		}

		timeout = rlink_remaining(core, core->send_since, now);
	}

	/* An announcement due is pending, not timed: the transport sends it when it can */
	if (rlink_state(core, RLINK_STATE_BOOTING) && rlink_state(core, RLINK_STATE_BOOT_SENT) &&
	    !rlink_boot_due(core, now)) {
		timeout = rlink_remaining(core, core->boot_sent_at, now);
	}

	if (rlink_waiting_ack(core)) {
		timeout = MIN(
			timeout,
			rlink_remaining(core, core->sent_at[rlink_slot_of(core, core->base)], now));
	}

	if (rlink_blocked(core)) {
		timeout = MIN(timeout, rlink_remaining(core, core->poll_sent_at, now));
	}

	return timeout;
}

uint32_t rlink_core_check(struct rlink_core *core, uint32_t now)
{
	uint32_t evt = 0U;

	if (rlink_lost(core, now)) {
		return rlink_go_back(core, now);
	}

	/* The header returning the credits may have been lost: ask for one, up to the same limit
	 * as a payload sent again
	 */
	if (rlink_blocked(core) && now - core->poll_sent_at >= core->cfg.retx_timeout) {
		evt = rlink_timed_out(core);
		if (evt == 0U) {
			core->owed |= RLINK_OWED_POLL;
			core->poll_sent_at = now;
		}

		return evt;
	}

	/* A payload waiting for the transport, which cannot send: a peer that takes no frame */
	if (rlink_can_send(core) && core->send_timed &&
	    now - core->send_since >= core->cfg.retx_timeout) {
		evt = rlink_timed_out(core);
		core->send_since = now;
	}

	return evt;
}

bool rlink_core_msg_next(const struct rlink_core *core, uint8_t rx_idx, size_t *offset,
			 struct rlink_msg *msg)
{
	const uint8_t *buf = rlink_rx_buf_of(core, rx_idx);

	return rlink_msg_next(&buf[RLINK_PAYLOAD_OFFSET], sys_get_le16(&buf[RLINK_HDR_LEN]), offset,
			      msg);
}

int rlink_core_rx_idx(const struct rlink_core *core, const void *ptr)
{
	/* Compared as addresses: the pointer may come from anywhere. A message is found by its
	 * header: the data of an empty one that ends a full frame is where the next buffer starts.
	 */
	uintptr_t p = (uintptr_t)ptr - RLINK_MSG_HDR_SIZE;
	uintptr_t base = (uintptr_t)core->cfg.rx_bufs;

	if (p < base || p - base >= (uintptr_t)core->cfg.rx_count * core->cfg.mtu) {
		return -1;
	}

	return (int)((p - base) / core->cfg.mtu);
}

/*
 * The header of the message whose data is at ptr, in a receive buffer that is not received into:
 * its frame is the last one delivered from it
 */
static uint8_t *rlink_rx_msg_hdr(const struct rlink_core *core, uint8_t rx_idx, const void *ptr)
{
	uint8_t *buf = rlink_rx_buf_of(core, rx_idx);
	uint8_t *payload = &buf[RLINK_PAYLOAD_OFFSET];
	uint16_t len = MIN(sys_get_le16(&buf[RLINK_HDR_LEN]), rlink_payload_max(core));
	struct rlink_msg msg;
	size_t offset = 0U;
	size_t start = 0U;

	while (rlink_msg_next(payload, len, &offset, &msg)) {
		if (msg.data == ptr) {
			return &payload[start];
		}

		start = offset;
	}

	return NULL;
}

int rlink_core_msg_hold(struct rlink_core *core, uint8_t rx_idx, uint8_t tag, const void *data)
{
	uint8_t *hdr;

	if (rx_idx == core->rx_armed) {
		return -EINVAL;
	}

	hdr = rlink_rx_msg_hdr(core, rx_idx, data);
	if (hdr == NULL || hdr[RLINK_MSG_TAG] != tag) {
		return -EINVAL;
	}

	if ((hdr[RLINK_MSG_FLAGS] & (RLINK_MSG_HELD | RLINK_MSG_RELEASED)) != 0U) {
		return -EALREADY;
	}

	hdr[RLINK_MSG_FLAGS] |= RLINK_MSG_HELD;

	return 0;
}

int rlink_core_msg_release(struct rlink_core *core, uint8_t rx_idx, const void *data)
{
	uint8_t *hdr;

	/* Received into again: whatever was held in it is long gone */
	if (rx_idx == core->rx_armed) {
		return -ENXIO;
	}

	hdr = rlink_rx_msg_hdr(core, rx_idx, data);
	if (hdr == NULL) {
		return -EINVAL;
	}

	if ((hdr[RLINK_MSG_FLAGS] & RLINK_MSG_HELD) != 0U) {
		hdr[RLINK_MSG_FLAGS] &= ~RLINK_MSG_HELD;
		hdr[RLINK_MSG_FLAGS] |= RLINK_MSG_RELEASED;

		return 0;
	}

	if ((hdr[RLINK_MSG_FLAGS] & RLINK_MSG_RELEASED) != 0U) {
		return -EALREADY;
	}

	return -ENXIO;
}

void rlink_core_rx_release(struct rlink_core *core, uint8_t rx_idx)
{
	ZASSERT(rx_idx < core->cfg.rx_count && rx_idx != core->rx_armed, "receive buffer %u",
		rx_idx);

	core->rx_free |= BIT(rx_idx);

	/* The peer stops sending at zero credits, tell it there's room again */
	if (core->credits_sent == 0U) {
		core->owed |= RLINK_OWED_CREDITS;
	}
}

uint16_t rlink_core_max_msg_len(const struct rlink_core *core)
{
	return RLINK_MSG_LEN_MAX(core->cfg.mtu);
}

static uint16_t rlink_msg_size(uint16_t len)
{
	return ROUND_UP(RLINK_MSG_HDR_SIZE + len, RLINK_MSG_ALIGN);
}

bool rlink_core_has_room(const struct rlink_core *core, uint16_t len)
{
	return rlink_established(core) && !core->tx_stale && len <= rlink_core_max_msg_len(core) &&
	       (core->fill_len + rlink_msg_size(len) <= rlink_payload_max(core) ||
		rlink_committed(core) < core->cfg.window);
}

uint32_t rlink_core_session(const struct rlink_core *core)
{
	return core->session;
}

bool rlink_core_connected(const struct rlink_core *core)
{
	return rlink_established(core);
}

bool rlink_core_booting(const struct rlink_core *core)
{
	return rlink_state(core, RLINK_STATE_BOOTING);
}

int rlink_core_send_reserve(struct rlink_core *core, uint8_t tag, uint16_t len, uint8_t **data)
{
	uint16_t size = rlink_msg_size(len);
	uint8_t *buf;

	if (!rlink_established(core)) {
		return -ENOTCONN;
	}

	if (len > rlink_core_max_msg_len(core)) {
		return -EMSGSIZE;
	}

	if (core->tx_stale || core->tx_writing == UINT8_MAX) {
		return -EAGAIN;
	}

	if (core->fill_len + size > rlink_payload_max(core)) {
		if (rlink_committed(core) >= core->cfg.window) {
			return -EAGAIN;
		}

		rlink_commit(core);
	}

	buf = rlink_tx_buf_of(core, rlink_slot_of(core, core->head));
	buf += RLINK_PAYLOAD_OFFSET + core->fill_len;

	buf[RLINK_MSG_TAG] = tag;
	buf[RLINK_MSG_FLAGS] = 0U;
	sys_put_le16(len, &buf[RLINK_MSG_LEN]);
	/* The padding is covered by the CRC, keep it defined */
	memset(&buf[RLINK_MSG_HDR_SIZE + len], 0, size - RLINK_MSG_HDR_SIZE - len);

	core->fill_len += size;
	core->tx_writing++;

	*data = &buf[RLINK_MSG_HDR_SIZE];

	return 0;
}

void rlink_core_send_done(struct rlink_core *core)
{
	core->tx_writing--;

	/* The last writer of a session that ended: the next one may reserve */
	if (core->tx_writing == 0U) {
		core->tx_stale = false;
	}
}

int rlink_core_send(struct rlink_core *core, uint8_t tag, const void *data, uint16_t len)
{
	uint8_t *room;
	int ret;

	ret = rlink_core_send_reserve(core, tag, len, &room);
	if (ret < 0) {
		return ret;
	}

	if (len > 0U) {
		memcpy(room, data, len);
	}

	rlink_core_send_done(core);

	return 0;
}
