/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Basalte bv
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * State and sizes of the protocol core of the reliable link, for the definition of a link
 * instance. Internal to the reliable link, not a public API.
 */

#ifndef ZEPHYR_INCLUDE_RLINK_INTERNAL_RLINK_CORE_H_
#define ZEPHYR_INCLUDE_RLINK_INTERNAL_RLINK_CORE_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/rlink/rlink.h>
#include <zephyr/sys/util.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @cond INTERNAL_HIDDEN */

#define RLINK_HDR_SIZE       12U
/* Before a payload: its CRC, at a place of its own that no message is ever written to, and two
 * reserved bytes that keep the messages aligned
 */
#define RLINK_PHDR_SIZE      4U
/* Where the payload starts in a frame */
#define RLINK_PAYLOAD_OFFSET (RLINK_HDR_SIZE + RLINK_PHDR_SIZE)
#define RLINK_MSG_HDR_SIZE   4U
#define RLINK_MSG_ALIGN      4U

#define RLINK_WINDOW_MAX  8U
#define RLINK_RX_BUFS_MAX 8U

/* Transmit slots: the window and the frame being filled */
#define RLINK_TX_SLOTS(window) ((window) + 1U)
/* The slots and the buffer of frames without a payload */
#define RLINK_TX_BUFS(window)  (RLINK_TX_SLOTS(window) + 1U)

/* Smallest frame, aligned: a header, a payload header and a message of up to RLINK_MSG_ALIGN
 * bytes. A smaller one only carries empty messages
 */
#define RLINK_MTU_MIN                                                                              \
	ROUND_UP(RLINK_PAYLOAD_OFFSET + RLINK_MSG_HDR_SIZE + RLINK_MSG_ALIGN, RLINK_MSG_ALIGN)

struct rlink_core_cfg {
	/* RLINK_TX_BUFS(window) buffers of mtu bytes */
	uint8_t *tx_bufs;
	/* rx_count buffers of mtu bytes */
	uint8_t *rx_bufs;
	/* Frame size, at least RLINK_MTU_MIN and a multiple of RLINK_MSG_ALIGN, so that the
	 * frame buffers and the messages in them stay aligned
	 */
	uint16_t mtu;
	/* Number of receive buffers, 2 to RLINK_RX_BUFS_MAX */
	uint8_t rx_count;
	/* Payloads in flight, 1 to RLINK_WINDOW_MAX */
	uint8_t window;
	/* Time without acknowledgment before a payload is sent again, also the interval of the
	 * boot announcements and of the polls for credits
	 */
	uint32_t retx_timeout;
	/* Timeouts in a row without an answer from the peer, while a payload waits for its
	 * acknowledgment or for credits, before the session ends. 0 for no limit.
	 */
	uint8_t max_retx;
	/* Send no CRCs and check none: for a bus that delivers its frames intact. The peer does
	 * the same, or is reported as mismatched.
	 */
	bool no_crc;
};

struct rlink_core {
	struct rlink_core_cfg cfg;

	/* Transmit window: base is the oldest unacknowledged sequence number, next the one to send
	 * and head the one being filled
	 */
	uint8_t base;
	uint8_t next;
	uint8_t head;
	uint8_t base_slot;
	uint16_t fill_len;
	/* Messages reserved and not yet written, and whether they are of a session that ended:
	 * nothing is reserved before they are done
	 */
	uint8_t tx_writing;
	bool tx_stale;
	uint16_t tx_len[RLINK_TX_SLOTS(RLINK_WINDOW_MAX)];
	/* When the slot was last sent, or found lost */
	uint32_t sent_at[RLINK_TX_SLOTS(RLINK_WINDOW_MAX)];
	/* The sequence number after the last payload that went out: payloads go out for the
	 * first time in order
	 */
	uint8_t sent;
	uint8_t peer_credits;
	/* Timeouts in a row without an answer from the peer */
	uint8_t retx_count;
	/* Since when a payload waits for the transport to send it, while send_timed */
	uint32_t send_since;
	bool send_timed;

	uint8_t expected;
	uint8_t rx_armed;
	uint8_t rx_free;
	uint8_t credits_sent;

	/* RLINK_STATE_* */
	uint8_t state;
	/* RLINK_OWED_* */
	uint8_t owed;

	uint32_t session;
	uint32_t boot_sent_at;
	uint32_t poll_sent_at;
	/* When the peer was last asked for its header again, once hdr_err_timed */
	uint32_t hdr_err_at;
	bool hdr_err_timed;

#ifdef CONFIG_RLINK_STATS
	struct rlink_stats stats;
#endif
};

/** @endcond */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_RLINK_INTERNAL_RLINK_CORE_H_ */
