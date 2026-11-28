/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Basalte bv
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Reliable link transport interface
 * @ingroup rlink_transport
 */

#ifndef ZEPHYR_INCLUDE_RLINK_TRANSPORT_H_
#define ZEPHYR_INCLUDE_RLINK_TRANSPORT_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/kernel.h>
#include <zephyr/rlink/internal/rlink_core.h>
#include <zephyr/rlink/rlink.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/slist.h>
#include <zephyr/sys/util.h>
#include <zephyr/toolchain.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief What a transport of the reliable link implements and uses
 * @defgroup rlink_transport Reliable link transport
 * @ingroup rlink
 * @{
 *
 * A transport carries the frames of a link over a bus. It defines the link with RLINK_DEFINE(),
 * implements @ref rlink_transport_api, and exchanges frames with rlink_pending(),
 * rlink_tx_prepare(), rlink_rx_buf() and rlink_rx(), which may be called from any context.
 */

/** @brief Events returned by rlink_rx() */
enum rlink_event {
	/** A session started */
	RLINK_EVT_CONNECTED = BIT(0),
	/** The frame had no valid header */
	RLINK_EVT_HDR_ERR = BIT(1),
	/**
	 * The peer runs another protocol version or frame size, or differs in whether it sends
	 * CRCs
	 */
	RLINK_EVT_PEER_MISMATCH = BIT(2),
};

/** @brief Operations of a transport */
struct rlink_transport_api {
	/**
	 * @brief Start exchanging frames
	 *
	 * Called once from rlink_open(), from a thread.
	 *
	 * @param link Link
	 *
	 * @retval 0 Success
	 * @retval -errno The bus could not be started
	 */
	int (*open)(struct rlink *link);

	/**
	 * @brief A frame is pending
	 *
	 * Called from any context, including an interrupt: the transport wakes up what sends
	 * the frame and returns, without calling the link back.
	 *
	 * @param link Link
	 */
	void (*kick)(struct rlink *link);
};

/** @brief Configuration of a link, from RLINK_DEFINE() */
struct rlink_config {
	/** Name of the link, for the log and the shell */
	const char *name;
	/** Operations of the transport */
	const struct rlink_transport_api *api;
	/** Configuration of the transport, given to RLINK_DEFINE() */
	const void *transport_config;
	/** State of the transport, given to RLINK_DEFINE() */
	void *transport_data;
	/** @cond INTERNAL_HIDDEN */
	uint8_t *tx_bufs;
	uint8_t *rx_bufs;
	/** @endcond */
	/** Frame size in bytes, a multiple of 4 */
	uint16_t mtu;
	/**
	 * Time without acknowledgment before a payload is sent again, in milliseconds. Also the
	 * interval of the boot announcements and of the polls for credits.
	 */
	uint32_t retransmit_timeout_ms;
	/** Send no CRCs and check none */
	bool no_crc;
};

/** @cond INTERNAL_HIDDEN */

/* Payloads in flight: no more than the peer, configured alike, has credits for */
#define RLINK_WINDOW       (CONFIG_RLINK_RX_BUFFERS - 1)
#define RLINK_TX_BUF_COUNT RLINK_TX_BUFS(RLINK_WINDOW)

struct rlink_rx_item {
	/* The session the frame was received in: its messages are only delivered in that session */
	uint32_t session;
	uint8_t idx;
};

struct rlink {
	/* The first member, set by RLINK_DEFINE() */
	const struct rlink_config *config;
	struct rlink_core core;
	struct k_spinlock lock;
	const struct rlink_cb *cb;
	void *user_data;
	/* The session the user was told of with the connected callback, while up: messages are
	 * only taken and delivered in that one
	 */
	uint32_t user_session;
	bool up;
	/* A message of tx_wanted bytes found no room: the user is told when it has */
	bool tx_starved;
	uint16_t tx_wanted;
	atomic_t tx_ready_due;
	/* Holds of each receive buffer, and the buffers being delivered */
	uint16_t rx_holds[CONFIG_RLINK_RX_BUFFERS];
	uint8_t rx_delivering;
	/* Received frames to deliver: a buffer is queued once between its arming and its release,
	 * so the queue holds them all
	 */
	struct k_msgq rxq;
	char rxq_buf[CONFIG_RLINK_RX_BUFFERS * sizeof(struct rlink_rx_item)];
	/* Calls the callbacks: the session changes, the messages and the room to send */
	struct k_work rx_work;
	/* Retransmissions, polls for credits and boot announcements */
	struct k_work_delayable timer;
	/* In the list of the open links */
	sys_snode_t node;
	bool opened;
	bool mismatch_logged;
};

/** @endcond */

/**
 * @brief Define a link
 *
 * Defines the static link @p _name with its buffers, to be opened with rlink_open(). Used by
 * the macro with which a transport defines a link.
 *
 * @param _name Name of the link, a `struct rlink`
 * @param _label Name of the link in the log and the shell, a string
 * @param _api Operations of the transport, a pointer to a @ref rlink_transport_api
 * @param _transport_config Configuration of the transport for this link, a pointer the
 *                          transport gets back from the configuration of the link
 * @param _transport_data State of the transport for this link, likewise
 * @param _mtu Frame size in bytes, a multiple of 4 from 24 to 65532, the same on both sides
 * @param _retransmit_timeout_ms Time without acknowledgment before a payload is sent again, in
 *                               milliseconds, at least 1
 * @param _no_crc Whether the link sends no CRCs and checks none, the same on both sides
 */
#define RLINK_DEFINE(_name, _label, _api, _transport_config, _transport_data, _mtu,                \
		     _retransmit_timeout_ms, _no_crc)                                              \
	BUILD_ASSERT((_mtu) >= RLINK_MTU_MIN && (_mtu) <= UINT16_MAX &&                            \
			     (_mtu) % RLINK_MSG_ALIGN == 0,                                        \
		     "Invalid frame size");                                                        \
	BUILD_ASSERT((_retransmit_timeout_ms) > 0, "Invalid retransmission timeout");              \
	static uint8_t _name##_tx_bufs[RLINK_TX_BUF_COUNT * (_mtu)] __aligned(RLINK_MSG_ALIGN);    \
	static uint8_t _name##_rx_bufs[CONFIG_RLINK_RX_BUFFERS * (_mtu)]                           \
		__aligned(RLINK_MSG_ALIGN);                                                        \
	static const struct rlink_config _name##_config = {                                        \
		.name = (_label),                                                                  \
		.api = (_api),                                                                     \
		.transport_config = (_transport_config),                                           \
		.transport_data = (_transport_data),                                               \
		.tx_bufs = _name##_tx_bufs,                                                        \
		.rx_bufs = _name##_rx_bufs,                                                        \
		.mtu = (_mtu),                                                                     \
		.retransmit_timeout_ms = (_retransmit_timeout_ms),                                 \
		.no_crc = (_no_crc),                                                               \
	};                                                                                         \
	static struct rlink _name = {                                                              \
		.config = &_name##_config,                                                         \
	}

/**
 * @brief Tell whether a frame is to be sent
 *
 * @param link Link
 *
 * @return True if rlink_tx_prepare() has a frame to build
 */
bool rlink_pending(struct rlink *link);

/**
 * @brief Build the next frame to send
 *
 * The CRC of a payload sent for the first time, on a link with CRCs, is computed in the caller's
 * context, after the link is unlocked.
 *
 * The frame is valid until the next call, with one exception. An acknowledgment that arrives
 * while a payload is sent again frees its buffer, and so does the end of the session: a message
 * queued from then on may be written into the frame while the transport still reads it. Such a
 * frame is one the peer drops whatever it holds, as it has that payload already, or the session
 * it belongs to is over.
 *
 * @param link Link
 * @param[out] len Length of the frame in bytes
 *
 * @return The frame
 */
const uint8_t *rlink_tx_prepare(struct rlink *link, size_t *len);

/**
 * @brief Get the buffer the next frame is received into
 *
 * @param link Link
 *
 * @return A buffer of the frame size, valid until the next rlink_rx()
 */
uint8_t *rlink_rx_buf(struct rlink *link);

/**
 * @brief Process the frame in the receive buffer
 *
 * Its CRCs, when it carries them, are computed in the caller's context, before the link is
 * locked.
 *
 * @param link Link
 * @param len Received length in bytes, at most the frame size
 * @param ok False if the transfer failed
 *
 * @return @ref rlink_event flags
 */
uint32_t rlink_rx(struct rlink *link, size_t len, bool ok);

/**
 * @}
 */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_RLINK_TRANSPORT_H_ */
