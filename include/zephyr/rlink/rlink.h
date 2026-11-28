/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Basalte bv
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Reliable link API
 * @ingroup rlink
 */

#ifndef ZEPHYR_INCLUDE_RLINK_RLINK_H_
#define ZEPHYR_INCLUDE_RLINK_RLINK_H_

#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Messages between two processors, in order and without loss
 * @defgroup rlink Reliable link
 * @ingroup os_services
 * @since 4.6
 * @version 0.1.0
 * @{
 *
 * A reliable link carries messages between two processors, in order and without loss or
 * duplication, within a session. A message is a tag and data: the link does not interpret the
 * tag, which tells the receiver what the message is, such as its type or the channel it is
 * for. A session starts when both sides agree on it and ends when the
 * peer reboots or stops answering. Messages that were not delivered when a session ends are
 * lost.
 *
 * A link is defined with the macro of its transport, such as RLINK_UART_DEFINE(), and used
 * through this API whatever the transport.
 */

/**
 * @brief A link
 *
 * Defined with the macro of a transport. Its members are internal.
 */
struct rlink;

/**
 * @brief Callbacks of a link
 *
 * Called from one thread, one at a time. A callback may call any function of this API. Any
 * member may be NULL.
 */
struct rlink_cb {
	/**
	 * @brief A session started
	 *
	 * Messages can be sent from here on, the callback included.
	 *
	 * @param link Link
	 * @param user_data Given to rlink_open()
	 */
	void (*connected)(struct rlink *link, void *user_data);

	/**
	 * @brief The session ended
	 *
	 * The peer rebooted or stopped answering. Nothing is sent from the moment the session
	 * ended, before this callback, until the next session started: rlink_tx_reserve()
	 * returns -ENOTCONN. No message of the session is received after this callback.
	 *
	 * @param link Link
	 * @param user_data Given to rlink_open()
	 */
	void (*disconnected)(struct rlink *link, void *user_data);

	/**
	 * @brief A message was received
	 *
	 * @param link Link
	 * @param tag Tag the message was sent with
	 * @param data Data of the message, valid until the callback returns unless held with
	 *             rlink_rx_hold(). Aligned to 4 bytes.
	 * @param len Length of the data in bytes
	 * @param user_data Given to rlink_open()
	 */
	void (*received)(struct rlink *link, uint8_t tag, const void *data, size_t len,
			 void *user_data);

	/**
	 * @brief There is room to send again
	 *
	 * Called once after rlink_tx_reserve() returned -ENOMEM, when a message of that length
	 * fits. Not called when the session ends first: the connected callback of the next one
	 * tells the same.
	 *
	 * @param link Link
	 * @param user_data Given to rlink_open()
	 */
	void (*tx_ready)(struct rlink *link, void *user_data);
};

/**
 * @brief Counters of a link
 *
 * Read with rlink_stats_get() and cleared with rlink_stats_reset().
 */
struct rlink_stats {
	/** Frames received */
	uint32_t rx_frames;
	/** Payloads sent for the first time */
	uint32_t tx_payloads;
	/** Payloads sent again */
	uint32_t retransmits;
	/** Payloads received in order and delivered */
	uint32_t rx_payloads;
	/** Failed transfers and headers that failed their check */
	uint32_t header_errors;
	/** Headers of a peer with another protocol version or configuration */
	uint32_t peer_mismatches;
	/** Payloads that failed their check */
	uint32_t payload_errors;
	/** Valid payloads dropped, out of order or without a free receive buffer */
	uint32_t rx_dropped;
	/** Peer reboots */
	uint32_t peer_resets;
	/** Sessions ended by a peer that stopped answering, or came back incompatible */
	uint32_t disconnects;
};

/**
 * @brief Open a link
 *
 * The link starts its transport and looks for its peer. An open link stays open.
 *
 * @param link Link
 * @param cb Callbacks, which must stay valid for as long as the link is open
 * @param user_data Passed to the callbacks, may be NULL
 *
 * @retval 0 Success
 * @retval -EINVAL @p cb is NULL, or the frame size or the retransmission timeout of the link
 *         is invalid
 * @retval -EALREADY The link is open already
 * @retval -ENODEV The bus of the link is not ready
 * @retval -errno The transport could not be started
 */
int rlink_open(struct rlink *link, const struct rlink_cb *cb, void *user_data);

/**
 * @brief Reserve room for a message to send
 *
 * The caller writes @p len bytes to the room and calls rlink_tx_commit(). A reserved message
 * cannot be given up, and holds up every message not sent yet until it is committed. Callable
 * from any context, without blocking.
 *
 * @param link Link
 * @param tag Tag of the message, delivered with it
 * @param len Length of the data in bytes, at most rlink_max_msg_len()
 * @param[out] buf Room for the data, aligned to 4 bytes and owned by the caller until
 *                 rlink_tx_commit()
 *
 * @retval 0 Success
 * @retval -ENOTCONN No session is established
 * @retval -EMSGSIZE @p len is larger than rlink_max_msg_len()
 * @retval -ENOMEM There is no room now: the peer has messages to acknowledge first. The
 *         tx_ready callback tells when to try again.
 */
int rlink_tx_reserve(struct rlink *link, uint8_t tag, size_t len, void **buf);

/**
 * @brief Send a message reserved with rlink_tx_reserve()
 *
 * Callable from any context, without blocking. A message committed after its session ended is
 * dropped.
 *
 * @param link Link
 * @param buf Room returned by rlink_tx_reserve(), which the link owns again
 */
void rlink_tx_commit(struct rlink *link, void *buf);

/**
 * @brief Send a message
 *
 * Copies the message: rlink_tx_reserve() and rlink_tx_commit() in one call.
 *
 * @param link Link
 * @param tag Tag of the message, delivered with it
 * @param data Data of the message, may be NULL when @p len is 0
 * @param len Length of the data in bytes, at most rlink_max_msg_len()
 *
 * @retval 0 Success
 * @retval -ENOTCONN No session is established
 * @retval -EMSGSIZE @p len is larger than rlink_max_msg_len()
 * @retval -ENOMEM There is no room now: the peer has messages to acknowledge first. The
 *         tx_ready callback tells when to try again.
 */
static inline int rlink_send(struct rlink *link, uint8_t tag, const void *data, size_t len)
{
	void *buf;
	int ret;

	ret = rlink_tx_reserve(link, tag, len, &buf);
	if (ret < 0) {
		return ret;
	}

	if (len > 0) {
		memcpy(buf, data, len);
	}

	rlink_tx_commit(link, buf);

	return 0;
}

/**
 * @brief Get the length of the largest message
 *
 * @param link Link
 *
 * @return The largest length rlink_tx_reserve() takes, in bytes
 */
size_t rlink_max_msg_len(const struct rlink *link);

/**
 * @brief Keep a received message after its callback returns
 *
 * Called from the received callback of the message, or while another message received with it
 * is held. A held message keeps receive room from the link: the peer stops sending when none is
 * left. Callable from any context.
 *
 * @param link Link
 * @param tag Tag of the message, as given to the received callback
 * @param data Data of the message, as given to the received callback
 *
 * @retval 0 Success
 * @retval -EINVAL @p data is not a received message with that tag that can still be held
 * @retval -EALREADY The message is held already, or was
 */
int rlink_rx_hold(struct rlink *link, uint8_t tag, const void *data);

/**
 * @brief Release a message held with rlink_rx_hold()
 *
 * Callable from any context, also after the session of the message ended.
 *
 * @param link Link
 * @param data Data of the message, as given to the received callback
 *
 * @retval 0 Success
 * @retval -EINVAL @p data is not a received message
 * @retval -EALREADY The message was released already
 * @retval -ENXIO The message was never held, or its room is received into again since it was
 *         released
 */
int rlink_rx_release(struct rlink *link, const void *data);

/**
 * @brief Get the counters of a link
 *
 * @param link Link
 * @param[out] stats Filled with the counters
 *
 * @retval 0 Success
 * @retval -ENOTSUP @kconfig{CONFIG_RLINK_STATS} is not enabled
 */
int rlink_stats_get(struct rlink *link, struct rlink_stats *stats);

/**
 * @brief Clear the counters of a link
 *
 * @param link Link
 *
 * @retval 0 Success
 * @retval -ENOTSUP @kconfig{CONFIG_RLINK_STATS} is not enabled
 */
int rlink_stats_reset(struct rlink *link);

/**
 * @}
 */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_RLINK_RLINK_H_ */
