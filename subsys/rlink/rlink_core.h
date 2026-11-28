/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Basalte bv
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Protocol core of the reliable link: builds the frames to send and processes the frames
 * received, without any I/O. The transport decides when a frame is exchanged. The link
 * serializes all calls on a core. Internal to the reliable link, not a public API.
 *
 * Frame layout, all fields little-endian:
 *
 *   Header, RLINK_HDR_SIZE bytes, covered by its own CRC unless RLINK_FLAG_NO_CRC is set
 *     0  ver      Protocol version
 *     1  flags    RLINK_FLAG_*
 *     2  seq      Sequence number of the payload, when len > 0
 *     3  ack      Next sequence number expected from the peer
 *     4  credits  Free receive buffers of the sender
 *     5  rsvd
 *     6  len      Payload length, 0 for a frame without payload
 *     8  mtu      Frame size of the sender
 *    10  hcrc     CRC-16 over bytes 0 to 9, or 0
 *
 *   With a payload only, RLINK_PHDR_SIZE bytes
 *    12  pcrc     CRC-16 over the payload, or 0
 *    14  rsvd
 *
 *   Payload, len bytes: messages back to back, each aligned to RLINK_MSG_ALIGN bytes
 *     0  tag      Opaque to the link, delivered with the message
 *     1  flags    Reserved
 *     2  len      Data length
 *     4  data
 *
 * Both CRCs are CRC-16/MCRF4XX: polynomial 0x1021 reflected, initial value 0xFFFF, no final
 * XOR. A link on a bus that delivers its frames intact sends both as 0 with RLINK_FLAG_NO_CRC
 * set, and checks neither. Time is in milliseconds.
 */

#ifndef ZEPHYR_SUBSYS_RLINK_RLINK_CORE_H_
#define ZEPHYR_SUBSYS_RLINK_RLINK_CORE_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/rlink/internal/rlink_core.h>
#include <zephyr/rlink/rlink.h>
#include <zephyr/sys/util.h>

#define RLINK_VERSION 1U

/* Header flags */
#define RLINK_FLAG_BOOT     BIT(0)
#define RLINK_FLAG_BOOT_ACK BIT(1)
#define RLINK_FLAG_HDR_ERR  BIT(2)
/* The sender waits for credits and asks for a header back */
#define RLINK_FLAG_POLL     BIT(3)
/* The frame carries no CRCs: their fields are 0 */
#define RLINK_FLAG_NO_CRC   BIT(4)

#define RLINK_PAYLOAD_MAX(mtu) ROUND_DOWN((mtu) - RLINK_PAYLOAD_OFFSET, RLINK_MSG_ALIGN)
#define RLINK_MSG_LEN_MAX(mtu) (RLINK_PAYLOAD_MAX(mtu) - RLINK_MSG_HDR_SIZE)

/* Session state */
/* Announcing a boot, until the peer acknowledges it: no session is established before */
#define RLINK_STATE_BOOTING      BIT(0)
/* An announcement went out, at boot_sent_at */
#define RLINK_STATE_BOOT_SENT    BIT(1)
/* The last header announced the peer's boot */
#define RLINK_STATE_PEER_BOOTING BIT(2)
/* The peer announced its boot, or acknowledged ours */
#define RLINK_STATE_CONNECTED    BIT(3)

/* What the next header carries */
#define RLINK_OWED_BOOT_ACK BIT(0)
/* The last frame received had no valid header: the peer sends its header again */
#define RLINK_OWED_HDR_ERR  BIT(1)
#define RLINK_OWED_ACK      BIT(2)
#define RLINK_OWED_CREDITS  BIT(3)
#define RLINK_OWED_POLL     BIT(4)

/* Results of rlink_core_rx_check() */
#define RLINK_RX_HDR_OK     BIT(0)
/* The payload fits the frame and its CRC matches, when it has one */
#define RLINK_RX_PAYLOAD_OK BIT(1)
/* The messages fill the payload exactly */
#define RLINK_RX_LAYOUT_OK  BIT(2)

/* Events returned by rlink_core_rx() and rlink_core_check() */
#define RLINK_CORE_EVT_RX            BIT(0)
#define RLINK_CORE_EVT_CONNECTED     BIT(1)
/* The peer runs another protocol version or frame size, or differs in whether it sends CRCs */
#define RLINK_CORE_EVT_PEER_MISMATCH BIT(2)
/* The frame had no valid header */
#define RLINK_CORE_EVT_HDR_ERR       BIT(3)
/* The session ended: too many retransmissions, or the peer came back incompatible */
#define RLINK_CORE_EVT_DISCONNECTED  BIT(4)

struct rlink_msg {
	uint8_t tag;
	uint16_t len;
	const uint8_t *data;
};

/*
 * Initialize a core, which starts by announcing its boot.
 *
 * @param core Core
 * @param cfg Configuration, copied
 */
void rlink_core_init(struct rlink_core *core, const struct rlink_core_cfg *cfg);

/*
 * Whether a frame is to be sent: data, an acknowledgment or credits to give, a boot
 * announcement due, or a header to receive again after a bad one.
 *
 * @param core Core
 * @param now Current time
 */
bool rlink_core_pending(const struct rlink_core *core, uint32_t now);

/*
 * Build the next frame to send.
 *
 * The frame is valid until the next call, with one exception. An acknowledgment that arrives
 * while a payload is sent again frees its buffer, and so does the end of the session: a message
 * queued from then on may be written into the frame while the transport still reads it. Such a
 * frame is one the peer drops whatever it holds, as it has that payload already, or the session
 * it belongs to is over. What reads the frame after this call must not rely on more than that.
 *
 * @param core Core
 * @param now Current time
 * @param len Set to the frame length
 * @param seal Set to whether the frame carries its payload for the first time, on a link with
 *             CRCs: its CRC is then still to be written, with rlink_core_tx_seal(), before the
 *             frame is sent
 *
 * @return The frame
 */
uint8_t *rlink_core_tx_prepare(struct rlink_core *core, uint32_t now, size_t *len, bool *seal);

/*
 * Compute and write the payload CRC of a frame. Reads the payload and writes the CRC, which has
 * a place of its own in the frame, so it needs no serialization with the other calls: the
 * transport calls it between two calls of rlink_core_tx_prepare(), and nothing else writes
 * there.
 *
 * @param frame Frame returned by rlink_core_tx_prepare()
 */
void rlink_core_tx_seal(uint8_t *frame);

/* @return The buffer the next frame is received into, mtu bytes */
uint8_t *rlink_core_rx_buf(const struct rlink_core *core);

/*
 * Check the frame in the receive buffer: the lengths and the CRCs, when the frame carries them.
 * Reads only the buffer, which the transport owns until rlink_core_rx(), so it needs no
 * serialization with the other calls.
 *
 * @param core Core
 * @param len Received length
 * @param ok False if the transfer failed
 *
 * @return RLINK_RX_* flags, for rlink_core_rx()
 */
uint8_t rlink_core_rx_check(const struct rlink_core *core, size_t len, bool ok);

/*
 * Process the frame in the receive buffer.
 *
 * @param core Core
 * @param checked The result of rlink_core_rx_check()
 * @param now Current time
 * @param rx_idx Set to the delivered receive buffer with RLINK_CORE_EVT_RX, which stays owned
 *               by the caller until rlink_core_rx_release()
 *
 * @return RLINK_CORE_EVT_* flags
 */
uint32_t rlink_core_rx(struct rlink_core *core, uint8_t checked, uint32_t now, uint8_t *rx_idx);

/*
 * Time the link: send again the payloads that waited too long for an acknowledgment, and ask
 * the peer for a header when payloads wait for its credits, as the header carrying them may have
 * been lost. Every timeout without an answer counts towards the limit that ends the session,
 * also one in which the transport could not send what waited.
 *
 * @param core Core
 * @param now Current time
 *
 * @return RLINK_CORE_EVT_* flags
 */
uint32_t rlink_core_check(struct rlink_core *core, uint32_t now);

/*
 * How long until rlink_core_check() has something to do: the core waits for the peer's boot
 * acknowledgment, for an acknowledgment or for credits, or a payload waits for the transport to
 * send it, which this call starts timing.
 *
 * @param core Core
 * @param now Current time
 *
 * @return The time until the next timeout, UINT32_MAX if nothing is waited for. A boot
 *         announcement due is pending rather than timed.
 */
uint32_t rlink_core_timeout(struct rlink_core *core, uint32_t now);

/*
 * Get the next message of a delivered receive buffer.
 *
 * @param core Core
 * @param rx_idx Receive buffer
 * @param offset Start at 0, advanced past the returned message
 * @param msg Filled with the message
 *
 * @return False when there are no more messages
 */
bool rlink_core_msg_next(const struct rlink_core *core, uint8_t rx_idx, size_t *offset,
			 struct rlink_msg *msg);

/* @return The receive buffer holding a delivered message, by its data, or -1 */
int rlink_core_rx_idx(const struct rlink_core *core, const void *ptr);

/*
 * Hold a message of a receive buffer that was delivered and not given back. The caller keeps
 * the buffer for as long as it holds a message in it.
 *
 * @param core Core
 * @param rx_idx Receive buffer, from rlink_core_rx_idx()
 * @param tag Tag of the message
 * @param data Data of the message, as rlink_core_msg_next() returned it
 *
 * @retval 0 Success
 * @retval -EINVAL @p data is not a message of that buffer with that tag
 * @retval -EALREADY The message is held already, or was
 */
int rlink_core_msg_hold(struct rlink_core *core, uint8_t rx_idx, uint8_t tag, const void *data);

/*
 * Release a held message.
 *
 * @param core Core
 * @param rx_idx Receive buffer, from rlink_core_rx_idx()
 * @param data Data of the message, as rlink_core_msg_next() returned it
 *
 * @retval 0 Success
 * @retval -EINVAL @p data is not a message of that buffer
 * @retval -EALREADY The message was released already
 * @retval -ENXIO The message was never held, or the buffer is received into again
 */
int rlink_core_msg_release(struct rlink_core *core, uint8_t rx_idx, const void *data);

/* Give a delivered receive buffer back. */
void rlink_core_rx_release(struct rlink_core *core, uint8_t rx_idx);

/*
 * Queue a message, in two steps, for a caller that copies a long message without holding up the
 * other calls: reserve its room, write @p len bytes to it, which needs no serialization with
 * the other calls, then call rlink_core_send_done(). No payload is sent for the first time in
 * between.
 *
 * @param core Core
 * @param tag Tag of the message
 * @param len Length of the message
 * @param data Set to the room for the data
 *
 * @retval 0 Success
 * @retval -ENOTCONN No session is established
 * @retval -EMSGSIZE @p len is too large
 * @retval -EAGAIN The transmit buffers are full, or a message of an earlier session is still
 *         being written
 */
int rlink_core_send_reserve(struct rlink_core *core, uint8_t tag, uint16_t len, uint8_t **data);

/* A message reserved with rlink_core_send_reserve() is written. */
void rlink_core_send_done(struct rlink_core *core);

/*
 * Queue a message in one step, copying it within the call.
 *
 * @retval 0 Success
 * @retval -ENOTCONN No session is established
 * @retval -EMSGSIZE @p len is too large
 * @retval -EAGAIN The transmit buffers are full, or a message of an earlier session is still
 *         being written
 */
int rlink_core_send(struct rlink_core *core, uint8_t tag, const void *data, uint16_t len);

/* @return The largest message length */
uint16_t rlink_core_max_msg_len(const struct rlink_core *core);

/*
 * Whether rlink_core_send() takes a message of @p len bytes now, rather than after an
 * acknowledgment frees the transmit buffers.
 */
bool rlink_core_has_room(const struct rlink_core *core, uint16_t len);

/* @return The session of a core, which changes whenever one starts or ends */
uint32_t rlink_core_session(const struct rlink_core *core);

/* @return Whether a session is established */
bool rlink_core_connected(const struct rlink_core *core);

/* @return Whether the core announces its boot, waiting for the peer to acknowledge it */
bool rlink_core_booting(const struct rlink_core *core);

#endif /* ZEPHYR_SUBSYS_RLINK_RLINK_CORE_H_ */
