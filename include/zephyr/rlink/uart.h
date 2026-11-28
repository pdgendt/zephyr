/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Basalte bv
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Reliable link over a UART
 * @ingroup rlink_uart
 */

#ifndef ZEPHYR_INCLUDE_RLINK_UART_H_
#define ZEPHYR_INCLUDE_RLINK_UART_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/data/cobs.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/rlink/rlink.h>
#include <zephyr/rlink/transport.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Links over a UART, COBS-framed
 * @defgroup rlink_uart Reliable link over a UART
 * @ingroup rlink
 * @{
 */

/** @cond INTERNAL_HIDDEN */

/* The asynchronous API receives into two buffers, the one in use and the next, handed over when
 * full or after an idle time
 */
#define RLINK_UART_RX_CHUNKS 2

/* COBS adds a byte per 254 and the delimiter: cobs_max_encoded_len(), checked when opening */
#define RLINK_UART_ENCODED_MAX(mtu) ((mtu) + (mtu) / 254 + 2)

/* Receive buffers of the asynchronous API */
struct rlink_uart_rx_bufs {
	uint8_t chunks[RLINK_UART_RX_CHUNKS][CONFIG_RLINK_UART_RX_CHUNK_SIZE];
};

struct rlink_uart_config {
	const struct device *uart;
	/* How long a transmission may take before it is given up, in microseconds */
	int32_t tx_timeout_us;
};

struct rlink_uart_data {
	struct rlink *link;
	struct k_work tx_work;
	struct cobs_encoder encoder;
	struct cobs_decoder decoder;
	/* The encoded frame being sent */
	uint8_t *tx_buf;
	size_t tx_size;
	size_t tx_len;
	size_t tx_sent;
	atomic_t tx_busy;
	/* The interrupt handler sends the encoded frame: not while it is being encoded */
	bool tx_sending;
	/* The frame being received, decoded into the link's receive buffer */
	uint8_t *rx_frame;
	size_t rx_len;
	bool rx_overflow;
	/* The asynchronous API is used, rather than the interrupt-driven one */
	bool async;
	/* Receive buffers of the asynchronous API, NULL without it */
	struct rlink_uart_rx_bufs *rx_bufs;
	uint8_t rx_chunk_used;
};

extern const struct rlink_transport_api rlink_uart_api;

/* Receive buffers of a link, for the asynchronous API only */
#define Z_RLINK_UART_RX_BUFS_DEFINE(_name)                                                         \
	IF_ENABLED(CONFIG_UART_ASYNC_API, (static struct rlink_uart_rx_bufs _name##_uart_rx_bufs;))
#define Z_RLINK_UART_RX_BUFS(_name)                                                                \
	COND_CODE_1(CONFIG_UART_ASYNC_API, (&_name##_uart_rx_bufs), (NULL))

/** @endcond */

/** @cond INTERNAL_HIDDEN */

#define Z_RLINK_UART_DEFINE(_name, _label, _uart, _hw_flow_control, _mtu, _retransmit_timeout_ms,  \
			    _no_crc)                                                               \
	static struct rlink _name;                                                                 \
	static uint8_t _name##_uart_tx_buf[RLINK_UART_ENCODED_MAX(_mtu)];                          \
	Z_RLINK_UART_RX_BUFS_DEFINE(_name)                                                         \
	static struct rlink_uart_data _name##_uart_data = {                                        \
		.link = &_name,                                                                    \
		.tx_buf = _name##_uart_tx_buf,                                                     \
		.tx_size = sizeof(_name##_uart_tx_buf),                                            \
		.rx_bufs = Z_RLINK_UART_RX_BUFS(_name),                                            \
	};                                                                                         \
	static const struct rlink_uart_config _name##_uart_config = {                              \
		.uart = (_uart),                                                                   \
		.tx_timeout_us = (_hw_flow_control) ? (_retransmit_timeout_ms) * USEC_PER_MSEC     \
						    : SYS_FOREVER_US,                              \
	};                                                                                         \
	RLINK_DEFINE(_name, _label, &rlink_uart_api, &_name##_uart_config, &_name##_uart_data,     \
		     _mtu, _retransmit_timeout_ms, _no_crc)

/** @endcond */

/**
 * @brief Define a link over a UART
 *
 * Defines the static `struct rlink` @p _name, to be opened with rlink_open(). The peer runs the
 * same link at the other end of the UART.
 *
 * @param _name Name of the link
 * @param _uart UART device, a `const struct device *`
 * @param _hw_flow_control Whether the UART uses hardware flow control: a transmission the peer
 *                         holds for longer than the retransmission timeout is then given up
 * @param _mtu Frame size in bytes, a multiple of 4 from 24 to 65532, the same on both sides
 * @param _retransmit_timeout_ms Time without acknowledgment before a payload is sent again, in
 *                               milliseconds, longer than a frame takes on the wire both ways
 * @param _no_crc Whether the link sends no CRCs and checks none, the same on both sides
 */
#define RLINK_UART_DEFINE(_name, _uart, _hw_flow_control, _mtu, _retransmit_timeout_ms, _no_crc)   \
	Z_RLINK_UART_DEFINE(_name, STRINGIFY(_name), _uart, _hw_flow_control, _mtu,                \
			    _retransmit_timeout_ms, _no_crc)

/**
 * @brief Define a link over a UART from a devicetree node
 *
 * As RLINK_UART_DEFINE(), for a child node of the UART whose binding includes
 * `rlink-uart.yaml`: the `mtu`, `retransmit-timeout-ms` and `no-crc` properties of the node and
 * the `hw-flow-control` property of the UART give the arguments.
 *
 * @param _name Name of the link
 * @param _node_id Devicetree node of the link
 */
#define RLINK_UART_DT_DEFINE(_name, _node_id)                                                      \
	Z_RLINK_UART_DEFINE(_name, DT_NODE_FULL_NAME(_node_id), DEVICE_DT_GET(DT_BUS(_node_id)),   \
			    DT_PROP_OR(DT_BUS(_node_id), hw_flow_control, false),                  \
			    DT_PROP(_node_id, mtu), DT_PROP(_node_id, retransmit_timeout_ms),      \
			    DT_PROP(_node_id, no_crc))

/**
 * @}
 */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_RLINK_UART_H_ */
