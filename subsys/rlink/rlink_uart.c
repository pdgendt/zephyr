/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Basalte bv
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Reliable link transport over a UART: each frame is COBS-encoded and ends with a 0x00
 * delimiter, so the receiver finds the next frame after any corruption. Frames go each way on
 * their own.
 */

#include <errno.h>
#include <string.h>

#include <zephyr/data/cobs.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/rlink/transport.h>
#include <zephyr/rlink/uart.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(rlink_uart, CONFIG_RLINK_LOG_LEVEL);

#define RLINK_UART_RX_CHUNK_SIZE      CONFIG_RLINK_UART_RX_CHUNK_SIZE
#define RLINK_UART_RX_IDLE_TIMEOUT_US CONFIG_RLINK_UART_RX_IDLE_TIMEOUT_US

static int rlink_uart_encoded(const uint8_t *buf, size_t len, void *user_data)
{
	struct rlink_uart_data *data = user_data;

	if (data->tx_len + len > data->tx_size) {
		return -ENOMEM;
	}

	memcpy(&data->tx_buf[data->tx_len], buf, len);
	data->tx_len += len;

	return 0;
}

static void rlink_uart_rx_reset(struct rlink_uart_data *data)
{
	data->rx_frame = NULL;
	data->rx_len = 0;
	data->rx_overflow = false;
}

static int rlink_uart_decoded(const uint8_t *buf, size_t len, void *user_data)
{
	struct rlink_uart_data *data = user_data;

	if (buf == NULL) {
		/* End of frame */
		if (data->rx_overflow) {
			(void)rlink_rx(data->link, 0, false);
		} else if (data->rx_len > 0) {
			(void)rlink_rx(data->link, data->rx_len, true);
		} else {
			/* A delimiter that ends nothing */
		}

		rlink_uart_rx_reset(data);

		return 0;
	}

	if (data->rx_overflow) {
		return 0;
	}

	if (data->rx_frame == NULL) {
		data->rx_frame = rlink_rx_buf(data->link);
	}

	if (data->rx_len + len > data->link->config->mtu) {
		data->rx_overflow = true;
		return 0;
	}

	memcpy(&data->rx_frame[data->rx_len], buf, len);
	data->rx_len += len;

	return 0;
}

/* One delimited frame at a time: a corrupted one is dropped, the ones after it are decoded */
static void rlink_uart_feed(struct rlink_uart_data *data, const uint8_t *buf, size_t len)
{
	while (len > 0) {
		const uint8_t *end = memchr(buf, 0x00, len);
		size_t seg = end != NULL ? (size_t)(end - buf) + 1U : len;

		/* The decoder only fails at the delimiter, and resets itself */
		if (cobs_decoder_write(&data->decoder, buf, seg) < 0) {
			rlink_uart_rx_reset(data);
			(void)rlink_rx(data->link, 0, false);
		}

		buf += seg;
		len -= seg;
	}
}

static void rlink_uart_tx_done(struct rlink_uart_data *data)
{
	(void)atomic_clear(&data->tx_busy);
	(void)k_work_submit(&data->tx_work);
}

static uint8_t *rlink_uart_rx_chunk(struct rlink_uart_data *data)
{
	for (size_t i = 0; i < RLINK_UART_RX_CHUNKS; i++) {
		if ((data->rx_chunk_used & BIT(i)) == 0U) {
			data->rx_chunk_used |= BIT(i);
			return data->rx_bufs->chunks[i];
		}
	}

	return NULL;
}

static void rlink_uart_rx_chunk_free(struct rlink_uart_data *data, const uint8_t *buf)
{
	for (size_t i = 0; i < RLINK_UART_RX_CHUNKS; i++) {
		if (buf == data->rx_bufs->chunks[i]) {
			data->rx_chunk_used &= ~BIT(i);
		}
	}
}

static int rlink_uart_rx_start(struct rlink_uart_data *data)
{
	const struct rlink_uart_config *cfg = data->link->config->transport_config;
	uint8_t *chunk = rlink_uart_rx_chunk(data);
	int ret;

	if (chunk == NULL) {
		return -ENOMEM;
	}

	ret = uart_rx_enable(cfg->uart, chunk, RLINK_UART_RX_CHUNK_SIZE,
			     RLINK_UART_RX_IDLE_TIMEOUT_US);
	if (ret < 0) {
		rlink_uart_rx_chunk_free(data, chunk);
	}

	return ret;
}

static void rlink_uart_async_cb(const struct device *uart, struct uart_event *evt, void *user_data)
{
	struct rlink_uart_data *data = user_data;
	uint8_t *chunk;

	switch (evt->type) {
	case UART_TX_DONE:
	case UART_TX_ABORTED:
		rlink_uart_tx_done(data);
		break;
	case UART_RX_RDY:
		rlink_uart_feed(data, &evt->data.rx.buf[evt->data.rx.offset], evt->data.rx.len);
		break;
	case UART_RX_BUF_REQUEST:
		chunk = rlink_uart_rx_chunk(data);
		if (chunk != NULL) {
			if (uart_rx_buf_rsp(uart, chunk, RLINK_UART_RX_CHUNK_SIZE) < 0) {
				rlink_uart_rx_chunk_free(data, chunk);
			}
		}
		break;
	case UART_RX_BUF_RELEASED:
		rlink_uart_rx_chunk_free(data, evt->data.rx_buf.buf);
		break;
	case UART_RX_DISABLED:
		if (rlink_uart_rx_start(data) < 0) {
			LOG_ERR("Failed to restart reception");
		}
		break;
	case UART_RX_STOPPED:
		LOG_DBG("Reception stopped (%d)", evt->data.rx_stop.reason);
		break;
	default:
		break;
	}
}

static void rlink_uart_isr(const struct device *uart, void *user_data)
{
	struct rlink_uart_data *data = user_data;
	uint8_t buf[32];
	int len;

	uart_irq_update(uart);

	while (uart_irq_rx_ready(uart) > 0) {
		len = uart_fifo_read(uart, buf, sizeof(buf));
		if (len <= 0) {
			break;
		}

		rlink_uart_feed(data, buf, len);
	}

	if (data->tx_sending && uart_irq_tx_ready(uart) > 0) {
		if (data->tx_sent < data->tx_len) {
			len = uart_fifo_fill(uart, &data->tx_buf[data->tx_sent],
					     data->tx_len - data->tx_sent);
			if (len > 0) {
				data->tx_sent += len;
			}
		}

		/* Copied into the FIFO, the encoded frame is done with: not every driver reports
		 * the completion of the transmission itself
		 */
		if (data->tx_sent >= data->tx_len) {
			data->tx_sending = false;
			uart_irq_tx_disable(uart);
			rlink_uart_tx_done(data);
		}
	}
}

static int rlink_uart_tx_start(struct rlink_uart_data *data)
{
	const struct rlink_uart_config *cfg = data->link->config->transport_config;

	if (data->async) {
		/* With flow control, a peer that stops taking bytes stops the transmission: it is
		 * given up after the retransmission timeout, by when the link sends again anyway,
		 * so that the retransmissions go on and a silent peer still ends the session.
		 * Without flow control nothing stops it, and no timeout applies.
		 */
		return uart_tx(cfg->uart, data->tx_buf, data->tx_len, cfg->tx_timeout_us);
	}

	data->tx_sent = 0;
	data->tx_sending = true;
	uart_irq_tx_enable(cfg->uart);

	return 0;
}

/*
 * The asynchronous API if the UART can receive with it, the interrupt-driven API otherwise: a
 * driver may take the callback of the asynchronous API for an instance that cannot use it, such
 * as one without DMA channels, and only fail to receive
 */
static int rlink_uart_io_open(struct rlink_uart_data *data)
{
	const struct rlink_uart_config *cfg = data->link->config->transport_config;
	int ret = -ENOTSUP;

	if (IS_ENABLED(CONFIG_UART_ASYNC_API)) {
		ret = uart_callback_set(cfg->uart, rlink_uart_async_cb, data);
		if (ret == 0) {
			data->async = true;

			ret = rlink_uart_rx_start(data);
			if (ret == 0) {
				return 0;
			}

			data->async = false;
		}
	}

	if (IS_ENABLED(CONFIG_UART_INTERRUPT_DRIVEN)) {
		ret = uart_irq_callback_user_data_set(cfg->uart, rlink_uart_isr, data);
		if (ret == 0) {
			uart_irq_rx_enable(cfg->uart);
		}
	}

	return ret;
}

static void rlink_uart_tx_work(struct k_work *work)
{
	struct rlink_uart_data *data = CONTAINER_OF(work, struct rlink_uart_data, tx_work);
	const uint8_t *frame;
	size_t len;
	int ret;

	if (!rlink_pending(data->link)) {
		return;
	}

	if (atomic_set(&data->tx_busy, 1) != 0) {
		/* The transmission under way submits this work again when done */
		return;
	}

	frame = rlink_tx_prepare(data->link, &len);

	data->tx_len = 0;
	ret = cobs_encoder_write(&data->encoder, frame, len);
	if (ret >= 0) {
		ret = cobs_encoder_close(&data->encoder);
	}

	if (ret >= 0) {
		ret = rlink_uart_tx_start(data);
	}

	if (ret < 0) {
		LOG_ERR("Failed to send a frame (%d)", ret);
		rlink_uart_tx_done(data);
	}
}

static int rlink_uart_open(struct rlink *link)
{
	const struct rlink_uart_config *cfg = link->config->transport_config;
	struct rlink_uart_data *data = link->config->transport_data;
	int ret;

	if (!device_is_ready(cfg->uart)) {
		LOG_ERR("UART not ready");
		return -ENODEV;
	}

	if (cobs_max_encoded_len(link->config->mtu, COBS_FLAG_TRAILING_DELIMITER) > data->tx_size) {
		LOG_ERR("Encoded frame buffer too small");
		return -EINVAL;
	}

	k_work_init(&data->tx_work, rlink_uart_tx_work);

	ret = cobs_encoder_init(&data->encoder, rlink_uart_encoded, data,
				COBS_FLAG_TRAILING_DELIMITER);
	if (ret < 0) {
		return ret;
	}

	(void)cobs_decoder_init(&data->decoder, rlink_uart_decoded, data,
				COBS_FLAG_TRAILING_DELIMITER);

	ret = rlink_uart_io_open(data);
	if (ret < 0) {
		LOG_ERR("Failed to open the UART (%d)", ret);
	}

	return ret;
}

static void rlink_uart_kick(struct rlink *link)
{
	struct rlink_uart_data *data = link->config->transport_data;

	(void)k_work_submit(&data->tx_work);
}

const struct rlink_transport_api rlink_uart_api = {
	.open = rlink_uart_open,
	.kick = rlink_uart_kick,
};
