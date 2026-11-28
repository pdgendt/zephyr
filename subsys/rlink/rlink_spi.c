/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Basalte bv
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Reliable link transport over an SPI bus, between a controller and a peripheral MCU. Every
 * transaction is one frame each way, of the frame size. The peripheral drives two lines: RDY
 * while it has a transfer armed, IRQ while it has something to send. The controller clocks a
 * transaction while RDY is active and either side has something to send.
 */

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/rlink/spi.h>
#include <zephyr/rlink/transport.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(rlink_spi, CONFIG_RLINK_LOG_LEVEL);

/*
 * How long the controller waits for RDY before it reads the lines again, and how long the
 * peripheral pauses after a transfer that fails right away: the retransmission timeout of the
 * instance, so that a link set up for a fast bus does not look at its lines slower than it sends
 * again
 */
#define RLINK_SPI_RETRY(link) K_MSEC((link)->config->retransmit_timeout_ms)

#ifdef CONFIG_SPI_ASYNC
static void rlink_spi_peripheral_done(const struct device *bus, int result, void *userdata)
{
	struct rlink *link = userdata;
	const struct rlink_spi_config *cfg = link->config->transport_config;
	struct rlink_spi_data *data = link->config->transport_data;

	ARG_UNUSED(bus);

	(void)gpio_pin_set_dt(&cfg->rdy, 0);

	data->result = result;
	k_sem_give(&data->done);
}

/* RDY may only rise once the transfer is armed, or the controller clocks an unarmed peripheral */
static int rlink_spi_peripheral_transceive(struct rlink *link, const struct spi_buf_set *tx,
					   const struct spi_buf_set *rx)
{
	const struct rlink_spi_config *cfg = link->config->transport_config;
	struct rlink_spi_data *data = link->config->transport_data;
	int ret;

	ret = spi_transceive_cb(cfg->bus.bus, &cfg->bus.config, tx, rx, rlink_spi_peripheral_done,
				link);
	if (ret < 0) {
		return ret;
	}

	(void)gpio_pin_set_dt(&cfg->rdy, 1);
	(void)k_sem_take(&data->done, K_FOREVER);
	/* A transfer that completed before RDY rose left it active */
	(void)gpio_pin_set_dt(&cfg->rdy, 0);

	return data->result;
}
#else
static int rlink_spi_peripheral_transceive(struct rlink *link, const struct spi_buf_set *tx,
					   const struct spi_buf_set *rx)
{
	ARG_UNUSED(link);
	ARG_UNUSED(tx);
	ARG_UNUSED(rx);

	return -ENOTSUP;
}
#endif /* CONFIG_SPI_ASYNC */

/* The peripheral keeps IRQ active while it has something to send */
static void rlink_spi_set_irq(struct rlink *link)
{
	const struct rlink_spi_config *cfg = link->config->transport_config;
	bool pending = rlink_pending(link);

	(void)gpio_pin_set_dt(&cfg->irq, pending ? 1 : 0);

	/* A message queued in between raised IRQ on its own, don't leave it lowered */
	if (!pending && rlink_pending(link)) {
		(void)gpio_pin_set_dt(&cfg->irq, 1);
	}
}

/* One transaction */
static void rlink_spi_transfer(struct rlink *link)
{
	const struct rlink_spi_config *cfg = link->config->transport_config;
	struct rlink_spi_data *data = link->config->transport_data;
	/* One buffer each way, the frame size: what a peripheral's DMA can run */
	struct spi_buf tx_buf = {.len = link->config->mtu};
	struct spi_buf rx_buf = {.len = link->config->mtu};
	const struct spi_buf_set tx = {.buffers = &tx_buf, .count = 1};
	const struct spi_buf_set rx = {.buffers = &rx_buf, .count = 1};
	size_t len;
	int ret;

	/* Before the frame is built: IRQ tells the controller that this frame carries something,
	 * and building it takes that from the link
	 */
	if (!cfg->controller) {
		rlink_spi_set_irq(link);
	}

	tx_buf.buf = (void *)rlink_tx_prepare(link, &len);
	rx_buf.buf = rlink_rx_buf(link);

	if (cfg->controller) {
		k_sem_reset(&data->rdy);
		ret = spi_transceive_dt(&cfg->bus, &tx, &rx);
	} else {
		ret = rlink_spi_peripheral_transceive(link, &tx, &rx);
	}

	if (ret < 0) {
		LOG_DBG("Transfer failed (%d)", ret);

		/* Don't spin on a bus that fails right away: the controller recovers lost
		 * transactions. Not after a bad header, the controller clocked that one.
		 */
		if (!cfg->controller) {
			k_sleep(RLINK_SPI_RETRY(link));
		}
	}

	/* A peripheral driver reports the received count: a transaction cut short delivers
	 * only part of the frame, none at all after a chip select pulse without clocks, and
	 * the rest of the buffer is stale
	 */
	(void)rlink_rx(link,
		       cfg->controller ? link->config->mtu
				       : MIN((size_t)MAX(ret, 0), link->config->mtu),
		       ret >= 0);
}

static bool rlink_spi_wait_rdy(struct rlink *link)
{
	const struct rlink_spi_config *cfg = link->config->transport_config;
	struct rlink_spi_data *data = link->config->transport_data;

	(void)k_sem_take(&data->rdy, RLINK_SPI_RETRY(link));

	/* The edge wakes the controller, but RDY may have fallen since: a rebooting peripheral.
	 * Without the edge, RDY may have been active already.
	 */
	return gpio_pin_get_dt(&cfg->rdy) > 0;
}

static void rlink_spi_controller_loop(struct rlink *link)
{
	const struct rlink_spi_config *cfg = link->config->transport_config;
	struct rlink_spi_data *data = link->config->transport_data;

	while (true) {
		if (!rlink_pending(link) && gpio_pin_get_dt(&cfg->irq) <= 0) {
			/* An IRQ edge after the level was read gives the semaphore: none is lost */
			(void)k_sem_take(&data->kick, K_FOREVER);
			continue;
		}

		/* The peripheral updates IRQ before it arms a transfer: the level read before
		 * RDY may be the one of its last frame
		 */
		if (rlink_spi_wait_rdy(link) &&
		    (rlink_pending(link) || gpio_pin_get_dt(&cfg->irq) > 0)) {
			rlink_spi_transfer(link);
		}
	}
}

static void rlink_spi_peripheral_loop(struct rlink *link)
{
	while (true) {
		rlink_spi_transfer(link);
	}
}

static void rlink_spi_thread(void *p1, void *p2, void *p3)
{
	struct rlink *link = p1;
	const struct rlink_spi_config *cfg = link->config->transport_config;

	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	if (cfg->controller) {
		rlink_spi_controller_loop(link);
	} else {
		rlink_spi_peripheral_loop(link);
	}
}

static void rlink_spi_rdy_handler(const struct device *port, struct gpio_callback *cb,
				  gpio_port_pins_t pins)
{
	struct rlink_spi_data *data = CONTAINER_OF(cb, struct rlink_spi_data, rdy_cb);

	ARG_UNUSED(port);
	ARG_UNUSED(pins);

	k_sem_give(&data->rdy);
}

static void rlink_spi_irq_handler(const struct device *port, struct gpio_callback *cb,
				  gpio_port_pins_t pins)
{
	struct rlink_spi_data *data = CONTAINER_OF(cb, struct rlink_spi_data, irq_cb);

	ARG_UNUSED(port);
	ARG_UNUSED(pins);

	k_sem_give(&data->kick);
}

static int rlink_spi_input_init(const struct gpio_dt_spec *spec, struct gpio_callback *cb,
				gpio_callback_handler_t handler)
{
	int ret;

	ret = gpio_pin_configure_dt(spec, GPIO_INPUT);
	if (ret < 0) {
		return ret;
	}

	gpio_init_callback(cb, handler, BIT(spec->pin));

	ret = gpio_add_callback_dt(spec, cb);
	if (ret < 0) {
		return ret;
	}

	return gpio_pin_interrupt_configure_dt(spec, GPIO_INT_EDGE_TO_ACTIVE);
}

static int rlink_spi_open(struct rlink *link)
{
	const struct rlink_spi_config *cfg = link->config->transport_config;
	struct rlink_spi_data *data = link->config->transport_data;
	k_tid_t tid;
	int ret;

	if (!cfg->controller && !IS_ENABLED(CONFIG_SPI_ASYNC)) {
		return -ENOTSUP;
	}

	if (!spi_is_ready_dt(&cfg->bus) || !gpio_is_ready_dt(&cfg->rdy) ||
	    !gpio_is_ready_dt(&cfg->irq)) {
		LOG_ERR("SPI bus or GPIOs not ready");
		return -ENODEV;
	}

	k_sem_init(&data->kick, 0, 1);
	k_sem_init(&data->rdy, 0, 1);
	k_sem_init(&data->done, 0, 1);

	if (cfg->controller) {
		ret = rlink_spi_input_init(&cfg->rdy, &data->rdy_cb, rlink_spi_rdy_handler);
		if (ret == 0) {
			ret = rlink_spi_input_init(&cfg->irq, &data->irq_cb, rlink_spi_irq_handler);
		}
	} else {
		ret = gpio_pin_configure_dt(&cfg->rdy, GPIO_OUTPUT_INACTIVE);
		if (ret == 0) {
			ret = gpio_pin_configure_dt(&cfg->irq, GPIO_OUTPUT_INACTIVE);
		}
	}

	if (ret < 0) {
		LOG_ERR("Failed to configure the GPIOs (%d)", ret);
		return ret;
	}

	tid = k_thread_create(&data->thread, cfg->stack, cfg->stack_size, rlink_spi_thread, link,
			      NULL, NULL, CONFIG_RLINK_SPI_PRIORITY, 0, K_NO_WAIT);
	(void)k_thread_name_set(tid, link->config->name);

	return 0;
}

static void rlink_spi_kick(struct rlink *link)
{
	const struct rlink_spi_config *cfg = link->config->transport_config;
	struct rlink_spi_data *data = link->config->transport_data;

	if (cfg->controller) {
		k_sem_give(&data->kick);
	} else {
		(void)gpio_pin_set_dt(&cfg->irq, 1);
	}
}

const struct rlink_transport_api rlink_spi_api = {
	.open = rlink_spi_open,
	.kick = rlink_spi_kick,
};
