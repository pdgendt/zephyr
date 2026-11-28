/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Basalte bv
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Reliable link over an SPI bus
 * @ingroup rlink_spi
 */

#ifndef ZEPHYR_INCLUDE_RLINK_SPI_H_
#define ZEPHYR_INCLUDE_RLINK_SPI_H_

#include <stdbool.h>
#include <stddef.h>

#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>
#include <zephyr/rlink/rlink.h>
#include <zephyr/rlink/transport.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Links over an SPI bus, between a controller and a peripheral MCU
 * @defgroup rlink_spi Reliable link over an SPI bus
 * @ingroup rlink
 * @{
 */

/** @cond INTERNAL_HIDDEN */

#define RLINK_SPI_OPERATION(_controller)                                                           \
	(((_controller) ? SPI_OP_MODE_CONTROLLER : SPI_OP_MODE_PERIPHERAL) | SPI_WORD_SET(8) |     \
	 SPI_TRANSFER_MSB)

struct rlink_spi_config {
	struct spi_dt_spec bus;
	/* Driven by the peripheral while it has a transfer armed */
	struct gpio_dt_spec rdy;
	/* Driven by the peripheral while it has something to send */
	struct gpio_dt_spec irq;
	k_thread_stack_t *stack;
	size_t stack_size;
	bool controller;
};

struct rlink_spi_data {
	struct rlink *link;
	struct k_thread thread;
	/* Something to send on the controller */
	struct k_sem kick;
	/* RDY became active */
	struct k_sem rdy;
	/* The peripheral's transfer completed */
	struct k_sem done;
	struct gpio_callback rdy_cb;
	struct gpio_callback irq_cb;
	int result;
};

extern const struct rlink_transport_api rlink_spi_api;

/** @endcond */

/**
 * @brief Define a link over an SPI bus from a devicetree node
 *
 * Defines the static `struct rlink` @p _name, to be opened with rlink_open(), for a child node
 * of the SPI controller whose binding includes `rlink-spi.yaml`: the `mtu`,
 * `retransmit-timeout-ms`, `no-crc`, `rdy-gpios` and `irq-gpios` properties of the node give its
 * settings. The peer runs the other role at the other end of the bus.
 *
 * @param _name Name of the link
 * @param _node_id Devicetree node of the link
 * @param _controller True for the controller role, false for the peripheral role, which needs
 *                    an SPI controller in peripheral mode and @kconfig{CONFIG_SPI_ASYNC}
 */
#define RLINK_SPI_DT_DEFINE(_name, _node_id, _controller)                                          \
	static struct rlink _name;                                                                 \
	static K_KERNEL_STACK_DEFINE(_name##_spi_stack, CONFIG_RLINK_SPI_STACK_SIZE);              \
	static struct rlink_spi_data _name##_spi_data = {                                          \
		.link = &_name,                                                                    \
	};                                                                                         \
	static const struct rlink_spi_config _name##_spi_config = {                                \
		.bus = SPI_DT_SPEC_GET(_node_id, RLINK_SPI_OPERATION(_controller)),                \
		.rdy = GPIO_DT_SPEC_GET(_node_id, rdy_gpios),                                      \
		.irq = GPIO_DT_SPEC_GET(_node_id, irq_gpios),                                      \
		.stack = _name##_spi_stack,                                                        \
		.stack_size = K_KERNEL_STACK_SIZEOF(_name##_spi_stack),                            \
		.controller = (_controller),                                                       \
	};                                                                                         \
	RLINK_DEFINE(_name, DT_NODE_FULL_NAME(_node_id), &rlink_spi_api, &_name##_spi_config,      \
		     &_name##_spi_data, DT_PROP(_node_id, mtu),                                    \
		     DT_PROP(_node_id, retransmit_timeout_ms), DT_PROP(_node_id, no_crc))

/**
 * @}
 */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_RLINK_SPI_H_ */
