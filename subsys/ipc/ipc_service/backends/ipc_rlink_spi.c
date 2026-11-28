/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Basalte bv
 * SPDX-License-Identifier: Apache-2.0
 */

/* The instances of the IPC service backend over a reliable link on an SPI bus, in either role */

#include <zephyr/devicetree.h>
#include <zephyr/rlink/spi.h>

#include "ipc_rlink.h"

#define IPC_RLINK_SPI_LINK_DEFINE(name, node_id, controller)                                       \
	RLINK_SPI_DT_DEFINE(name, node_id, controller)
#define IPC_RLINK_SPI_DEFINE(inst, controller)                                                     \
	IPC_RLINK_SPI_LINK_DEFINE(IPC_RLINK_LINK(DT_DRV_INST(inst)), DT_DRV_INST(inst),            \
				  controller);                                                     \
	IPC_RLINK_DEVICE_DT_DEFINE(DT_DRV_INST(inst), &IPC_RLINK_LINK(DT_DRV_INST(inst)));

#define DT_DRV_COMPAT zephyr_ipc_rlink_spi
DT_INST_FOREACH_STATUS_OKAY_VARGS(IPC_RLINK_SPI_DEFINE, true)
#undef DT_DRV_COMPAT

#define DT_DRV_COMPAT zephyr_ipc_rlink_spi_peripheral
DT_INST_FOREACH_STATUS_OKAY_VARGS(IPC_RLINK_SPI_DEFINE, false)
#undef DT_DRV_COMPAT
