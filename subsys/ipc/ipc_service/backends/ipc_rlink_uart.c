/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Basalte bv
 * SPDX-License-Identifier: Apache-2.0
 */

/* The instances of the IPC service backend over a reliable link on a UART */

#define DT_DRV_COMPAT zephyr_ipc_rlink_uart

#include <zephyr/devicetree.h>
#include <zephyr/rlink/uart.h>

#include "ipc_rlink.h"

#define IPC_RLINK_UART_LINK_DEFINE(name, node_id) RLINK_UART_DT_DEFINE(name, node_id)
#define IPC_RLINK_UART_DEFINE(inst)                                                                \
	IPC_RLINK_UART_LINK_DEFINE(IPC_RLINK_LINK(DT_DRV_INST(inst)), DT_DRV_INST(inst));          \
	IPC_RLINK_DEVICE_DT_DEFINE(DT_DRV_INST(inst), &IPC_RLINK_LINK(DT_DRV_INST(inst)));

DT_INST_FOREACH_STATUS_OKAY(IPC_RLINK_UART_DEFINE)
