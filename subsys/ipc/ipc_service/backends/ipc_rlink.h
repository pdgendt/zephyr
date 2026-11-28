/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Basalte bv
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The instances of the IPC service backend over a reliable link: an instance is a device on a
 * link, defined with IPC_RLINK_DEVICE_DT_DEFINE(). Internal to the backend and its tests.
 */

#ifndef ZEPHYR_SUBSYS_IPC_IPC_SERVICE_BACKENDS_IPC_RLINK_H_
#define ZEPHYR_SUBSYS_IPC_IPC_SERVICE_BACKENDS_IPC_RLINK_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/ipc/ipc_service_backend.h>
#include <zephyr/kernel.h>
#include <zephyr/rlink/rlink.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

#define IPC_RLINK_NUM_EP CONFIG_IPC_SERVICE_BACKEND_RLINK_NUM_EP

BUILD_ASSERT(IPC_RLINK_NUM_EP <= 254, "Endpoint addresses are one byte");

struct ipc_rlink_ept {
	const struct ipc_ept_cfg *cfg;
	/* The peer's address of the endpoint, 0 while unbound */
	uint8_t remote_addr;
	/* Control messages to send, IPC_RLINK_EPT_* */
	uint8_t ctrl;
	/* Counts the endpoints that left the slot. The token of an endpoint carries it, so that
	 * what the application still holds of one that left never names the next
	 */
	uint16_t gen;
	/* Deregistered, until the peer acknowledges the unbind: it may still send to the address */
	bool retired;
};

struct ipc_rlink_config {
	struct rlink *link;
};

struct ipc_rlink_data {
	struct k_spinlock lock;
	struct ipc_rlink_ept epts[IPC_RLINK_NUM_EP];
	/* Peer addresses whose unbind is to be acknowledged, one bit per address */
	ATOMIC_DEFINE(unbind_ack_due, UINT8_MAX + 1);
	/* Held while the link calls back, endpoint callbacks included, for a deregistration to
	 * wait on
	 */
	struct k_mutex deliver_lock;
	/* In a session, as the link last told */
	bool up;
	bool opened;
};

extern const struct ipc_service_backend ipc_rlink_backend_ops;

int ipc_rlink_init(const struct device *dev);

/*
 * The name of the link of the instance of a devicetree node. A macro with expanded arguments: the
 * name is pasted to.
 */
#define IPC_RLINK_LINK(node_id) UTIL_CAT(ipc_rlink_link_, DT_DEP_ORD(node_id))

/*
 * Define the IPC service instance of a devicetree node, on a link.
 *
 * @param node_id Devicetree node of the instance
 * @param _link The link the instance opens and uses alone, a struct rlink pointer
 */
#define IPC_RLINK_DEVICE_DT_DEFINE(node_id, _link)                                                 \
	static struct ipc_rlink_data UTIL_CAT(ipc_rlink_data_, DT_DEP_ORD(node_id));               \
	static const struct ipc_rlink_config UTIL_CAT(ipc_rlink_config_, DT_DEP_ORD(node_id)) = {  \
		.link = (_link),                                                                   \
	};                                                                                         \
	DEVICE_DT_DEFINE(node_id, ipc_rlink_init, NULL,                                            \
			 &UTIL_CAT(ipc_rlink_data_, DT_DEP_ORD(node_id)),                          \
			 &UTIL_CAT(ipc_rlink_config_, DT_DEP_ORD(node_id)), POST_KERNEL,           \
			 CONFIG_IPC_SERVICE_BACKEND_RLINK_INIT_PRIORITY, &ipc_rlink_backend_ops)

#endif /* ZEPHYR_SUBSYS_IPC_IPC_SERVICE_BACKENDS_IPC_RLINK_H_ */
