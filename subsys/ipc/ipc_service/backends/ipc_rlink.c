/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Basalte bv
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * IPC service backend over a reliable link: the endpoints, bound by name, on top of the messages
 * and the sessions of the link. Nothing here depends on the bus of the link.
 *
 * A message of the link carries one message of the backend. Its tag is the endpoint address at
 * the receiver, IPC_RLINK_CTRL_ADDR for the control channel.
 *
 * Control messages are [op][endpoint address at the sender], followed by the name for a bind,
 * and by the address of the endpoint bound for its reply.
 */

#include <errno.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/ipc/ipc_service_backend.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/rlink/rlink.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/math_extras.h>
#include <zephyr/sys/util.h>

#include "ipc_rlink.h"

LOG_MODULE_REGISTER(ipc_rlink, CONFIG_IPC_SERVICE_BACKEND_RLINK_LOG_LEVEL);

#define IPC_RLINK_EPT_NAME_MAX CONFIG_IPC_SERVICE_BACKEND_RLINK_EPT_NAME_MAX

#define IPC_RLINK_CTRL_ADDR 0U

#define IPC_RLINK_CTRL_BIND          1U
#define IPC_RLINK_CTRL_BIND_ACK      2U
#define IPC_RLINK_CTRL_UNBIND        3U
/* The peer unbound the endpoint at the address carried: the address can be reused */
#define IPC_RLINK_CTRL_UNBIND_ACK    4U
#define IPC_RLINK_CTRL_HDR_SIZE      2U
#define IPC_RLINK_CTRL_BIND_ACK_SIZE 3U

/* Control messages pending for an endpoint */
#define IPC_RLINK_EPT_BIND   BIT(0)
#define IPC_RLINK_EPT_REPLY  BIT(1)
#define IPC_RLINK_EPT_UNBIND BIT(2)

/* Control messages reserved with the lock held and committed at once after it is released */
#define IPC_RLINK_FLUSH_BATCH 8U

static uint8_t ipc_rlink_ept_addr(const struct ipc_rlink_data *data,
				  const struct ipc_rlink_ept *ept)
{
	return (uint8_t)(ept - data->epts) + 1U;
}

/*
 * A token names one registration: the address of the endpoint, and the generation of its slot.
 * An endpoint that left its slot, deregistered or released by an unbind, is not found by its
 * token any more, whoever is in the slot by then.
 */
static void *ipc_rlink_token(const struct ipc_rlink_data *data, const struct ipc_rlink_ept *ept)
{
	return (void *)(((uintptr_t)ept->gen << 8) | ipc_rlink_ept_addr(data, ept));
}

static uint16_t ipc_rlink_token_gen(const void *token)
{
	return (uint16_t)((uintptr_t)token >> 8);
}

/* With the lock held: the endpoint a token names, or NULL once it left its slot */
static struct ipc_rlink_ept *ipc_rlink_token_ept(struct ipc_rlink_data *data, const void *token)
{
	uint8_t addr = (uint8_t)((uintptr_t)token & 0xffU);
	struct ipc_rlink_ept *ept;

	if (addr == IPC_RLINK_CTRL_ADDR || addr > ARRAY_SIZE(data->epts)) {
		return NULL;
	}

	ept = &data->epts[addr - 1U];
	if (ept->cfg == NULL || ept->gen != ipc_rlink_token_gen(token)) {
		return NULL;
	}

	return ept;
}

/* Reserve a message to an address on the link */
static int ipc_rlink_reserve(const struct device *dev, uint8_t addr, size_t len, uint8_t **room)
{
	const struct ipc_rlink_config *cfg = dev->config;
	void *buf;
	int ret;

	ret = rlink_tx_reserve(cfg->link, addr, len, &buf);
	if (ret < 0) {
		return ret;
	}

	*room = buf;

	return 0;
}

static void ipc_rlink_commit(const struct device *dev, uint8_t *room)
{
	const struct ipc_rlink_config *cfg = dev->config;

	rlink_tx_commit(cfg->link, room);
}

/*
 * With the lock held: reserve and write a control message. It is committed once the lock is
 * released, as a commit calls into the transport.
 */
static int ipc_rlink_put_ctrl_msg(const struct device *dev, const uint8_t *msg, size_t len,
				  uint8_t **room)
{
	int ret;

	ret = ipc_rlink_reserve(dev, IPC_RLINK_CTRL_ADDR, len, room);
	if (ret < 0) {
		return ret;
	}

	memcpy(*room, msg, len);

	return 0;
}

/* With the lock held: the peer may reuse the address it unbound */
static int ipc_rlink_put_unbind_ack(const struct device *dev, uint8_t addr, uint8_t **room)
{
	const uint8_t msg[IPC_RLINK_CTRL_HDR_SIZE] = {IPC_RLINK_CTRL_UNBIND_ACK, addr};

	return ipc_rlink_put_ctrl_msg(dev, msg, sizeof(msg), room);
}

/* With the lock held: a control message about one of our endpoints */
static int ipc_rlink_put_ctrl(const struct device *dev, struct ipc_rlink_ept *ept, uint8_t op,
			      uint8_t **room)
{
	uint8_t msg[IPC_RLINK_CTRL_HDR_SIZE + IPC_RLINK_EPT_NAME_MAX];
	size_t len = IPC_RLINK_CTRL_HDR_SIZE;

	msg[0] = op;
	msg[1] = ipc_rlink_ept_addr(dev->data, ept);

	switch (op) {
	case IPC_RLINK_CTRL_BIND:
		len += strlen(ept->cfg->name);
		memcpy(&msg[IPC_RLINK_CTRL_HDR_SIZE], ept->cfg->name,
		       len - IPC_RLINK_CTRL_HDR_SIZE);
		break;
	case IPC_RLINK_CTRL_BIND_ACK:
		/* Names the bind it answers: a reply to a bind withdrawn since is dropped there */
		msg[IPC_RLINK_CTRL_HDR_SIZE] = ept->remote_addr;
		len = IPC_RLINK_CTRL_BIND_ACK_SIZE;
		break;
	default:
		break;
	}

	return ipc_rlink_put_ctrl_msg(dev, msg, len, room);
}

/*
 * With the lock held: reserve and write the control messages that the link takes, up to size of
 * them, for the caller to commit. The link tells when it has room for the ones it did not take,
 * and a session that ends takes them along.
 *
 * Returns whether more may be taken once these are committed.
 */
static bool ipc_rlink_flush_ctrl_locked(const struct device *dev, uint8_t **rooms, size_t size,
					size_t *count)
{
	static const struct {
		uint8_t flag;
		uint8_t op;
	} ops[] = {
		{IPC_RLINK_EPT_UNBIND, IPC_RLINK_CTRL_UNBIND},
		{IPC_RLINK_EPT_REPLY, IPC_RLINK_CTRL_BIND_ACK},
		{IPC_RLINK_EPT_BIND, IPC_RLINK_CTRL_BIND},
	};
	struct ipc_rlink_data *data = dev->data;

	*count = 0;

	/* The peer waits for these to reuse its addresses */
	for (size_t i = 0; i < ARRAY_SIZE(data->unbind_ack_due); i++) {
		atomic_val_t due = atomic_get(&data->unbind_ack_due[i]);

		while (due != 0) {
			size_t addr = i * ATOMIC_BITS + u64_count_trailing_zeros((uint64_t)due);

			if (*count == size) {
				return true;
			}

			if (ipc_rlink_put_unbind_ack(dev, (uint8_t)addr, &rooms[*count]) < 0) {
				break;
			}

			(*count)++;
			atomic_clear_bit(data->unbind_ack_due, addr);
			due = atomic_get(&data->unbind_ack_due[i]);
		}
	}

	for (size_t j = 0; j < ARRAY_SIZE(ops); j++) {
		bool left = false;

		for (size_t i = 0; i < ARRAY_SIZE(data->epts); i++) {
			struct ipc_rlink_ept *ept = &data->epts[i];

			if ((ept->ctrl & ops[j].flag) == 0U) {
				continue;
			}

			if (*count == size) {
				return true;
			}

			/* One that doesn't fit doesn't block a shorter one after it */
			if (ipc_rlink_put_ctrl(dev, ept, ops[j].op, &rooms[*count]) == 0) {
				ept->ctrl &= ~ops[j].flag;
				(*count)++;
			} else {
				left = true;
			}
		}

		/* The unbind of an endpoint stays ahead of the bind of one registered under the
		 * same name since, at another address: the peer unbinds before it binds again
		 */
		if (ops[j].flag == IPC_RLINK_EPT_UNBIND && left) {
			return false;
		}
	}

	return false;
}

/* Send the control messages that the link takes. Not with the lock held. */
static void ipc_rlink_flush_ctrl(const struct device *dev)
{
	struct ipc_rlink_data *data = dev->data;
	uint8_t *rooms[IPC_RLINK_FLUSH_BATCH];
	k_spinlock_key_t key;
	size_t count;
	bool more;

	do {
		key = k_spin_lock(&data->lock);
		more = ipc_rlink_flush_ctrl_locked(dev, rooms, ARRAY_SIZE(rooms), &count);
		k_spin_unlock(&data->lock, key);

		for (size_t i = 0; i < count; i++) {
			ipc_rlink_commit(dev, rooms[i]);
		}
	} while (more);
}

/*
 * With the lock held: an unbind releases the endpoint, which the application registers again to
 * bind again
 */
static const struct ipc_ept_cfg *ipc_rlink_ept_release(struct ipc_rlink_ept *ept)
{
	const struct ipc_ept_cfg *ept_cfg = ept->cfg;

	ept->cfg = NULL;
	ept->remote_addr = 0U;
	ept->ctrl = 0U;
	ept->gen++;

	return ept_cfg;
}

/* A session started: every registered endpoint is announced */
static void ipc_rlink_connected(struct rlink *link, void *user_data)
{
	const struct device *dev = user_data;
	struct ipc_rlink_data *data = dev->data;
	k_spinlock_key_t key;

	ARG_UNUSED(link);

	key = k_spin_lock(&data->lock);

	data->up = true;

	for (size_t i = 0; i < ARRAY_SIZE(data->epts); i++) {
		if (data->epts[i].cfg != NULL) {
			data->epts[i].ctrl = IPC_RLINK_EPT_BIND;
		}
	}

	k_spin_unlock(&data->lock, key);

	ipc_rlink_flush_ctrl(dev);
}

/*
 * The session ended: the bound endpoints are released and told, the others stay registered for
 * the next session. The link takes nothing until that one started, so nothing is sent to an
 * address of the session that ended.
 */
static void ipc_rlink_disconnected(struct rlink *link, void *user_data)
{
	const struct device *dev = user_data;
	struct ipc_rlink_data *data = dev->data;
	k_spinlock_key_t key;

	ARG_UNUSED(link);

	(void)k_mutex_lock(&data->deliver_lock, K_FOREVER);

	key = k_spin_lock(&data->lock);

	data->up = false;

	for (size_t i = 0; i < ARRAY_SIZE(data->unbind_ack_due); i++) {
		(void)atomic_clear(&data->unbind_ack_due[i]);
	}

	k_spin_unlock(&data->lock, key);

	for (size_t i = 0; i < ARRAY_SIZE(data->epts); i++) {
		struct ipc_rlink_ept *ept = &data->epts[i];
		const struct ipc_ept_cfg *ept_cfg = NULL;

		key = k_spin_lock(&data->lock);

		if (ept->remote_addr != 0U) {
			ept_cfg = ipc_rlink_ept_release(ept);
		} else {
			ept->ctrl = 0U;
		}

		/* The peer forgot the address */
		ept->retired = false;

		k_spin_unlock(&data->lock, key);

		if (ept_cfg != NULL && ept_cfg->cb.unbound != NULL) {
			ept_cfg->cb.unbound(ept_cfg->priv);
		}
	}

	(void)k_mutex_unlock(&data->deliver_lock);
}

/* With the lock held */
static struct ipc_rlink_ept *ipc_rlink_find_ept(struct ipc_rlink_data *data, const char *name,
						size_t len)
{
	for (size_t i = 0; i < ARRAY_SIZE(data->epts); i++) {
		struct ipc_rlink_ept *ept = &data->epts[i];

		if (ept->cfg != NULL && strlen(ept->cfg->name) == len &&
		    memcmp(ept->cfg->name, name, len) == 0) {
			return ept;
		}
	}

	return NULL;
}

static void ipc_rlink_handle_ctrl(const struct device *dev, const uint8_t *msg, size_t len)
{
	struct ipc_rlink_data *data = dev->data;
	const struct ipc_ept_cfg *unbound_cfg = NULL;
	const struct ipc_ept_cfg *ept_cfg = NULL;
	struct ipc_rlink_ept *ept = NULL;
	k_spinlock_key_t key;
	bool unknown = false;
	bool bound = false;

	if (len < IPC_RLINK_CTRL_HDR_SIZE || msg[1] == IPC_RLINK_CTRL_ADDR) {
		LOG_WRN("Invalid control message");
		return;
	}

	/* No endpoint here has that name, and the peer is not told: it never binds */
	if (len - IPC_RLINK_CTRL_HDR_SIZE > IPC_RLINK_EPT_NAME_MAX) {
		LOG_WRN("Endpoint name of %zu bytes from the peer, longer than the %u of "
			"CONFIG_IPC_SERVICE_BACKEND_RLINK_EPT_NAME_MAX",
			len - IPC_RLINK_CTRL_HDR_SIZE, IPC_RLINK_EPT_NAME_MAX);
		return;
	}

	key = k_spin_lock(&data->lock);

	switch (msg[0]) {
	case IPC_RLINK_CTRL_BIND:
		/* Without a match, the bind of the endpoint registered later will match */
		ept = ipc_rlink_find_ept(data, (const char *)&msg[IPC_RLINK_CTRL_HDR_SIZE],
					 len - IPC_RLINK_CTRL_HDR_SIZE);
		if (ept == NULL) {
			break;
		}

		bound = ept->remote_addr == 0U;
		ept->remote_addr = msg[1];
		ept->ctrl |= IPC_RLINK_EPT_REPLY;
		break;
	case IPC_RLINK_CTRL_BIND_ACK:
		/* To the endpoint whose bind it answers: one deregistered since, whose address is
		 * retired until the peer acknowledges the unbind, takes no reply
		 */
		if (len != IPC_RLINK_CTRL_BIND_ACK_SIZE || msg[2] == IPC_RLINK_CTRL_ADDR ||
		    msg[2] > ARRAY_SIZE(data->epts) || data->epts[msg[2] - 1U].cfg == NULL) {
			break;
		}

		ept = &data->epts[msg[2] - 1U];
		if (ept->remote_addr != 0U && ept->remote_addr != msg[1]) {
			ept = NULL;
			break;
		}

		bound = ept->remote_addr == 0U;
		ept->remote_addr = msg[1];
		break;
	case IPC_RLINK_CTRL_UNBIND:
		for (size_t i = 0; i < ARRAY_SIZE(data->epts); i++) {
			if (data->epts[i].cfg != NULL && data->epts[i].remote_addr == msg[1]) {
				/* With it goes a reply still due, which would answer a bind the
				 * peer withdrew
				 */
				unbound_cfg = ipc_rlink_ept_release(&data->epts[i]);
				break;
			}
		}

		/* Bound here or not, nothing is sent to that address from here on */
		atomic_set_bit(data->unbind_ack_due, msg[1]);
		break;
	case IPC_RLINK_CTRL_UNBIND_ACK:
		if (msg[1] <= ARRAY_SIZE(data->epts)) {
			data->epts[msg[1] - 1U].retired = false;
		}
		break;
	default:
		unknown = true;
		break;
	}

	if (ept != NULL) {
		ept_cfg = ept->cfg;
	}

	k_spin_unlock(&data->lock, key);

	/* A reply, before any data that a bound callback sends */
	ipc_rlink_flush_ctrl(dev);

	if (unknown) {
		LOG_WRN("Unknown control message %u", msg[0]);
	}

	if (bound && ept_cfg->cb.bound != NULL) {
		ept_cfg->cb.bound(ept_cfg->priv);
	}

	if (unbound_cfg != NULL && unbound_cfg->cb.unbound != NULL) {
		unbound_cfg->cb.unbound(unbound_cfg->priv);
	}
}

static void ipc_rlink_received(struct rlink *link, uint8_t addr, const void *msg, size_t len,
			       void *user_data)
{
	const struct device *dev = user_data;
	struct ipc_rlink_data *data = dev->data;
	const struct ipc_ept_cfg *ept_cfg = NULL;
	k_spinlock_key_t key;

	ARG_UNUSED(link);

	/* A message at a time: a deregistration waits for no more than its callbacks */
	(void)k_mutex_lock(&data->deliver_lock, K_FOREVER);

	if (addr == IPC_RLINK_CTRL_ADDR) {
		ipc_rlink_handle_ctrl(dev, msg, len);
	} else {
		key = k_spin_lock(&data->lock);

		/* Only to a bound endpoint: a slot may have been reused since */
		if (addr <= ARRAY_SIZE(data->epts) && data->epts[addr - 1U].remote_addr != 0U) {
			ept_cfg = data->epts[addr - 1U].cfg;
		}

		k_spin_unlock(&data->lock, key);

		if (ept_cfg == NULL) {
			LOG_DBG("Message for unbound endpoint %u", addr);
		} else if (ept_cfg->cb.received != NULL) {
			ept_cfg->cb.received(msg, len, ept_cfg->priv);
		} else {
			/* Nothing to call */
		}
	}

	(void)k_mutex_unlock(&data->deliver_lock);
}

/* The link has room again for a control message it did not take */
static void ipc_rlink_tx_ready(struct rlink *link, void *user_data)
{
	const struct device *dev = user_data;

	ARG_UNUSED(link);

	ipc_rlink_flush_ctrl(dev);
}

static int ipc_rlink_open_instance(const struct device *dev)
{
	static const struct rlink_cb cb = {
		.connected = ipc_rlink_connected,
		.disconnected = ipc_rlink_disconnected,
		.received = ipc_rlink_received,
		.tx_ready = ipc_rlink_tx_ready,
	};
	const struct ipc_rlink_config *cfg = dev->config;
	struct ipc_rlink_data *data = dev->data;
	int ret;

	if (data->opened) {
		return -EALREADY;
	}

	ret = rlink_open(cfg->link, &cb, (void *)dev);
	if (ret < 0) {
		return ret;
	}

	data->opened = true;

	return 0;
}

static int ipc_rlink_close_instance(const struct device *dev)
{
	ARG_UNUSED(dev);

	return -ENOTSUP;
}

static int ipc_rlink_register_endpoint(const struct device *dev, void **token,
				       const struct ipc_ept_cfg *ept_cfg)
{
	const struct ipc_rlink_config *cfg = dev->config;
	struct ipc_rlink_data *data = dev->data;
	struct ipc_rlink_ept *ept = NULL;
	k_spinlock_key_t key;
	size_t name_len;
	bool announce;

	if (ept_cfg->name == NULL) {
		return -EINVAL;
	}

	name_len = strlen(ept_cfg->name);
	if (name_len == 0 || name_len > IPC_RLINK_EPT_NAME_MAX) {
		return -EINVAL;
	}

	/* The bind message carries the name, in one message of the link */
	if (IPC_RLINK_CTRL_HDR_SIZE + name_len > rlink_max_msg_len(cfg->link)) {
		return -EBADMSG;
	}

	if (!data->opened) {
		return -ENETDOWN;
	}

	key = k_spin_lock(&data->lock);

	for (size_t i = 0; i < ARRAY_SIZE(data->epts); i++) {
		if (data->epts[i].cfg != NULL &&
		    strcmp(data->epts[i].cfg->name, ept_cfg->name) == 0) {
			k_spin_unlock(&data->lock, key);
			return -EEXIST;
		}

		/* A slot whose unbind is on its way, or not acknowledged yet, isn't free: the
		 * peer may still send to its previous occupant
		 */
		if (ept == NULL && data->epts[i].cfg == NULL && data->epts[i].ctrl == 0U &&
		    !data->epts[i].retired) {
			ept = &data->epts[i];
		}
	}

	if (ept == NULL) {
		k_spin_unlock(&data->lock, key);
		return -ENOMEM;
	}

	ept->cfg = ept_cfg;

	/* The bind may call bound() as soon as the lock is released */
	*token = ipc_rlink_token(data, ept);

	announce = data->up;
	if (announce) {
		ept->ctrl = IPC_RLINK_EPT_BIND;
	}

	k_spin_unlock(&data->lock, key);

	if (announce) {
		ipc_rlink_flush_ctrl(dev);
	}

	return 0;
}

static int ipc_rlink_deregister_endpoint(const struct device *dev, void *token)
{
	struct ipc_rlink_data *data = dev->data;
	struct ipc_rlink_ept *ept;
	k_spinlock_key_t key;

	key = k_spin_lock(&data->lock);

	ept = ipc_rlink_token_ept(data, token);
	if (ept != NULL) {
		/* The peer may have bound it, or bind it from an announcement on its way: the
		 * unbind goes out with the address alone, and the slot stays taken until the
		 * peer acknowledges it
		 */
		ept->ctrl = data->up ? IPC_RLINK_EPT_UNBIND : 0U;
		ept->retired = ept->ctrl != 0U;
		ept->remote_addr = 0U;
		ept->cfg = NULL;
		ept->gen++;
	}

	k_spin_unlock(&data->lock, key);

	if (ept != NULL) {
		ipc_rlink_flush_ctrl(dev);
	}

	/* A callback of the endpoint may be running, also the unbound callback of one that an
	 * unbind released since: wait for it to end. Called from a callback, the lock is held
	 * already and taken again at once.
	 */
	if (!k_is_in_isr()) {
		(void)k_mutex_lock(&data->deliver_lock, K_FOREVER);
		(void)k_mutex_unlock(&data->deliver_lock);
	}

	return ept != NULL ? 0 : -ENOENT;
}

static int ipc_rlink_send(const struct device *dev, void *token, const void *msg, size_t len)
{
	struct ipc_rlink_data *data = dev->data;
	struct ipc_rlink_ept *ept;
	k_spinlock_key_t key;
	uint8_t *reply = NULL;
	uint8_t *room = NULL;
	int ret;

	if (msg == NULL) {
		return -EINVAL;
	}

	if (len > UINT16_MAX) {
		return -EBADMSG;
	}

	key = k_spin_lock(&data->lock);

	ept = ipc_rlink_token_ept(data, token);
	if (ept == NULL) {
		ret = -ENOENT;
	} else if (ept->remote_addr == 0U) {
		ret = -EBUSY;
	} else {
		/* The peer only takes data for an endpoint once it has the reply */
		ret = 0;
		if ((ept->ctrl & IPC_RLINK_EPT_REPLY) != 0U) {
			ret = ipc_rlink_put_ctrl(dev, ept, IPC_RLINK_CTRL_BIND_ACK, &reply);
			if (ret == 0) {
				ept->ctrl &= ~IPC_RLINK_EPT_REPLY;
			}
		}

		if (ret == 0) {
			ret = ipc_rlink_reserve(dev, ept->remote_addr, len, &room);
		}
	}

	k_spin_unlock(&data->lock, key);

	if (reply != NULL) {
		ipc_rlink_commit(dev, reply);
	}

	switch (ret) {
	case 0:
		break;
	case -EMSGSIZE:
		return -EBADMSG;
	case -ENOTCONN:
		/* The session ended, and the endpoint is about to be told */
		return -EBUSY;
	default:
		return ret;
	}

	/* The copy, outside the lock: the link sends nothing before the message is committed */
	if (len > 0) {
		memcpy(room, msg, len);
	}

	ipc_rlink_commit(dev, room);

	return (int)len;
}

static int ipc_rlink_get_tx_buffer_size(const struct device *dev, void *token)
{
	const struct ipc_rlink_config *cfg = dev->config;

	ARG_UNUSED(token);

	return (int)rlink_max_msg_len(cfg->link);
}

static int ipc_rlink_hold_rx_buffer(const struct device *dev, void *token, void *buf)
{
	const struct ipc_rlink_config *cfg = dev->config;
	struct ipc_rlink_data *data = dev->data;
	struct ipc_rlink_ept *ept;
	k_spinlock_key_t key;
	uint8_t addr = 0U;

	key = k_spin_lock(&data->lock);

	ept = ipc_rlink_token_ept(data, token);
	if (ept != NULL) {
		addr = ipc_rlink_ept_addr(data, ept);
	}

	k_spin_unlock(&data->lock, key);

	if (ept == NULL) {
		return -ENOENT;
	}

	/* A message is held by the endpoint it was sent to */
	return rlink_rx_hold(cfg->link, addr, buf);
}

static int ipc_rlink_release_rx_buffer(const struct device *dev, void *token, void *buf)
{
	const struct ipc_rlink_config *cfg = dev->config;

	/* By whatever endpoint: the one that held the message may have been released by an
	 * unbind since, and be registered again at another address
	 */
	ARG_UNUSED(token);

	return rlink_rx_release(cfg->link, buf);
}

const struct ipc_service_backend ipc_rlink_backend_ops = {
	.open_instance = ipc_rlink_open_instance,
	.close_instance = ipc_rlink_close_instance,
	.send = ipc_rlink_send,
	.register_endpoint = ipc_rlink_register_endpoint,
	.deregister_endpoint = ipc_rlink_deregister_endpoint,
	.get_tx_buffer_size = ipc_rlink_get_tx_buffer_size,
	.hold_rx_buffer = ipc_rlink_hold_rx_buffer,
	.release_rx_buffer = ipc_rlink_release_rx_buffer,
};

int ipc_rlink_init(const struct device *dev)
{
	struct ipc_rlink_data *data = dev->data;

	k_mutex_init(&data->deliver_lock);

	return 0;
}
