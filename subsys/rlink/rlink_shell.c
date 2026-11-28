/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Basalte bv
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <string.h>

#include <zephyr/rlink/rlink.h>
#include <zephyr/rlink/transport.h>
#include <zephyr/shell/shell.h>

#include "rlink_priv.h"

static void rlink_shell_print(const struct shell *sh, struct rlink *link)
{
	struct rlink_stats stats;

	if (rlink_stats_get(link, &stats) < 0) {
		return;
	}

	shell_print(sh, "%s, messages of up to %zu B", link->config->name, rlink_max_msg_len(link));
	shell_print(sh, "rx frames:       %u", stats.rx_frames);
	shell_print(sh, "tx payloads:     %u", stats.tx_payloads);
	shell_print(sh, "retransmits:     %u", stats.retransmits);
	shell_print(sh, "rx payloads:     %u", stats.rx_payloads);
	shell_print(sh, "header errors:   %u", stats.header_errors);
	shell_print(sh, "peer mismatches: %u", stats.peer_mismatches);
	shell_print(sh, "payload errors:  %u", stats.payload_errors);
	shell_print(sh, "rx dropped:      %u", stats.rx_dropped);
	shell_print(sh, "peer resets:     %u", stats.peer_resets);
	shell_print(sh, "disconnects:     %u", stats.disconnects);
}

static void rlink_shell_reset(const struct shell *sh, struct rlink *link)
{
	ARG_UNUSED(sh);

	(void)rlink_stats_reset(link);
}

/* Runs fn for the open link named in argv[1], or for every open link without one */
static int rlink_shell_foreach(const struct shell *sh, size_t argc, char **argv,
			       void (*fn)(const struct shell *sh, struct rlink *link))
{
	bool found = false;

	for (struct rlink *link = rlink_next(NULL); link != NULL; link = rlink_next(link)) {
		if (argc > 1 && strcmp(argv[1], link->config->name) != 0) {
			continue;
		}

		fn(sh, link);
		found = true;
	}

	if (argc > 1 && !found) {
		shell_error(sh, "%s: not an open link", argv[1]);
		return -ENODEV;
	}

	return 0;
}

static int cmd_stats(const struct shell *sh, size_t argc, char **argv)
{
	return rlink_shell_foreach(sh, argc, argv, rlink_shell_print);
}

static int cmd_reset(const struct shell *sh, size_t argc, char **argv)
{
	return rlink_shell_foreach(sh, argc, argv, rlink_shell_reset);
}

static void link_name_get(size_t idx, struct shell_static_entry *entry)
{
	struct rlink *link = rlink_next(NULL);

	while (link != NULL && idx > 0) {
		link = rlink_next(link);
		idx--;
	}

	entry->syntax = (link != NULL) ? link->config->name : NULL;
	entry->handler = NULL;
	entry->help = NULL;
	entry->subcmd = NULL;
}

SHELL_DYNAMIC_CMD_CREATE(dsub_link_name, link_name_get);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_rlink,
			       SHELL_CMD_ARG(stats, &dsub_link_name,
					     "Show the counters of one or all open links [link]",
					     cmd_stats, 1, 1),
			       SHELL_CMD_ARG(reset, &dsub_link_name,
					     "Clear the counters of one or all open links [link]",
					     cmd_reset, 1, 1),
			       SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(rlink, &sub_rlink, "Reliable link commands", NULL);
