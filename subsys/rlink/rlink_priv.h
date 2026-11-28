/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Basalte bv
 * SPDX-License-Identifier: Apache-2.0
 */

/* Internal to the reliable link */

#ifndef ZEPHYR_SUBSYS_RLINK_RLINK_PRIV_H_
#define ZEPHYR_SUBSYS_RLINK_RLINK_PRIV_H_

#include <zephyr/rlink/rlink.h>

/*
 * Walk the open links.
 *
 * @param link The link before, NULL for the first
 *
 * @return The next open link, NULL after the last
 */
struct rlink *rlink_next(struct rlink *link);

#endif /* ZEPHYR_SUBSYS_RLINK_RLINK_PRIV_H_ */
