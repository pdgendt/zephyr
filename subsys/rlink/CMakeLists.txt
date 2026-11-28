# SPDX-FileCopyrightText: Copyright (c) 2026 Basalte bv
# SPDX-License-Identifier: Apache-2.0

zephyr_library()
zephyr_library_sources(rlink_core.c rlink.c)
zephyr_library_sources_ifdef(CONFIG_RLINK_SHELL rlink_shell.c)
zephyr_library_sources_ifdef(CONFIG_RLINK_UART rlink_uart.c)
zephyr_library_sources_ifdef(CONFIG_RLINK_SPI rlink_spi.c)
