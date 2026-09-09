/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

/* KUnit stub — linux/ipc_logging.h is a downstream/vendor header absent from
 * mainline v6.16. Only the two symbols btspi/spi/thq-spi reference are stubbed.
 */
#ifndef _KUNIT_STUB_IPC_LOGGING_H
#define _KUNIT_STUB_IPC_LOGGING_H

static inline void *ipc_log_context_create(int max_num_pages,
					    const char *modname, uint16_t user_version)
{
	return NULL;
}

static inline int ipc_log_string(void *ctxt, const char *fmt, ...)
{
	return 0;
}

#endif
