/* SPDX-License-Identifier: GPL-2.0-only
 *
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#undef TRACE_SYSTEM
#define TRACE_SYSTEM btspi_trace

#if !defined(_TRACE_SPI_CNSS_TRACE_H) || defined(TRACE_HEADER_MULTI_READ)
#define _TRACE_SPI_CNSS_TRACE_H

#include <linux/ktime.h>
#include <linux/tracepoint.h>
#include <linux/version.h>
#define MAX_MSG_LEN 1024

TRACE_EVENT(btspi_log_info,
	TP_PROTO(const char *name, const char *msg),
	TP_ARGS(name, msg),
	TP_STRUCT__entry(
		__string(name, name)
		__string(msg, msg)
	),
	TP_fast_assign(
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 10, 0)
		__assign_str(name);
		__assign_str(msg);
#else
		__assign_str(name, name);
		__assign_str(msg, msg);
#endif
	),
	TP_printk("%s: %s", __get_str(name), __get_str(msg))
);

#endif //_TRACE_SPI_CNSS_TRACE_H

/* This part must be outside protection */
#undef TRACE_INCLUDE_PATH
#define TRACE_INCLUDE_PATH .
#define TRACE_INCLUDE_FILE  btspi-trace
#include <trace/define_trace.h>
