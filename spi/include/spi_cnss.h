/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#ifndef __LINUX_SPI_CNSS_H
#define __LINUX_SPI_CNSS_H

#include <linux/types.h>
#include "asm-generic/errno-base.h"

#define KERNEL_DUMP_MAGIC 0x4B444D50  // "KDMP" in ASCII
#define KERNEL_DUMP_VERSION 1
#define MAX_DUMP_FILENAME_LEN 256

#define SPI_SOFT_RESET_BIT  BIT(0)
#define SPI_SLEEP_CMD_BIT  BIT(1)
#define SPI_CNSS_IPC_LOG_BIT  BIT(2)
#define SPI_PROTOCOL_SWITCH_CMD_BIT BIT(3)

struct kernel_dump_header {
	u32 magic;           // Magic number to identify the dump format
	u8 version;          // Version of the dump format
	u8 num_files;        // Number of dump files included
	u16 reserved;        // Reserved for future use
	u64 total_dump_size; // Total size of all dump data (excluding header and metadata)
};
struct kernel_dump_file_entry {
	char file_name[MAX_DUMP_FILENAME_LEN]; // Name of the dump file (256 bytes)
	u64 file_offset;                        // Offset from start of data section (8 bytes)
	u64 file_size;                          // Size of the file data (8 bytes)
	u8 status;                              // Status byte (1 byte + 7 bytes padding)
	u8 reserved[7];                         // Padding to align structure
};
/*
* Protocol Indicator
*/
/*
enum proto_ind {
	UCI_CMD    = 0x21,
	UCI_DATA   = 0x22,
	PERI_CMD   = 0x31,
	PERI_DATA  = 0x32,
	PERI_EVENT = 0x34,
};
*/
/*
* command type: enum aligned with q2spi
*/
enum cmd_type {
	USER_READ = 2,
	USER_DATA_WRITE = 3,
	USER_WRITE = 5,
	SRESET = 6,
	PROTOCOL_SWITCH = 7,
	PROTOCOL_VERSION_READ = 8,
	/*
	 * STALE_IRQ_FLAG_READ: read the stale_irq_retry_fail_flag from the
	 * kernel driver without using ioctl.  User space sets cmd to this
	 * value in spi_client_request and calls read(); the kernel writes
	 * a u32 (0 or 1) to data_buf.
	 */
	STALE_IRQ_FLAG_READ = 9,
	/*
	 * SET_NOP_LEN: set nop_cmd_len in the kernel driver at runtime.
	 * User space sets cmd=SET_NOP_LEN and data_len=<new_length> in
	 * spi_usr_request and calls write().  Valid range: [1, 99].
	 * Equivalent to BT's BTSPI_SET_NOP_LEN ioctl (0xBC03).
	 */
	SET_NOP_LEN = 10,
	/*
	 * SET_CRF_RETRY: set crf_retry_max in the kernel driver at runtime.
	 * User space sets cmd=SET_CRF_RETRY and data_len=<retry_count> in
	 * spi_usr_request and calls write().
	 * Equivalent to BT's BTSPI_SET_CRF_RETRY ioctl (0xBC04).
	 */
	SET_CRF_RETRY = 11,
	/*
	 * SET_MAX_FREQ: set spi_max_freq in the kernel driver at runtime.
	 * User space sets cmd=SET_MAX_FREQ and data_len=<frequency_hz> in
	 * spi_usr_request and calls write().  A value of 0 means use the
	 * driver default.
	 * Equivalent to BT's BTSPI_SET_MAX_FREQ ioctl (0xBC05).
	 */
	SET_MAX_FREQ = 12,
};

/*
* priority type
*/
enum priority_type {
	NORMAL = 0,
	HIGH,
};

/*
* Xfer status
*/
enum xfer_status {
	SUCCESS = 0,
	FAILURE = 1,
	TIMEOUT = 6,
	OTHER,
	INVALID_STATUS = -EINVAL,
};

/*
* spi user request
*/
struct spi_usr_request {
	void *data_buf;
	enum cmd_type cmd;
	u32 addr;
	u8 end_point;
	u8 proto_ind;
	u32 data_len;
	enum priority_type priority;
	u8 flow_id;
	_Bool sync;
	u32 reserved[20];
};

/*
* spi client request
*/
struct spi_client_request {
	void *data_buf;
	u32 data_len;
	u8 end_point;
	u8 proto_ind;
	enum cmd_type cmd;
	enum xfer_status status;
	u8 flow_id;
	u32 reserved[20];
};

#ifdef CONFIG_SPI_LOOPBACK_ENABLED
void notification_to_schedule_wq(void);
#endif

#endif //__LINUX_SPI_CNSS_H
