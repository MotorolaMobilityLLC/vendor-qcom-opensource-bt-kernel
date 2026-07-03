/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#ifndef __LINUX_SPI_CNSS_PROTO_H
#define __LINUX_SPI_CNSS_PROTO_H

#include <linux/cdev.h>
#include <linux/types.h>
#include <linux/spi/spi.h>
#include <linux/kthread.h>
#include <linux/poll.h>
#include <linux/kfifo.h>
#include <linux/timer.h>
#include <linux/ipc_logging.h>
#include <linux/spinlock.h>
#include "btspi.h"

#define MAX_DEV 2
#define MAX_INIT_RETRY 2
#define DEVICE_NAME_MAX_LEN 64
#define DATA_WORD_LEN 4
#define XFER_TIMEOUT 5000
#define MAX_CLIENT_PKTS 128
#define SPI_IRQ_TIMEOUT 2000
#define XFER_PROT_VER_CHANGE 2000
#define NOP_XFER_TIMEOUT 150
#define CLIENT_WAKE_TIME_OUT 350 //NOP_XFER_TIMEOUT*2 + 50
#define SPI_AUTOSUSPEND_DELAY CLIENT_WAKE_TIME_OUT + 10 //XFER_TIMEOUT + 50
#define SPI_CLIENT_SLEEP_TIME_MS 250

#define SPI_WRITE_OPCODE    (0x02)
#define SPI_FREAD_OPCODE    (0x0B)
#define SPI_REGISTER_READ   (0x81)
#define SPI_REGISTER_WRITE  (0x82)
#define BTSPI_CONTEXT_SYNC  (0x80)
#define NOP_CMD_LEN 100

//Registers
#define SPI_SLAVE_SANITY_REG    (0x00)
#define SPI_SLAVE_DEVICE_ID_REG (0x04)
#define SPI_SLAVE_STATUS_REG    (0x08)
#define SPI_SLAVE_CONFIG_REG    (0x0C)

#define SPI_CONTEXT_INFO_BASE 0x00000000

#define UCI_REQ   0x21
#define UCI_DATA  0x22
#define PERI_CMD  0x31
#define PERI_DATA 0x32
#define PERI_EVT  0x34
#define HCI_CMD   0x01
#define HCI_EVT   0x04
#define ACL_PKT   0x02
#define THR_PKT   0x41

#define CMD_SIZE                  1
#define ADDR_BYTES                4
#define PROTO_BYTE                1
#define DUMMY_CYCLE               5
#define REG_READ_DUMMY_CYCLE      2
#define CONTEXT_BUF_SIZE          1050
/* Maximum valid HBUF_SIZE / CBUF_SIZE reported by the controller (8 KB) */
#define BTSPI_MAX_BUF_SIZE        (8 * 1024)
#define WRITE_SIZE                (CMD_SIZE + ADDR_BYTES + PROTO_BYTE)
#define NOTIFIER_WRITE_SIZE       9
#define FREAD_TX_SIZE             (5 + DUMMY_CYCLE)//1 byte opcode + 4 byte addr + 4 byte dummy cycles
#define FREAD_RX_SIZE             4
#define FWRITE_SIZE               FREAD_RX_SIZE
//#define SLEEP_CMD_SIZE          6
#define IRQ_WRITE_SIZE            9
#define REGISTER_READ_SIZE        (2 + REG_READ_DUMMY_CYCLE)//1 byte opcode + 1 byte addr +  2 byte dummy cycles
#define CONTEXT_INFO_READ_SIZE    (5 + DUMMY_CYCLE + 20)//1 opcode + 4 addr + 5 dummy + 20 bytes context info
#define UWB                       1
#define BT                        0
#define HOST_IRQ                  0x00000001
#define SOFT_RESET_IRQ            0x00008000
#define SLEEP_CMD_BYTE            0xFE
#define RESET_CMD_BYTE            0xF0
#define PROTOCOL_SWITCH_CMD_BYTE  0xF1
#define CMD_BYTE_OFFSET           5
#define REG_TX_SIZE               16
#define REG_RX_SIZE               16

#define HCI_COMMAND_PREAMBLE_SIZE    4
#define HCI_ACL_PREAMBLE_SIZE        5
#define HCI_SCO_PREAMBLE_SIZE        4
#define HCI_EVENT_PREAMBLE_SIZE      3
#define HCI_PERI_EVENT_PREAMBLE_SIZE 4
#define HCI_ISO_PREAMBLE_SIZE       5
#define HCI_ANT_CMD_PREAMBLE_SIZE   4
#define HCI_FM_CMD_PREAMBLE_SIZE    4
#define HCI_FM_EVENT_PREAMBLE_SIZE  3

/*
 * opcode  | Address | HLEN    | HBUF
 * 1 byte  | 4 bytes | 4 bytes | HBUF_SIZE
 */
#define SPI_V2_TX_PAYLOAD_LEN (3*REGISTER_LEN)
/*
 * opcode  | DUMMY BYTES | CBUF
 * 1 byte  | 4 bytes     | HBUF_SIZE
 */
#define SPI_V2_RX_PAYLOAD_LEN (FREAD_TX_SIZE)
/*
 * opcode  | Address | HLEN    | HBUF
 * 1 byte  | 4 bytes | 4 bytes |  1 byte
 */
#define SPI_V2_SINGLE_BUF_LEN (NOTIFIER_WRITE_SIZE + REGISTER_LEN)
/* This is nothing but CRF size */
#define SPI_V2_CRF_LEN (FREAD_TX_SIZE + 4*FREAD_RX_SIZE)

//static u8 *client_irq_buf;

/*static u8 *host_irq_buf;
static u8 *hlen_tx_buf;
static u8 *hlen_rx_buf;
static u8 *clen_tx_buf;
static u8 *clen_rx_buf;
static u8 *soft_reset_buf;
static u8 *nop_cmd_buf;
static u8 *sleep_cmd_buf;*/
//static u8 *client_sleep_buff;
static int btspi_cdev_major;
static int btspi_alloc_count;
#define BTSPI_SET_SLEEP_STATUS 0xBC00
#define BTSPI_CONFIGURE_SPI_LOG 0xBC01
#define BTSPI_SET_CLK_FREQ     0xBC02
/*
 * BTSPI_SET_NOP_LEN: set the NOP command buffer length.
 * arg = desired NOP payload length in bytes (0 = disable NOP).
 * Must be called after btspi_open() before any NOP is needed.
 * The driver re-allocates nop_cmd_buf to the requested size.
 */
#define BTSPI_SET_NOP_LEN      0xBC03
/*
 * BTSPI_SET_CRF_RETRY: set the maximum number of CRF_V2 re-read retries
 * when the IRQ GPIO stays high after a CRF read (stale/stuck IRQ).
 * Default is WRITE_RETRY (2).  Pass 0 to disable retries entirely.
 */
#define BTSPI_SET_CRF_RETRY    0xBC04
/*
 * BTSPI_GET_STALE_IRQ_RETRY_FAIL_CNT: read the cumulative count of times
 * the CRF_V2 stale-IRQ retry loop was exhausted without the GPIO going low
 * (i.e. the "IRQ still high after N retries" path was hit).
 * arg = pointer to u32 in user space; the driver writes the counter value.
 * Returns 0 on success, -EFAULT if copy_to_user fails.
 */
#define BTSPI_GET_STALE_IRQ_RETRY_FAIL_CNT 0xBC05
/*
 * BTSPI_GET_WRITE_ERR_CODE: read the last btspi_err_code set by the driver.
 * arg = pointer to u32 in user space; the driver writes the enum value.
 * Returns 0 on success, -EFAULT if copy_to_user fails.
 * The code is cleared back to BTSPI_ERR_NONE on each btspi_open().
 */
#define BTSPI_GET_WRITE_ERR_CODE 0xBC06
#define MAX_NUM_PAGES 15
#define BTSPI_LOG_DBG_MSG(print, dev, x...) do { \
if (print) { \
	if (dev) \
		dev_dbg((dev), x); \
	else \
		pr_debug(x); \
} \
} while (0)

#define BTSPI_LOG_ERR_MSG(print, dev, x...) do { \
if (print) { \
	if (dev) \
		dev_err((dev), x); \
	else \
		pr_err(x); \
} \
} while (0)

#define BTSPI_INFO(spi_ptr, x...) do { \
if (spi_ptr) { \
	if (spi_ptr->ipc) \
		ipc_log_string(spi_ptr->ipc, x);\
	if (spi_ptr->dev) \
		btspi_trace_log(spi_ptr->dev, x); \
	/*pr_info(x);*/ \
} \
} while (0)

#define BTSPI_DBG(spi_ptr, x...) do { \
if (spi_ptr) { \
	BTSPI_LOG_DBG_MSG (true, spi_ptr->dev, x); \
	if (spi_ptr->ipc) \
		ipc_log_string(spi_ptr->ipc, x); \
	if (spi_ptr->dev) \
		btspi_trace_log(spi_ptr->dev, x); \
	/*pr_info(x);*/ \
} \
} while (0)

#define BTSPI_ERR(spi_ptr, x...) do { \
if (spi_ptr) { \
	if (spi_ptr->ipc) \
		ipc_log_string(spi_ptr->ipc, x); \
	BTSPI_LOG_ERR_MSG(true, spi_ptr->dev, x); \
	if (spi_ptr->dev) \
		btspi_trace_log(spi_ptr->dev, x); \
} \
} while (0)

enum sleep_state {
	ASLEEP,
	AWAKE_PENDING,
	CLIENT_WAKEUP,
	AWAKE,
	RESET,
};

/*
 * btspi_err_code: driver-specific error codes.
 * Positive values; queryable from user space via BTSPI_GET_WRITE_ERR_CODE ioctl.
 * BTSPI_ERR_NONE (0) means no error.
 */
enum btspi_err_code {
	BTSPI_ERR_NONE              = 0,
	BTSPI_ERR_SOC_WAKEUP_FAILED = 1,
};

/*
 * PM state machine: tracks driver power state across runtime-PM and system-PM.
 *
 * State transitions:
 *
 *   probe / init
 *       └──────────────────────────────► RUNTIME_SUSPENDED
 *
 *   ACTIVE ──[runtime_suspend]──► RUNTIME_SUSPENDING
 *                                       ├── success ──► RUNTIME_SUSPENDED
 *                                       └── failure ──► ACTIVE
 *
 *   RUNTIME_SUSPENDED ──[runtime_resume]──► RUNTIME_RESUMING ──► ACTIVE
 *
 *   ACTIVE ──[system_suspend]───► SYSTEM_SUSPENDING
 *                                       ├── success ──► SYSTEM_SUSPENDED
 *                                       └── failure ──► ACTIVE
 *
 *   SYSTEM_SUSPENDED ──[system_resume]──► SYSTEM_RESUMING
 *                                               ├── success ──► SYSTEM_RESUMED
 *                                               └── failure ──► SYSTEM_SUSPENDED
 *
 *   SYSTEM_RESUMED ──[runtime_resume]──► RUNTIME_RESUMING
 *                                               ├── success ──► ACTIVE
 *                                               └── failure ──► SYSTEM_RESUMED
 */
enum btspi_pm_state {
	BTSPI_PM_ACTIVE = 0,          /* normal operation                    */
	BTSPI_PM_RUNTIME_SUSPENDING,  /* runtime_suspend callback entered    */
	BTSPI_PM_RUNTIME_SUSPENDED,   /* runtime_suspend completed OK        */
	BTSPI_PM_RUNTIME_RESUMING,    /* runtime_resume callback entered     */
	BTSPI_PM_SYSTEM_SUSPENDING,   /* system suspend callback entered     */
	BTSPI_PM_SYSTEM_SUSPENDED,    /* system suspend completed OK         */
	BTSPI_PM_SYSTEM_RESUMING,     /* system resume callback entered      */
	BTSPI_PM_SYSTEM_RESUMED,      /* system resume completed, runtime resume pending */
};

struct memory_manager {
	u8* tx_payload;
	u8* rx_payload;
	u8* rx_cmd_buf;
	u8* notifier_one;
	u8* notifier_two;
	u8 *host_irq_buf;
	/*u8 *hlen_tx_buf;
	u8 *hlen_rx_buf;*/
	u8 *len_tx_buf;
	u8 *len_rx_buf;
	u8 *soft_reset_buf;
	u8 *nop_cmd_buf;
	u8 *single_byte_cmd_buf;
	u8* register_tx_buf;
	u8* register_rx_buf;
	u8* clen_notifier_one;
	u8* clen_notifier_two;
};

struct client_info {
	u32 buffer_pointer;
	u32 HBUF_LEN;
	u32 CBUF_LEN;
	u32 HBUF_SIZE;
	u32 CBUF_SIZE;
	u32 HBUF_LEN_ADDR;
	u32 CBUF_LEN_ADDR;
	u32 HBUF_BASE_ADDR;
	u32 CBUF_BASE_ADDR;
	u32 HCINT_BASE_ADDR;
	u32 CHINT_BASE_ADDR;
};
/*
* Char device struct
*/
struct btspi_chrdev {
	dev_t spidev;
	struct cdev c_dev[MAX_DEV];
	int major;
	int minor;
	char dev_name[DEVICE_NAME_MAX_LEN];
	struct device *class_dev;
	struct class *btspi_class;
};

/**
 * btspi_packet: stuct to store user request
 */
struct btspi_packet {
	int id;
	int status;
	struct spi_usr_request user_req;
	struct list_head list;
};

/**
 * btspi_user: user space client structure
 */
struct btspi_user {
	int id;
	atomic_t rx_avail;
	bool is_active;
	bool fifo_full;
	bool read_pending;
	wait_queue_head_t readq;
	wait_queue_head_t readwq;
	DECLARE_KFIFO(user_fifo, struct spi_client_request, MAX_CLIENT_PKTS);
	struct completion sync_wait;
	/* Signaled at the end of btspi_release() after all cleanup.
	 * btspi_shutdown() waits on this before calling btspi_remove(). */
	struct completion release_done;

	struct spi_client_request *rskb;
	unsigned char *rdata;
	size_t rdata_len;
};
/**
 * struct btspi_priv - structure to store spi cnss information
 * @spi: pointer to spi device
 * @spi_msg1: message for single transfer
 * @sp_xfer1: single msg transfer
 * @chrdev: char device structure
 * @user: btspi_user structure, user-space client associated with char dev
 * @tx_list: struct list head for tx packet
 * @rx_list: struct list head for rx
 * @kwriter: kernel write thread for user request
 * @send_msg: work function to process user request
 * @kreader: kernel read thread to read data from controller
 * @read_msg: work function to process read request
 * @dev: driver model representation of the device
 * @spi_max_freq: spi max freq
 * @irq: interrupt number
 * @gpio: gpio for interrupt
 * @readq: wait queue for rx data
 * @queue_lock: mutex lock for tx list
 * @xfer_lock: mutex lock for spi transfer
 * @xfer1_desc_lock: mutex protecting spi_xfer1/spi_msg1 descriptor setup
 *                    (tx_buf/rx_buf/len writes) across its shared callers,
 *                    so one caller's btspi_reinit_xfer()+field writes can't
 *                    interleave with another's while the transfer is set up.
 * @usr_req: user request struct
 * @sync_wait: completion for user request
 * @bh_work: work to queue for bh ISR
 * @bh_work_wq: workqueue pointer for bh ISR
 * @rx_avail: used to notify rx data to client
 * @client: struct to store context info address
 * @write_pending: write process book keeper
 * @read_pending: read process book keeper
 * @client_init: client status
 * @usr_cnt: keeps count of active users
 * @client_state: used to store sleep state
 * @wake_wait: completion for wakeup sequence
 * @buff_wait: completion for kwriter if it is waiting for HBUF
 * @wait_to_notify: bool for buff_wait completion
 * @state_lock: mutex to protect client state update
 * @client_irq_buf: pointer to hold clear irq buf
 * @spi_alloc_cnt: number of memory chunks allocated
 *
 */
struct btspi_priv {
	struct spi_device *spi;
	struct spi_message spi_msg1;
	struct spi_transfer spi_xfer1;
	struct spi_message spi_tx_msg1;
	struct spi_transfer spi_tx_xfer1;
	/* Dedicated message/transfer for NOP commands (never shared with other paths) */
	struct spi_message spi_nop_msg;
	struct spi_transfer spi_xfer_nop;
	struct btspi_chrdev chrdev;
	struct btspi_user user[MAX_DEV];
	struct list_head tx_list;
	spinlock_t tx_list_lock;
	struct list_head rx_list;
	struct kthread_worker *kwriter;
	struct kthread_work send_msg;
	struct workqueue_struct *kreader; /* dedicated workqueue for FIFO-full recovery reads */
	struct work_struct read_msg;
	struct device *dev;
	u32 spi_max_freq;
	int irq;
	int gpio;
	wait_queue_head_t readq;
	//wait_queue_head_t readwq;
	struct mutex queue_lock;
	struct mutex xfer_lock;
	struct mutex xfer1_desc_lock;
	struct mutex read_lock;
	struct mutex irq_lock;
	struct mutex sleep_lock;
	struct mutex wakeup_lock;
	struct mutex tx_lock;
	struct spi_usr_request usr_req;
	struct wait_queue_head sync_wait;
	struct kthread_work bh_work;
	struct kthread_worker *bh_worker;
	struct work_struct sleep_work;
	struct workqueue_struct *sleep_wq;
	atomic_t rx_avail;
	struct client_info client;
	atomic_t bh_pending;
	bool write_pending;
	bool read_pending;
	bool context_read_pending;
	bool client_init;
	u8 usr_cnt;
	enum sleep_state client_state;
	bool state_transition;
	struct completion wake_wait;
	struct completion buff_wait;
	struct completion resume_wait;
	atomic_t check_resume_wait;
	bool wait_to_notify;
	bool do_ssr;
	struct mutex state_lock;
	struct mutex mem_lock;
	u8 *client_irq_buf;
	atomic_t spi_alloc_cnt;
	struct timer_list client_sleep_timer;
	struct memory_manager mem_mngr;
	void *ipc;
	bool sleep_enabled;
	atomic_t write_err_code;
	/* SOC wakeup error code (btspi_err_code); queryable via BTSPI_GET_WRITE_ERR_CODE ioctl.
	 * Set to BTSPI_ERR_SOC_WAKEUP_FAILED when the controller fails to wake.
	 * Cleared to BTSPI_ERR_NONE on each btspi_open(). */
	atomic_t soc_err_code;
	bool add_header;
	bool read_context_buffer;
	bool context_sync_ongoing;
	enum spi_protocol_version spi_protocol_ver;
	bool is_btspi_log_disabled;

	/* Activity tracking fields for suspend decisions */
	unsigned long last_tx_time;
	unsigned long last_irq_time;

	/*
	 * nop_cmd_len: length of the NOP command buffer.
	 * Defaults to 0 (NOP disabled).  Updated at runtime via the
	 * BTSPI_SET_NOP_LEN ioctl which also re-allocates nop_cmd_buf.
	 */
	u32 nop_cmd_len;
	/* Maximum CRF_V2 re-read retries for stale IRQ; default = WRITE_RETRY */
	u32 crf_retry_max;

	/*
	 * irq_seq: monotonically increasing counter, incremented in btspi_irq()
	 * for every confirmed new rising-edge IRQ (after the stale-IRQ filter).
	 *
	 * Used by btspi_read_v2_crf() to distinguish a stale/stuck IRQ from a
	 * brand-new IRQ that arrived while CRF was being read:
	 *
	 *   seq_before = irq_seq          <- snapshot before CRF SPI transfer
	 *   <do CRF read>
	 *   if (gpio still high) {
	 *       if (irq_seq != seq_before) -> new IRQ arrived, not stale, stop
	 *       else                       -> stale IRQ, wait and retry CRF read
	 *   }
	 */
	atomic_t irq_seq;

	/*
	 * stale_irq_retry_success_cnt: cumulative count of times a stale/stuck
	 * IRQ was successfully resolved by re-reading CRF_V2 on retry attempt
	 * 2 or 3 (crf_retry > 0).  Incremented in btspi_read_context_info()
	 * and printed in btspi_open() so the field engineer can see how often
	 * the retry path is exercised across BT-on cycles.
	 */
	atomic_t stale_irq_retry_success_cnt;
		/*
	 * stale_irq_retry_fail_flag: boolean flag set to 1 (true) when the
	 * CRF_V2 stale-IRQ retry loop is fully exhausted (all crf_retry_max
	 * retries consumed) and the GPIO is STILL high at the end.
	 * Cleared back to 0 (false) at the start of each btspi_open() so
	 * the flag reflects only the current BT-on session.
	 * Readable from user space via BTSPI_GET_STALE_IRQ_RETRY_FAIL_CNT ioctl:
	 *   returns 1 if the failure was seen this session, 0 otherwise.
	 */
	atomic_t stale_irq_retry_fail_flag;

	/* Unified PM state; updated via btspi_set_pm_state() under pm_state_lock */
	atomic_t     pm_state;
	/* Spinlock (irqsave) protecting pm_state transitions */
	spinlock_t   pm_state_lock;
	/* Time (ms) spent waiting for BTSPI_PM_ACTIVE before controller init; 0 = no wait needed */
	u32          pm_active_wait_ms;
	/* Time (ms) spent waiting for BTSPI_PM_ACTIVE before send_msg; 0 = no wait needed */
	u32          send_msg_pm_wait_ms;

};

/* Returns true if driver is in any non-ACTIVE PM state */
static inline bool btspi_is_pm_suspended(struct btspi_priv *spi_drv)
{
	return atomic_read(&spi_drv->pm_state) != BTSPI_PM_ACTIVE;
}

/* Returns human-readable name for a btspi_pm_state value */
static inline const char *btspi_pm_state_str(int state)
{
	switch (state) {
	case BTSPI_PM_ACTIVE:               return "ACTIVE";
	case BTSPI_PM_RUNTIME_SUSPENDING:   return "RUNTIME_SUSPENDING";
	case BTSPI_PM_RUNTIME_SUSPENDED:    return "RUNTIME_SUSPENDED";
	case BTSPI_PM_RUNTIME_RESUMING:     return "RUNTIME_RESUMING";
	case BTSPI_PM_SYSTEM_SUSPENDING:    return "SYSTEM_SUSPENDING";
	case BTSPI_PM_SYSTEM_SUSPENDED:     return "SYSTEM_SUSPENDED";
	case BTSPI_PM_SYSTEM_RESUMING:      return "SYSTEM_RESUMING";
	case BTSPI_PM_SYSTEM_RESUMED:       return "SYSTEM_RESUMED";
	default:                            return "UNKNOWN";
	}
}
#endif //__LINUX_SPI_CNSS_PROTO_H
