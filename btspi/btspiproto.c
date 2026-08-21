/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

/*
* SPI protocol driver for Bluetooth
*/

#include <linux/init.h>
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/platform_device.h>
#include <linux/gpio.h>
#include <linux/of_gpio.h>
#include <linux/of.h>
#include <linux/delay.h>
#include <linux/clk.h>
#include <linux/of_device.h>
#include <linux/kthread.h>
#include <linux/pm_runtime.h>
#include <linux/suspend.h>
#include <linux/version.h>
#include <linux/device.h>
#include <linux/sched.h>
#include "btspiproto.h"
#ifdef CONFIG_SPI_LOOPBACK_ENABLED
#include "spi_stub_driver.h"
#endif
#define CREATE_TRACE_POINTS
#include "btspi-trace.h"

#define WRITE_RETRY 2
#define DATA_BYTES_PER_LINE 64
#define SANITY_CHECK_ITERATION 5
/*
 * CRF_IRQ_CLEAR_WAIT_MS: how long (ms) to poll per retry for the IRQ to
 * clear after a CRF_V2 read.  The wait loop exits early if GPIO goes low
 * (IRQ de-asserted) OR if irq_seq changes (new IRQ arrived and btspi_irq()
 * ran).  In practice btspi_irq() is scheduled ~10ms after the GPIO edge, so
 * this timeout must be > 10ms to give the irq_seq check a chance to fire.
 * 15ms provides 1.5x margin over the typical 10ms scheduling latency.
 */
#define CRF_IRQ_CLEAR_WAIT_MS 15
/* Maximum time (ms) to wait for BTSPI_PM_ACTIVE before any SPI operation */
#define BTSPI_PM_ACTIVE_WAIT_MS 3000
u32 slave_config = 0x05000000;
int user_id = 0xFFFF;

#define CONFIG_SLEEP
#define CONFIG_AGGRESSIVE_SLEEP

#define NUM_OF_TRIALS_DURING_OPEN 10
#define NUM_OF_TRIALS_DURING_TRANS 2
#define INVALID_CRF_TRIGGER_PANIC 0x50
static void btspi_notify_data_avail(struct btspi_user *user);
static void btspi_reinit_xfer(struct spi_transfer* xfer, int size);
static int btspi_register_xfer(struct btspi_priv *spi_drv, u8 reg, u8 opcode);
static const char *btspi_client_state_str(int state);
void* btspi_kzalloc(struct btspi_priv *spi_drv, int size);
void btspi_kfree(struct btspi_priv *spi_drv, void **ptr);

static void btspi_wakeup_sequence(struct btspi_priv *spi_drv);
static int btspi_read_base_context_info(struct btspi_priv *spi_drv);
static int btspi_read_context_info(struct btspi_priv *spi_drv, bool is_irq);
static void btspi_free_allocated_memory(struct btspi_priv *spi_drv);
static int btspi_allocate_memory(struct btspi_priv *spi_drv);
#ifdef CONFIG_SLEEP
static u32 btspi_wait_for_pm_active(struct btspi_priv *spi_drv);
#endif

#ifdef CONFIG_AGGRESSIVE_SLEEP
static int btspi_send_byte_cmd(struct btspi_priv *spi_drv, int cmd);
#endif

#ifdef CONFIG_SPI_LOOPBACK_ENABLED
extern int spi_stub_driver_read(u8 *tx_buf, u8 *rx_buf);
extern bool spi_stub_driver_process_incoming_cmd(u8* tx_buf, u8* rx_buf, u8 cmd_len);
struct btspi_priv *test_drv;
static int btspi_read_context_info(struct btspi_priv *spi_drv, bool is_irq);

void notification_to_schedule_wq(void)
{
	pr_info("%s\n",__func__);
	queue_work(test_drv->bh_work_wq, &test_drv->bh_work);
}
EXPORT_SYMBOL(notification_to_schedule_wq);
#endif

/**
 * FTrace logging
 *
 * Formats the message into a local buffer and strips any trailing newline
 * before passing it to trace_btspi_log_info.  This prevents the \n that is
 * required by printk-based callers from creating a blank line between every
 * entry in the ftrace output (ftrace already appends its own newline).
 */
static void btspi_trace_log(struct device *dev, const char *fmt, ...)
{
	struct btspi_priv *spi_drv = dev_get_drvdata(dev);
	char buf[MAX_MSG_LEN];
	va_list args;
	int len;

	/* Check if logging is disabled for this device */
	if (spi_drv && spi_drv->is_btspi_log_disabled)
		return;

	va_start(args, fmt);
	len = vsnprintf(buf, sizeof(buf), fmt, args);
	va_end(args);

	/* Strip trailing newline so ftrace output has no blank lines */
	if (len > 0 && buf[len - 1] == '\n')
		buf[len - 1] = '\0';

	trace_btspi_log_info(dev_name(dev), buf);
}

/**
 * is_peri_cmd: is cmd is peri cmd
 * @id: proto ind
 * return: true if peri cmd, false otherwise
 */
#if 0
static bool is_peri_cmd(u8 id)
{
	return (id == PERI_CMD ||
			id == PERI_DATA ||
			id == PERI_EVT);
}
#endif
/**
 * is_rx_data_valid: check if rx data is valid
 * @rx_buf: rx buf read from controller
 * return: true if data is valid, false otherwise
 */
static bool is_rx_data_valid(u8 *rx_buf)
{
	u8 *p_buf = rx_buf;
	int proto_ind = *p_buf;
	switch(proto_ind) {
		case UCI_REQ:
		case UCI_DATA:
		case PERI_CMD:
		case PERI_DATA:
		case PERI_EVT:
		case HCI_CMD:
		case HCI_EVT:
		case ACL_PKT:
		case THR_PKT:
			return true;
		default:
			return false;
	}
	return false;
}

static int btspi_get_pkt_len_from_proto_id(u8 *rx_buf)
{
	int len = 0;
	u8 proto_ind = rx_buf[0];

	switch (proto_ind) {
		case HCI_CMD:
			len = rx_buf[3];
			len += HCI_COMMAND_PREAMBLE_SIZE;
			break;
		case HCI_EVT:
			len = rx_buf[2];
			len += HCI_EVENT_PREAMBLE_SIZE;
			break;
		case ACL_PKT:
		case THR_PKT:
			len = (rx_buf[4] << 8) | rx_buf[3];
			len += HCI_ACL_PREAMBLE_SIZE;
			break;
		case PERI_EVT:
			len = rx_buf[3];
			len += HCI_PERI_EVENT_PREAMBLE_SIZE;
			break;
	}
	return len;
}

/**
 * btspi_notify_data_avail: notify rx available to user space
 * @usr: user-space client specific struct
 * return: void
 */
void btspi_notify_data_avail(struct btspi_user *usr)
{
	struct btspi_priv *spi_drv = NULL;
	if (!usr) {
		pr_err("%s: usr is null\n",__func__);
		return;
	}
	spi_drv = container_of(usr, struct btspi_priv, user[usr->id]);
	BTSPI_DBG(spi_drv, "%s\n",__func__);
	if (!spi_drv) {
		pr_err("%s: spi drv is null\n",__func__);
		return;
	}
	BTSPI_DBG(spi_drv,"%s\n",__func__);
	atomic_inc(&usr->rx_avail);
	BTSPI_DBG(spi_drv,"%s: rx_avail incremented\n",__func__);
	/*
	 * Use wake_up() instead of wake_up_interruptible() for readwq so that
	 * processes blocked in TASK_UNINTERRUPTIBLE state (e.g. waiting for
	 * state_lock inside btspi_read()) are also woken when new RX data
	 * arrives.  wake_up_interruptible() silently skips TASK_UNINTERRUPTIBLE
	 * waiters, causing a missed wakeup: the process leaves readq when
	 * wait_event_interruptible() returns, then blocks on state_lock in
	 * TASK_UNINTERRUPTIBLE before it can re-register on readwq via poll().
	 * The next btspi_notify_data_avail() fires while nobody is on either
	 * queue, so the wake_up is lost and userspace never collects the packet.
	 */
	wake_up(&usr->readwq);
	wake_up(&usr->readq);
}

/**
 * btspi_parse_and_enqueue: parse and queue data to FIFO
 * @spi_drv: pointer to main btspi struct
 * @rx_buf: pointer to rx buffer
 * @data_len: rx data length
 * return: void
 */
static void btspi_parse_and_enqueue(struct btspi_priv *spi_drv, u8 *rx_buf, int data_len)
{
	struct spi_client_request cp;
	struct btspi_user *usr;
	int ret = 0;
	u8 index = FREAD_TX_SIZE;
#ifdef CONFIG_SPI_LOOPBACK_ENABLED
	index = 0;
#endif
	cp.proto_ind = rx_buf[index];
	cp.end_point = rx_buf[index+1];

	cp.flow_id = (index + ret); /* repurposed for offset. */

	/* This is need for SPI V2 as it send data in words, so there could be
	 * possiblity of dummy bytes appended in end
	 */
	if (spi_drv->spi_protocol_ver == SPI_PROTOCOL_V2)
		data_len = btspi_get_pkt_len_from_proto_id((rx_buf + index));

	cp.data_len = (data_len - ret);
	cp.data_buf = btspi_kzalloc(spi_drv, cp.data_len);
	if (cp.data_buf) {
		memcpy((u8*)cp.data_buf, rx_buf+index, cp.data_len);
	} else {
		BTSPI_ERR(spi_drv, "%s:BtSpiError failed to alloc memory\n",__func__);
		return;
	}
	usr = &spi_drv->user[1];
	ret = kfifo_put(&usr->user_fifo, cp);
	if (ret == 0) {
		BTSPI_ERR(spi_drv, "%s: fifo is full\n", __func__);
		btspi_kfree(spi_drv, (void **)&cp.data_buf);
		return;
	}
	BTSPI_DBG(spi_drv, "%s: notify data available\n",__func__);
	btspi_notify_data_avail(usr);
}

/**
 * btspi_multi_transfer: submit multi xfers to SPI core
 * @spi_drv: pointer to main btspi struct
 * @xfers: pointer to spi transfer
 * @num_xfers: number of transfers to be queued
 * return: zero if spi_sync_transfer is success
 */
#ifndef CONFIG_SPI_LOOPBACK_ENABLED
static int btspi_multi_transfer(struct btspi_priv *spi_drv, struct spi_transfer *xfers, int num_xfers)
{
	int ret = 0;
	BTSPI_DBG(spi_drv, "%s\n",__func__);
	mutex_lock(&spi_drv->xfer_lock);
	ret = spi_sync_transfer(spi_drv->spi, xfers,num_xfers);
	mutex_unlock(&spi_drv->xfer_lock);
	BTSPI_DBG(spi_drv, "%s exiting \n",__func__);
	return ret;
}
#endif

/**
 * btspi_single_transfer: Submit single spi msg to SPI core
 * @spi_drv: pointer to main btspi struct
 * return: zero if spi_sync_transfer is success
 */
static int btspi_single_transfer(struct btspi_priv *spi_drv,  struct spi_message *msg)
{
	int ret = 0;
	BTSPI_DBG(spi_drv, "%s\n",__func__);
	mutex_lock(&spi_drv->xfer_lock);
	ret = spi_sync(spi_drv->spi, msg);
	mutex_unlock(&spi_drv->xfer_lock);
	BTSPI_DBG(spi_drv, "%s: exit\n",__func__);
	return ret;
}

/**
 * btspi_prepare_data_log: Log data dump
 * @spi_drv: pointer to main btspi struct
 * @prefix: prefix to use in log
 * @str: string to dump in log
 * @total: payload size
 * @offset: start of str position
 * @size: total size str
 * return: void
 */
static void btspi_prepare_data_log(struct btspi_priv *spi_drv, char *prefix,
										char *str, int total, int offset, int size)
{
	if (!spi_drv->is_btspi_log_disabled) {
		char buf[DATA_BYTES_PER_LINE * 5];
		char data[DATA_BYTES_PER_LINE * 5];
		int len = min(size, DATA_BYTES_PER_LINE);

		hex_dump_to_buffer(str, len, DATA_BYTES_PER_LINE, 1, buf, sizeof(buf), false);
		scnprintf(data, sizeof(data), "%s[%d-%d of %d]: %s", prefix, offset + 1,
					offset + len, total, buf);
		BTSPI_DBG(spi_drv, "%s: %s\n", __func__, data);
	}
}

/**
 * btspi_kzalloc: alloc kernel memory
 * @spi_drv: pointer to main btspi struct
 * @size: size of memory to allocate
 * return: pointer to allocated memory if success, null otherwise
 */
void* btspi_kzalloc(struct btspi_priv *spi_drv, int size)
{
	void *ptr = NULL;
	mutex_lock(&spi_drv->mem_lock);
	ptr = kzalloc(size, GFP_ATOMIC);
	if (ptr) {
		atomic_inc(&spi_drv->spi_alloc_cnt);
		BTSPI_DBG(spi_drv,"%s: Allocated Total buffers now : %d Current pointer:%p allocated size:%d\n", __func__, atomic_read(&spi_drv->spi_alloc_cnt), ptr,size);
	}
	else {
		BTSPI_ERR(spi_drv,"%s: Mem alloc failed for size %d\n", __func__, size);
	}
	mutex_unlock(&spi_drv->mem_lock);
	return ptr;
}

/**
 * btspi_kfree: free allocated memory
 * @spi_drv: pointer to main btspi struct
 * @ptr: pointer to allocated memory
 * return: void
 */
void btspi_kfree(struct btspi_priv *spi_drv, void **ptr)
{
	mutex_lock(&spi_drv->mem_lock);
	if (ptr && *ptr) {
		atomic_dec(&spi_drv->spi_alloc_cnt);
		BTSPI_DBG(spi_drv, "%s: Freeing mem %p Remained allocated buffers:%d\n",
			  __func__, *ptr, atomic_read(&spi_drv->spi_alloc_cnt));
		kfree(*ptr);
		*ptr = NULL;
	} else {
		BTSPI_ERR(spi_drv, "%s:BtSpiError Ptr is null. Nothing to free\n",
			  __func__);
	}
	mutex_unlock(&spi_drv->mem_lock);
}

/**
 * btspi_nop_cmd: write NOP to controller
 * @spi_drv: pointer to main btspi struct
 * return: spi write status
 */
static int btspi_nop_cmd(struct btspi_priv *spi_drv)
{
	int ret = -1;
	BTSPI_DBG(spi_drv, "%s: writing NOP cmd\n", __func__);

	/*
	 * nop_cmd_len == 0 means the upper layer has not yet configured the
	 * NOP buffer length via BTSPI_SET_NOP_LEN ioctl.  Silently skip the
	 * NOP write so that wakeup/transfer paths continue to work.
	 */
	if (spi_drv->nop_cmd_len == 0) {
		BTSPI_DBG(spi_drv, "%s: nop_cmd_len=0, skipping NOP\n", __func__);
		return 0;
	}

	if (spi_drv->mem_mngr.nop_cmd_buf == NULL) {
		BTSPI_ERR(spi_drv, "%s: BtSpiError buffer is null\n", __func__);
		return -ENOMEM;
	}

	/*
	 * Use the dedicated NOP transfer/message (spi_xfer_nop / spi_nop_msg)
	 * so that NOP commands never share spi_xfer1/spi_msg1 with other paths
	 * (register reads, CRF reads, IRQ clears, etc.).  This eliminates the
	 * tx_buf/rx_buf/len aliasing that caused silent data corruption when a
	 * NOP was issued concurrently with another SPI operation.
	 *
	 * spi_xfer_nop is a TX-only transfer: rx_buf stays NULL so the SPI
	 * core does not try to DMA into an unallocated receive buffer.
	 */
	spi_drv->spi_xfer_nop.tx_buf  = spi_drv->mem_mngr.nop_cmd_buf;
	spi_drv->spi_xfer_nop.rx_buf  = NULL;
	spi_drv->spi_xfer_nop.len     = spi_drv->nop_cmd_len;
	spi_drv->spi_xfer_nop.speed_hz = spi_drv->spi_max_freq;

	ret = btspi_single_transfer(spi_drv, &spi_drv->spi_nop_msg);
	if (ret < 0)
		BTSPI_ERR(spi_drv,
			"%s:BtSpiError spi write failed = %d(%pe) pm_state=%s pm_usage=%d\n",
			__func__, ret, ERR_PTR(ret),
			btspi_pm_state_str(atomic_read(&spi_drv->pm_state)),
			atomic_read(&spi_drv->dev->power.usage_count));
	return ret;
}

/**
 * btspi_soft_reset: write NOP to controller
 * @spi_drv: pointer to main btspi struct
 * return: spi write status
 */
static int btspi_soft_reset(struct btspi_priv *spi_drv)
{
	struct spi_transfer *xfer;
	int ret;
	u32 addr, val = 0;
	/*
	 * Save the current HCINT_BASE_ADDR before calling
	 * btspi_read_base_context_info().  If the context read fails the
	 * address fields may be left in an inconsistent state, so we fall
	 * back to the value that was valid before the call.
	 */
	u32 saved_hcint_addr = spi_drv->client.HCINT_BASE_ADDR;

	/* Ensure the SPI bus is active before issuing any SPI transfers. */
#ifdef CONFIG_SLEEP
	if (atomic_read(&spi_drv->pm_state) != BTSPI_PM_ACTIVE)
		btspi_wait_for_pm_active(spi_drv);
#endif

	/*
	 * btspi_read_base_context_info() touches spi_drv->mem_mngr buffers
	 * that btspi_reallocate_memory() may free/realloc (on a version or
	 * buffer-size change) and that the IRQ read path also accesses
	 * under read_lock (see btspi_read_context_info's is_irq=true
	 * branch). Take read_lock here so this reset-triggered read can't
	 * race with a concurrent IRQ-driven read/reallocation.
	 */
	mutex_lock(&spi_drv->read_lock);
	ret = btspi_read_base_context_info(spi_drv);
	mutex_unlock(&spi_drv->read_lock);
	if (ret < 0) {
		BTSPI_ERR(spi_drv,
			"%s: Context base info read failed (ret=%d), "
			"using saved HCINT_BASE_ADDR=0x%x for soft reset\n",
			__func__, ret, saved_hcint_addr);
		/*
		 * Detect controller V1 protocol downgrade (dummy_cycle=15).
		 *
		 * Initially the controller uses 15 dummy cycles; after the
		 * SPI_SLAVE_CONFIG_REG write during btspi_controller_init() it
		 * switches to 5 (DUMMY_CYCLE).  If the controller resets back to V1
		 * the dummy count reverts to 15 and never returns to 5 on its own.
		 *
		 * With dummy_cycle=15 the actual context data starts at rxbuf[20]
		 * (= 5 addr/opcode bytes + 15 dummy bytes) instead of the normal
		 * rxbuf[FREAD_TX_SIZE=10].  So rxbuf[20] == SPI_PROTOCOL_V1 (1)
		 * is a reliable indicator that the controller has downgraded.
		 *
		 * Recovery: free + reallocate memory, then re-run the register
		 * read/write sequence from btspi_controller_init() (skipping the
		 * wakeup step which is not needed here).  Writing SPI_SLAVE_CONFIG_REG
		 * resets the dummy cycle back to 5, after which a fresh context-info
		 * read succeeds normally.
		 */
		if (spi_drv->mem_mngr.rx_payload &&
		    spi_drv->mem_mngr.rx_payload[20] == SPI_PROTOCOL_V1) {
			BTSPI_ERR(spi_drv,
				"%s: Controller downgraded to V1 (rxbuf[20]=1, dummy_cycle=15), "
				"re-initializing registers to reset dummy_cycle to 5\n",
				__func__);

			btspi_free_allocated_memory(spi_drv);
			ret = btspi_allocate_memory(spi_drv);
			if (ret < 0) {
				BTSPI_ERR(spi_drv, "%s: Memory re-allocation failed after V1 downgrade\n",
					__func__);
				return ret;
			}

			/*
			 * Re-run the register init sequence (without btspi_wakeup_client).
			 * Writing SPI_SLAVE_CONFIG_REG is the key step that resets the
			 * controller's dummy-cycle count back to 5.
			 */
			btspi_register_xfer(spi_drv, SPI_SLAVE_DEVICE_ID_REG, SPI_REGISTER_READ);
			btspi_register_xfer(spi_drv, SPI_SLAVE_STATUS_REG,    SPI_REGISTER_READ);
			btspi_register_xfer(spi_drv, SPI_SLAVE_CONFIG_REG,    SPI_REGISTER_READ);
			btspi_register_xfer(spi_drv, SPI_SLAVE_CONFIG_REG,    SPI_REGISTER_WRITE);
			btspi_register_xfer(spi_drv, SPI_SLAVE_CONFIG_REG,    SPI_REGISTER_READ);
			btspi_register_xfer(spi_drv, SPI_SLAVE_SANITY_REG,    SPI_REGISTER_READ);

			/* Re-read context info now that dummy_cycle is back to 5 */
			ret = btspi_read_context_info(spi_drv, false);
			if (ret < 0) {
				BTSPI_ERR(spi_drv,
					"%s: Context re-read failed after V1 reinit (ret=%d), "
					"using saved HCINT_BASE_ADDR=0x%x\n",
					__func__, ret, saved_hcint_addr);
				spi_drv->client.HCINT_BASE_ADDR = saved_hcint_addr;
			} else {
				saved_hcint_addr = spi_drv->client.HCINT_BASE_ADDR;
			}
			if (atomic_read(&spi_drv->stale_irq_retry_fail_flag)) {
				atomic_set(&spi_drv->stale_irq_retry_fail_flag, 0);
				return ret;
			}
		} else {
			/*
			 * Not a V1 downgrade. The controller team requires that the
			 * soft-reset write is sent irrespective of whether the context
			 * read succeeded.  Use the saved address so the write goes to
			 * a known-good location.
			 */
			spi_drv->client.HCINT_BASE_ADDR = saved_hcint_addr;
		}
	}

	BTSPI_DBG(spi_drv, "%s", __func__);
	u8 *soft_reset_buf = btspi_kzalloc(spi_drv, IRQ_WRITE_SIZE);

	if (!soft_reset_buf) {
		BTSPI_ERR(spi_drv, "%s:BtSpiError mem alloc failed\n",__func__);
		return -ENOMEM;
	}
	soft_reset_buf[0] = SPI_WRITE_OPCODE;
	addr = cpu_to_be32(spi_drv->client.HCINT_BASE_ADDR);
	memcpy(&soft_reset_buf[1], &addr, ADDR_BYTES);
	val |= SOFT_RESET_IRQ;
	memcpy(&soft_reset_buf[5], &val, sizeof(u32));

	xfer = &spi_drv->spi_xfer1;
	mutex_lock(&spi_drv->xfer1_desc_lock);
	btspi_reinit_xfer(xfer, 1);

	xfer->tx_buf = soft_reset_buf;
	xfer->len = IRQ_WRITE_SIZE;
	xfer->speed_hz = spi_drv->spi_max_freq;
	ret = btspi_single_transfer(spi_drv, &spi_drv->spi_msg1);
	mutex_unlock(&spi_drv->xfer1_desc_lock);
	if (ret < 0) {
		BTSPI_ERR(spi_drv,
			"%s:BtSpiError spi write failed = %d(%pe) pm_state=%s pm_usage=%d\n",
			__func__, ret, ERR_PTR(ret),
			btspi_pm_state_str(atomic_read(&spi_drv->pm_state)),
			atomic_read(&spi_drv->dev->power.usage_count));
		goto end;
	}
	ret = btspi_nop_cmd(spi_drv);
	if (ret < 0) {
		BTSPI_ERR(spi_drv,"%s: NOP failed = %d\n",__func__, ret);
	}
end:
	btspi_kfree(spi_drv, (void **)&soft_reset_buf);
	return ret;
}

static void btspi_reinit_xfer(struct spi_transfer *xfer, int size)
{
	int i;

	for (i = 0; i < size; i++) {
		xfer[i].tx_buf = NULL;
		xfer[i].rx_buf = NULL;
		xfer[i].len = 0;
	}
}

/**
 * prepare_notifiers: prepare HLEN and HCIRQ spi msg
 * @spi_drv: pointer to main btspi struct
 * @xfer: pointer to spi transfer
 * @index: index to spi transfer array to be populated
 * @data_len: payload length
 * return: zero on success, non-zero otherwise
 */
#ifndef CONFIG_SPI_LOOPBACK_ENABLED
static int prepare_notifiers(struct btspi_priv *spi_drv,
						struct spi_transfer *xfer, int index, int data_len)
{
	/* prepare HLEN */
	u8 cmnd = SPI_WRITE_OPCODE;
	u8 *txbuf, *txbuf1;
	u32 val = HOST_IRQ;
	int offset;
	u32 addr;
	if (spi_drv->mem_mngr.notifier_one == NULL ||
	    spi_drv->mem_mngr.notifier_two == NULL) {
		BTSPI_ERR(spi_drv, "%s:BtSpiError buffer is null",__func__);
		return -ENOMEM;
	}
	txbuf = spi_drv->mem_mngr.notifier_one;
	txbuf1 = spi_drv->mem_mngr.notifier_two;
	memcpy(txbuf, &cmnd, sizeof(cmnd));
	offset = sizeof(cmnd);
	addr = spi_drv->client.HBUF_LEN_ADDR;
	addr = cpu_to_be32(addr);
	memcpy(txbuf + offset, &addr, ADDR_BYTES);
	offset += ADDR_BYTES;
	BTSPI_DBG(spi_drv, "%s: hlen = %d\n",__func__, data_len);
	memcpy(txbuf + offset, &data_len, sizeof(u32));
	xfer[index].tx_buf = txbuf;
	xfer[index].speed_hz = spi_drv->spi_max_freq;
	xfer[index].cs_change = 1;
	xfer[index].len = NOTIFIER_WRITE_SIZE;
	index++;
	offset = 0;

	xfer[index].len = IRQ_WRITE_SIZE;

	xfer[index].tx_buf = txbuf1;
	xfer[index].speed_hz = spi_drv->spi_max_freq;
	memcpy(txbuf1, &cmnd, sizeof(cmnd));
	offset = sizeof(cmnd);
	addr = spi_drv->client.HCINT_BASE_ADDR;
	addr = cpu_to_be32(addr);
	memcpy(txbuf1 + offset, &addr, ADDR_BYTES);
	offset += ADDR_BYTES;
	memcpy(txbuf1 + offset, &val, 4);
	return 0;
}

/**
 * btspi_build_transfer_v2: build spi tx msg
 * @spi_drv: pointer to main btspi struct
 * @tx_buf: pointer to tx buffer
 * @rx_buf: pointer to rx buffer
 * @payload_len: payload length
 * @len: total length of tx buffer
 * return: zero on success, non-zero otherwise
 */
 static int btspi_build_transfer_v2(struct btspi_priv *spi_drv,
			u8* tx_buf, u8* rx_buf, int payload_len, int len, bool update_hlen) {
	struct spi_transfer *xfer;
	int ret;

	BTSPI_DBG(spi_drv,"%s\n",__func__);
	mutex_lock(&spi_drv->tx_lock);
	BTSPI_DBG(spi_drv,"%s: len = %d, payload = %d\n",__func__, len, payload_len);

	xfer = &spi_drv->spi_tx_xfer1;
	btspi_reinit_xfer(xfer, 1);
	xfer->tx_buf = tx_buf;
	xfer->rx_buf = rx_buf;
	xfer->len = len;
	xfer->speed_hz = spi_drv->spi_max_freq;
	spi_drv->client.HBUF_LEN = update_hlen?payload_len:0;
#ifdef CONFIG_AGGRESSIVE_SLEEP
	if (spi_drv->sleep_enabled && spi_drv->client_state == ASLEEP && update_hlen && (!gpio_get_value(spi_drv->gpio))) {
		mod_timer(&spi_drv->client_sleep_timer, jiffies + msecs_to_jiffies(CLIENT_WAKE_TIME_OUT));
		btspi_wakeup_sequence(spi_drv);
		if (spi_drv->client_state == AWAKE) {
			BTSPI_DBG(spi_drv, "%s:reset mod timer to 100msec\n",__func__);
			mod_timer(&spi_drv->client_sleep_timer, jiffies + msecs_to_jiffies(SPI_CLIENT_SLEEP_TIME_MS));
		}
		BTSPI_DBG(spi_drv, "%s: After wakeup sequence client state = %d\n",__func__, spi_drv->client_state);
		if (spi_drv->client_state == CLIENT_WAKEUP)
			btspi_nop_cmd(spi_drv);
	} else if (spi_drv->sleep_enabled && update_hlen &&
		(spi_drv->client_state != AWAKE || gpio_get_value(spi_drv->gpio) || spi_drv->context_read_pending)) {
		BTSPI_ERR(spi_drv, "%s: nop reason: client_state=%d(AWAKE=%d) gpio=%d context_read_pending=%d\n",
			__func__, spi_drv->client_state, AWAKE,
			gpio_get_value(spi_drv->gpio), spi_drv->context_read_pending);
		btspi_nop_cmd(spi_drv);
		BTSPI_DBG(spi_drv, "%s: After nop client state = %d\n",__func__, spi_drv->client_state);
	}
#endif
	ret = btspi_single_transfer(spi_drv, &spi_drv->spi_tx_msg1);
	if (ret < 0) {
		BTSPI_ERR(spi_drv,
			"%s:BtSpiError spi write failed = %d(%pe) pm_state=%s pm_usage=%d\n",
			__func__, ret, ERR_PTR(ret),
			btspi_pm_state_str(atomic_read(&spi_drv->pm_state)),
			atomic_read(&spi_drv->dev->power.usage_count));
	}
	mutex_unlock(&spi_drv->tx_lock);
	return ret;
}

/**
 * btspi_build_transfer: build spi tx msg
 * @spi_drv: pointer to main btspi struct
 * @tx_buf: pointer to tx buffer
 * @rx_buf: pointer to rx buffer
 * @payload_len: payload length
 * @len: total length of tx buffer
 * return: zero on success, non-zero otherwise
 */
static int btspi_build_transfer(struct btspi_priv *spi_drv,
			u8* tx_buf, u8* rx_buf, int payload_len, int len, bool update_hlen)
{
	struct spi_transfer xfer[3] = {};
	//struct spi_device *spi;
	struct btspi_user *user = NULL;
	int ret = 0, offset = 0, num_xfer = 0;
	mutex_lock(&spi_drv->tx_lock);
	BTSPI_DBG(spi_drv,"%s: len = %d, payload = %d\n",__func__, len, payload_len);
	xfer[offset].tx_buf = tx_buf;
	xfer[offset].speed_hz = spi_drv->spi_max_freq;
	xfer[offset].cs_change = 1;
	if (rx_buf) {
		xfer[offset].rx_buf = rx_buf;
	}
	xfer[offset].len = len;
	offset++;
	if (spi_drv->write_pending == true) {
		user = &spi_drv->user[user_id];
		BTSPI_DBG(spi_drv,"%s: check sync_wait completion user_id = %d\n",__func__, user_id);
		if (completion_done(&user->sync_wait)) {
			BTSPI_ERR(spi_drv, "%s:BtSpiError sync_wait completed abrubtly!",__func__);
			BUG();
		}
	}
	ret = prepare_notifiers(spi_drv, xfer, offset, payload_len);
	if (ret < 0) {
		BTSPI_ERR(spi_drv, "%s:BtSpiError failed prepare write notifier",__func__);
		mutex_unlock(&spi_drv->tx_lock);
		return ret;
	}
	num_xfer = 3;

	spi_drv->client.HBUF_LEN = update_hlen?payload_len:0;
	BTSPI_DBG(spi_drv, "%s: HBUF_LEN = %d, client_state = %d\n",__func__, spi_drv->client.HBUF_LEN, spi_drv->client_state);
#ifdef CONFIG_AGGRESSIVE_SLEEP
	if (spi_drv->sleep_enabled && spi_drv->client_state == ASLEEP && update_hlen && (!gpio_get_value(spi_drv->gpio))) {
		mod_timer(&spi_drv->client_sleep_timer, jiffies + msecs_to_jiffies(CLIENT_WAKE_TIME_OUT));
		btspi_wakeup_sequence(spi_drv);
		if (spi_drv->client_state == AWAKE) {
			BTSPI_DBG(spi_drv, "%s:reset mod timer to 100msec\n",__func__);
			mod_timer(&spi_drv->client_sleep_timer, jiffies + msecs_to_jiffies(SPI_CLIENT_SLEEP_TIME_MS));
		}
		BTSPI_DBG(spi_drv, "%s: After wakeup sequence client stat = %d\n",__func__, spi_drv->client_state);
		if (spi_drv->client_state == CLIENT_WAKEUP)
			btspi_nop_cmd(spi_drv);
	} else if (spi_drv->sleep_enabled && update_hlen &&
		(spi_drv->client_state != AWAKE || gpio_get_value(spi_drv->gpio) || spi_drv->context_read_pending)) {
		BTSPI_ERR(spi_drv, "%s: nop reason: client_state=%d(AWAKE=%d) gpio=%d context_read_pending=%d\n",
			__func__, spi_drv->client_state, AWAKE,
			gpio_get_value(spi_drv->gpio), spi_drv->context_read_pending);
		btspi_nop_cmd(spi_drv);
		BTSPI_DBG(spi_drv, "%s: After nop client stat = %d\n",__func__, spi_drv->client_state);
	}
#endif
	ret = btspi_multi_transfer(spi_drv, xfer, num_xfer);
	if (ret < 0) {
		BTSPI_ERR(spi_drv,
			"%s:BtSpiError SPI transaction failed = %d(%pe) pm_state=%s pm_usage=%d\n",
			__func__, ret, ERR_PTR(ret),
			btspi_pm_state_str(atomic_read(&spi_drv->pm_state)),
			atomic_read(&spi_drv->dev->power.usage_count));
	}
	mutex_unlock(&spi_drv->tx_lock);
	return ret;
}
#endif

/**
 * btspi_prepare_xfer: prepare multi transfer from host to controller
 * @spi_drv: pointer to main btspi struct
 * @usr_pkt: pointer to btspi_packet
 * @cmd: command type
 * return: zero on success, non-zero otherwise
 */
static int btspi_prepare_xfer(struct btspi_priv *spi_drv,
				struct btspi_packet *usr_pkt, enum cmd_type cmd)
{
	u8 *tx_buf = NULL;
	u8 *rx_buf = NULL;
	u8 cmnd;
	int alloc_size = 0;
	int offset = 0, ret;//, len = 0;
	u32 addr, payload_len;
	if (cmd == USER_WRITE) {
	//	bool peri = false;
		u8 proto_ind = usr_pkt->user_req.proto_ind;
		u8 end_point = usr_pkt->user_req.end_point;

		BTSPI_DBG(spi_drv,"%s: proto_ind = %d; end_point = %d\n",__func__, proto_ind, end_point);

		// decide length
		if (spi_drv->add_header) 
			alloc_size = usr_pkt->user_req.data_len + PROTO_BYTE;
		 else
			alloc_size = usr_pkt->user_req.data_len;
	#if 0
		if (spi_drv->add_header && is_peri_cmd(proto_ind)) {
			alloc_size++;
			peri = true;
		}
	#endif
		payload_len = alloc_size;
		alloc_size += ((alloc_size % DATA_WORD_LEN)?
					DATA_WORD_LEN - (alloc_size % DATA_WORD_LEN) : 0);
		
		// for SPI v2 lenght parameter is word aligned
		if (spi_drv->spi_protocol_ver == SPI_PROTOCOL_V2) {
			payload_len = alloc_size/DATA_WORD_LEN;
			// an extra 4 byte which has len
			alloc_size += REGISTER_LEN; 
		}
		alloc_size += ADDR_BYTES + CMD_SIZE;

		tx_buf = spi_drv->mem_mngr.tx_payload;
	//	memset(tx_buf, 0, alloc_size);

		// Copy Write opcode
		cmnd = SPI_WRITE_OPCODE;
		memcpy(tx_buf + offset, &cmnd, sizeof(cmnd));
		offset += sizeof(cmnd);

		// Copy address
		if (spi_drv->spi_protocol_ver == SPI_PROTOCOL_V2) {
			addr = cpu_to_be32(spi_drv->client.HBUF_LEN_ADDR);
		} else {
			addr = cpu_to_be32(spi_drv->client.HBUF_BASE_ADDR);
		}
		memcpy(tx_buf+offset, &addr, ADDR_BYTES);
		offset += sizeof(addr);
		// SPI V2 need HLEN to be appended
		if (spi_drv->spi_protocol_ver == SPI_PROTOCOL_V2) {
			memcpy(tx_buf+offset, &payload_len, sizeof(u32));
			offset += sizeof(addr);
		}

		if (spi_drv->add_header) {
			memcpy(tx_buf+offset, &proto_ind, PROTO_BYTE);
			offset += PROTO_BYTE;
		}
#if 0
		if (peri) {
			memcpy(tx_buf+offset, &usr_pkt->user_req.end_point, PROTO_BYTE);
			offset += PROTO_BYTE;
		}
#endif
		memcpy(tx_buf+offset, usr_pkt->user_req.data_buf, usr_pkt->user_req.data_len);
#ifdef CONFIG_SPI_LOOPBACK_ENABLED
		spi_stub_driver_process_incoming_cmd(&tx_buf[5], rx_buf, payload_len);
		ret = 0;
#else
		if (spi_drv->spi_protocol_ver == SPI_PROTOCOL_V2) {
			ret = btspi_build_transfer_v2(spi_drv, tx_buf, rx_buf, payload_len, alloc_size, true);
		} else {
			ret = btspi_build_transfer(spi_drv, tx_buf, rx_buf, payload_len, alloc_size, true);
		}
#endif
		return ret;
	}
	return 0;
}

/**
 * btspi_clear_clen: clear clen after successful read
 * @spi_drv: pointer to main btspi struct
 * return: zero on success, non-zero otherwise
 */
#ifndef CONFIG_SPI_LOOPBACK_ENABLED
static int btspi_clear_clen(struct btspi_priv *spi_drv)
{
	struct spi_transfer xfer[2] = {};
	int ret;
	u8 *txbuf, *txbuf1;
	u8 offset = 0;
	u32 addr, val = HOST_IRQ;
	u8 cmd = SPI_WRITE_OPCODE;
	BTSPI_DBG(spi_drv,"%s\n",__func__);
	if (spi_drv->mem_mngr.clen_notifier_one == NULL ||
			spi_drv->mem_mngr.clen_notifier_two == NULL) {
			BTSPI_ERR(spi_drv, "%s: BtSpiError buffer is null\n", __func__);
			return -ENOMEM;
	}
	txbuf = spi_drv->mem_mngr.clen_notifier_one;
	txbuf1 = spi_drv->mem_mngr.clen_notifier_two;
	addr = cpu_to_be32(spi_drv->client.CBUF_LEN_ADDR);
	txbuf[0] = cmd;
	memcpy(txbuf+sizeof(cmd), &addr, ADDR_BYTES);
	txbuf1[0] = cmd;
	offset += sizeof(cmd);
	addr = cpu_to_be32(spi_drv->client.HCINT_BASE_ADDR);
	memcpy(txbuf1+offset, &addr, ADDR_BYTES);
	offset += ADDR_BYTES;
	memcpy(txbuf1+offset, &val, sizeof(u32));
	btspi_reinit_xfer(xfer, 2);
	xfer[0].tx_buf = txbuf;
	xfer[0].len = NOTIFIER_WRITE_SIZE;
	xfer[0].speed_hz = spi_drv->spi_max_freq;
	xfer[0].cs_change = 1;
	xfer[1].tx_buf = txbuf1;
	xfer[1].len = IRQ_WRITE_SIZE;
	xfer[1].speed_hz = spi_drv->spi_max_freq;

	ret = btspi_multi_transfer(spi_drv, xfer, 2);
	if (ret < 0) {
		BTSPI_ERR(spi_drv,
			"%s:BtSpiError spi xfer failed to clear clen = %d(%pe) pm_state=%s pm_usage=%d\n",
			__func__, ret, ERR_PTR(ret),
			btspi_pm_state_str(atomic_read(&spi_drv->pm_state)),
			atomic_read(&spi_drv->dev->power.usage_count));
	}
	return ret;
}
#endif

#if 0
#ifdef CONFIG_AGGRESSIVE_SLEEP
static void btspi_process_aggressive_sleep(struct btspi_priv *spi_drv)
{
	//BTSPI_ERR(spi_drv,"%s\n",__func__);
	if (!timer_pending(&spi_drv->client_sleep_timer)) {
		if (!spi_drv->context_read_pending && spi_drv->client.CBUF_LEN == 0 &&
			!gpio_get_value(spi_drv->gpio) && spi_drv->client_state == AWAKE && !spi_drv->write_pending) {
			BTSPI_DBG(spi_drv, "%s\n",__func__);
			btspi_send_byte_cmd(spi_drv, SLEEP_CMD_BYTE);
		}
	}

}
#endif
#endif

/**
 * btspi_send_byte_cmd: send single byte cmd e.g
 * sleep proto byte to controller
 * @spi_drv: pointer to main btspi struct
 * return: zero on success, non-zero otherwise
 */
#ifdef CONFIG_SLEEP
static int btspi_send_byte_cmd(struct btspi_priv *spi_drv, int cmd)
{
	u32 addr;
	u8 *txbuf;
	int ret, index = 0;
	BTSPI_DBG(spi_drv,"%s",__func__);
	if (spi_drv->client_state == ASLEEP) {
		return 1;
	}
#ifdef CONFIG_AGGRESSIVE_SLEEP
	if (!spi_drv->sleep_enabled && (cmd == SLEEP_CMD_BYTE)) {
		BTSPI_DBG(spi_drv,"%s: sleep disabled by app",__func__);
		return -2;
	}
#endif
	if (spi_drv->mem_mngr.single_byte_cmd_buf == NULL) {
		BTSPI_ERR(spi_drv, "%s: BtSpiError buffer is null\n", __func__);
		return -ENOMEM;
	}
	if (spi_drv->spi_protocol_ver == SPI_PROTOCOL_V2) {
		addr = cpu_to_be32(spi_drv->client.HBUF_LEN_ADDR);
	} else {
		addr = cpu_to_be32(spi_drv->client.HBUF_BASE_ADDR);
	}
	txbuf = spi_drv->mem_mngr.single_byte_cmd_buf;
	txbuf[index] = SPI_WRITE_OPCODE;
	index = 1;
	// copy address
	memcpy(&txbuf[index], &addr, ADDR_BYTES);
	index += ADDR_BYTES;
	if (spi_drv->spi_protocol_ver == SPI_PROTOCOL_V2) {
		u32 len = 1;
		memcpy(&txbuf[index], &len, 4);
		index += 4;
	}
	
	txbuf[index] = cmd;
	if (cmd == SLEEP_CMD_BYTE) {
		spi_drv->client_state = ASLEEP;
	}
	if (spi_drv->spi_protocol_ver == SPI_PROTOCOL_V2) {
		 ret = btspi_build_transfer_v2(spi_drv, txbuf, NULL, 1, SPI_V2_SINGLE_BUF_LEN, cmd != SLEEP_CMD_BYTE);
	} else {
		ret = btspi_build_transfer(spi_drv, txbuf, NULL, 1, IRQ_WRITE_SIZE, false);
	}
	return ret;
}
#endif

/**
 * btspi_read_len:read len from controller
 * @spi_drv: pointer to main btspi struct
 * return: zero on success, non-zero otherwise
 */
static int btspi_read_len(struct btspi_priv *spi_drv)
{
	struct spi_transfer *xfer;
	int ret;
	u8 index;
	u32 addr;
	BTSPI_DBG(spi_drv,"%s\n",__func__);
	u8 *clen_rx_buf, *clen_tx_buf;
	if (spi_drv->mem_mngr.len_tx_buf == NULL ||
			spi_drv->mem_mngr.len_rx_buf == NULL) {
			ret = -ENOMEM;
			BTSPI_ERR(spi_drv, "%s:BtSpiError buffer is null\n",__func__);
			goto err;
	}
	//memset(spi_drv->mem_mngr.len_tx_buf, 0, FREAD_TX_SIZE + (2* FREAD_RX_SIZE));
	//memset(spi_drv->mem_mngr.len_rx_buf, 0, FREAD_TX_SIZE + (2* FREAD_RX_SIZE));
	clen_rx_buf = spi_drv->mem_mngr.len_rx_buf;
	clen_tx_buf =  spi_drv->mem_mngr.len_tx_buf;
	xfer = &spi_drv->spi_xfer1;
	mutex_lock(&spi_drv->xfer1_desc_lock);
	btspi_reinit_xfer(xfer, 1);
	xfer->tx_buf = clen_tx_buf;
	xfer->rx_buf = clen_rx_buf;
	clen_tx_buf[0] = SPI_FREAD_OPCODE;
	addr = spi_drv->client.CBUF_LEN_ADDR;
	addr = cpu_to_be32(addr);
	memcpy(&clen_tx_buf[1], &addr, ADDR_BYTES);
	xfer->len = FREAD_TX_SIZE + (2* FREAD_RX_SIZE);
	xfer->speed_hz = spi_drv->spi_max_freq;
	ret = btspi_single_transfer(spi_drv, &spi_drv->spi_msg1);
	mutex_unlock(&spi_drv->xfer1_desc_lock);
	BTSPI_DBG(spi_drv,"%s: spi xfer returned\n",__func__);
	if (ret < 0) {
		BTSPI_ERR(spi_drv,
			"%s:BtSpiError spi xfer failed = %d(%pe) pm_state=%s pm_usage=%d\n",
			__func__, ret, ERR_PTR(ret),
			btspi_pm_state_str(atomic_read(&spi_drv->pm_state)),
			atomic_read(&spi_drv->dev->power.usage_count));
		goto err;
	}
	index = FREAD_TX_SIZE;
	spi_drv->client.CBUF_LEN = ((clen_rx_buf[index + 3]) << 24 |
								(clen_rx_buf[index + 2]) << 16 |
								(clen_rx_buf[index + 1]) << 8 |
								clen_rx_buf[index]);
	spi_drv->client.HBUF_LEN = ((clen_rx_buf[index + 7]) << 24 |
								(clen_rx_buf[index + 6]) << 16 |
								(clen_rx_buf[index + 5]) << 8 |
								clen_rx_buf[index+4]);
	BTSPI_DBG(spi_drv,"%s: CLEN = %d, HLEN = %d\n",__func__, spi_drv->client.CBUF_LEN, spi_drv->client.HBUF_LEN);
	if ((spi_drv->client.CBUF_LEN >= CONTEXT_BUF_SIZE) ||
		(spi_drv->client.HBUF_LEN >= CONTEXT_BUF_SIZE)) {
		BTSPI_ERR(spi_drv,"%s: Incorrect clen or hlen from controller \n",__func__);
		ret = -EINVAL;
	}
err:
	return ret;
}

/**
 * btspi_clear_irq: clear client to host irq
 * @spi_drv: pointer to main btspi struct
 * return: zero on success, non-zero otherwise
 */
static int btspi_clear_irq(struct btspi_priv *spi_drv)
{
	struct spi_transfer *xfer;
	int ret;
	u32 addr;
	bool local_alloc = false;
	BTSPI_DBG(spi_drv,"%s\n",__func__);

	if (!spi_drv->client_irq_buf) {
		spi_drv->client_irq_buf = btspi_kzalloc(spi_drv, IRQ_WRITE_SIZE);
		if (!spi_drv->client_irq_buf) {
			BTSPI_ERR(spi_drv, "%s:BtSpiError mem alloc failed\n",__func__);
			return -ENOMEM;
		}
		local_alloc = true;
	}
	//memset(spi_drv->client_irq_buf, 0, IRQ_WRITE_SIZE);
	spi_drv->client_irq_buf[0] = SPI_WRITE_OPCODE;
	addr = spi_drv->client.CHINT_BASE_ADDR;
	addr = cpu_to_be32(addr);
	memcpy(&spi_drv->client_irq_buf[1], &addr, ADDR_BYTES);

	xfer = &spi_drv->spi_xfer1;
	mutex_lock(&spi_drv->xfer1_desc_lock);
	btspi_reinit_xfer(xfer, 1);
	xfer->tx_buf = spi_drv->client_irq_buf;
	xfer->len = IRQ_WRITE_SIZE;
	xfer->speed_hz = spi_drv->spi_max_freq;

	ret = btspi_single_transfer(spi_drv, &spi_drv->spi_msg1);
	mutex_unlock(&spi_drv->xfer1_desc_lock);
	BTSPI_DBG(spi_drv,"%s spi xfer returned\n",__func__);
	if (ret < 0) {
		BTSPI_ERR(spi_drv,
			"%s:BtSpiError spi xfer failed = %d(%pe) pm_state=%s pm_usage=%d\n",
			__func__, ret, ERR_PTR(ret),
			btspi_pm_state_str(atomic_read(&spi_drv->pm_state)),
			atomic_read(&spi_drv->dev->power.usage_count));
	}
	if (local_alloc)
		btspi_kfree(spi_drv, (void **)&spi_drv->client_irq_buf);
	return ret;

}

/**
 * btspi_wakeup_client: wake up controller
 * @spi_drv: pointer to main btspi struct
 * return: zero on success, non-zero otherwise
 */
static int btspi_wakeup_client(struct btspi_priv *spi_drv, int retry)
{
	int i,ret = 0;
	BTSPI_INFO(spi_drv, "%s\n",__func__);
	if (spi_drv->client_init && spi_drv->client_state != ASLEEP) {
		BTSPI_DBG(spi_drv,"%s: client is not asleep, bailing\n",__func__);
		return -EIO;
	}
	spi_drv->client_state = AWAKE_PENDING;
	for (i = 0; i < retry; i++) {
	//Write NOP and wait for interrupt
		BTSPI_DBG(spi_drv, "%s: writing NOP cmd: try = %d",__func__, i);
		reinit_completion(&spi_drv->wake_wait);
		ret = btspi_nop_cmd(spi_drv);
		if (ret < 0) {
			BTSPI_ERR(spi_drv,
				"%s:BtSpiError spi write failed = %d(%pe) pm_state=%s pm_usage=%d\n",
				__func__, ret, ERR_PTR(ret),
				btspi_pm_state_str(atomic_read(&spi_drv->pm_state)),
				atomic_read(&spi_drv->dev->power.usage_count));
			return ret;
		}
		if (spi_drv->client_state == AWAKE_PENDING) {
			ret = wait_for_completion_timeout(&spi_drv->wake_wait, msecs_to_jiffies(NOP_XFER_TIMEOUT));
		}
		if (ret >= 0 && spi_drv->client_state == AWAKE) {
			BTSPI_DBG(spi_drv, "%s: client awake\n",__func__);
			ret = btspi_nop_cmd(spi_drv);
			break;
		}
		if (!spi_drv->client_init && ((i + 1) % SANITY_CHECK_ITERATION == 0) &&
			spi_drv->client_state != AWAKE) {
			ret = btspi_register_xfer(spi_drv, SPI_SLAVE_SANITY_REG, SPI_REGISTER_READ);
			if (ret == 0) {
				spi_drv->client_state = AWAKE;
				break;
			}
		}
	}
	if (spi_drv->client_state != AWAKE) {
		ret = btspi_register_xfer(spi_drv, SPI_SLAVE_SANITY_REG, SPI_REGISTER_READ);
		if (ret < 0) {
			BTSPI_ERR(spi_drv, "%s:BtSpiError Controller is in bad state or not powered on: %d\n",__func__, ret);
			spi_drv->client_state = ASLEEP;
			ret = -ENODEV;
		}
	}
	return ret;
}

/**
 * __btspi_read_msg: read client data from controller
 * @spi_drv: pointer to main btspi struct
 * return: zero on success, non-zero otherwise
 */
static int __btspi_read_msg(struct btspi_priv *spi_drv)
{
	int i, read, ret = 0, index = 0;
	u8 cmd = SPI_FREAD_OPCODE;
	u32 len, rx_len;
#ifdef CONFIG_SPI_LOOPBACK_ENABLED
	u8 length = 0;
#endif
	if (spi_drv == NULL) {
		BTSPI_ERR(spi_drv,"%s: spi_drv is null or released\n",__func__);
		return -EINVAL;
	}
	read = spi_drv->usr_cnt;
	for (i = 0; i < MAX_DEV; i++) {
		if (spi_drv->user[i].is_active) { /*spi_drv->user[i].fifo_full*/
			spi_drv->user[i].fifo_full =
				(kfifo_len(&spi_drv->user[i].user_fifo) == MAX_CLIENT_PKTS);
			if (spi_drv->user[i].fifo_full) read--;
		}
	}
	BTSPI_DBG(spi_drv, "%s: active clients total=%d available=%d\n",
		  __func__, spi_drv->usr_cnt, read);
	if (read > 0) {
		//fifo available to read
		u8 *tx_buf, *rx_buf;
		struct spi_transfer *xfer;
		u32 addr;
		if (spi_drv->mem_mngr.rx_cmd_buf == NULL ||
				spi_drv->mem_mngr.rx_payload == NULL) {
				BTSPI_ERR(spi_drv, "%s:BtSpiError buffer is null\n",__func__);
				return -ENOMEM;
		}
		rx_buf = spi_drv->mem_mngr.rx_payload;
		tx_buf = spi_drv->mem_mngr.rx_cmd_buf;

	//memset(rx_buf, 0, spi_drv->client.CBUF_SIZE + FREAD_TX_SIZE);
		//memset(tx_buf, 0, spi_drv->client.CBUF_SIZE + FREAD_TX_SIZE);

		memcpy(tx_buf, &cmd, sizeof(cmd));
		index += sizeof(cmd);
		addr = cpu_to_be32(spi_drv->client.CBUF_BASE_ADDR);
		memcpy(tx_buf+index, &addr, ADDR_BYTES);
		index += ADDR_BYTES;

#ifdef CONFIG_SPI_LOOPBACK_ENABLED
		length = spi_stub_driver_read(tx_buf, rx_buf);
		BTSPI_INFO(spi_drv,"%s: read complete; length = %d\n", __func__, length);
		goto loop_back;
#endif

		xfer = &spi_drv->spi_xfer1;
		mutex_lock(&spi_drv->xfer1_desc_lock);
		btspi_reinit_xfer(xfer, 1);
		xfer->tx_buf = tx_buf;
		xfer->rx_buf = rx_buf;
		xfer->speed_hz = spi_drv->spi_max_freq;
		if (spi_drv->spi_protocol_ver == SPI_PROTOCOL_V2) {
			len = FREAD_TX_SIZE + (spi_drv->client.CBUF_LEN * DATA_WORD_LEN);
			rx_len = (spi_drv->client.CBUF_LEN * DATA_WORD_LEN);
			spi_drv->client.CBUF_LEN = 0;
		} else {
			len = FREAD_TX_SIZE + spi_drv->client.CBUF_LEN;
			rx_len = spi_drv->client.CBUF_LEN;
		}
		xfer->len = len;
		ret = btspi_single_transfer(spi_drv, &spi_drv->spi_msg1);
		mutex_unlock(&spi_drv->xfer1_desc_lock);
		if (ret < 0) {
			BTSPI_ERR(spi_drv,
				"%s:BtSpiError spi xfer failed = %d(%pe) pm_state=%s pm_usage=%d\n",
				__func__, ret, ERR_PTR(ret),
				btspi_pm_state_str(atomic_read(&spi_drv->pm_state)),
				atomic_read(&spi_drv->dev->power.usage_count));
			return ret;
		}
#ifdef CONFIG_SPI_LOOPBACK_ENABLED
loop_back:
		index = 0;
#endif
		index = FREAD_TX_SIZE;
		BTSPI_INFO(spi_drv,"%s: data valid, 1st = %x, 2nd = %x\n", __func__, rx_buf[index], rx_buf[index+1]);
		if(is_rx_data_valid(&rx_buf[index])) {
			int usr = 1;
			BTSPI_INFO(spi_drv,"%s: data valid, usr = %d\n", __func__, usr);
			if (spi_drv->user[usr].fifo_full) {
				BTSPI_INFO(spi_drv,"%s: host buffer full, dont clear CBUF LEN\n", __func__);
				spi_drv->user[usr].read_pending = true;
			} else {
#ifdef CONFIG_SPI_LOOPBACK_ENABLED
				btspi_parse_and_enqueue(spi_drv, rx_buf, length);
				spi_drv->client.CBUF_LEN = 0;
#else
				btspi_parse_and_enqueue(spi_drv, rx_buf, rx_len);
				if (spi_drv->spi_protocol_ver == SPI_PROTOCOL_V1) {
					ret = btspi_clear_clen(spi_drv);
					if(ret < 0) {
						BTSPI_ERR(spi_drv,"%s: spi xfer to clear clen failed\n",__func__);
					} else {
						spi_drv->client.CBUF_LEN = 0;
					}
				}
#endif
				spi_drv->read_pending =  false;
			}
		} else {
			BTSPI_ERR(spi_drv, "%s:BtSpiError invalid data\n",__func__);
			spi_drv->read_pending = false;
		}
	} else {
		BTSPI_ERR(spi_drv, "%s:BtSpiError No active client, bailing\n",__func__);
		/*
		 * If we have active users but read == 0, it means all users are backpressured
		 * (all FIFOs full). Keep spi_drv->read_pending = true so the BH does not spam
		 * context reads. If truly no users (usr_cnt == 0), drop data and clear it.
		 *
		 * Also set per-user read_pending for every active user whose FIFO is full.
		 * Without this, btspi_read() never calls queue_work() to schedule the recovery
		 * read: it only checks usr->read_pending (not spi_drv->read_pending), so the
		 * SoC data stays stuck in CBUF and spi_drv->read_pending is never cleared,
		 * causing the BH to skip all subsequent context reads indefinitely.
		 */
		if (spi_drv->usr_cnt > 0) {
			spi_drv->read_pending = true;
			for (i = 0; i < MAX_DEV; i++) {
				if (spi_drv->user[i].is_active &&
				    spi_drv->user[i].fifo_full)
					spi_drv->user[i].read_pending = true;
			}
		} else {
			spi_drv->read_pending = false;
		}
	}
	BTSPI_DBG(spi_drv,"%s: return\n",__func__);
	return ret;
}

/**
 * btspi_handle_read: workqueue handler for FIFO-full recovery reads
 * @work: pointer to work_struct embedded in btspi_priv
 */
static void btspi_handle_read(struct work_struct *work)
{
	struct btspi_priv *spi_drv = container_of(work, struct btspi_priv, read_msg);
	int ret = 0;

	BTSPI_DBG(spi_drv, "%s: Enter\n", __func__);
	if (!spi_drv->usr_cnt) {
		BTSPI_ERR(spi_drv, "%s: no user, clear CLEN\n", __func__);
		if (spi_drv->client.CBUF_LEN > 0) {
			btspi_clear_clen(spi_drv);
			return;
		}
	}
	mutex_lock(&spi_drv->read_lock);
	if (spi_drv->client.CBUF_LEN > 0) {
		spi_drv->read_pending = true;
		ret = __btspi_read_msg(spi_drv);
		BTSPI_INFO(spi_drv, "%s: read complete\n", __func__);
		if (ret < 0)
			BTSPI_ERR(spi_drv, "%s:BtSpiError failed\n", __func__);
	} else {
		/*
		 * CBUF_LEN is 0: the SoC has no data to read. Clear spi_drv->read_pending
		 * so the BH is not stuck skipping context reads indefinitely. Without this,
		 * if the SoC clears its buffer between the FIFO-full event and this recovery
		 * handler running, read_pending stays true and the BH never processes new IRQs.
		 */
		BTSPI_DBG(spi_drv, "%s: CBUF LEN cleared, clearing read_pending\n", __func__);
		spi_drv->read_pending = false;
	}
	mutex_unlock(&spi_drv->read_lock);
#ifdef CONFIG_AGGRESSIVE_SLEEP
	if (spi_drv->sleep_enabled) {
		mod_timer(&spi_drv->client_sleep_timer,
			jiffies + msecs_to_jiffies(CLIENT_WAKE_TIME_OUT));
	}
#endif
	BTSPI_DBG(spi_drv, "%s: Exit\n", __func__);
}

/**
 * __btspi_send_msg: process tx queue and send to controller
 * @spi_drv: pointer to main btspi struct
 * @usr: pointer to user request
 * return: zero if success, non-zer otherwise
 */
static int __btspi_send_msg(struct btspi_priv *spi_drv, struct btspi_user **usr)
{
	int ret = 0;
	int len = 0;
	struct btspi_packet *user_pkt,*user_pkt_temp;
	bool empty;
	//struct client_info client = spi_drv->client;

	spin_lock(&spi_drv->tx_list_lock);
	empty = list_empty(&spi_drv->tx_list);
	spin_unlock(&spi_drv->tx_list_lock);
	if (empty) {
		BTSPI_ERR(spi_drv,"%s: no tx pending\n",__func__);
		return -ENODATA;

	}
	mutex_lock(&spi_drv->read_lock);
	len = spi_drv->client.HBUF_LEN;
	mutex_unlock(&spi_drv->read_lock);
#ifdef CONFIG_AGGRESSIVE_SLEEP
	if (spi_drv->sleep_enabled)
		mod_timer(&spi_drv->client_sleep_timer, jiffies + msecs_to_jiffies(SPI_CLIENT_SLEEP_TIME_MS));
#endif
	if (len != 0) {
		unsigned long timeout = 0, xfer_timeout = 0;
		reinit_completion(&spi_drv->buff_wait);
		xfer_timeout = msecs_to_jiffies(SPI_IRQ_TIMEOUT);
		BTSPI_DBG(spi_drv,"%s: waiting for oob\n",__func__);
		spi_drv->wait_to_notify = true;
		timeout = wait_for_completion_interruptible_timeout(&spi_drv->buff_wait, xfer_timeout);

		/* Acquire irq_lock before clearing flag to sync with BH PM logic */
		mutex_lock(&spi_drv->irq_lock);

		if (timeout <= 0 && spi_drv->client.HBUF_LEN != 0) {
			if (spi_drv->do_ssr) {
				/* Clear wait_to_notify before dropping lock to keep PM logic consistent */
				spi_drv->wait_to_notify = false;
				BTSPI_ERR(spi_drv,"%s: couldnt get buffer free, HBUF_LEN is non-zero >> Doing force crash\n",
					__func__);
			} else {
				/* Clear wait_to_notify BEFORE releasing lock to prevent BH race */
				spi_drv->wait_to_notify = false;
				BTSPI_ERR(spi_drv,"%s: couldnt get buffer free in time\n",__func__);
				list_for_each_entry_safe(user_pkt, user_pkt_temp, &spi_drv->tx_list, list) {
					*usr = &spi_drv->user[user_pkt->id];
				}
				mutex_unlock(&spi_drv->irq_lock);
				return -EBUSY;
			}
		} else {
			/* Normal path: clear wait_to_notify while still under irq_lock */
			spi_drv->wait_to_notify = false;
		}
	} else {
		mutex_lock(&spi_drv->irq_lock);
	}

	len = spi_drv->client.HBUF_LEN;
	BTSPI_DBG(spi_drv,"%s: Read len again %d\n",__func__, len);
	if ((len == 0 && !spi_drv->write_pending) || (len != 0 && spi_drv->do_ssr)) {
		bool found = false;
		list_for_each_entry_safe(user_pkt, user_pkt_temp, &spi_drv->tx_list, list) {
			BTSPI_DBG(spi_drv,"%s user id = %d\n",__func__, user_pkt->id);
			//mutex_lock(&spi_drv->xfer_lock);
			found = true;
			spi_drv->write_pending = true;
			user_id = user_pkt->id;
			ret = btspi_prepare_xfer(spi_drv, user_pkt, USER_WRITE);
			spi_drv->write_pending = false;
			*usr = &spi_drv->user[user_id];
			//mutex_unlock(&spi_drv->xfer_lock);
		}
		spi_drv->do_ssr = false;
		if (!found) {
			BTSPI_ERR(spi_drv,"%s: tx_list empty at iteration, writer gone\n",__func__);
			ret = -ENODATA;
		}
	} else {
		bool found = false;
		BTSPI_ERR(spi_drv,"%s: host buffer not available or write pending, wait for oob\n",__func__);
		list_for_each_entry_safe(user_pkt, user_pkt_temp, &spi_drv->tx_list, list) {
			found = true;
			*usr = &spi_drv->user[user_pkt->id];
		}
		ret = found ? -EBUSY : -ENODATA;
	}
	mutex_unlock(&spi_drv->irq_lock);
	return ret;
}

#ifdef CONFIG_SLEEP
/**
 * btspi_wait_for_pm_active: poll until pm_state reaches BTSPI_PM_ACTIVE or
 * BTSPI_PM_ACTIVE_WAIT_MS elapses.  Caller must check pm_state != ACTIVE
 * before calling to avoid the overhead of this function when not needed.
 * @spi_drv: pointer to main btspi struct
 * return: time waited in milliseconds
 */
static u32 btspi_wait_for_pm_active(struct btspi_priv *spi_drv)
{
	unsigned long pm_wait_start = jiffies;
	u32 waited_ms;

	while (atomic_read(&spi_drv->pm_state) != BTSPI_PM_ACTIVE &&
	       time_before(jiffies,
			   pm_wait_start + msecs_to_jiffies(BTSPI_PM_ACTIVE_WAIT_MS))) {
		usleep_range(1000, 2000);
	}
	waited_ms = jiffies_to_msecs(jiffies - pm_wait_start);
	BTSPI_ERR(spi_drv,
		"%s: pm_state=%s pm_active_wait_ms=%u pm_usage=%d\n",
		__func__,
		btspi_pm_state_str(atomic_read(&spi_drv->pm_state)),
		waited_ms,
		atomic_read(&spi_drv->dev->power.usage_count));
	return waited_ms;
}
#endif

/**
 * btspi_send_msg: kthread work function write thread
 * @work: pointer to kthread work struct
 */
static void btspi_send_msg(struct kthread_work *work)
{
	struct btspi_priv *spi_drv = container_of(work, struct btspi_priv, send_msg);
	int ret = 0;
	struct btspi_user *usr = NULL;
	BTSPI_DBG(spi_drv, "%s: Enter \n",__func__);
	if (spi_drv == NULL || !spi_drv->client_init) {
		BTSPI_ERR(spi_drv, "%s:BtSpiError spi_drv is null or released\n",__func__);
		return;
	}

	/* If not PM ACTIVE, wait up to BTSPI_PM_ACTIVE_WAIT_MS before sending. */
#ifdef CONFIG_SLEEP
	if (atomic_read(&spi_drv->pm_state) != BTSPI_PM_ACTIVE)
		spi_drv->send_msg_pm_wait_ms = btspi_wait_for_pm_active(spi_drv);
#endif

	/* If controller is still asleep (resume wakeup may have failed),
	 * retry wakeup here. On failure report -ENODEV to the write() caller.
	 */
#ifdef CONFIG_SLEEP
	if (spi_drv->sleep_enabled && spi_drv->client_state == ASLEEP) {
		struct btspi_packet *user_pkt, *user_pkt_temp;

		BTSPI_ERR(spi_drv, "%s: client asleep at TX, retrying wakeup\n", __func__);
		btspi_wakeup_sequence(spi_drv);

		if (spi_drv->client_state == ASLEEP) {
			BTSPI_ERR(spi_drv, "%s:BtSpiError wakeup failed, aborting TX\n", __func__);
			atomic_set(&spi_drv->soc_err_code, BTSPI_ERR_SOC_WAKEUP_FAILED);
			spin_lock(&spi_drv->tx_list_lock);
			list_for_each_entry_safe(user_pkt, user_pkt_temp,
						 &spi_drv->tx_list, list)
			usr = &spi_drv->user[user_pkt->id];
			spin_unlock(&spi_drv->tx_list_lock);
			if (usr)
				complete(&usr->sync_wait);
			else
				BTSPI_ERR(spi_drv, "%s: stale work, writer gone\n", __func__);
			return;
		}
		BTSPI_ERR(spi_drv, "%s: wakeup retry succeeded\n", __func__);
		atomic_set(&spi_drv->soc_err_code, BTSPI_ERR_NONE);
	}
#endif

	ret = __btspi_send_msg(spi_drv, &usr);
	if (ret == 0) {
		BTSPI_DBG(spi_drv, "%s: Sync wait completed\n",__func__);
	} else if (ret < 0) {
		BTSPI_ERR(spi_drv, "%s:BtSpiError failed \n",__func__);
		atomic_set(&spi_drv->write_err_code, ret);
	}
	if (usr) {
		complete(&usr->sync_wait);
	} else {
		BTSPI_ERR(spi_drv, "%s: stale work, writer already gone\n",
			  __func__);
	}
	BTSPI_DBG(spi_drv, "%s: Exit\n",__func__);
}

static void btspi_free_allocated_memory(struct btspi_priv *spi_drv)
{
	btspi_kfree(spi_drv, (void **)&spi_drv->mem_mngr.len_rx_buf);
	btspi_kfree(spi_drv, (void **)&spi_drv->mem_mngr.len_tx_buf);
	btspi_kfree(spi_drv, (void **)&spi_drv->mem_mngr.nop_cmd_buf);
	btspi_kfree(spi_drv, (void **)&spi_drv->mem_mngr.notifier_one);
	btspi_kfree(spi_drv, (void **)&spi_drv->mem_mngr.notifier_two);
	btspi_kfree(spi_drv, (void **)&spi_drv->mem_mngr.register_rx_buf);
	btspi_kfree(spi_drv, (void **)&spi_drv->mem_mngr.register_tx_buf);
	btspi_kfree(spi_drv, (void **)&spi_drv->mem_mngr.rx_cmd_buf);
	btspi_kfree(spi_drv, (void **)&spi_drv->mem_mngr.rx_payload);
	btspi_kfree(spi_drv, (void **)&spi_drv->mem_mngr.single_byte_cmd_buf);
	btspi_kfree(spi_drv, (void **)&spi_drv->mem_mngr.tx_payload);
	btspi_kfree(spi_drv, (void **)&spi_drv->mem_mngr.clen_notifier_one);
	btspi_kfree(spi_drv, (void **)&spi_drv->mem_mngr.clen_notifier_two);
}

static int btspi_allocate_memory(struct btspi_priv *spi_drv)
{
	int ret = 0;
	BTSPI_DBG(spi_drv, "%s\n",__func__);
	spi_drv->mem_mngr.tx_payload = btspi_kzalloc(spi_drv, CONTEXT_BUF_SIZE);
	if (!spi_drv->mem_mngr.tx_payload) {
		BTSPI_ERR(spi_drv, "%s:BtSpiErrortx_payload failed\n",__func__);
		ret = -ENOMEM;
		goto err;
	}
	spi_drv->mem_mngr.rx_payload = btspi_kzalloc(spi_drv, CONTEXT_BUF_SIZE + FREAD_TX_SIZE);
	if (!spi_drv->mem_mngr.rx_payload) {
		BTSPI_ERR(spi_drv, "%s:BtSpiErrorrx_payload failed\n",__func__);
		ret = -ENOMEM;
		goto err;
	}

	spi_drv->mem_mngr.notifier_one = btspi_kzalloc(spi_drv, NOTIFIER_WRITE_SIZE);
	if (!spi_drv->mem_mngr.notifier_one) {
		BTSPI_ERR(spi_drv, "%s:BtSpiErrornotifier_one failed\n",__func__);
		ret = -ENOMEM;
		goto err;

	}

	spi_drv->mem_mngr.notifier_two = btspi_kzalloc(spi_drv, NOTIFIER_WRITE_SIZE);
	if (!spi_drv->mem_mngr.notifier_two) {
		BTSPI_ERR(spi_drv, "%s:BtSpiErrornotifier_two failed\n",__func__);
		ret = -ENOMEM;
		goto err;

	}

	spi_drv->mem_mngr.nop_cmd_buf = btspi_kzalloc(spi_drv, NOP_CMD_LEN);
	if (!spi_drv->mem_mngr.nop_cmd_buf) {;
		BTSPI_ERR(spi_drv, "%s:BtSpiErrornop_cmd_buf failed\n",__func__);
		ret = -ENOMEM;
		goto err;

	}

	spi_drv->mem_mngr.single_byte_cmd_buf = btspi_kzalloc(spi_drv, NOTIFIER_WRITE_SIZE);
	if (!spi_drv->mem_mngr.single_byte_cmd_buf) {
		BTSPI_DBG(spi_drv, "%s:single_byte_cmd_buf failed\n",__func__);
		ret = -ENOMEM;
		goto err;

	}

	spi_drv->mem_mngr.rx_cmd_buf = btspi_kzalloc(spi_drv, CONTEXT_BUF_SIZE + FREAD_TX_SIZE);
	if (!spi_drv->mem_mngr.rx_cmd_buf) {
		BTSPI_ERR(spi_drv, "%s:BtSpiErrorrx_cmd_buf failed\n",__func__);
		ret = -ENOMEM;
		goto err;

	}

	spi_drv->mem_mngr.len_tx_buf = btspi_kzalloc(spi_drv,(FREAD_TX_SIZE + (2* FREAD_RX_SIZE)));
	if (!spi_drv->mem_mngr.len_tx_buf) {
		BTSPI_ERR(spi_drv, "%s:BtSpiErrorlen_tx_buf failed\n",__func__);
		ret = -ENOMEM;
		goto err;

	}

	spi_drv->mem_mngr.len_rx_buf = btspi_kzalloc(spi_drv, (FREAD_TX_SIZE + (2* FREAD_RX_SIZE)));
	if (!spi_drv->mem_mngr.len_rx_buf) {
		BTSPI_ERR(spi_drv, "%s:BtSpiErrorlen_rx_buf failed\n",__func__);
		ret = -ENOMEM;
		goto err;

	}

	spi_drv->mem_mngr.register_tx_buf = btspi_kzalloc(spi_drv, REG_TX_SIZE);
	if (!spi_drv->mem_mngr.register_tx_buf) {
		BTSPI_ERR(spi_drv, "%s:BtSpiErrorregister_tx_buf failed\n",__func__);
		ret = -ENOMEM;
		goto err;
	}
	spi_drv->mem_mngr.register_rx_buf = btspi_kzalloc(spi_drv, REG_RX_SIZE);
	if (!spi_drv->mem_mngr.register_rx_buf) {
		BTSPI_ERR(spi_drv, "%s:BtSpiErrorregister_rx_buf failed\n",__func__);
		ret = -ENOMEM;
		goto err;
	}
	spi_drv->mem_mngr.clen_notifier_one = btspi_kzalloc(spi_drv, NOTIFIER_WRITE_SIZE);
	if (!spi_drv->mem_mngr.clen_notifier_one) {
		BTSPI_ERR(spi_drv, "%s:BtSpiErrorclen_notifier_one failed\n",__func__);
		ret = -ENOMEM;
		goto err;

	}
	spi_drv->mem_mngr.clen_notifier_two = btspi_kzalloc(spi_drv, NOTIFIER_WRITE_SIZE);
	if (!spi_drv->mem_mngr.clen_notifier_two) {
		BTSPI_ERR(spi_drv, "%s:BtSpiErrorclen_notifer_two failed\n",__func__);
		ret = -ENOMEM;
		goto err;

	}
err:
	if (ret < 0) {
		btspi_free_allocated_memory(spi_drv);
	}
	return ret;
}

static int btspi_reallocate_memory(struct btspi_priv *spi_drv)
{
	int ret = 0;
	int tx_payload_len;
	int rx_payload_len;
	int notifier_size;
	int clen_read_len;

	BTSPI_ERR(spi_drv, "%s\n",__func__);

	btspi_kfree(spi_drv, (void **)&spi_drv->mem_mngr.tx_payload );
	btspi_kfree(spi_drv, (void **)&spi_drv->mem_mngr.rx_payload );
	btspi_kfree(spi_drv, (void **)&spi_drv->mem_mngr.rx_cmd_buf);
	btspi_kfree(spi_drv, (void **)&spi_drv->mem_mngr.single_byte_cmd_buf);
	btspi_kfree(spi_drv, (void **)&spi_drv->mem_mngr.len_rx_buf);
	btspi_kfree(spi_drv, (void **)&spi_drv->mem_mngr.len_tx_buf);
	
	if (spi_drv->spi_protocol_ver == SPI_PROTOCOL_V2) {
		//-------------------------------------------------
		// opcode  | Address | HLEN    | HBUF
		// 1 byte  | 4 bytes | 4 bytes | HBUF_SIZE
		//-------------------------------------------------
		tx_payload_len = spi_drv->client.HBUF_SIZE + SPI_V2_TX_PAYLOAD_LEN;
		//-------------------------------------------------
		// opcode  | DUMMY BYTES | CBUF
		// 1 byte  | 4 bytes     | HBUF_SIZE
		//-------------------------------------------------
		rx_payload_len = spi_drv->client.CBUF_SIZE + SPI_V2_RX_PAYLOAD_LEN;
		//-------------------------------------------------
		// opcode  | Address | HLEN    | HBUF
		// 1 byte  | 4 bytes | 4 bytes |  1 byte
		//-------------------------------------------------
		notifier_size = SPI_V2_SINGLE_BUF_LEN;
		// This is nothing but CRF size
		clen_read_len =  SPI_V2_CRF_LEN;
	} else {
		//-------------------------------------------------
		// opcode  | Address | HBUF
		// 1 byte  | 4 bytes | HBUF_SIZE
		//-------------------------------------------------
		tx_payload_len = spi_drv->client.HBUF_SIZE + 2* REGISTER_LEN;
		//-------------------------------------------------
		// opcode  | DUMMY BYTES | CBUF
		// 1 byte  | 4 bytes     | HBUF_SIZE
		//-------------------------------------------------
		rx_payload_len = spi_drv->client.CBUF_SIZE + FREAD_TX_SIZE;
		//-------------------------------------------------
		// opcode  | HLEN/HCINT  | Data
		// 1 byte  | 4 bytes     | 4
		//-------------------------------------------------
		notifier_size = NOTIFIER_WRITE_SIZE;
		clen_read_len = FREAD_TX_SIZE + 2*FREAD_RX_SIZE;
	}
	
	spi_drv->mem_mngr.tx_payload = btspi_kzalloc(spi_drv, tx_payload_len);
	if (!spi_drv->mem_mngr.tx_payload) {
		BTSPI_ERR(spi_drv, "%s:BtSpiErrortx_payload failed\n",__func__);
		ret = -ENOMEM;
		goto err;
	}

	spi_drv->mem_mngr.rx_payload = btspi_kzalloc(spi_drv, rx_payload_len);
	if (!spi_drv->mem_mngr.rx_payload) {
		BTSPI_ERR(spi_drv, "%s:BtSpiErrorrx_payload failed\n",__func__);
		ret = -ENOMEM;
		goto err;
	}

	// ToDo This can be reused with mem_mngr.rx_payload in SPI V2.
	spi_drv->mem_mngr.rx_cmd_buf = btspi_kzalloc(spi_drv, rx_payload_len);
	if (!spi_drv->mem_mngr.rx_cmd_buf) {
		BTSPI_ERR(spi_drv, "%s:BtSpiErrorrx_cmd_buf failed\n",__func__);
		ret = -ENOMEM;
		goto err;
	}

	spi_drv->mem_mngr.single_byte_cmd_buf = btspi_kzalloc(spi_drv, notifier_size);
	if (!spi_drv->mem_mngr.single_byte_cmd_buf) {
		BTSPI_ERR(spi_drv, "%s:BtSpiErrorsingle_byte_cmd_buf failed\n",__func__);
		ret = -ENOMEM;
		goto err;
	}

	spi_drv->mem_mngr.len_rx_buf = btspi_kzalloc(spi_drv, clen_read_len);
	if (!spi_drv->mem_mngr.len_rx_buf) {
		BTSPI_ERR(spi_drv, "%s:BtSpiErrorlen_rx_byte failed\n",__func__);
		ret = -ENOMEM;
		goto err;
	}

	spi_drv->mem_mngr.len_tx_buf = btspi_kzalloc(spi_drv, clen_read_len);
	if (!spi_drv->mem_mngr.len_tx_buf) {
		BTSPI_ERR(spi_drv, "%s:BtSpiErrorlen_tx_byte failed\n",__func__);
		ret = -ENOMEM;
		goto err;
	}
err:
	if (ret < 0) {
		btspi_free_allocated_memory(spi_drv);
	}
	return ret;
}

static int btspi_validate_memory(struct btspi_priv *spi_drv)
{
	if (spi_drv->spi_protocol_ver == SPI_PROTOCOL_INVALID) {
		BTSPI_ERR(spi_drv, "%s:BtSpiError Invalid SPI protocol version\n", __func__);
		return -EINVAL;
	}

	if (spi_drv->client.CBUF_SIZE == 0 || spi_drv->client.HBUF_SIZE == 0) {
		BTSPI_ERR(spi_drv, "%s:BtSpiError Invalid buffer sizes: CBUF_SIZE=%u HBUF_SIZE=%u\n",
			__func__, spi_drv->client.CBUF_SIZE, spi_drv->client.HBUF_SIZE);
		return -EINVAL;
	}

	if (spi_drv->spi_protocol_ver == SPI_PROTOCOL_V2) {
		if (!spi_drv->mem_mngr.tx_payload || !spi_drv->mem_mngr.rx_payload ||
			!spi_drv->mem_mngr.rx_cmd_buf || !spi_drv->mem_mngr.single_byte_cmd_buf ||
			!spi_drv->mem_mngr.len_rx_buf || !spi_drv->mem_mngr.len_tx_buf) {
			BTSPI_ERR(spi_drv, "%s:BtSpiError Failed to allocate memory for V2\n", __func__);
			return -ENOMEM;
		}
	} else {
		if (!spi_drv->mem_mngr.tx_payload || !spi_drv->mem_mngr.rx_payload ||
			!spi_drv->mem_mngr.rx_cmd_buf || !spi_drv->mem_mngr.single_byte_cmd_buf ||
			!spi_drv->mem_mngr.len_rx_buf || !spi_drv->mem_mngr.len_tx_buf ||
			!spi_drv->mem_mngr.nop_cmd_buf || !spi_drv->mem_mngr.notifier_one ||
			!spi_drv->mem_mngr.notifier_two || !spi_drv->mem_mngr.register_tx_buf ||
			!spi_drv->mem_mngr.register_rx_buf || !spi_drv->mem_mngr.clen_notifier_one ||
			!spi_drv->mem_mngr.clen_notifier_two) {
			BTSPI_ERR(spi_drv, "%s:BtSpiError Failed to allocate memory for V1\n", __func__);
			return -ENOMEM;
		}
	}
	return 0;
}

static int btspi_read_v2_crf(struct btspi_priv *spi_drv)
{
	struct spi_transfer *xfer;
	int ret;
	u8 *clen_rx_buf, *clen_tx_buf, index;
	u32 addr,clen, hlen;

	BTSPI_DBG(spi_drv, "%s\n", __func__);

	clen_tx_buf = spi_drv->mem_mngr.len_tx_buf;
	clen_rx_buf = spi_drv->mem_mngr.len_rx_buf;
	if (clen_tx_buf == NULL || clen_rx_buf == NULL) {
		BTSPI_ERR(spi_drv, "%s no memory either of them clen_tx_buf/clen_rx_buf  \n", __func__);
		return -ENOMEM;
	}

//	memset(clen_tx_buf, 0, SPI_V2_CRF_LEN);
//	memset(clen_rx_buf, 0, SPI_V2_CRF_LEN);

	xfer = &spi_drv->spi_xfer1;
	mutex_lock(&spi_drv->xfer1_desc_lock);
	btspi_reinit_xfer(xfer, 1);
	xfer->tx_buf = clen_tx_buf;
	xfer->rx_buf = clen_rx_buf;

	clen_tx_buf[0] = SPI_FREAD_OPCODE;
	addr = cpu_to_be32(spi_drv->client.buffer_pointer);
	memcpy(&clen_tx_buf[1], &addr, ADDR_BYTES);
	xfer->len = SPI_V2_CRF_LEN;
	xfer->speed_hz = spi_drv->spi_max_freq;

	ret = btspi_single_transfer(spi_drv, &spi_drv->spi_msg1);
	mutex_unlock(&spi_drv->xfer1_desc_lock);
	BTSPI_DBG(spi_drv,"%s: bspi xfer returned\n",__func__);
	if (ret < 0) {
		BTSPI_ERR(spi_drv,
			"%s:BtSpiError spi xfer failed = %d(%pe) pm_state=%s pm_usage=%d\n",
			__func__, ret, ERR_PTR(ret),
			btspi_pm_state_str(atomic_read(&spi_drv->pm_state)),
			atomic_read(&spi_drv->dev->power.usage_count));
		return ret;
	}

	//ignore 4 bytes of HCINT
	index = FREAD_TX_SIZE + REGISTER_LEN; 

	if ((clen_rx_buf[index] & 0x01) == 0x01) {
		BTSPI_DBG(spi_drv,"%s: interrupt to read client data\n",__func__);
	}

	if ((clen_rx_buf[index] & 0x10) == 0x10) {
		BTSPI_DBG(spi_drv,"%s: Ack for hbuf empty\n",__func__);
	}

	//move to CLEN
	index += REGISTER_LEN;
	clen = ((clen_rx_buf[index + 3]) << 24 |  (clen_rx_buf[index + 2]) << 16 |
					(clen_rx_buf[index + 1]) << 8 | clen_rx_buf[index]);
	
	index += REGISTER_LEN;
	hlen = ((clen_rx_buf[index + 3]) << 24 | (clen_rx_buf[index + 2]) << 16 |
					(clen_rx_buf[index + 1]) << 8 | clen_rx_buf[index]);

	if (clen > spi_drv->client.CBUF_SIZE || hlen > spi_drv->client.HBUF_SIZE) {
		BTSPI_ERR(spi_drv,"%s: CLEN = %d, HLEN = %d , invalid clen/hlen got from SoC\n",__func__, clen, hlen);
		pr_err("%s: BtSpiError invalid clen/hlen\n",__func__);
		return -INVALID_CRF_TRIGGER_PANIC;
	}
	spi_drv->client.CBUF_LEN = clen;
	spi_drv->client.HBUF_LEN = hlen;
	BTSPI_DBG(spi_drv,"%s: CLEN = %d, HLEN = %d\n",__func__, spi_drv->client.CBUF_LEN, spi_drv->client.HBUF_LEN);

	return ret;
}

static int btspi_read_base_context_info(struct btspi_priv *spi_drv)
{
	int ret = 0;
	enum spi_protocol_version current_spi_protocol_version;
#ifndef CONFIG_SPI_LOOPBACK_ENABLED
	struct spi_transfer *xfer;
#endif
	BTSPI_ERR(spi_drv,"%s\n",__func__);
	u8 *txbuf,*rxbuf, cmd = 0;
	u32 addr = 0, CBUF_SIZE, HBUF_SIZE;
	u8 index =0;

	CBUF_SIZE = spi_drv->client.CBUF_SIZE;
	HBUF_SIZE = spi_drv->client.HBUF_SIZE;
	txbuf = spi_drv->mem_mngr.rx_cmd_buf;
	rxbuf = spi_drv->mem_mngr.rx_payload;
	BTSPI_DBG(spi_drv, "%s: memsetting\n",__func__);
//	memset(txbuf, 0, CONTEXT_BUF_SIZE + FREAD_TX_SIZE);
//	memset(rxbuf, 0, CONTEXT_BUF_SIZE + FREAD_TX_SIZE);
	BTSPI_DBG(spi_drv, "%s: memsetting done\n",__func__);
	cmd |= SPI_FREAD_OPCODE;
	memcpy(txbuf, &cmd, sizeof(u8));
	addr |= SPI_CONTEXT_INFO_BASE;
	memcpy(txbuf+sizeof(cmd), &addr, ADDR_BYTES);
#ifdef CONFIG_SPI_LOOPBACK_ENABLED
	spi_stub_driver_process_incoming_cmd(txbuf, rxbuf, 9);
#else
	xfer = &spi_drv->spi_xfer1;
	mutex_lock(&spi_drv->xfer1_desc_lock);
	btspi_reinit_xfer(xfer, 1);
	xfer->tx_buf = txbuf;
	xfer->rx_buf = rxbuf;
	xfer->len = FREAD_TX_SIZE + CONTEXT_INFO_READ_SIZE;
	xfer->speed_hz = spi_drv->spi_max_freq;
	BTSPI_DBG(spi_drv, "%s: calling single transfer\n",__func__);
	ret = btspi_single_transfer(spi_drv, &spi_drv->spi_msg1);
	mutex_unlock(&spi_drv->xfer1_desc_lock);
#endif
	if (ret < 0) {
		BTSPI_ERR(spi_drv,
			"%s:BtSpiError spi xfer failed = %d(%pe) pm_state=%s pm_usage=%d\n",
			__func__, ret, ERR_PTR(ret),
			btspi_pm_state_str(atomic_read(&spi_drv->pm_state)),
			atomic_read(&spi_drv->dev->power.usage_count));
		/* NOTE: txbuf and rxbuf are managed buffers from mem_mngr, don't free them here */
		return ret;
	}
	BTSPI_DBG(spi_drv, "%s: calling single transfer\n",__func__);
	current_spi_protocol_version = spi_drv->spi_protocol_ver;
	if (rxbuf != NULL) {
		index = FREAD_TX_SIZE;
		spi_drv->spi_protocol_ver =  rxbuf[index];
		index++;//skip protocol version
		spi_drv->client.buffer_pointer = 0;
		spi_drv->client.buffer_pointer = rxbuf[index+2] << 16 | rxbuf[index+1] << 8 | rxbuf[index];
		index += 3;
		spi_drv->client.HBUF_SIZE = (rxbuf[index+3] << 24 | rxbuf[index+2] << 16 | rxbuf[index+1] << 8 | rxbuf[index]);
		index +=4;
		spi_drv->client.CBUF_SIZE = (rxbuf[index+3] << 24 | rxbuf[index+2] << 16 | rxbuf[index+1] << 8 | rxbuf[index]);
		if (spi_drv->spi_protocol_ver == SPI_PROTOCOL_V2) {
			spi_drv->client.HCINT_BASE_ADDR = spi_drv->client.buffer_pointer;
			spi_drv->client.CHINT_BASE_ADDR = spi_drv->client.HCINT_BASE_ADDR + REGISTER_LEN;
			spi_drv->client.CBUF_LEN_ADDR = spi_drv->client.CHINT_BASE_ADDR + REGISTER_LEN;
			spi_drv->client.HBUF_LEN_ADDR = spi_drv->client.CBUF_LEN_ADDR + REGISTER_LEN;
			// as per spec this will be BUFF_POINTER + 0x10
			spi_drv->client.HBUF_BASE_ADDR =  spi_drv->client.HBUF_LEN_ADDR + REGISTER_LEN;
			// as per spec this will be BUFF_POINTER + 0x80
			spi_drv->client.CBUF_BASE_ADDR =  spi_drv->client.buffer_pointer + SPI_V2_CBUF_BASE_ADDR_OFFSET;
			index += 4;
			spi_drv->client.HCINT_BASE_ADDR = (rxbuf[index+3] << 24 | rxbuf[index+2] << 16 | rxbuf[index+1] << 8 | rxbuf[index]);
		} else {
			index += 4;
			spi_drv->client.HCINT_BASE_ADDR = (rxbuf[index+3] << 24 | rxbuf[index+2] << 16 | rxbuf[index+1] << 8 | rxbuf[index]);
			index += 4;
			spi_drv->client.CHINT_BASE_ADDR = (rxbuf[index+3] << 24 | rxbuf[index+2] << 16 | rxbuf[index+1] << 8 | rxbuf[index]);

			spi_drv->client.CBUF_LEN_ADDR = spi_drv->client.buffer_pointer;
			spi_drv->client.HBUF_LEN_ADDR = spi_drv->client.buffer_pointer + sizeof(u32);
			spi_drv->client.HBUF_BASE_ADDR = spi_drv->client.HBUF_LEN_ADDR + sizeof(u32);
			spi_drv->client.CBUF_BASE_ADDR = spi_drv->client.HBUF_BASE_ADDR + spi_drv->client.HBUF_SIZE;
		}

		BTSPI_ERR(spi_drv,"%s: SPI Protocol Version = %d\n", __func__, spi_drv->spi_protocol_ver);
		BTSPI_ERR(spi_drv,"%s: HBUF_SIZE = %x, CBUF_SIZE = %x\n", __func__, spi_drv->client.HBUF_SIZE, spi_drv->client.CBUF_SIZE);
		BTSPI_ERR(spi_drv,"%s: buffer_pointer = %x, CBUF_LEN_ADDR = %x, HBUF_LEN_ADDR = %x\n",
			__func__, spi_drv->client.buffer_pointer, spi_drv->client.CBUF_LEN_ADDR,spi_drv->client.HBUF_LEN_ADDR);
		BTSPI_ERR(spi_drv,"%s: HCINT_BASE_ADDR = %x, CHINT_BASE_ADDR = %x, HBUF_BASE_ADDR = %x, CBUF_BASE_ADDR = %x\n", __func__, spi_drv->client.HCINT_BASE_ADDR, spi_drv->client.CHINT_BASE_ADDR,spi_drv->client.HBUF_BASE_ADDR, spi_drv->client.CBUF_BASE_ADDR);

		/*
		 * Reject anything outside the legal protocol-version range
		 * ({V1, V2}), not just INVALID(0). A torn/garbage SPI read
		 * (e.g. from a caller racing on the shared spi_xfer1/spi_msg1
		 * descriptor) can produce values that are nonzero but still
		 * not a value the controller could legitimately report; those
		 * must not be treated as a real protocol-version change below.
		 */
		if (spi_drv->spi_protocol_ver == SPI_PROTOCOL_INVALID ||
			(spi_drv->spi_protocol_ver != SPI_PROTOCOL_V1 &&
			 spi_drv->spi_protocol_ver != SPI_PROTOCOL_V2) ||
			spi_drv->client.CBUF_SIZE == 0 || spi_drv->client.HBUF_SIZE == 0) {
			BTSPI_ERR(spi_drv, "%s: BtSpiError invalid data from chip, aborting ver %d CBUF %x HBUF %x\n",
				__func__, spi_drv->spi_protocol_ver, spi_drv->client.CBUF_SIZE, spi_drv->client.HBUF_SIZE);
			ret = -EINVAL;
			goto error;
		}

		if (current_spi_protocol_version != spi_drv->spi_protocol_ver) {
			BTSPI_ERR(spi_drv, "%s change in protocol version from %d to %d", __func__,
				(int)current_spi_protocol_version, (int)spi_drv->spi_protocol_ver);
			/*
			 * Sanity-check buffer sizes before freeing and reallocating.
			 * A corrupted SPI read can produce a valid protocol version
			 * but garbage HBUF_SIZE/CBUF_SIZE (e.g. 7 MB).  Proceeding
			 * would free all buffers, fail the huge allocation, and leave
			 * tx_payload NULL — causing a NULL deref in btspi_prepare_xfer.
			 */
			if (spi_drv->client.CBUF_SIZE > BTSPI_MAX_BUF_SIZE ||
			    spi_drv->client.HBUF_SIZE > BTSPI_MAX_BUF_SIZE) {
				BTSPI_ERR(spi_drv,
					"%s: BtSpiError buf sizes out of range CBUF %x HBUF %x, keeping old memory\n",
					__func__, spi_drv->client.CBUF_SIZE, spi_drv->client.HBUF_SIZE);
				ret = -EINVAL;
				goto error;
			}
			btspi_reallocate_memory(spi_drv);
		} else if(((CBUF_SIZE != spi_drv->client.CBUF_SIZE) || (HBUF_SIZE != spi_drv->client.HBUF_SIZE))) {
			BTSPI_ERR(spi_drv, "%s: change in CBUF or HBUF size\n", __func__);
			/*
			 * Same sanity check for buffer-size-only changes.
			 */
			if (spi_drv->client.CBUF_SIZE > BTSPI_MAX_BUF_SIZE ||
			    spi_drv->client.HBUF_SIZE > BTSPI_MAX_BUF_SIZE) {
				BTSPI_ERR(spi_drv,
					"%s: BtSpiError buf sizes out of range CBUF %x HBUF %x, keeping old memory\n",
					__func__, spi_drv->client.CBUF_SIZE, spi_drv->client.HBUF_SIZE);
				ret = -EINVAL;
				goto error;
			}
			btspi_reallocate_memory(spi_drv);
		}
error:
		if ((ret < 0 || (current_spi_protocol_version != spi_drv->spi_protocol_ver) ||
			((CBUF_SIZE != spi_drv->client.CBUF_SIZE) || (HBUF_SIZE != spi_drv->client.HBUF_SIZE))) &&
			spi_drv->context_sync_ongoing) {
			BTSPI_ERR(spi_drv, "%s change in protocol notifying done", __func__);
			spi_drv->context_sync_ongoing = false;
			wake_up_interruptible(&spi_drv->sync_wait);
		}
		
	}
	return ret;
}

/**
 * btspi_read_context_info: read context info
 * @spi_drv: pointer to main btspi struct
 * @is_irq: false when this function is invoked during controller init
 *          true when IRQ is triggered
 * return: zero if success, non-zer otherwise
 */
static int btspi_read_context_info(struct btspi_priv *spi_drv, bool is_irq)
{
	int ret = 0;
	BTSPI_DBG(spi_drv,"%s\n",__func__);
	if (is_irq) {
		mutex_lock(&spi_drv->read_lock);
		if (spi_drv->client_state == CLIENT_WAKEUP ||
			spi_drv->client_state == ASLEEP) {
			spi_drv->client_state = AWAKE;
			btspi_nop_cmd(spi_drv);
		}
		if (spi_drv->context_sync_ongoing) {
			BTSPI_ERR(spi_drv, "%s: reading context info", __func__);
			pr_err("%s: reading context info", __func__);
			ret = btspi_read_base_context_info(spi_drv);
		}
		if (spi_drv->spi_protocol_ver == SPI_PROTOCOL_V2) {
			/*
			 * Read CRF_V2.  After a successful read the controller
			 * should de-assert the IRQ (GPIO goes low).  If GPIO is
			 * still high we need to decide whether it is a STALE IRQ
			 * (same IRQ, controller slow to de-assert) or a NEW IRQ
			 * (controller fired again while we were reading).
			 *
			 * irq_seq is incremented by btspi_irq() for every
			 * confirmed rising edge.  We snapshot it before each CRF
			 * read and compare after:
			 *
			 *   seq unchanged + GPIO high  => stale IRQ
			 *     -> wait up to CRF_IRQ_CLEAR_WAIT_MS, then retry
			 *   seq changed   + GPIO high  => new IRQ arrived
			 *     -> stop; BH will service the new IRQ
			 *
			 * The wait loop exits on EITHER condition (GPIO low OR
			 * new IRQ) so we never spin unnecessarily.
			 */
			int crf_retry;
			u32 seq_before = 0;

			for (crf_retry = 0; crf_retry <= (int)spi_drv->crf_retry_max; crf_retry++) {
				if (crf_retry > 0)
					BTSPI_DBG(spi_drv,
						"%s: stale IRQ retry: re-reading CRF_V2 (attempt %d/%d)\n",
						__func__, crf_retry + 1, (int)spi_drv->crf_retry_max + 1);

				/*
				 * Snapshot irq_seq BEFORE the SPI transfer so we
				 * can detect a new IRQ that arrives while the bus
				 * transaction is in flight.
				 */
				smp_rmb();
				seq_before = atomic_read(&spi_drv->irq_seq);

				ret = btspi_read_v2_crf(spi_drv);
				BTSPI_DBG(spi_drv, "%s: irq gpio=%d\n",
					  __func__, gpio_get_value(spi_drv->gpio));

				/*
				 * Hard SPI bus error: bail immediately.
				 * -EINVAL (invalid clen/hlen) is handled below.
				 */
				if (ret < 0 && ret != -EINVAL)
					break;

				/* Happy path: IRQ de-asserted after CRF read */
				if (!gpio_get_value(spi_drv->gpio)) {
					if (crf_retry > 0)
						atomic_inc(&spi_drv->stale_irq_retry_success_cnt);
					break;
				}

				/*
				 * GPIO still high.  Check whether a new IRQ
				 * arrived while the CRF transfer was in flight.
				 */
				smp_rmb();
				if (atomic_read(&spi_drv->irq_seq) != seq_before) {
					BTSPI_DBG(spi_drv,
						"%s: GPIO high but new IRQ during CRF read "
						"(seq %u -> %u), leaving for BH\n",
						__func__, seq_before,
						atomic_read(&spi_drv->irq_seq));
					if (crf_retry > 0)
						atomic_inc(&spi_drv->stale_irq_retry_success_cnt);
					break;
				}

				/* Same seq: stale/stuck IRQ */
				if (crf_retry < (int)spi_drv->crf_retry_max) {
					unsigned long timeout =
						jiffies + msecs_to_jiffies(CRF_IRQ_CLEAR_WAIT_MS);

					BTSPI_ERR(spi_drv,
						"%s: stale IRQ (gpio high, seq unchanged %u), "
						"waiting up to %d ms before retry %d\n",
						__func__, seq_before,
						CRF_IRQ_CLEAR_WAIT_MS, crf_retry + 1);
					/*
					 * Poll until GPIO goes low OR a new IRQ
					 * arrives (irq_seq changes) OR timeout.
					 * Exiting on either of the first two means
					 * we can move forward immediately without
					 * waiting for the full timeout.
					 */
					while (gpio_get_value(spi_drv->gpio) &&
					       time_before(jiffies, timeout) &&
					       atomic_read(&spi_drv->irq_seq) == seq_before)
						usleep_range(500, 1000);

					if (!gpio_get_value(spi_drv->gpio)) {
						atomic_inc(&spi_drv->stale_irq_retry_success_cnt);
						break;
					}

					smp_rmb();
					if (atomic_read(&spi_drv->irq_seq) != seq_before) {
						BTSPI_DBG(spi_drv,
							"%s: new IRQ during wait "
							"(seq %u -> %u), stopping retry\n",
							__func__, seq_before,
							atomic_read(&spi_drv->irq_seq));
						atomic_inc(&spi_drv->stale_irq_retry_success_cnt);
						break;
					}
					/* Timeout with same seq: still stale, loop to re-read CRF */
				}
			}

                        if (gpio_get_value(spi_drv->gpio) &&
                            atomic_read(&spi_drv->irq_seq) == seq_before) {
                                /*
                                 * All retries exhausted and IRQ is still high.
                                 * Set the boolean failure flag (true=1) so user
                                 * space can detect this via
                                 * BTSPI_GET_STALE_IRQ_RETRY_FAIL_CNT ioctl.
                                 * The flag is cleared back to false in btspi_open().
                                 */
                                atomic_set(&spi_drv->stale_irq_retry_fail_flag, 1);
                                BTSPI_ERR(spi_drv,
                                        "%s: IRQ still high after %u CRF read retries, "
                                        "proceeding (stale_irq_retry_fail_flag=true)\n",
                                        __func__, spi_drv->crf_retry_max);
                        }
                } else if (spi_drv->spi_protocol_ver == SPI_PROTOCOL_V1) {
			/*
			 * Use V1 path only when protocol is explicitly V1.
			 * SPI_PROTOCOL_INVALID is not handled here to avoid
			 * operating on uninitialized/invalid protocol state.
			 */
			btspi_clear_irq(spi_drv);
			ret = btspi_read_len(spi_drv);
			if (ret < 0) {
				BTSPI_ERR(spi_drv, "%s:BtSpiError read len failed\n",__func__);
				return ret;
			}
			if ((ret >= 0) &&
				gpio_get_value(spi_drv->gpio)) {
				BTSPI_ERR(spi_drv,"%s: IRQ failed to clear after wakeup, retrying",__func__);
				btspi_clear_irq(spi_drv);//if Peri waking up from sleep misses first clear irq
				ret = btspi_read_len(spi_drv);
				if (ret < 0) {
					BTSPI_ERR(spi_drv, "%s:BtSpiError read len failed\n",__func__);
					mutex_unlock(&spi_drv->read_lock);
					return ret;
				}
				spi_drv->state_transition = false;
			}
		} else {
			/* SPI_PROTOCOL_INVALID: protocol not yet negotiated, skip CRF/len read */
			BTSPI_ERR(spi_drv, "%s: invalid SPI protocol version, skipping CRF read\n", __func__);
		}
		mutex_unlock(&spi_drv->read_lock);
	} else {
		int base_ret;

		pr_err("%s irq %d\n",__func__, is_irq);
		/*
		 * Guard this controller-init-time context read with read_lock,
		 * matching the is_irq=true branch above, since both paths
		 * read/reallocate the same spi_drv->mem_mngr buffers. Must be
		 * released before calling btspi_read_context_info(spi_drv, true)
		 * below, which re-acquires read_lock itself.
		 */
		mutex_lock(&spi_drv->read_lock);
		base_ret = btspi_read_base_context_info(spi_drv);
		mutex_unlock(&spi_drv->read_lock);
		if (base_ret >= 0) {
			if (!spi_drv->context_sync_ongoing) {
#ifndef CONFIG_SPI_LOOPBACK_ENABLED
				ret = btspi_read_context_info(spi_drv, true);
#endif
				spi_drv->client_init = true;
				ret = 0;
			}
		}
	}
	return ret;
}

#ifdef CONFIG_AGGRESSIVE_SLEEP
static bool btspi_client_sleep(struct btspi_priv *spi_drv)
{
	bool status = false;
	unsigned long now = jiffies;

	/* Ensure we see latest values from ISR/BH on all CPUs */
	smp_rmb();

	/* Only allow sleep decisions when client is actually AWAKE and stable */
	if (spi_drv->client_state != AWAKE) {
		return false;
	}

	/* PRIMARY CHECK: If sleep is not enabled by upper layers, never allow suspend
	 * Upper layers call BTSPI_SET_SLEEP_STATUS ioctl after BT init is successful
	 */
	if (!spi_drv->sleep_enabled) {
		return false;
	}

	/* Check for recent TX activity (within 100ms) - prevents suspend during active data transfer */
	if (spi_drv->last_tx_time &&
	    time_before(now, spi_drv->last_tx_time + msecs_to_jiffies(100))) {
		return false;
	}
	/* Check for recent IRQ activity (within 50ms) - prevents suspend during controller communication */
	if (spi_drv->last_irq_time &&
	    time_before(now, spi_drv->last_irq_time + msecs_to_jiffies(50))) {
		return false;
	}

	/* State-based checks - only allow sleep if no immediate operations pending */
	if (!spi_drv->read_pending && spi_drv->client.CBUF_LEN == 0 && !spi_drv->write_pending
		&& !spi_drv->wait_to_notify && !gpio_get_value(spi_drv->gpio)
		&& !spi_drv->context_read_pending && atomic_read(&spi_drv->bh_pending) == 0
		&& spi_drv->client_state == AWAKE && spi_drv->client_state != RESET) {
		status = true;
	}
	return status;
}
#endif

static int __btspi_suspend_common(struct btspi_priv *spi_drv)
{
	int ret = 0;
#ifdef CONFIG_SLEEP
	/* CRITICAL FIX: Don't assume ASLEEP state means client is actually asleep
	 * The state might be stale or incorrect. Always verify with btspi_client_sleep()
	 * which checks the actual hardware and system conditions.
	 */
	if (spi_drv->client_state == RESET || spi_drv->client_state == ASLEEP) {
		return 0;
	}

	if (btspi_client_sleep(spi_drv)) {
		ret = btspi_send_byte_cmd(spi_drv, SLEEP_CMD_BYTE);
		if (ret < 0) {
			if (ret != -2) {
				BTSPI_ERR(spi_drv,"%s: failed to send sleep cmd, ret=%d\n",__func__, ret);
			}
			spi_drv->client_state = AWAKE;
		}
	} else {
#ifdef CONFIG_AGGRESSIVE_SLEEP
		/* Restart sleep timer to retry when conditions become favorable */
		if (spi_drv->sleep_enabled) {
			mod_timer(&spi_drv->client_sleep_timer, jiffies + msecs_to_jiffies(CLIENT_WAKE_TIME_OUT));
		}
#endif
		return -EBUSY;
	}
#endif
	return ret;
}

#ifdef CONFIG_AGGRESSIVE_SLEEP
static void btspi_sleep_timeout_handler(struct timer_list *t)
{
#if (KERNEL_VERSION(6, 16, 0) > LINUX_VERSION_CODE)
        struct btspi_priv *spi_drv = from_timer(spi_drv, t, client_sleep_timer);
#else
        struct btspi_priv *spi_drv = container_of(t, struct btspi_priv, client_sleep_timer);
#endif

	/* Check if we should ignore sleep command and build reason string */
	if (spi_drv->context_read_pending || spi_drv->read_pending || gpio_get_value(spi_drv->gpio) ||
		spi_drv->client_state == ASLEEP || spi_drv->write_pending ||
		timer_pending(&spi_drv->client_sleep_timer) || spi_drv->client_state == RESET) {
		BTSPI_ERR(spi_drv, "%s: Pending Tasks or already in sleep Ignore sleep cmd\n",__func__);
		return;
	}

	BTSPI_DBG(spi_drv, "%s: sleep_enabled=%d, queuing sleep work\n", __func__, spi_drv->sleep_enabled);
    if (spi_drv->sleep_enabled)
		queue_work(spi_drv->sleep_wq, &spi_drv->sleep_work);
	else
		BTSPI_DBG(spi_drv, "%s: sleep disabled, not sending command\n", __func__);
}

static void btspi_handle_sleep(struct work_struct *work)
{
	struct btspi_priv *spi_drv = container_of(work, struct btspi_priv, sleep_work);

	BTSPI_DBG(spi_drv,"%s\n",__func__);

	mutex_lock(&spi_drv->irq_lock);
	mutex_lock(&spi_drv->sleep_lock);

	/* Check if timer was re-armed while we were waiting */
	if (timer_pending(&spi_drv->client_sleep_timer)) {
		BTSPI_DBG(spi_drv, "%s: timer pending, ignore sleep cmd\n",__func__);
		mutex_unlock(&spi_drv->sleep_lock);
		mutex_unlock(&spi_drv->irq_lock);
		return;
	}

	/* Use common suspend logic which checks bh_pending/read_pending/etc */
	__btspi_suspend_common(spi_drv);

	mutex_unlock(&spi_drv->sleep_lock);
	mutex_unlock(&spi_drv->irq_lock);
}
#endif
void btspi_wakeup_sequence(struct btspi_priv *spi_drv)
{
	int ret = 0;
	pr_err("%s", __func__);

	/* Serialize concurrent callers (e.g. runtime_resume vs send_msg). */
	mutex_lock(&spi_drv->wakeup_lock);
	if (spi_drv->client_state == AWAKE) {
		mutex_unlock(&spi_drv->wakeup_lock);
		return;
	}

	ret = btspi_wakeup_client(spi_drv, NUM_OF_TRIALS_DURING_TRANS);
	if (ret < 0 && (spi_drv->client_state == ASLEEP)) {
		BTSPI_ERR(spi_drv, "%s:BtSpiError Failed to wakeup client\n",__func__);
		mutex_unlock(&spi_drv->wakeup_lock);
		return;
	}
	if (ret == 0) {
		pr_err("%s: reading context buffer", __func__);
		btspi_read_context_info(spi_drv, true);

		/*
		 * After reading context info, if CBUF_LEN is non-zero the
		 * controller has data waiting.  Read it now so the controller
		 * is not blocked waiting for the host to drain its buffer.
		 * This mirrors the read logic in btspi_handle_work().
		 *
		 * IMPORTANT: Acquire read_lock BEFORE checking CBUF_LEN to close
		 * the TOCTOU race with btspi_handle_work. Both paths read the CRF
		 * (setting CBUF_LEN) and then check CBUF_LEN > 0 before calling
		 * __btspi_read_msg. Without the lock around the check, both can
		 * see CBUF_LEN > 0 and both call __btspi_read_msg for the same
		 * data. The second call issues a zero-length SPI read (CBUF_LEN
		 * was already cleared to 0 by the first call) and re-enqueues the
		 * stale rx_payload content. If the first buffer was freed by the
		 * reader in the meantime, the allocator may return the same address,
		 * producing a double-free and duplicate packet delivery.
		 */
		mutex_lock(&spi_drv->read_lock);
		if (spi_drv->client.CBUF_LEN > 0 && !spi_drv->read_pending) {
			if (!spi_drv->usr_cnt) {
				BTSPI_ERR(spi_drv,
					"%s: CBUF_LEN=%u non-zero, no user, clearing\n",
					__func__, spi_drv->client.CBUF_LEN);
				btspi_clear_clen(spi_drv);
			} else {
				BTSPI_ERR(spi_drv,
					"%s: CBUF_LEN=%u non-zero after wakeup, reading data\n",
					__func__, spi_drv->client.CBUF_LEN);
				ret = __btspi_read_msg(spi_drv);
				if (ret < 0)
					BTSPI_ERR(spi_drv,
						"%s: __btspi_read_msg failed ret=%d\n",
						__func__, ret);
			}
		}
		mutex_unlock(&spi_drv->read_lock);
	}
	mutex_unlock(&spi_drv->wakeup_lock);
}

/**
 * btspi_resolve_suspend_state: Intelligently resolve stuck suspend state
 * @spi_drv: pointer to main btspi struct
 * return: true if not in suspend or successfully resolved, false if still in suspend
 */
static bool btspi_resolve_suspend_state(struct btspi_priv *spi_drv)
{
	if (atomic_read(&spi_drv->check_resume_wait) == TRUE) {
		/*
		 * We're marked as in suspend state, but if we have active users
		 * and the client is initialized, this might be a stuck state
		 */
		if (spi_drv->usr_cnt > 0 && spi_drv->client_init) {
			/*
			 * CRITICAL FIX: Wait for btspi_resume to execute before clearing suspend state
			 * This prevents the race where we clear the flag before actual resume happens
			 */
			BTSPI_INFO(spi_drv,
				"%s: waiting for btspi_resume to wakeup pm_state=%s client_state=%s\n",
				__func__,
				btspi_pm_state_str(atomic_read(&spi_drv->pm_state)),
				btspi_client_state_str(spi_drv->client_state));

			/* Wait up to BTSPI_PM_ACTIVE_WAIT_MS for btspi_resume to execute */
			if (wait_for_completion_timeout(&spi_drv->resume_wait, msecs_to_jiffies(BTSPI_PM_ACTIVE_WAIT_MS)) > 0) {
				BTSPI_INFO(spi_drv, "%s: Resume completed successfully\n", __func__);
				return true;
			}
			
			/* If timeout occurred, check if resume has already cleared the flag */
			if (atomic_read(&spi_drv->check_resume_wait) == FALSE) {
				BTSPI_INFO(spi_drv, "%s: Resume already cleared suspend state\n", __func__);
				return true;
			}
			
			/* If still in suspend after waiting, then clear it as stuck state */
			if (atomic_cmpxchg(&spi_drv->check_resume_wait, TRUE, FALSE) == TRUE) {
				/* Successfully cleared - complete any waiting resume */
				complete(&spi_drv->resume_wait);
				BTSPI_ERR(spi_drv,
					"%s: Cleared stuck suspend state after timeout pm_state=%s client_state=%s\n",
					__func__,
					btspi_pm_state_str(atomic_read(&spi_drv->pm_state)),
					btspi_client_state_str(spi_drv->client_state));
				return true;
			}
		}
		return false; /* Still in suspend state */
	}
	return true; /* Not in suspend state */
}


/**
 * btspi_pm_runtime_get_sync_with_retry: PM runtime get sync with retry logic
 * @spi_drv: pointer to main btspi struct
 * return: zero on success, negative error code on failure
 */
#ifdef CONFIG_SLEEP
static int btspi_pm_runtime_get_sync_with_retry(struct btspi_priv *spi_drv)
{
	int ret;
	int retry_count = 0;
	unsigned long timeout = jiffies + msecs_to_jiffies(500); /* 500ms total timeout */

	do {
		ret = pm_runtime_get_sync(spi_drv->dev);

		if (ret >= 0) {
			break; /* Success */
		}

		if (ret == -EINVAL && time_before(jiffies, timeout)) {
			BTSPI_ERR(spi_drv, "%s: PM error state (retry %d), clearing\n",
				  __func__, retry_count + 1);
			pm_runtime_set_active(spi_drv->dev);
			retry_count++;
			if (retry_count >= 2)
				break;
			continue;
 		}

		if (ret == -EACCES && time_before(jiffies, timeout)) {
			/* System in suspend/resume transition, exponential backoff */
			int delay = min(10 << retry_count, 50); /* 10, 20, 40, 50ms max */
			BTSPI_DBG(spi_drv, "%s: PM transition, retry %d after %dms\n",
				  __func__, retry_count + 1, delay);
			msleep(delay);
			retry_count++;
		} else {
			/* Timeout or unrecoverable error */
			break;
		}
	} while (time_before(jiffies, timeout));

	if (ret < 0) {
		BTSPI_ERR(spi_drv, "%s:BtSpiError pm_runtime_get_sync failed %d after %d retries\n",
			  __func__, ret, retry_count);
	}

	return ret;
}
#endif

/**
 * btspi_handle_work: BH processing of IRQ
 * @work: pointer bottom half work struct
 * return: void
 */
static void btspi_handle_work(struct kthread_work *work)
{
	struct btspi_priv *spi_drv = container_of(work, struct btspi_priv, bh_work);
	int ret;
	bool none_scheduled = true;
	bool writer_active = false;
	bool need_pm_ref = false;

	BTSPI_INFO(spi_drv, "%s\n",__func__);

	/* Ensure we see the latest bh_pending value set by ISR BEFORE acquiring lock */
	smp_rmb();
	mutex_lock(&spi_drv->irq_lock);


	/* Check and resolve suspend state */
	if (!btspi_resolve_suspend_state(spi_drv)) {
		/* We're genuinely in suspend - but we have pending IRQ/data that needs processing */
		BTSPI_ERR(spi_drv, "%s: In suspend state but IRQ/data pending, exiting suspend and servicing\n", __func__);

		/*
		 * CRITICAL FIX: Exit suspend state when we have pending operations
		 * If we have pending reads/writes during suspend, we should:
		 * 1. Clear the suspend state to prevent further suspend/resume races
		 * 2. Process the pending operations normally
		 * 3. Allow the system to return to normal operation
		 */
		if (spi_drv->wait_to_notify || spi_drv->read_pending) {
			/* Force exit from suspend state since we have active operations */
			if (atomic_cmpxchg(&spi_drv->check_resume_wait, TRUE, FALSE) == TRUE) {
				/* Successfully cleared suspend state */
				complete(&spi_drv->resume_wait);
				BTSPI_INFO(spi_drv, "%s: Exited suspend state due to pending operations\n", __func__);
			}

			if (spi_drv->wait_to_notify) {
				BTSPI_INFO(spi_drv, "%s: Processing writer request after exiting suspend\n", __func__);
			}
			if (spi_drv->read_pending) {
				BTSPI_INFO(spi_drv, "%s: Processing read request after exiting suspend\n", __func__);
			}

			/* Continue with normal processing now that we've exited suspend */
			goto process_critical;
		}
	}

	/* Original fast-path logic:
	 * If RX is already backpressured (read_pending) and there is no
	 * writer waiting for HBUF to free (wait_to_notify == false),
	 * then there is nothing useful to do in this bottom half.
	 * Avoid expensive CRF/len reads and PM churn in this state.
	 */
	if (spi_drv->read_pending && !spi_drv->wait_to_notify) {
		mutex_lock(&spi_drv->read_lock);
		if (spi_drv->read_pending) {
			mutex_unlock(&spi_drv->read_lock);
			BTSPI_DBG(spi_drv, "%s: RX backpressured, skipping context read\n", __func__);
			/* Clear bh_pending before early return */
			atomic_set(&spi_drv->bh_pending, 0);
			mutex_unlock(&spi_drv->irq_lock);
#ifdef CONFIG_AGGRESSIVE_SLEEP
			if (spi_drv->sleep_enabled) {
				mod_timer(&spi_drv->client_sleep_timer, jiffies + msecs_to_jiffies(CLIENT_WAKE_TIME_OUT));
			}
#endif
			return;
		}
		mutex_unlock(&spi_drv->read_lock);
	}

process_critical:
	/* If there are no active users or client is not initialized,
	 * short-circuit and avoid doing SPI context reads.
	 */
	if (!spi_drv->usr_cnt || !spi_drv->client_init) {
		/* Clear bh_pending before early return */
		atomic_set(&spi_drv->bh_pending, 0);
		mutex_unlock(&spi_drv->irq_lock);
#ifdef CONFIG_AGGRESSIVE_SLEEP
		if (spi_drv->sleep_enabled) {
			mod_timer(&spi_drv->client_sleep_timer, jiffies + msecs_to_jiffies(CLIENT_WAKE_TIME_OUT));
		}
#endif
		return;
	}

	spi_drv->context_read_pending = true;
	writer_active = spi_drv->wait_to_notify;

	/* DEADLOCK FIX: Determine if we need PM reference without calling PM functions under lock */
	need_pm_ref = (spi_drv->usr_cnt > 0 && spi_drv->client_init);

	mutex_unlock(&spi_drv->irq_lock);

#ifdef CONFIG_SLEEP
	/*
	 * DEADLOCK FIX: Acquire PM reference OUTSIDE of irq_lock to prevent deadlock
	 * with btspi_runtime_suspend() which also tries to acquire irq_lock
	 */
	if (need_pm_ref) {
		ret = btspi_pm_runtime_get_sync_with_retry(spi_drv);

		if (ret < 0) {
			pm_runtime_put_noidle(spi_drv->dev);
			/* Set context_read_pending to false */
			mutex_lock(&spi_drv->irq_lock);
			spi_drv->context_read_pending = false;
			mutex_unlock(&spi_drv->irq_lock);
			/* Reschedule timer even on PM error to retry later */
#ifdef CONFIG_AGGRESSIVE_SLEEP
			if (spi_drv->sleep_enabled) {
				mod_timer(&spi_drv->client_sleep_timer,
						  jiffies + msecs_to_jiffies(CLIENT_WAKE_TIME_OUT));
			}
#endif
			return;
		}
	}
#endif

	/*
	 * If system suspend is in progress, do NOT bail out early.
	 * We still want to service the IRQ and read CLEN/CBUF as soon as possible.
	 * Just log that we are in suspend and continue.
	 */
	if (atomic_read(&spi_drv->check_resume_wait) == TRUE) {
		BTSPI_ERR(spi_drv, "%s: In suspend state but IRQ/data pending, servicing anyway\n", __func__);
	}

#ifdef CONFIG_SPI_LOOPBACK_ENABLED
	spi_drv->client.CBUF_LEN = 275;
	queue_work(spi_drv->kreader, &spi_drv->read_msg);
#ifdef CONFIG_SLEEP
	pm_runtime_mark_last_busy(spi_drv->dev);
	pm_runtime_put_autosuspend(spi_drv->dev);
#endif
	mutex_lock(&spi_drv->irq_lock);
	spi_drv->context_read_pending = false;
	mutex_unlock(&spi_drv->irq_lock);
	return;
#endif

	ret = btspi_read_context_info(spi_drv, true);

	mutex_lock(&spi_drv->irq_lock);
	spi_drv->context_read_pending = false;
	if (ret < 0) {
		BTSPI_ERR(spi_drv,"%s: failed to read context info\n",__func__);
		pr_err("%s: failed to read context info\n",__func__);
		mutex_unlock(&spi_drv->irq_lock);
		none_scheduled = true;  /* Ensure timer is set on error */
		writer_active = false;  /* Fix PM ref handling on error */
		goto cleanup_and_exit;
	}

	if (!spi_drv->client_init) {
		BTSPI_ERR(spi_drv,"%s: client is turned off\n",__func__);
		pr_err("%s: client is turned off\n",__func__);
		mutex_unlock(&spi_drv->irq_lock);
		none_scheduled = true;
		goto cleanup_and_exit;
	}

	/* Data is available to be read from the controller */
	if (spi_drv->client.CBUF_LEN > 0 && !spi_drv->read_pending) {
		/* If no user is active, just clear the buffer on the controller */
		if (!spi_drv->usr_cnt) {
			BTSPI_ERR(spi_drv, "%s: no user, clearing CBUF_LEN\n", __func__);
			/* Release irq_lock before calling btspi_clear_clen to avoid lock ordering issues */
			mutex_unlock(&spi_drv->irq_lock);
			btspi_clear_clen(spi_drv);
			mutex_lock(&spi_drv->irq_lock);
		} else {
			/* Otherwise, perform the read operation */
			BTSPI_INFO(spi_drv, "%s: data available, starting read\n", __func__);
			/* Release irq_lock before calling __btspi_read_msg to maintain consistent lock ordering */
			mutex_unlock(&spi_drv->irq_lock);
			mutex_lock(&spi_drv->read_lock);
			/*
			 * Re-check CBUF_LEN under read_lock to close the TOCTOU race
			 * with btspi_wakeup_sequence. Both paths check CBUF_LEN > 0
			 * before acquiring read_lock; without this second check the
			 * wakeup path can win the lock after btspi_handle_work already
			 * consumed the data (CBUF_LEN == 0), causing __btspi_read_msg
			 * to issue a zero-length SPI read and re-enqueue stale
			 * rx_payload content. If the first buffer was freed in the
			 * meantime the allocator may return the same address, producing
			 * a double-free and duplicate packet delivery.
			 */
			if (spi_drv->client.CBUF_LEN > 0 && !spi_drv->read_pending) {
				ret = __btspi_read_msg(spi_drv);
				if (ret < 0)
					BTSPI_ERR(spi_drv, "%s: __btspi_read_msg failed\n", __func__);
			}
			mutex_unlock(&spi_drv->read_lock);
			mutex_lock(&spi_drv->irq_lock);
		}
	} else if (spi_drv->read_pending) {
		BTSPI_INFO(spi_drv, "%s: read is pending, not scheduling new read\n", __func__);
	}

	if (spi_drv->client.HBUF_LEN == 0 && !spi_drv->write_pending &&
		spi_drv->wait_to_notify) {
		BTSPI_INFO(spi_drv, "%s: schedule write\n",__func__);
		none_scheduled = false;
		//kthread_queue_work(spi_drv->kwriter, &spi_drv->send_msg);
		complete(&spi_drv->buff_wait);
	}

	/* Clear bh_pending at the end after all work is complete */
	atomic_set(&spi_drv->bh_pending, 0);
	mutex_unlock(&spi_drv->irq_lock);

cleanup_and_exit:
#ifdef CONFIG_AGGRESSIVE_SLEEP
	if (none_scheduled && spi_drv->sleep_enabled) {
		mod_timer(&spi_drv->client_sleep_timer, jiffies + msecs_to_jiffies(CLIENT_WAKE_TIME_OUT));
	}
#endif

#ifdef CONFIG_SLEEP
	if (writer_active) {
		pm_runtime_put(spi_drv->dev);
	} else {
		pm_runtime_mark_last_busy(spi_drv->dev);
		pm_runtime_put_autosuspend(spi_drv->dev);
	}
#endif
}

/* btspi_irq: ISR to handle OOB interrupt */
static irqreturn_t btspi_irq(int irq, void *data)
{
	struct btspi_priv *spi_drv = data;
	//Read HLEN/CLEN and then schedule work
	BTSPI_INFO(spi_drv, "%s\n",__func__);
	spi_drv->last_irq_time = jiffies; /* Track IRQ activity for suspend decisions */
	if (!gpio_get_value(spi_drv->gpio)) {
		BTSPI_ERR(spi_drv, "%s: stale irq. Ignore it\n", __func__);
		return IRQ_HANDLED;
	}
	if (!spi_drv->client_init ||
		spi_drv->client_state == AWAKE_PENDING) {
		BTSPI_ERR(spi_drv, "%s: power on ack\n",__func__);
		spi_drv->client_state = AWAKE;
		spi_drv->state_transition = true;
		complete(&spi_drv->wake_wait);
		return IRQ_HANDLED;
	} else if (spi_drv->client_state != AWAKE) {
		spi_drv->client_state = CLIENT_WAKEUP;
		spi_drv->state_transition = true;
	} else {
		spi_drv->state_transition = false;
	}

	/*
	 * Bump the IRQ sequence counter so that btspi_read_context_info()
	 * can tell whether a GPIO-high seen after a CRF read belongs to
	 * THIS new IRQ (not stale) or to the same IRQ it just tried to
	 * clear (stale/stuck).  Must be visible before bh_pending is set.
	 */
	atomic_inc(&spi_drv->irq_seq);
	smp_wmb();

	/* Mark BH work as pending with a barrier to ensure visibility on all CPUs */
	atomic_set(&spi_drv->bh_pending, 1);
	smp_wmb();

	kthread_queue_work(spi_drv->bh_worker, &spi_drv->bh_work);
	return IRQ_HANDLED;
}
/**
 * btspi_transfer: will schedule write thread
 * @spi_drv: pointer to btspi main struct
 * @usr: pointer to user request struct
 * @len: payload length
 * return: len if success, ETIMEDOUT if tx fails
 */
static int btspi_transfer(struct btspi_priv *spi_drv,
										struct btspi_user *usr, size_t len)
{
	unsigned long timeout = 0, xfer_timeout = 0;

	reinit_completion(&usr->sync_wait);
	kthread_queue_work(spi_drv->kwriter, &spi_drv->send_msg);

	xfer_timeout = msecs_to_jiffies(XFER_TIMEOUT);
	BTSPI_DBG(spi_drv, "%s: waiting on sync_wait\n",__func__);
	timeout = wait_for_completion_timeout(
				&usr->sync_wait, xfer_timeout);
	if (timeout <= 0) {
		BTSPI_ERR(spi_drv, "%s:BtSpiError err timeout for sync_wait\n",__func__);
		return -ETIMEDOUT;
	}
	BTSPI_DBG(spi_drv, "%s: sync_wait complete with len = %lu\n",__func__, len);
	return len;
}

/**
 * btspi_register_xfer: register read/write
 * @spi_drv: pointer to btspi main struct
 * @reg: register address
 * @opcode: read/write
 * return: zero if success, non-zeor otherwise
 */

static int btspi_register_xfer(struct btspi_priv *spi_drv, u8 reg, u8 opcode)
{
	int ret = 0;
	u8 *tx_buf, *rx_buf;
#ifndef CONFIG_SPI_LOOPBACK_ENABLED
	struct spi_transfer *xfer = NULL;
#endif
	if ( spi_drv->mem_mngr.register_tx_buf == NULL ||
			spi_drv->mem_mngr.register_rx_buf == NULL) {
			BTSPI_ERR(spi_drv, "%s: BtSpiError buffer is null\n", __func__);
			return -ENOMEM;
	}
	tx_buf = spi_drv->mem_mngr.register_tx_buf;
	rx_buf = spi_drv->mem_mngr.register_rx_buf;
//	memset(tx_buf, 0, REG_TX_SIZE);
//	memset(rx_buf, 0, REG_RX_SIZE);
	tx_buf[0] = opcode;
	tx_buf[1] = reg;

	if (reg == SPI_SLAVE_CONFIG_REG) {
		if (opcode == SPI_REGISTER_WRITE) {
			u32 payload = slave_config;
			payload = cpu_to_be32(payload);
			memcpy(&tx_buf[2], &payload, sizeof(payload));
			//xfer->rx_buf = NULL;
		}
	}

#ifdef CONFIG_SPI_LOOPBACK_ENABLED
	spi_stub_driver_process_incoming_cmd(tx_buf,rx_buf, 8);
#else
	xfer = &spi_drv->spi_xfer1;
	mutex_lock(&spi_drv->xfer1_desc_lock);
	btspi_reinit_xfer(xfer, 1);
	xfer->tx_buf = tx_buf;
	if (reg == SPI_SLAVE_CONFIG_REG &&
		opcode == SPI_REGISTER_WRITE) {
		xfer->rx_buf = NULL;
	} else {
		xfer->rx_buf = rx_buf;
	}
	xfer->len = REG_TX_SIZE;
	xfer->speed_hz = spi_drv->spi_max_freq;
	ret = btspi_single_transfer(spi_drv, &spi_drv->spi_msg1);
	mutex_unlock(&spi_drv->xfer1_desc_lock);
#endif
	if (ret < 0) {
		BTSPI_ERR(spi_drv,
			"%s:BtSpiError spi xfer failed = %d(%pe) pm_state=%s pm_usage=%d\n",
			__func__, ret, ERR_PTR(ret),
			btspi_pm_state_str(atomic_read(&spi_drv->pm_state)),
			atomic_read(&spi_drv->dev->power.usage_count));
	} else {
		u8 index = REGISTER_READ_SIZE;
		int val = (rx_buf[index] << 24 | rx_buf[index+1] << 16 | rx_buf[index+2] << 8 | rx_buf[index+3]);
		BTSPI_DBG(spi_drv, "%s: reg = %x", __func__, reg);
		BTSPI_DBG(spi_drv, "%s: value = %x\n",__func__, val);
		if (reg == SPI_SLAVE_CONFIG_REG && opcode == SPI_REGISTER_READ) {
			val = val & 0xF0FFFFFF;
			slave_config |= val;
		}
		else if (reg == SPI_SLAVE_SANITY_REG ) {
			if (val == 0xdeadbeef) {
				spi_drv->client_state = AWAKE;
				ret = 0;
			} else {
				BTSPI_ERR(spi_drv,"%s: sanity reg val incorrect.Either controller in bad state or not powered on\n",__func__);
				ret = -ENODEV;
			}
		}
	}
	return ret;
}

/**
 * btspi_controller_init: controller initialization during uwb on
 * @spi_drv: pointer to btspi main struct
 * return: zero if success, non-zeor otherwise
 */
static int btspi_controller_init(struct btspi_priv *spi_drv)
{

	int ret = 0;
	BTSPI_DBG(spi_drv, "%s\n",__func__);

#ifdef CONFIG_SPI_LOOPBACK_ENABLED
	spi_drv->client_state = AWAKE;
	test_drv = spi_drv;
	spi_stub_driver_reg_cb(notification_to_schedule_wq);
#else
	enable_irq(spi_drv->irq);
	/*
	 * Mark this IRQ as a wakeup source so the MSM GIC does not mask it
	 * during system suspend (deep sleep).  Without this, the BT controller
	 * asserting the IRQ line while MSM is in deep sleep is silently ignored
	 * until the next unrelated wakeup event, causing 1-5 second delays in
	 * btspi_irq() being called.  enable_irq_wake() tells the kernel to keep
	 * this IRQ unmasked in the GIC wakeup domain so it can wake the system.
	 */
	enable_irq_wake(spi_drv->irq);
	if (gpio_get_value(spi_drv->gpio)) {
		pr_err("%s: irq gpio is high which should not suppose to be high", __func__);
	}

	/* If not PM ACTIVE, wait up to BTSPI_PM_ACTIVE_WAIT_MS before issuing SPI transfers. */
#ifdef CONFIG_SLEEP
	if (atomic_read(&spi_drv->pm_state) != BTSPI_PM_ACTIVE)
		spi_drv->pm_active_wait_ms = btspi_wait_for_pm_active(spi_drv);
#endif

	ret = btspi_wakeup_client(spi_drv, NUM_OF_TRIALS_DURING_OPEN);

	if (ret < 0 && gpio_get_value(spi_drv->gpio)) {
		ret = btspi_register_xfer(spi_drv, SPI_SLAVE_SANITY_REG, SPI_REGISTER_READ);
		if (ret < 0) {
			BTSPI_ERR(spi_drv, "%s:BtSpiError Controller is in bad state or not powered on: %d\n",__func__, ret);
			spi_drv->client_state = ASLEEP;
			return -ENODEV;
		} else {
			spi_drv->client_state = AWAKE;
		}
	}
#endif
	if (spi_drv->client_state == AWAKE) {
		ret = btspi_register_xfer(spi_drv, SPI_SLAVE_DEVICE_ID_REG, SPI_REGISTER_READ);
		if (ret < 0) {
			BTSPI_ERR(spi_drv, "%s:BtSpiError SPI_SLAVE_DEVICE_ID_REG read failed: %d\n",__func__, ret);
			return ret;
		}
		BTSPI_DBG(spi_drv,"%s: slave dev id read\n",__func__);
		ret = btspi_register_xfer(spi_drv, SPI_SLAVE_STATUS_REG, SPI_REGISTER_READ);
		if (ret < 0) {
			BTSPI_ERR(spi_drv, "%s:BtSpiError SPI_SLAVE_STATUS_REG read failed: %d\n",__func__, ret);
			return ret;
		}
		BTSPI_DBG(spi_drv,"%s:status reg read\n",__func__);
		ret = btspi_register_xfer(spi_drv, SPI_SLAVE_CONFIG_REG, SPI_REGISTER_READ);
		if (ret < 0) {
			BTSPI_ERR(spi_drv, "%s:BtSpiError SPI_SLAVE_STATUS_REG read failed: %d\n",__func__, ret);
			return ret;
		}

		ret = btspi_register_xfer(spi_drv, SPI_SLAVE_CONFIG_REG, SPI_REGISTER_WRITE);
		if (ret < 0) {
			BTSPI_ERR(spi_drv, "%s:BtSpiError SPI_SLAVE_STATUS_REG read failed: %d\n",__func__, ret);
			return ret;
		}

		ret = btspi_register_xfer(spi_drv, SPI_SLAVE_CONFIG_REG, SPI_REGISTER_READ);
		if (ret < 0) {
			BTSPI_ERR(spi_drv, "%s:BtSpiError SPI_SLAVE_STATUS_REG read failed: %d\n",__func__, ret);
			return ret;
		}

		BTSPI_DBG(spi_drv,"%s:read slave sanity reg\n",__func__);
		ret = btspi_register_xfer(spi_drv, SPI_SLAVE_SANITY_REG, SPI_REGISTER_READ);
		if (ret < 0) {
			BTSPI_ERR(spi_drv, "%s:BtSpiError init failed, bailing out\n",__func__);
			return ret;
		}
		BTSPI_DBG(spi_drv,"%s:slave config written\n",__func__);
		ret = btspi_read_context_info(spi_drv, false);
		if (ret < 0) {
			BTSPI_ERR(spi_drv, "%s:BtSpiError btspi_read_context_info, init failed: %d\n",__func__, ret);
			return ret;
		}
	}
	return ret;
}

/**
 * btspi_create_workers: create kthread workers for a BT session
 * @spi_drv: pointer to main btspi struct
 * return: zero on success, non-zero otherwise
 */
static int btspi_create_workers(struct btspi_priv *spi_drv)
{
	struct sched_param param = { .sched_priority = 80 };
	int ret;

	/* Re-init works to clear stale work->worker pointers from the
	 * previous session; avoids WARN_ON in kthread_queue_work(). */
	kthread_init_work(&spi_drv->send_msg, btspi_send_msg);
	kthread_init_work(&spi_drv->bh_work, btspi_handle_work);

	spi_drv->kwriter = kthread_create_worker(0, "kthread_btspi_writer");
	if (IS_ERR(spi_drv->kwriter)) {
		BTSPI_ERR(spi_drv, "%s failed to create writer worker thread", __func__);
		ret = PTR_ERR(spi_drv->kwriter);
		spi_drv->kwriter = NULL;
		return ret;
	}
	sched_setscheduler(spi_drv->kwriter->task, SCHED_FIFO, &param);

	spi_drv->kreader = alloc_workqueue("spi_reader_wq",
					   WQ_UNBOUND | WQ_HIGHPRI, 0);
	if (!spi_drv->kreader) {
		BTSPI_ERR(spi_drv, "%s failed to alloc reader workqueue", __func__);
		kthread_destroy_worker(spi_drv->kwriter);
		spi_drv->kwriter = NULL;
		return -ENOMEM;
	}

	param.sched_priority = 81;
	spi_drv->bh_worker = kthread_create_worker(0, "kthread_btspi_bh");
	if (IS_ERR(spi_drv->bh_worker)) {
		BTSPI_ERR(spi_drv, "%s failed to create bh worker thread", __func__);
		ret = PTR_ERR(spi_drv->bh_worker);
		spi_drv->bh_worker = NULL;
		destroy_workqueue(spi_drv->kreader);
		spi_drv->kreader = NULL;
		kthread_destroy_worker(spi_drv->kwriter);
		spi_drv->kwriter = NULL;
		return ret;
	}
	sched_setscheduler(spi_drv->bh_worker->task, SCHED_FIFO, &param);

	return 0;
}

/**
 * btspi_destroy_workers: destroy kthread workers at end of BT session
 * @spi_drv: pointer to main btspi struct
 */
static void btspi_destroy_workers(struct btspi_priv *spi_drv)
{
	if (spi_drv->bh_worker) {
		kthread_destroy_worker(spi_drv->bh_worker);
		spi_drv->bh_worker = NULL;
	}
	if (spi_drv->kreader) {
		flush_workqueue(spi_drv->kreader);
		destroy_workqueue(spi_drv->kreader);
		spi_drv->kreader = NULL;
	}
	if (spi_drv->kwriter) {
		kthread_destroy_worker(spi_drv->kwriter);
		spi_drv->kwriter = NULL;
	}
}

static int btspi_open(struct inode *inode, struct file *filp)
{
	struct btspi_priv *spi_drv;
	struct btspi_user *usr;
	struct cdev *cdev;
	struct btspi_chrdev *btspi_cdev;
	int rc = 0, ret=0;

	rc = iminor(inode);
	if (rc >= MAX_DEV) {
		pr_err("%s Err spi dev minor:%d\n", __func__, rc);
		return -ENODEV;
	}

	cdev = inode->i_cdev;
	btspi_cdev = container_of(cdev, struct btspi_chrdev, c_dev[rc]);
	if (!btspi_cdev) {
		pr_err("%s: chrdev is null\n",__func__);
		return -EINVAL;
	}
	spi_drv = container_of(btspi_cdev, struct btspi_priv, chrdev);
	if (!spi_drv) {
		pr_err("%s: btspi is null\n",__func__);
		return -ENODEV;
	}
	BTSPI_ERR(spi_drv, "%s: *** BT ON START *** rc=%d PID=%d stale_irq_retry_success_cnt=%d pm_usage=%d\n",
		  __func__, rc, current->pid,
		  atomic_read(&spi_drv->stale_irq_retry_success_cnt),
		  atomic_read(&spi_drv->dev->power.usage_count));
	mutex_lock(&spi_drv->state_lock);
 	usr = &spi_drv->user[rc];
	if (usr->is_active) {
		BTSPI_ERR(spi_drv, "%s BtSpiError spi open without release\n", __func__);
		ret = -EBUSY;
		goto end;
    }
	
    ret = btspi_allocate_memory(spi_drv);
	if (ret < 0) {
		goto end;
	}
	if (!spi_drv->client_irq_buf) {
		spi_drv->client_irq_buf = btspi_kzalloc(spi_drv, IRQ_WRITE_SIZE);
		if (!spi_drv->client_irq_buf) {
			BTSPI_ERR(spi_drv, "%s:BtSpiError client_irq_buf mem alloc failed\n", __func__);
			ret = -ENOMEM;
			goto end;
		}
	}
	spi_drv->spi_protocol_ver = SPI_PROTOCOL_INVALID;
	spi_drv->client.HBUF_LEN = 0;
	spi_drv->read_pending = false;
	/*
	 * Reset per-session tunable parameters to their defaults on every
	 * open() so that a previous session's ioctl overrides do not bleed
	 * into the next BT-on cycle.
	 *
	 * nop_cmd_len  : restored to NOP_CMD_LEN (100 bytes).  The buffer
	 *                was (re-)allocated by btspi_allocate_memory() above,
	 *                so it is safe to set the length back to the default.
	 * crf_retry_max: restored to WRITE_RETRY (2).
	 * irq_seq      : reset to 0 so stale-IRQ detection starts from a
	 *                clean baseline for this session.
	 */
        spi_drv->nop_cmd_len  = NOP_CMD_LEN;
        spi_drv->crf_retry_max = WRITE_RETRY;
        atomic_set(&spi_drv->irq_seq, 0);
        /*
         * Clear the stale-IRQ retry failure flag so each BT-on session
         * starts with a clean slate.  User space reads this via
         * BTSPI_GET_STALE_IRQ_RETRY_FAIL_CNT ioctl.
         */
        atomic_set(&spi_drv->stale_irq_retry_fail_flag, 0);
        atomic_set(&spi_drv->write_err_code, 0);
        atomic_set(&spi_drv->soc_err_code, BTSPI_ERR_NONE);
        BTSPI_DBG(spi_drv, "%s: nop_cmd_len=%u crf_retry_max=%u irq_seq reset stale_fail_flag cleared\n",
                  __func__, spi_drv->nop_cmd_len, spi_drv->crf_retry_max);
        if (!spi_drv->client_init) {
		ret = btspi_create_workers(spi_drv);
		if (ret < 0) {
			BTSPI_ERR(spi_drv, "%s failed to create worker threads\n", __func__);
			goto end;
		}
		spi_drv->sleep_enabled = false;
#ifdef CONFIG_SLEEP
		/*
		 * Recover from stale PM state before calling pm_runtime_get_sync():
		 * - If PM was disabled (-EINVAL): re-enable with autosuspend settings.
		 * - If RPM_ERROR state (-EPERM): clear via pm_runtime_set_active().
		 * Safe at open time since btspi_runtime_resume() returns 0 when usr_cnt==0.
		 */
		if (!pm_runtime_enabled(spi_drv->dev)) {
			BTSPI_ERR(spi_drv,
				"%s: runtime PM disabled at open, re-enabling\n",
				__func__);
			pm_runtime_enable(spi_drv->dev);
			pm_runtime_set_autosuspend_delay(spi_drv->dev, SPI_AUTOSUSPEND_DELAY);
			pm_runtime_use_autosuspend(spi_drv->dev);
		}
		if (pm_runtime_status_suspended(spi_drv->dev)) {
			BTSPI_ERR(spi_drv,
				"%s: device suspended at open, calling pm_runtime_set_active\n",
				__func__);
			pm_runtime_set_active(spi_drv->dev);
		}
		/*
		 * Ensure the SPI bus is active before sending any commands to
		 * the controller.  Without this, the bus may still be runtime-
		 * suspended (pm_state = RUNTIME_SUSPENDED at probe time) and
		 * every SPI transfer will fail with -ETIMEDOUT (-110).
		 */
		ret = pm_runtime_get_sync(spi_drv->dev);
		if (ret < 0) {
			BTSPI_ERR(spi_drv,
				"%s: pm_runtime_get_sync failed: %d, aborting init\n",
				__func__, ret);
			pm_runtime_put_noidle(spi_drv->dev);
			btspi_destroy_workers(spi_drv);
			goto end;
		}
		BTSPI_ERR(spi_drv, "%s: pm_state=%s before controller init\n",
			  __func__,
			  btspi_pm_state_str(atomic_read(&spi_drv->pm_state)));
#endif

		spi_drv->client_state = ASLEEP;
		if ((ret = btspi_controller_init(spi_drv)) < 0 ||
			(ret = btspi_validate_memory(spi_drv)) < 0) {
			BTSPI_ERR(spi_drv, "%s:BtSpiError controller init failed\n", __func__);
			btspi_kfree(spi_drv, (void **)&spi_drv->client_irq_buf);
			disable_irq_wake(spi_drv->irq);
			disable_irq(spi_drv->irq);
			spi_drv->client_init = false;
			btspi_free_allocated_memory(spi_drv);
			btspi_destroy_workers(spi_drv);
#ifdef CONFIG_SLEEP
			pm_runtime_put_noidle(spi_drv->dev);
#endif
			goto end;
		}
#ifdef CONFIG_SLEEP
		/* Init succeeded; mark last busy and drop the reference so
		 * autosuspend can fire when the bus goes idle. */
		pm_runtime_mark_last_busy(spi_drv->dev);
		pm_runtime_put_autosuspend(spi_drv->dev);
#endif
	}
	usr = &spi_drv->user[rc];
	usr->id = rc;
	/* Reset release_done so btspi_shutdown() waits for this cycle's
	 * btspi_release() to complete before calling btspi_remove(). */
	reinit_completion(&usr->release_done);
	usr->is_active = true;
	init_waitqueue_head(&usr->readq);
	init_waitqueue_head(&usr->readwq);
	init_completion(&usr->sync_wait);
	INIT_KFIFO(usr->user_fifo);
	filp->private_data = usr;
	spi_drv->usr_cnt++;
end:
	mutex_unlock(&spi_drv->state_lock);
	return ret;
}

static ssize_t btspi_write(struct file *filp, const char __user *buf, size_t len, loff_t *f_pos)
{
	struct btspi_priv *spi_drv;
	struct btspi_user *usr;
	struct spi_usr_request *user_req;
	struct btspi_packet user_pkt;
	void *data_buf = NULL;
	int ret,rc;
	int err_code = 0;

	if (!filp || !buf || !len || !filp->private_data) {
		pr_err("%s: Null pointer\n", __func__);
		return -EINVAL;
	}
	usr = filp->private_data;
	spi_drv = container_of(usr, struct btspi_priv, user[usr->id]);
	if (!spi_drv) {
		pr_err("%s: spi_drv is null\n",__func__);
		ret = -ENODEV;
		goto end;
	}
	if (!spi_drv->client_init) {
		pr_err("%s: controller is not initialized\n",__func__);
		return -EINVAL;
	}
	user_req = &user_pkt.user_req;
	atomic_set(&spi_drv->write_err_code, 0);
	rc = usr->id;
	user_pkt.id = rc;
	BTSPI_DBG(spi_drv, "%s PID =%d\n", __func__, current->pid);
	if (len != sizeof(struct spi_usr_request)) {
		BTSPI_ERR(spi_drv, "%sInvalid write request length: %lu, expected: %lu\n",
								__func__, len, sizeof(struct spi_usr_request));
		return -EINVAL;
	}
	if (copy_from_user(user_req, buf, len)) {
		BTSPI_ERR(spi_drv, "%s:BtSpiError copy_from_user err\n",__func__);
		return -EFAULT;
	}

	if (!spi_drv->is_btspi_log_disabled) {
		BTSPI_DBG(spi_drv,"%s command = %d, len = %d, sleep bit = %d\n",
					__func__, user_req->cmd, user_req->data_len, user_req->reserved[0]);
	}
	//spi_drv->sleep_enabled = (user_req->reserved[0] & SPI_SLEEP_CMD_BIT);
	spi_drv->add_header = (user_req->reserved[0] & 0x40);
	if ((user_req->cmd == USER_WRITE) || (user_req->cmd == DO_SSR)) {
		if (user_req->cmd == DO_SSR) {
			BTSPI_ERR(spi_drv,"%s crash cmd received\n",__func__);
			spi_drv->do_ssr = true;
		}
		data_buf = btspi_kzalloc(spi_drv, user_req->data_len);
		if (!data_buf) {
			BTSPI_ERR(spi_drv,"%s: buffer alloc failed\n",__func__);
			return -ENOMEM;
		}
		if (copy_from_user(data_buf, user_req->data_buf, user_req->data_len)) {
			BTSPI_ERR(spi_drv, "%s:BtSpiError data buffer copy failed\n",__func__);
			return -EFAULT;
		}
		user_req->data_buf = data_buf;
		btspi_prepare_data_log(spi_drv, "spi write", (char *)data_buf,
								user_req->data_len, 0, user_req->data_len);

		/* Track TX activity for suspend decisions */
		spi_drv->last_tx_time = jiffies;
	} else if (user_req->cmd == SRESET) {
		BTSPI_ERR(spi_drv, "%s: BTSPIERROR Triggering Soft Reset\n", __func__);
#ifdef CONFIG_SLEEP
		ret = pm_runtime_get_sync(spi_drv->dev);
		if (ret < 0) {
			BTSPI_ERR(spi_drv, "%s:BtSpiError Err pm get sync, with err = %d\n",__func__,ret);
			pm_runtime_put_noidle(spi_drv->dev);
			pm_runtime_set_suspended(spi_drv->dev);
			return ret;
		}
#endif
		ret = btspi_soft_reset(spi_drv);
		if (ret >= 0)
				ret = len;
		goto end;
	} else if (user_req->cmd == BTSPI_CONTEXT_SYNC) {
		if (spi_drv->spi_protocol_ver > SPI_PROTOCOL_V1) {
			BTSPI_ERR(spi_drv, "%s: Higher protocol version is already enabled\n",__func__);
			ret = len;
			return ret;
		}
		spi_drv->context_sync_ongoing = true;
#ifdef CONFIG_SLEEP
				ret = pm_runtime_get_sync(spi_drv->dev);
				if (ret < 0) {
					BTSPI_ERR(spi_drv, "%s:BtSpiError Err pm get sync, with err = %d\n",__func__,ret);
					pm_runtime_put_noidle(spi_drv->dev);
					pm_runtime_set_suspended(spi_drv->dev);
					return ret;
				}
#endif
		btspi_send_byte_cmd(spi_drv, PROTOCOL_SWITCH_CMD_BYTE);
		if (wait_event_interruptible_timeout(spi_drv->sync_wait,
			!spi_drv->context_sync_ongoing, msecs_to_jiffies(XFER_PROT_VER_CHANGE)) <= 0) {
			BTSPI_ERR(spi_drv, "%s:BtSpiError err timeout for sync_wait\n",__func__);
			return -ETIMEDOUT;
		}

		ret = btspi_validate_memory(spi_drv);
		if (ret < 0) {
			BTSPI_ERR(spi_drv, "%s:BtSpiError memory validation failed after context sync, err=%d\n",
				__func__, ret);
			return ret;
		}
		BTSPI_ERR(spi_drv, "%s: protocol context switch completed, returning len = %ld\n", __func__, len);
#ifdef CONFIG_SLEEP
	//BTSPI_ERR(spi_drv, "%s: btspi_runtime_mark_last_busy",__func__);
	pm_runtime_mark_last_busy(spi_drv->dev);
	pm_runtime_put_autosuspend(spi_drv->dev);
#endif
	return len;
	} else {
		BTSPI_ERR(spi_drv,"%s: command not handled\n",__func__);
		return -EINVAL;
	}
#ifdef CONFIG_SLEEP
		ret = pm_runtime_get_sync(spi_drv->dev);
		if (ret < 0) {
			BTSPI_ERR(spi_drv, "%s:BtSpiError Err pm get sync, with err = %d\n",__func__,ret);
			pm_runtime_put_noidle(spi_drv->dev);
			pm_runtime_set_suspended(spi_drv->dev);
			btspi_kfree(spi_drv, (void **)&data_buf);
			return ret;
		}
#endif

	mutex_lock(&spi_drv->queue_lock);
	spin_lock(&spi_drv->tx_list_lock);
	list_add_tail(&user_pkt.list, &spi_drv->tx_list);
	spin_unlock(&spi_drv->tx_list_lock);
	ret = btspi_transfer(spi_drv, &spi_drv->user[rc], len);
	err_code = atomic_read(&spi_drv->write_err_code);
	if ((ret != -ETIMEDOUT) && (err_code < 0)) {
		ret = err_code;
		BTSPI_ERR(spi_drv, "%s: Write Failure=%d\n", __func__, ret);
	}
	if (ret != -ETIMEDOUT &&
	    atomic_read(&spi_drv->soc_err_code) == BTSPI_ERR_SOC_WAKEUP_FAILED) {
		ret = -ENODEV;
		BTSPI_ERR(spi_drv, "%s: SOC wakeup failed, soc_err_code=%d\n",
			  __func__, BTSPI_ERR_SOC_WAKEUP_FAILED);
	}
	if (data_buf) {
		btspi_kfree(spi_drv, (void **)&data_buf);
	}
	spin_lock(&spi_drv->tx_list_lock);
	list_del(&user_pkt.list);
	spin_unlock(&spi_drv->tx_list_lock);
	mutex_unlock(&spi_drv->queue_lock);
end:
#ifdef CONFIG_SLEEP
	//BTSPI_ERR(spi_drv, "%s: btspi_runtime_mark_last_busy",__func__);
	pm_runtime_mark_last_busy(spi_drv->dev);
	pm_runtime_put_autosuspend(spi_drv->dev);
#endif
	return ret;
}

static ssize_t btspi_read(struct file *filp, char __user *buf, size_t count, loff_t *ppos)
{
	struct btspi_user *usr;
	struct btspi_priv *spi_drv;
	int ret, use;
#ifdef CONFIG_SLEEP
	int status;
#endif
	if (!filp || !filp->private_data) {
		pr_err("%s Err Null pointer\n", __func__);
		return -EINVAL;
	}
	usr = filp->private_data;
	spi_drv = container_of(usr, struct btspi_priv, user[usr->id]);
	if (!spi_drv) {
		pr_err("%s: spi_drv is null\n",__func__);
		return -EINVAL;
	}
	if (!spi_drv->client_init) {
		pr_err("%s: controller is not initialized\n",__func__);
		return -EINVAL;
	}

#ifdef CONFIG_SPI_LOOPBACK_ENABLED
	if (!atomic_read(&usr->rx_avail))
		queue_work(spi_drv->bh_work_wq, &spi_drv->bh_work);
#endif

	ret = wait_event_interruptible(usr->readq, atomic_read(&usr->rx_avail));

	if (ret < 0) {
		BTSPI_ERR(spi_drv,"%s: Err wait interrupt ret=%d\n",__func__, ret);
		return ret;
	}

	/* Serialize rskb access with btspi_release() to prevent NULL deref in btspi_kfree(). */
	mutex_lock(&spi_drv->state_lock);

	if (!usr->rskb && atomic_read(&usr->rx_avail)) {
		BTSPI_DBG(spi_drv,"%s: data available to read\n",__func__);
		usr->rskb = kzalloc(sizeof(struct spi_client_request), GFP_ATOMIC);
		if (!usr->rskb) {
			/* kzalloc failed: kfifo_get(NULL) would corrupt memory. */
			BTSPI_ERR(spi_drv, "%s:BtSpiError rskb alloc failed\n",
				  __func__);
			mutex_unlock(&spi_drv->state_lock);
			return -ENOMEM;
		}
		ret = kfifo_get(&usr->user_fifo, usr->rskb);
		if (!ret) {
			BTSPI_ERR(spi_drv, "%s:BtSpiError fifo is empty (?)\n",__func__);
			kfree(usr->rskb);
			usr->rskb = NULL;
			mutex_unlock(&spi_drv->state_lock);
			return -EAGAIN;
		}

		usr->rdata = usr->rskb->data_buf;
		usr->rdata_len = usr->rskb->data_len;
	}

	if (!usr->rskb) {
		BTSPI_ERR(spi_drv, "%s:no data to read from fifo (?)\n",__func__);
		mutex_unlock(&spi_drv->state_lock);
		return -EAGAIN;
	}

	use = min_t(size_t, count, usr->rdata_len);
	ret = copy_to_user(buf, usr->rdata, use);
	if (ret) {
		BTSPI_ERR(spi_drv,"%s: copy to user databuf failed\n",__func__);
		mutex_unlock(&spi_drv->state_lock);
		return -EAGAIN;
	}

	btspi_prepare_data_log(spi_drv, "spi read", usr->rdata,
				use, 0, use);

	usr->rdata +=use;
	usr->rdata_len -= use;

	if (!usr->rdata_len) {
		atomic_dec(&usr->rx_avail);
		/* state_lock held: rskb is guaranteed non-NULL here. */
		btspi_kfree(spi_drv, (void **)&usr->rskb->data_buf);
		kfree(usr->rskb);
		usr->rdata = NULL;
		usr->rskb = NULL;
	}
	ret = (ret < 0) ? ret : use;

	mutex_unlock(&spi_drv->state_lock);

	if (usr->fifo_full && kfifo_len(&usr->user_fifo) < MAX_CLIENT_PKTS) {
		usr->fifo_full = false;
		if (usr->read_pending) {
			usr->read_pending = false;
#ifdef CONFIG_SLEEP
			status = pm_runtime_get_sync(spi_drv->dev);
			if (status < 0) {
				BTSPI_ERR(spi_drv, "%s:BtSpiError pm get sync err=%d\n", __func__, status);
				pm_runtime_put_noidle(spi_drv->dev);
				pm_runtime_set_suspended(spi_drv->dev);
				return status;
			}
#endif
			queue_work(spi_drv->kreader, &spi_drv->read_msg);
#ifdef CONFIG_SLEEP
			pm_runtime_mark_last_busy(spi_drv->dev);
			pm_runtime_put_autosuspend(spi_drv->dev);
#endif
		}
	}
	return ret;
}

static __poll_t btspi_poll(struct file *filp, poll_table *wait)
{
	struct btspi_priv *spi_drv;
	struct btspi_user *usr;
	__poll_t mask = 0;

	if (!filp || !filp->private_data) {
		pr_err("%s Err Null pointer\n", __func__);
		return -EINVAL;
	}
	usr = filp->private_data;
	if (!usr) {
		pr_err("%s: private data is null\n",__func__);
		return -EINVAL;
	}
	spi_drv = container_of(usr, struct btspi_priv, user[usr->id]);
	if (!spi_drv) {
		pr_err("%s: spi drv is null\n",__func__);
		return -EINVAL;
	}
	if (!spi_drv->client_init) {
		pr_err("%s: controller is not initialized\n",__func__);
		return -ENODEV;
	}
	poll_wait(filp, &usr->readwq, wait);
	if (atomic_read(&usr->rx_avail)) {
		mask = (POLLIN|POLLRDNORM);
		BTSPI_DBG(spi_drv,"%s: rx data available", __func__);
	}
	return mask;
}

static int btspi_release(struct inode *inode, struct file *filp)
{
	struct btspi_user *usr;
	struct btspi_priv *spi_drv = NULL;
	int ret = 0;

	if (!filp || !filp->private_data) {
		pr_err("%s Err Null pointer\n", __func__);
		return -EINVAL;
	}
	usr = filp->private_data;
	if (!usr) {
		pr_err("%s: private data is null\n",__func__);
		return -EINVAL;
	}
	spi_drv = container_of(usr, struct btspi_priv, user[usr->id]);
	if (!spi_drv) {
		pr_err("%s: driver data is null\n",__func__);
		return -EINVAL;
	}
	BTSPI_ERR(spi_drv, "%s: *** BT OFF START *** PID=%d\n", __func__, current->pid);
	if (spi_drv->write_pending || spi_drv->read_pending || spi_drv->context_read_pending) {
		BTSPI_ERR(spi_drv,"%s: spi transfer in progress\n",__func__);
		usleep_range(500000, 1000000);
	}
	BTSPI_ERR(spi_drv, "%s: Before fifo size = %d\n",__func__, kfifo_len(&usr->user_fifo));
	
	/* Drain FIFO and free any remaining data buffers to prevent memory leaks */
	{
		struct spi_client_request cp;
		int drained_count = 0;
		while (kfifo_get(&usr->user_fifo, &cp)) {
			if (cp.data_buf) {
				btspi_kfree(spi_drv, (void **)&cp.data_buf);
				drained_count++;
			}
		}
		if (drained_count > 0) {
			BTSPI_ERR(spi_drv, "%s: Drained %d data buffers from FIFO to prevent leaks\n", __func__, drained_count);
		}
	}
	
	kfifo_free(&usr->user_fifo);
	BTSPI_ERR(spi_drv, "%s: After fifo size = %d\n",__func__, kfifo_len(&usr->user_fifo));

#ifdef CONFIG_SLEEP
	/*
	 * Ensure the SPI bus is active before any SPI operations during BT OFF
	 * (wakeup sequence, clear-clen, etc.).  Common for both the ASLEEP and
	 * non-ASLEEP paths below.
	 */
	ret = pm_runtime_get_sync(spi_drv->dev);
	if (ret < 0) {
		BTSPI_ERR(spi_drv,
			"%s: pm_runtime_get_sync failed: %d, skipping wakeup\n",
			__func__, ret);
		pm_runtime_put_noidle(spi_drv->dev);
		/* Clear RPM_ERROR state set by failed btspi_runtime_resume() so
		 * the next btspi_open() can call pm_runtime_get_sync() successfully. */
		pm_runtime_set_active(spi_drv->dev);
		goto skip_wakeup;
	}
	/* If not PM ACTIVE yet, wait up to BTSPI_PM_ACTIVE_WAIT_MS. */
	if (atomic_read(&spi_drv->pm_state) != BTSPI_PM_ACTIVE)
		btspi_wait_for_pm_active(spi_drv);
#endif

	if (spi_drv->spi_protocol_ver == SPI_PROTOCOL_V2 && spi_drv->client_state == ASLEEP) {
		BTSPI_ERR(spi_drv, "%s: Client asleep. Waking it up\n",__func__);
		btspi_wakeup_sequence(spi_drv);
		if (spi_drv->client_state != ASLEEP) {
			BTSPI_DBG(spi_drv, "%s: wakeup client success\n",__func__);
		} else {
			BTSPI_ERR(spi_drv, "%s:BtSpiError Failed to wakeup client\n",__func__);
		}
	}
#ifdef CONFIG_SLEEP
	pm_runtime_mark_last_busy(spi_drv->dev);
	pm_runtime_put_autosuspend(spi_drv->dev);
skip_wakeup:
#endif
	usr->is_active = false;
	spi_drv->usr_cnt--;
	BTSPI_DBG(spi_drv, "%s usr_cnt = %d\n", __func__, spi_drv->usr_cnt);
	if (spi_drv->usr_cnt == 0) {
		/*
		 * Remove wakeup capability before disabling the IRQ.
		 * Paired with enable_irq_wake() in btspi_controller_init().
		 */
		disable_irq_wake(spi_drv->irq);
		disable_irq(spi_drv->irq);
		spi_drv->client_init = false;
		kthread_flush_worker(spi_drv->bh_worker);
		kthread_flush_worker(spi_drv->kwriter);
		if (spi_drv->kreader)
			flush_workqueue(spi_drv->kreader);
		btspi_destroy_workers(spi_drv);
#ifdef CONFIG_SLEEP
		if (spi_drv->spi_protocol_ver != SPI_PROTOCOL_V2) {
			ret = btspi_clear_clen(spi_drv);
			if(ret < 0) {
				BTSPI_ERR(spi_drv,"%s: spi xfer to clear clen failed\n",__func__);
				return ret;
			}
		}
		if (spi_drv->spi_protocol_ver == SPI_PROTOCOL_V2) {
			// Wait for 100 msec before sending reset cmd byte.
			msleep(100);
			spi_drv->client_state = RESET;
			BTSPI_DBG(spi_drv, "%s:Sending RESET_CMD_BYTE\n",__func__);
			ret = btspi_send_byte_cmd(spi_drv, RESET_CMD_BYTE);
			if (ret < 0) {
				if (ret != -2) {
					BTSPI_ERR(spi_drv,"%s: failed to send sleep cmd\n",__func__);
				}
				spi_drv->client_state = AWAKE;
			}
			// Wait for 100 msec after sending reset cmd byte.
			msleep(100);
		}
		/* Allow suspend during teardown regardless of session sleep state;
		 * client_state=RESET ensures __btspi_suspend_common returns 0. */
		spi_drv->sleep_enabled = true;
		spi_drv->client_state = RESET;
		ret = pm_runtime_suspend(spi_drv->dev);
		BTSPI_DBG(spi_drv, "%s: pm_runtime_suspend status = %d\n",__func__,ret);
#endif
		btspi_kfree(spi_drv, (void **)&spi_drv->client_irq_buf);
		btspi_free_allocated_memory(spi_drv);
		spi_drv->client_irq_buf = NULL;
		spi_drv->client_init = false;
		spi_drv->sleep_enabled = false;
		//spi_drv->client.HBUF_LEN = 0;
		spi_drv->is_btspi_log_disabled = false;
		atomic_set(&usr->rx_avail, 0);
		/* Serialize with btspi_read(): wait for any in-progress read to finish. */
		mutex_lock(&spi_drv->state_lock);
		if (usr->rskb) {
			btspi_kfree(spi_drv, (void **)&usr->rskb->data_buf);
			kfree(usr->rskb);
		}
		usr->rskb = NULL;
		usr->rdata_len = 0;
		usr->rdata = NULL;
		mutex_unlock(&spi_drv->state_lock);
#ifdef CONFIG_AGGRESSIVE_SLEEP
#if (KERNEL_VERSION(6, 15, 0) > LINUX_VERSION_CODE)
		del_timer_sync(&spi_drv->client_sleep_timer);
#else
		timer_delete_sync(&spi_drv->client_sleep_timer);
#endif
#endif
	}
	BTSPI_ERR(spi_drv, "%s: memory alloc = %d pm_usage=%d\n", __func__,
		  atomic_read(&spi_drv->spi_alloc_cnt),
		  atomic_read(&spi_drv->dev->power.usage_count));
#ifdef CONFIG_SPI_LOOPBACK_ENABLED
	spi_stub_driver_unreg_cb();
#endif
	/* Signal release_done after all cleanup so btspi_shutdown() can
	 * safely call btspi_remove() without racing with this function. */
	complete(&usr->release_done);
	return ret;
}

static long btspi_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct btspi_user *usr;
	struct btspi_priv *spi_drv = NULL;
	int ret = -1;
	if (!filp || !filp->private_data) {
		pr_err("%s Err Null pointer\n", __func__);
		return -EINVAL;
	}
	usr = filp->private_data;
	if (!usr) {
		pr_err("%s: private data is null\n",__func__);
		return -EINVAL;
	}
	spi_drv = container_of(usr, struct btspi_priv, user[usr->id]);
	if (!spi_drv) {
		pr_err("%s: driver data is null\n",__func__);
		return -EINVAL;
	}

	BTSPI_ERR(spi_drv,"%s: cmd %x arg %d ",__func__,cmd,(int)arg);
	switch(cmd) {
		case BTSPI_SET_SLEEP_STATUS: {
			if ((int)arg == 0x01) {
				spi_drv->sleep_enabled = true;
			pr_info("%s: sleep:%s", __func__,
				(spi_drv->sleep_enabled == true ? "enabled":"disabled"));
			}	
			break;	
		} 
		case BTSPI_CONFIGURE_SPI_LOG: {
			if ((int)arg == 0x01) {
				spi_drv->is_btspi_log_disabled = true;
			}
			BTSPI_ERR(spi_drv, "%s: spi logging is %s", __func__,
				(spi_drv->is_btspi_log_disabled == true ? "enabled":"disabled"));
			break;	
		} 
		case BTSPI_SET_CLK_FREQ:{
			spi_drv->spi_max_freq = (u32)arg * 1000000;
			pr_info("%s: set_spi_clk_cmd_ with arg %ld spi_max_freq %u\n", __func__, arg, spi_drv->spi_max_freq);
			ret = 0;
			break;
		}
		case BTSPI_SET_CRF_RETRY: {
			/*
			 * Update the maximum number of CRF_V2 re-read retries
			 * for stale/stuck IRQ detection.  Default is WRITE_RETRY (2).
			 * Pass 0 to disable retries entirely.
			 */
			spi_drv->crf_retry_max = (u32)arg;
			BTSPI_ERR(spi_drv, "%s: crf_retry_max updated to %u\n",
				  __func__, spi_drv->crf_retry_max);
			ret = 0;
			break;
		}
		case BTSPI_SET_NOP_LEN: {
			u32 new_len = (u32)arg;
			/*
			 * Reallocate nop_cmd_buf to the requested size.
			 * Default is NOP_CMD_LEN (100) set during btspi_allocate_memory.
			 * new_len == 0 disables NOP (buffer freed, nop_cmd_len = 0).
			 */
			if (spi_drv->mem_mngr.nop_cmd_buf)
				btspi_kfree(spi_drv, (void **)&spi_drv->mem_mngr.nop_cmd_buf);
			spi_drv->nop_cmd_len = 0;
			if (new_len > 0) {
				spi_drv->mem_mngr.nop_cmd_buf =
					btspi_kzalloc(spi_drv, new_len);
				if (!spi_drv->mem_mngr.nop_cmd_buf) {
					BTSPI_ERR(spi_drv,
						"%s: nop_cmd_buf alloc failed for len %u\n",
						__func__, new_len);
					ret = -ENOMEM;
					break;
				}
				spi_drv->nop_cmd_len = new_len;
			}
                        BTSPI_ERR(spi_drv, "%s: nop_cmd_len updated to %u\n",
                                  __func__, spi_drv->nop_cmd_len);
                        ret = 0;
                        break;
        }
        case BTSPI_GET_STALE_IRQ_RETRY_FAIL_CNT: {
			/*
				* Return 1 (true) if the stale-IRQ retry loop was
				* exhausted at least once this BT-on session, or 0
				* (false) if it was never hit.
				* arg is a __user pointer to u32.
				* The flag is cleared back to 0 in btspi_open().
				*/
			u32 fail_flag = (u32)atomic_read(&spi_drv->stale_irq_retry_fail_flag);
			if (copy_to_user((void __user *)(uintptr_t)arg,
							&fail_flag, sizeof(fail_flag))) {
					BTSPI_ERR(spi_drv,
							"%s: copy_to_user failed for stale_irq_retry_fail_flag\n",
							__func__);
					ret = -EFAULT;
			} else {
					BTSPI_ERR(spi_drv,
							"%s: stale_irq_retry_fail_flag=%u\n",
							__func__, fail_flag);
					ret = 0;
			}
			break;
		}
		case BTSPI_GET_WRITE_ERR_CODE: {
			u32 err = (u32)atomic_read(&spi_drv->soc_err_code);  /* btspi_err_code value */
			if (copy_to_user((void __user *)(uintptr_t)arg,
					 &err, sizeof(err))) {
				BTSPI_ERR(spi_drv,
					"%s: copy_to_user failed for soc_err_code\n",
					__func__);
				ret = -EFAULT;
			} else {
				BTSPI_ERR(spi_drv, "%s: soc_err_code=%u\n",
					  __func__, err);
				ret = 0;
			}
			break;
		}
		default:
				pr_err("%s: Unknown IOCTL cmd (%x)\n", __func__, cmd);
				break;
	}
	return ret;
}

static struct file_operations btspi_fops = {
	.owner   = THIS_MODULE,
	.open    = btspi_open,
	.read    = btspi_read,
	.write   = btspi_write,
	.poll    = btspi_poll,
	.release = btspi_release,
	.unlocked_ioctl =  btspi_ioctl,
	.compat_ioctl   = btspi_ioctl,
};

/**
 * btspi_create_chrdev: allocate 2 char devices
 * @spi_drv: pointer to btspi main struct
 * return: zero if success, non-zeor otherwise
 */
static int btspi_create_chrdev(struct btspi_priv *spi_drv)
{
	int ret = 0, i;
	pr_info("%s PID =%d\n", __func__, current->pid);
	ret = alloc_chrdev_region(&spi_drv->chrdev.spidev, 0, MAX_DEV, "btspidev");
	if (ret < 0) {
		pr_err("%s ret: %d\n", __func__, ret);
		return ret;
	}

	btspi_cdev_major = MAJOR(spi_drv->chrdev.spidev);
	spi_drv->chrdev.btspi_class = class_create("btspidev");
	if (IS_ERR(spi_drv->chrdev.btspi_class)) {
		BTSPI_ERR(spi_drv, "%s err: %ld\n", __func__, PTR_ERR(spi_drv->chrdev.btspi_class));
		ret = PTR_ERR(spi_drv->chrdev.btspi_class);
		goto error_class_create;
	}

	for (i = 0; i < MAX_DEV; i++) {
		cdev_init(&spi_drv->chrdev.c_dev[i], &btspi_fops);
		spi_drv->chrdev.c_dev[i].owner = THIS_MODULE;
		spi_drv->chrdev.major = btspi_cdev_major;
		spi_drv->chrdev.minor = i;
		ret = cdev_add(&spi_drv->chrdev.c_dev[i], MKDEV(btspi_cdev_major,i), 1);
		if (ret < 0) {
			BTSPI_ERR(spi_drv, "%s ret: %d\n", __func__, ret);
			goto class_destory;
		}
		if (i) {
			spi_drv->chrdev.class_dev = device_create(spi_drv->chrdev.btspi_class, NULL,
								MKDEV(btspi_cdev_major,i),
								NULL, "btspi");
		} else {
			spi_drv->chrdev.class_dev = device_create(spi_drv->chrdev.btspi_class, NULL,
								MKDEV(btspi_cdev_major,i),
								NULL, "spibt");
		}
		if (IS_ERR(spi_drv->chrdev.class_dev)) {
			ret = PTR_ERR(spi_drv->chrdev.class_dev);
			BTSPI_ERR(spi_drv, "%s ret: %d\n", __func__, ret);
			goto error_device_add;
		}
	}
	return 0;

error_device_add:
	for (i = 0; i < MAX_DEV; i++) {
		cdev_del(&spi_drv->chrdev.c_dev[i]);
	}
class_destory:
	class_destroy(spi_drv->chrdev.btspi_class);
error_class_create:
	unregister_chrdev_region(MKDEV(btspi_cdev_major, 0), MINORMASK);
	return ret;
}

static int btspi_configure_isr(struct btspi_priv *spi_drv)
{
	struct device *dev = spi_drv->dev;
	int ret = 0;

	spi_drv->gpio = of_get_named_gpio(spi_drv->spi->dev.of_node, "qcom,irq-gpio", 0);
	gpio_direction_input(spi_drv->gpio);
	spi_drv->irq = gpio_to_irq(spi_drv->gpio);
	irq_set_status_flags(spi_drv->irq, IRQ_NOAUTOEN);

	BTSPI_DBG(spi_drv, "%s gpio:%d irq = %d\n", __func__,
		      spi_drv->gpio, spi_drv->irq);

	ret = devm_request_irq(dev, spi_drv->irq, btspi_irq,
				IRQF_TRIGGER_RISING, dev_name(dev), spi_drv);
	return ret;
}

static void btspi_init_params(struct btspi_priv *spi_drv)
{
	int i;

	spi_drv->usr_cnt = 0;
	spi_drv->client_init = false;
	atomic_set(&spi_drv->bh_pending, 0);
	spi_drv->client_state = ASLEEP;

	kthread_init_work(&spi_drv->send_msg, btspi_send_msg);
	INIT_WORK(&spi_drv->read_msg, btspi_handle_read);

	mutex_init(&spi_drv->queue_lock);
	mutex_init(&spi_drv->xfer_lock);
	mutex_init(&spi_drv->xfer1_desc_lock);
	mutex_init(&spi_drv->state_lock);
	mutex_init(&spi_drv->read_lock);
	mutex_init(&spi_drv->irq_lock);
	mutex_init(&spi_drv->mem_lock);
	mutex_init(&spi_drv->sleep_lock);
	mutex_init(&spi_drv->wakeup_lock);
	mutex_init(&spi_drv->tx_lock);


	init_waitqueue_head(&spi_drv->readq);
	INIT_LIST_HEAD(&spi_drv->tx_list);
	spin_lock_init(&spi_drv->tx_list_lock);
	INIT_LIST_HEAD(&spi_drv->rx_list);

	init_waitqueue_head(&spi_drv->sync_wait);
	init_completion(&spi_drv->wake_wait);
	init_completion(&spi_drv->buff_wait);
	init_completion(&spi_drv->resume_wait);
	atomic_set(&spi_drv->check_resume_wait, FALSE);

	kthread_init_work(&spi_drv->bh_work, btspi_handle_work);

	spi_message_init(&spi_drv->spi_msg1);
	spi_message_add_tail(&spi_drv->spi_xfer1, &spi_drv->spi_msg1);

	spi_message_init(&spi_drv->spi_tx_msg1);
	spi_message_add_tail(&spi_drv->spi_tx_xfer1, &spi_drv->spi_tx_msg1);

	spi_message_init(&spi_drv->spi_nop_msg);
	spi_message_add_tail(&spi_drv->spi_xfer_nop, &spi_drv->spi_nop_msg);

	/* Initialize activity tracking fields */
	spi_drv->last_tx_time = 0;
	spi_drv->last_irq_time = 0;

	/*
	 * nop_cmd_len defaults to NOP_CMD_LEN (100 bytes) matching the buffer
	 * allocated in btspi_allocate_memory().  Upper layer can override via
	 * BTSPI_SET_NOP_LEN ioctl after open().
	 */
	spi_drv->nop_cmd_len = NOP_CMD_LEN;

	/*
	 * crf_retry_max: maximum CRF_V2 re-read retries for stale/stuck IRQ.
	 * Defaults to WRITE_RETRY (2).  Upper layer can override via
	 * BTSPI_SET_CRF_RETRY ioctl after open().
	 */
	spi_drv->crf_retry_max = WRITE_RETRY;

	/* Initialize IRQ sequence counter (0 = no IRQ seen yet) */
	atomic_set(&spi_drv->irq_seq, 0);

        /* Initialize stale-IRQ retry success counter */
        atomic_set(&spi_drv->stale_irq_retry_success_cnt, 0);

	/* Initialize stale-IRQ retry failure flag (0 = no failure yet) */
        atomic_set(&spi_drv->stale_irq_retry_fail_flag, 0);
	atomic_set(&spi_drv->write_err_code, 0);
	atomic_set(&spi_drv->soc_err_code, BTSPI_ERR_NONE);

	/* PM state machine: start suspended (pm_runtime_get_sync not yet called) */
	spin_lock_init(&spi_drv->pm_state_lock);
	atomic_set(&spi_drv->pm_state, BTSPI_PM_RUNTIME_SUSPENDED);
	spi_drv->pm_active_wait_ms    = 0;
	spi_drv->send_msg_pm_wait_ms  = 0;

	for (i = 0; i < MAX_DEV; i++) {
		spi_drv->user[i].is_active = false;
		/* Init release_done as "done"; btspi_open() resets it to
		 * "not done" so btspi_shutdown() waits only when needed. */
		init_completion(&spi_drv->user[i].release_done);
		complete(&spi_drv->user[i].release_done);
	}
}

static int btspi_probe(struct spi_device *spi)
{
	struct btspi_priv *spi_drv;
	int ret = 0;
	struct device_node *node;
	struct device *dev = &spi->dev;

	spi_drv = devm_kzalloc(&spi->dev, sizeof(*spi_drv), GFP_KERNEL);
	if (!spi_drv) {
		pr_err("%s No Memory\n", __func__);
		return -ENOMEM;
	}

	BTSPI_INFO(spi_drv, "%s\n", __func__);
	spi_drv->spi = spi;
	spi_drv->dev = &spi->dev;
	node = spi_drv->spi->dev.of_node;
	/* Configure IRQ for ISR */
	ret = btspi_configure_isr(spi_drv);
	if (ret < 0) {
		BTSPI_ERR(spi_drv, "IRQ request failed %d\n", ret);
		goto err_free_drv;
	}
	/*
	 * Mark the device as wakeup-capable so the PM core allows
	 * enable_irq_wake() to succeed and registers the IRQ with the
	 * wakeup domain of the GIC.
	 */
	device_init_wakeup(dev, true);

	if (of_property_read_u32(node , "spi-max-freq", &spi_drv->spi_max_freq)) {
		BTSPI_ERR(spi_drv, "SPI max freq not specified\n");
		spi_drv->spi_max_freq = 10000000;
	}
	BTSPI_DBG(spi_drv, "%s: spi-max-freq = %d\n", __func__, spi_drv->spi_max_freq);
	
	ret = btspi_create_chrdev(spi_drv);
	if (ret) {
		goto err_disable_wakeup;
	}

#ifdef CONFIG_AGGRESSIVE_SLEEP
	spi_drv->sleep_wq = alloc_workqueue("spi_sleep_wq",WQ_UNBOUND|WQ_HIGHPRI, 0);
	if (!spi_drv->sleep_wq) {
			BTSPI_ERR(spi_drv, "%s:BtSpiError falied to alloc spi sleep workqueue", __func__);
			destroy_workqueue(spi_drv->sleep_wq);
			ret = -ENOMEM;
			goto err_disable_wakeup;
	}

	INIT_WORK(&spi_drv->sleep_work, btspi_handle_sleep);
	timer_setup(&spi_drv->client_sleep_timer, btspi_sleep_timeout_handler, 0);
#endif

	btspi_init_params(spi_drv);

	dev_dbg(dev, "SPI CNSS driver probe successful\n");
	spi_set_drvdata(spi, spi_drv);
	BTSPI_INFO(spi_drv, "%s: probe successful\n", __func__);

#ifdef CONFIG_SLEEP
	pm_runtime_enable(spi_drv->dev);
	pm_runtime_set_autosuspend_delay(spi_drv->dev, SPI_AUTOSUSPEND_DELAY);
	pm_runtime_use_autosuspend(spi_drv->dev);
#endif

	if (IS_ENABLED(CONFIG_IPC_LOGGING)) {
		spi_drv->ipc = ipc_log_context_create(MAX_NUM_PAGES, dev_name(dev), 0);
		if (!spi_drv->ipc)
			dev_err(dev, "Error creating IPC logs\n");
	}
	return ret;

err_disable_wakeup:
	device_init_wakeup(dev, false);
err_free_drv:
	kfree(spi_drv);
	return ret;

}

static void btspi_remove(struct spi_device *spi)
{
	struct btspi_priv *spi_drv;
	int i;

	spi_drv = spi_get_drvdata(spi);
	BTSPI_DBG(spi_drv, "%s PID =%d\n", __func__, current->pid);

	/* Undo device_init_wakeup() set in btspi_probe() */
	device_init_wakeup(spi_drv->dev, false);

#ifdef CONFIG_SLEEP
	pm_runtime_disable(spi_drv->dev);
#endif
	btspi_destroy_workers(spi_drv);
#ifdef CONFIG_AGGRESSIVE_SLEEP
	destroy_workqueue(spi_drv->sleep_wq);
#endif
	for (i = 0; i < MAX_DEV; i++) {
		device_destroy(spi_drv->chrdev.btspi_class, MKDEV(btspi_cdev_major, i));
		cdev_del(&spi_drv->chrdev.c_dev[i]);
	}
	class_unregister(spi_drv->chrdev.btspi_class);
	unregister_chrdev_region(MKDEV(btspi_cdev_major, 0), MINORMASK);
	class_destroy(spi_drv->chrdev.btspi_class);
	devm_kfree(&spi->dev, spi_drv);
	spi_set_drvdata(spi, NULL);
}

static void btspi_shutdown(struct spi_device *spi)
{
	struct btspi_priv *spi_drv = spi_get_drvdata(spi);
	int i;

	/* Wait for btspi_release() to finish before tearing down.
	 * Prevents UAF (devm_kfree racing with active fops) and kthread WARNING. */
	for (i = 0; i < MAX_DEV; i++) {
		if (!wait_for_completion_timeout(&spi_drv->user[i].release_done,
						 msecs_to_jiffies(3000))) {
			/* Timeout: release still running; skip btspi_remove()
			 * to avoid UAF. Resources leaked but system is halting. */
			pr_err("%s: timeout waiting for user[%d] release_done, skipping btspi_remove to avoid UAF\n",
			       __func__, i);
			return;
		}
	}

	btspi_remove(spi);
	pr_err("%s PID =%d\n", __func__, current->pid);
}

/**
 * btspi_client_state_str - return a human-readable name for a client_state value
 * @state: one of ASLEEP / AWAKE_PENDING / CLIENT_WAKEUP / AWAKE / RESET
 */
static const char *btspi_client_state_str(int state)
{
	switch (state) {
	case ASLEEP:        return "ASLEEP";
	case AWAKE_PENDING: return "AWAKE_PENDING";
	case CLIENT_WAKEUP: return "CLIENT_WAKEUP";
	case AWAKE:         return "AWAKE";
	case RESET:         return "RESET";
	default:            return "UNKNOWN";
	}
}

/**
 * btspi_set_pm_state - set pm_state under pm_state_lock and log the transition
 * @spi_drv:   pointer to main btspi struct
 * @new_state: new btspi_pm_state value
 */
static inline void btspi_set_pm_state(struct btspi_priv *spi_drv,
				      enum btspi_pm_state new_state)
{
	unsigned long flags;
	int old_state;

	spin_lock_irqsave(&spi_drv->pm_state_lock, flags);
	old_state = atomic_read(&spi_drv->pm_state);
	atomic_set(&spi_drv->pm_state, (int)new_state);
	spin_unlock_irqrestore(&spi_drv->pm_state_lock, flags);

	BTSPI_ERR(spi_drv, "%s: pm_state [%s -> %s] client_state=%s\n", __func__,
		  btspi_pm_state_str(old_state),
		  btspi_pm_state_str((int)new_state),
		  btspi_client_state_str(spi_drv->client_state));
}

/**
 * btspi_print_pm_state - log the current pm_state
 * @spi_drv: pointer to main btspi struct
 * @caller:  call-site tag (may be NULL)
 */
static void __maybe_unused btspi_print_pm_state(struct btspi_priv *spi_drv, const char *caller)
{
	unsigned long flags;
	int state;

	spin_lock_irqsave(&spi_drv->pm_state_lock, flags);
	state = atomic_read(&spi_drv->pm_state);
	spin_unlock_irqrestore(&spi_drv->pm_state_lock, flags);

	BTSPI_ERR(spi_drv, "%s: [%s] pm_state = %s\n", __func__,
		  caller ? caller : "?",
		  btspi_pm_state_str(state));
}

static int btspi_runtime_suspend(struct device *dev)
{
#ifdef CONFIG_SLEEP
	int ret = 0;
	struct spi_device *spi = to_spi_device(dev);
	struct btspi_priv *spi_drv = spi_get_drvdata(spi);
	BTSPI_DBG(spi_drv,"%s\n",__func__);
	if (spi_drv == NULL) {
		BTSPI_ERR(spi_drv, "%s:BtSpiError spi_drv is null\n",__func__);
		return 0;
	}
	if (spi_drv->sleep_enabled == false) {
		pr_err("%s: sleep disabled", __func__);
		return -EBUSY;
	}

	/* PM state machine: entering runtime suspend */
	btspi_set_pm_state(spi_drv, BTSPI_PM_RUNTIME_SUSPENDING);

	/* DEADLOCK FIX: Use trylock to avoid deadlock with IRQ bottom half */
	if (!mutex_trylock(&spi_drv->irq_lock)) {
		BTSPI_DBG(spi_drv, "%s: irq_lock busy, deferring suspend\n", __func__);
		btspi_set_pm_state(spi_drv, BTSPI_PM_ACTIVE);
		return -EBUSY;  /* Defer suspend to avoid deadlock */
	}

	if (!mutex_trylock(&spi_drv->sleep_lock)) {
		BTSPI_DBG(spi_drv, "%s: sleep_lock busy, deferring suspend\n", __func__);
		mutex_unlock(&spi_drv->irq_lock);
		btspi_set_pm_state(spi_drv, BTSPI_PM_ACTIVE);
		return -EBUSY;  /* Defer suspend to avoid deadlock */
	}

	ret = __btspi_suspend_common(spi_drv);
	mutex_unlock(&spi_drv->sleep_lock);
	mutex_unlock(&spi_drv->irq_lock);

	/* PM state machine: update final state */
	if (ret == 0)
		btspi_set_pm_state(spi_drv, BTSPI_PM_RUNTIME_SUSPENDED);
	else
		btspi_set_pm_state(spi_drv, BTSPI_PM_ACTIVE);

	if (ret != 0 && ret != -EBUSY && ret != -EAGAIN) {
		BTSPI_DBG(spi_drv, "%s: ret=%d mapped to -EBUSY\n", __func__, ret);
		ret = -EBUSY;
	}

	BTSPI_ERR(spi_drv, "%s PID=%d ret=%d pm_usage=%d\n", __func__, current->pid, ret,
		  atomic_read(&spi_drv->dev->power.usage_count));
	return ret;
#else
	return 0;
#endif
}

static int btspi_runtime_resume(struct device *dev)
{
#ifdef CONFIG_SLEEP
	struct spi_device *spi = to_spi_device(dev);
	struct btspi_priv *spi_drv = spi_get_drvdata(spi);

	btspi_trace_log(dev, "runtime resume flush");
	pr_err("%s\n", __func__);
	if (spi_drv == NULL) {
		pr_err("%s: spi_drv is null\n",__func__);
		return 0;
	}

	/* PM state machine: entering runtime resume */
	btspi_set_pm_state(spi_drv, BTSPI_PM_RUNTIME_RESUMING);

	if (spi_drv->usr_cnt == 0) {
		pr_err("%s: no active clients\n",__func__);
		btspi_set_pm_state(spi_drv, BTSPI_PM_ACTIVE);
		return 0;
	}
	if (spi_drv->sleep_enabled == false || spi_drv->client_state == AWAKE) {
		btspi_set_pm_state(spi_drv, BTSPI_PM_ACTIVE);
		return 0;
	}
	btspi_wakeup_sequence(spi_drv);

	if (spi_drv->client_state != ASLEEP) {
		BTSPI_DBG(spi_drv, "%s: wakeup client success\n",__func__);
	} else if (spi_drv->sleep_enabled == false) {
		/* nothing to do */
	} else {
		/* Wakeup failed: log but do not return error. Returning non-zero
		 * here sets RPM_ERROR and breaks all future pm_runtime_get_sync()
		 * calls. TX path (btspi_send_msg) will retry and report -ENODEV
		 * to the write() caller if the controller remains unresponsive.
		 */
		atomic_set(&spi_drv->soc_err_code, BTSPI_ERR_SOC_WAKEUP_FAILED);
		BTSPI_ERR(spi_drv,
			"%s:BtSpiError Failed to wakeup client, soc_err_code=%d TX path will retry\n",
			__func__, BTSPI_ERR_SOC_WAKEUP_FAILED);
	}

	btspi_set_pm_state(spi_drv, BTSPI_PM_ACTIVE);
	BTSPI_ERR(spi_drv, "%s PID=%d pm_usage=%d\n", __func__, current->pid,
		  atomic_read(&spi_drv->dev->power.usage_count));
	return 0;
#endif
	return 0;
}

static int btspi_suspend(struct device *dev)
{
	int ret = 0;
#ifdef CONFIG_SLEEP

	struct spi_device *spi = to_spi_device(dev);
	struct btspi_priv *spi_drv = spi_get_drvdata(spi);

	if (spi_drv == NULL) {
		pr_err("%s: spi_drv is null\n",__func__);
		return 0;
	}

	BTSPI_ERR(spi_drv, "%s\n", __func__);

	/* PM state machine: entering system suspend */
	btspi_set_pm_state(spi_drv, BTSPI_PM_SYSTEM_SUSPENDING);

	mutex_lock(&spi_drv->irq_lock);
	if (!pm_runtime_status_suspended(spi_drv->dev)) {
		mutex_lock(&spi_drv->sleep_lock);
		ret = __btspi_suspend_common(spi_drv);
		mutex_unlock(&spi_drv->sleep_lock);
		if (ret != 0)
			BTSPI_ERR(spi_drv, "%s runtime suspend failed\n", __func__);
	}
	if (ret == 0) {
		/* Abort suspend if BH already queued (IRQ arrived before suspend decision) */
		smp_rmb();
		if (atomic_read(&spi_drv->bh_pending)) {
			BTSPI_INFO(spi_drv, "%s: BH pending, aborting suspend\n", __func__);
			ret = -EBUSY;
		} else {
			/* Set flag so BH waits for btspi_resume() before doing SPI work */
			if (atomic_read(&spi_drv->check_resume_wait) == FALSE)
				reinit_completion(&spi_drv->resume_wait);
			smp_wmb();
			atomic_set(&spi_drv->check_resume_wait, TRUE);
			smp_wmb();
		}
	}
	mutex_unlock(&spi_drv->irq_lock);

	/* PM state machine: update final state */
	if (ret == 0)
		btspi_set_pm_state(spi_drv, BTSPI_PM_SYSTEM_SUSPENDED);
	else
		btspi_set_pm_state(spi_drv, BTSPI_PM_ACTIVE);

	BTSPI_ERR(spi_drv, "%s PID=%d ret=%d pm_usage=%d\n", __func__, current->pid, ret,
		  atomic_read(&spi_drv->dev->power.usage_count));
#endif
	return ret;
}

static int btspi_resume(struct device *dev)
{
	struct spi_device *spi = to_spi_device(dev);
	struct btspi_priv *spi_drv = spi_get_drvdata(spi);
#ifdef CONFIG_SLEEP

	BTSPI_DBG(spi_drv, "%s\n", __func__);

	if (spi_drv == NULL) {
		pr_err("%s: spi_drv is null\n",__func__);
		return 0;
	}

	/* PM state machine: entering system resume */
	btspi_set_pm_state(spi_drv, BTSPI_PM_SYSTEM_RESUMING);

	if (spi_drv->usr_cnt == 0) {
		pr_err("%s: no active clients\n",__func__);
		/*
		 * BUG FIX: Even with no active clients, clear check_resume_wait
		 * if it was set by btspi_suspend().  Without this, the flag stays
		 * TRUE across BT OFF → system resume → BT ON.
		 */
		smp_rmb();
		if (atomic_read(&spi_drv->check_resume_wait)) {
			if (atomic_cmpxchg(&spi_drv->check_resume_wait, TRUE, FALSE) == TRUE) {
				smp_wmb();
				complete(&spi_drv->resume_wait);
				BTSPI_DBG(spi_drv, "%s Clearing the stale resume wait\n", __func__);
			}
		}
		btspi_set_pm_state(spi_drv, BTSPI_PM_ACTIVE);
		return 0;
	}

	/*
	 * CRITICAL FIX: Add proper memory barriers for resume synchronization
	 * Ensure we see the latest check_resume_wait value and completion is visible
	 */
	smp_rmb(); /* Ensure we see latest check_resume_wait value */
	if (atomic_read(&spi_drv->check_resume_wait)) {
		/*
		 * CRITICAL FIX: Clear the flag before completing to prevent races
		 * This ensures only one completion per suspend/resume cycle
		 */
		if (atomic_cmpxchg(&spi_drv->check_resume_wait, TRUE, FALSE) == TRUE) {
			/* Successfully cleared flag - safe to complete */
			smp_wmb(); /* Ensure completion is visible before signaling */
			complete(&spi_drv->resume_wait);
		} else {
			/* Flag was already cleared - completion already sent */
			BTSPI_DBG(spi_drv, "%s: resume completion already sent\n", __func__);
		}
	}

	/*
	 * PM state machine: system resume complete -> SYSTEM_RESUMED.
	 * The runtime_resume callback will follow and move to ACTIVE on
	 * success, or revert back to SYSTEM_RESUMED on failure.
	 */
	btspi_set_pm_state(spi_drv, BTSPI_PM_SYSTEM_RESUMED);

	/*
	 * If device was not runtime-suspended before system suspend
	 * (usage_count > 0), the PM framework won't call btspi_runtime_resume
	 * automatically. Call it directly to complete SYSTEM_RESUMED -> ACTIVE.
	 */
	if (!pm_runtime_status_suspended(spi_drv->dev)) {
		BTSPI_ERR(spi_drv, "%s: not runtime-suspended, calling btspi_runtime_resume directly\n",
			  __func__);
		return btspi_runtime_resume(dev);
	}
#endif
	BTSPI_DBG(spi_drv, "%s PID=%d pm_usage=%d\n", __func__, current->pid,
		  atomic_read(&spi_drv->dev->power.usage_count));
	return 0;
}

static const struct dev_pm_ops btspi_pm = {
	SET_RUNTIME_PM_OPS(btspi_runtime_suspend,
			   btspi_runtime_resume, NULL)
	SET_SYSTEM_SLEEP_PM_OPS(btspi_suspend,
				btspi_resume)
};
static const struct of_device_id btspi_driver_match_table[] = {
	{.compatible = "qcom,btspi", },
	{}
};

static struct spi_driver btspi_proto_driver = {
	.driver = {
			.name = "btspi-proto",
			.of_match_table = btspi_driver_match_table,
			.pm = &btspi_pm,
	},
	.probe = btspi_probe,
	.remove = btspi_remove,
	.shutdown =  btspi_shutdown,
};

module_spi_driver(btspi_proto_driver);
MODULE_DESCRIPTION("btspi protocol driver");
MODULE_LICENSE("GPL v2");
