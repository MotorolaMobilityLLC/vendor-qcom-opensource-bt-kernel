/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

/*
* SPI cnss protocol driver for UWB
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
#include <linux/version.h>
#include <linux/pm_runtime.h>
#include <linux/suspend.h>
#include <linux/device.h>
#include "spi_cnss_proto.h"
#ifdef CONFIG_SPI_LOOPBACK_ENABLED
#include "spi_stub_driver.h"
#endif
#define CREATE_TRACE_POINTS
#include "spi-cnss-trace.h"
#include <linux/vmalloc.h>

#define WRITE_RETRY 2
#define DATA_BYTES_PER_LINE 32
#define SANITY_CHECK_ITERATION 5
/*
 * CRF_IRQ_CLEAR_WAIT_MS: how long (ms) to poll per retry for the IRQ to
 * clear after a CRF_V2 read.  The wait loop exits early if GPIO goes low
 * (IRQ de-asserted) OR if irq_seq changes (new IRQ arrived and spi_cnss_irq()
 * ran).  In practice spi_cnss_irq() is scheduled ~10ms after the GPIO edge, so
 * this timeout must be > 10ms to give the irq_seq check a chance to fire.
 * 15ms provides 1.5x margin over the typical 10ms scheduling latency.
 */
#define CRF_IRQ_CLEAR_WAIT_MS 15
#define INVALID_CRF_TRIGGER_PANIC 0x50
#define BT_MINOR_DEV_NUM 0
#define UWB_MINOR_DEV_NUM 1
#define SPI_PROTOCOL_VERSION_V2 0x02
#define SPI_PROTOCOL_VERSION_V1 0x01
u32 slave_config = 0x05000000;
int user_id = 0xFFFF;
atomic_t protocol_switch_request = ATOMIC_INIT(0);
atomic_t notify_proto_switch_pending = ATOMIC_INIT(0);
struct spi_cnss_user *switch_usr;

/* Global memory regions for DDR dumps */
void *spi_cnss_mem_base;
#define HCI_PACKET_TYPE_CRASH_EVT 0xBB

#define CONFIG_SLEEP
#define CONFIG_AGGRESSIVE_SLEEP
/* Real-time thread priorities for SPI timing optimization */
#define SPI_RT_PRIORITY_WRITER    85  /* Highest priority for time-critical UWB ranging commands */
#define SPI_RT_PRIORITY_READER    84  /* Reader thread priority */
#define SPI_RT_PRIORITY_BH_WORKER 83  /* Bottom half worker priority */

#define NUM_OF_TRIALS_DURING_OPEN 10
#define NUM_OF_TRIALS_DURING_TRANS 5
static void spi_cnss_notify_data_avail(struct spi_cnss_user *user);
static void spi_cnss_reinit_xfer(struct spi_transfer* xfer, int size);
static int spi_cnss_register_xfer(struct spi_cnss_priv *spi_drv, u8 reg, u8 opcode);
void* spi_cnss_kzalloc(struct spi_cnss_priv *spi_drv, int size);
void spi_cnss_kfree(struct spi_cnss_priv *spi_drv, void **ptr);

static void spi_cnss_wakeup_sequence(struct spi_cnss_priv *spi_drv);
static int spi_cnss_send_byte_cmd(struct spi_cnss_priv *spi_drv, int cmd);
static int spi_cnss_read_context_info(struct spi_cnss_priv *spi_drv, bool is_irq);
#ifdef CONFIG_SPI_LOOPBACK_ENABLED
extern int spi_stub_driver_read(u8 *tx_buf, u8 *rx_buf);
extern bool spi_stub_driver_process_incoming_cmd(u8* tx_buf, u8* rx_buf, u8 cmd_len);
struct spi_cnss_priv *test_drv;

void notification_to_schedule_wq(void)
{
	pr_info("%s\n",__func__);
	queue_work(test_drv->bh_work_wq, &test_drv->bh_work);
}
EXPORT_SYMBOL(notification_to_schedule_wq);
#endif

/**
 * FTrace logging
 */
static void spi_cnss_trace_log(struct device *dev, const char *fmt, ...)
{
	struct va_format vaf = {
				.fmt = fmt,
	};
	va_list args;
	va_start(args, fmt);
	vaf.va = &args;
	trace_spi_cnss_log_info(dev_name(dev), &vaf);
	va_end(args);
}

/**
 * is_peri_cmd: is cmd is peri cmd
 * @id: proto ind
 * return: true if peri cmd, false otherwise
 */
static bool is_peri_cmd(u8 id)
{
	return (id == PERI_CMD ||
			id == PERI_DATA ||
			id == PERI_EVT);
}

/**
 * get_usr: get user client
 * @proto_ind: protocol indicator
 * return: uwb if UCI req/data
 */
static int get_usr(int proto_ind)
{
	int ret = UWB;
	switch (proto_ind) {
		case UCI_REQ:
		case UCI_DATA:
			ret = UWB;
			break;
		default:
			ret = BT;
	}
	return ret;
}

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
		case FW_CRASH_EVT:
			return true;
		default:
			return false;
	}
	return false;
}

/**
 * spi_cnss_notify_data_avail: notify rx available to user space
 * @usr: user-space client specific struct
 * return: void
 */
void spi_cnss_notify_data_avail(struct spi_cnss_user *usr)
{
	struct spi_cnss_priv *spi_drv = NULL;
	if (!usr) {
		pr_err("%s: usr is null\n",__func__);
		return;
	}
	spi_drv = container_of(usr, struct spi_cnss_priv, user[usr->id]);
	SPI_CNSS_DBG(spi_drv, "%s\n",__func__);
	if (!spi_drv) {
		pr_err("%s: spi drv is null\n",__func__);
		return;
	}
	SPI_CNSS_DBG(spi_drv,"%s\n",__func__);
	atomic_inc(&usr->rx_avail);
	SPI_CNSS_DBG(spi_drv,"%s: rx_avail incremented\n",__func__);
	wake_up_interruptible(&usr->readwq);
	wake_up(&usr->readq);
}

static void spi_cnss_delete_packet(struct spi_cnss_priv *spi_drv, u8* buf, struct spi_cnss_user *usr)
{
	int status;
	SPI_CNSS_DBG(spi_drv, "%s",__func__);
	spi_cnss_kfree(spi_drv,(void **)&buf);

	SPI_CNSS_DBG(spi_drv, "%s: fifo size = %d\n",__func__, kfifo_len(&usr->user_fifo));

	if (usr->fifo_full == true) {
#ifdef CONFIG_SLEEP
		status = pm_runtime_get_sync(spi_drv->dev);
		if (status < 0) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError Err pm get sync, with err = %d\n",__func__,status);
			pm_runtime_put_noidle(spi_drv->dev);
			pm_runtime_set_suspended(spi_drv->dev);
		}
#endif
		SPI_CNSS_DBG(spi_drv, "%s: read pending\n",__func__);
		usr->read_pending = false;
		kthread_queue_work(spi_drv->kreader, &spi_drv->read_msg);
#ifdef CONFIG_SLEEP
		/*
		 * Only put back the reference we actually got above.  On
		 * get_sync() failure the get was already rebalanced with
		 * pm_runtime_put_noidle(), so putting again here would be an
		 * extra put with no matching get and underflow usage_count.
		 */
		if (status >= 0) {
			pm_runtime_mark_last_busy(spi_drv->dev);
			pm_runtime_put_autosuspend(spi_drv->dev);
		}
#endif
	}

}
/**
 * spi_cnss_parse_and_enqueue: parse and queue data to FIFO
 * @spi_drv: pointer to main spi_cnss struct
 * @rx_buf: pointer to rx buffer
 * @data_len: rx data length
 * return: void
 */

static void spi_cnss_parse_and_enqueue(struct spi_cnss_priv *spi_drv,
					u8 *rx_buf, int data_len, bool crash_pkt)
{
	struct spi_client_request cp;
	struct spi_cnss_user *usr;
	int ret = 0;
	u8 index = FREAD_TX_SIZE;
#ifdef CONFIG_SPI_LOOPBACK_ENABLED
	index = 0;
#endif
	if (crash_pkt) {
		cp.proto_ind = PERI_EVT;
		cp.end_point = UWB;
	} else {
		cp.proto_ind = rx_buf[index];
		ret++;
		if (is_peri_cmd(cp.proto_ind)) {
			cp.end_point = rx_buf[index+1];
			if (cp.end_point != UWB) {
				cp.end_point = UWB;
			}
			ret++;
		} else {
			cp.end_point = get_usr(cp.proto_ind);
		}
	}
	if (spi_drv->protocol_version == SPI_PROTOCOL_VERSION_V1) {
		cp.flow_id = ret;//repurposed for offset.
		cp.data_len = (data_len - ret);
		cp.data_buf = spi_cnss_kzalloc(spi_drv, data_len);
		if (cp.data_buf) {
			memcpy((u8*)cp.data_buf, rx_buf+index, data_len);
		} else {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError failed to alloc memory\n",__func__);
			spi_drv->ipc_log_enable = false;
			return;
		}
	} else {
		cp.flow_id = ret;
		cp.data_len = (data_len - ret);
		cp.data_buf = spi_cnss_kzalloc(spi_drv, data_len);
		if (cp.data_buf) {
			memcpy((u8*)cp.data_buf, rx_buf+index, data_len);
		} else {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError failed to alloc memory\n",__func__);
			return;
		}
	}
	usr = &spi_drv->user[cp.end_point];
	ret = kfifo_put(&usr->user_fifo, cp);
	if (ret == 0/*kfifo_len(&usr.user_fifo) == MAX_CLIENT_PKTS*/) {
		SPI_CNSS_ERR(spi_drv,"%s: fifo is full\n",__func__);
		usr->fifo_full = true;
		return;
	}
	SPI_CNSS_DBG(spi_drv, "%s: notify data available\n",__func__);
	spi_cnss_notify_data_avail(usr);
}

/**
 * spi_cnss_multi_transfer: submit multi xfers to SPI core
 * @spi_drv: pointer to main spi_cnss struct
 * @xfers: pointer to spi transfer
 * @num_xfers: number of transfers to be queued
 * return: zero if spi_sync_transfer is success
 */
#ifndef CONFIG_SPI_LOOPBACK_ENABLED
static int spi_cnss_multi_transfer(struct spi_cnss_priv *spi_drv, struct spi_transfer *xfers, int num_xfers)
{
	int ret = 0;
	SPI_CNSS_DBG(spi_drv, "%s\n",__func__);
	mutex_lock(&spi_drv->xfer_lock);
	SPI_CNSS_DBG(spi_drv, "%s acquired lock \n",__func__);
	ret = spi_sync_transfer(spi_drv->spi, xfers,num_xfers);
	mutex_unlock(&spi_drv->xfer_lock);
	SPI_CNSS_DBG(spi_drv, "%s exiting \n",__func__);
	return ret;
}
#endif

/**
 * spi_cnss_single_transfer: Submit single spi msg to SPI core
 * @spi_drv: pointer to main spi_cnss struct
 * return: zero if spi_sync_transfer is success
 */
static int spi_cnss_single_transfer(struct spi_cnss_priv *spi_drv, struct spi_message *msg)
{
	int ret = 0;
	SPI_CNSS_DBG(spi_drv, "%s\n",__func__);
	mutex_lock(&spi_drv->xfer_lock);
	SPI_CNSS_DBG(spi_drv, "%s acquire lock\n",__func__);
	//ret = spi_sync(spi_drv->spi, &spi_drv->spi_msg1);
	ret = spi_sync(spi_drv->spi, msg);
	mutex_unlock(&spi_drv->xfer_lock);
	SPI_CNSS_DBG(spi_drv, "%s: exit\n",__func__);
	return ret;
}

/**
 * spi_cnss_prepare_data_log: Log data dump
 * @spi_drv: pointer to main spi_cnss struct
 * @prefix: prefix to use in log
 * @str: string to dump in log
 * @total: payload size
 * @offset: start of str position
 * @size: total size str
 * return: void
 */
static void spi_cnss_prepare_data_log(struct spi_cnss_priv *spi_drv, char *prefix,
										char *str, int total, int offset, int size)
{
	char buf[DATA_BYTES_PER_LINE * 16];
	char data[DATA_BYTES_PER_LINE * 16];
	int len = min(size, DATA_BYTES_PER_LINE);
	int offset_ = offset;
	int i = 0;
	int size_ = size;
	/*if (spi_drv->protocol_version == SPI_PROTOCOL_VERSION_V2) {
		for(i = 0; i + DATA_BYTES_PER_LINE < size; i += DATA_BYTES_PER_LINE) {
			len = min(size, DATA_BYTES_PER_LINE);
			hex_dump_to_buffer(str + i, len, DATA_BYTES_PER_LINE, 1, buf, sizeof(buf), false);
			scnprintf(data, sizeof(data), "%s[%d-%d of %d]: %s", prefix, offset_ + 1,
						offset_ + len, total, buf);
			offset_ += DATA_BYTES_PER_LINE;
			SPI_CNSS_DBG(spi_drv, "%s: %s\n", __func__, data);
		}
	}*/
	memset(buf, 0, sizeof(buf));
	memset(data, 0, sizeof(data));
	size_ -= i;
	len = min(size_, DATA_BYTES_PER_LINE);
	hex_dump_to_buffer(str + i, len, DATA_BYTES_PER_LINE, 1, buf, sizeof(buf), false);
	scnprintf(data, sizeof(data), "%s[%d-%d of %d]: %s", prefix, offset_ + 1,
				offset_ + len, total, buf);
	SPI_CNSS_DBG(spi_drv, "%s: %s\n", __func__, data);
}

/**
 * spi_cnss_kzalloc: alloc kernel memory
 * @spi_drv: pointer to main spi_cnss struct
 * @size: size of memory to allocate
 * return: pointer to allocated memory if success, null otherwise
 */
void* spi_cnss_kzalloc(struct spi_cnss_priv *spi_drv, int size)
{
	void *ptr = NULL;
	mutex_lock(&spi_drv->mem_lock);
	SPI_CNSS_DBG(spi_drv,"%s: requesting size = %d\n",__func__, size);
	ptr = kzalloc(size, GFP_ATOMIC);
	if (ptr) {
		atomic_inc(&spi_drv->spi_alloc_cnt);
		SPI_CNSS_DBG(spi_drv,"%s: Allocated Total buffers now : %d Current pointer:%p allocated size:%d\n", __func__, atomic_read(&spi_drv->spi_alloc_cnt), ptr,size);
	}
	else {
		SPI_CNSS_ERR(spi_drv,"%s: Mem alloc failed \n", __func__);
		spi_drv->ipc_log_enable = false;
	}
	mutex_unlock(&spi_drv->mem_lock);
	return ptr;
}

/**
 * spi_cnss_kfree: free allocated memory
 * @spi_drv: pointer to main spi_cnss struct
 * @ptr: pointer to allocated memory
 * return: void
 */
void spi_cnss_kfree(struct spi_cnss_priv *spi_drv, void **ptr)
{
    mutex_lock(&spi_drv->mem_lock);
    if (*ptr) {
        atomic_dec(&spi_drv->spi_alloc_cnt);
        SPI_CNSS_DBG(spi_drv, "%s: Freeing mem %p Remained allocated buffers:%d\n", __func__, *ptr, atomic_read(&spi_drv->spi_alloc_cnt));
        kfree(*ptr);
        *ptr = NULL;
    } else {
        SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError Ptr is null. Nothing to free \n", __func__);
    }
    mutex_unlock(&spi_drv->mem_lock);
}

/**
 * spi_cnss_nop_cmd: write NOP to controller
 * @spi_drv: pointer to main spi_cnss struct
 * return: spi write status
 */
static int spi_cnss_nop_cmd(struct spi_cnss_priv *spi_drv)
{
	int ret = -1;
	SPI_CNSS_DBG(spi_drv, "%s: writing NOP cmd\n", __func__);

	/*
	 * nop_cmd_len == 0 means the upper layer has not yet configured the
	 * NOP buffer length.  Silently skip the NOP write so that
	 * wakeup/transfer paths continue to work.
	 */
	if (spi_drv->nop_cmd_len == 0) {
		SPI_CNSS_DBG(spi_drv, "%s: nop_cmd_len=0, skipping NOP\n", __func__);
		return 0;
	}

	if (spi_drv->mem_mngr.nop_cmd_buf == NULL) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError buffer is null\n", __func__);
		spi_drv->ipc_log_enable = false;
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
	spi_drv->spi_xfer_nop.tx_buf   = spi_drv->mem_mngr.nop_cmd_buf;
	spi_drv->spi_xfer_nop.rx_buf   = NULL;
	spi_drv->spi_xfer_nop.len      = spi_drv->nop_cmd_len;
	spi_drv->spi_xfer_nop.speed_hz = spi_drv->spi_max_freq;

	ret = spi_cnss_single_transfer(spi_drv, &spi_drv->spi_nop_msg);
	if (ret < 0) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError spi write failed = %d\n", __func__, ret);
		spi_drv->ipc_log_enable = false;
	}
	return ret;
}

/**
 * spi_cnss_soft_reset: write NOP to controller
 * @spi_drv: pointer to main spi_cnss struct
 * return: spi write status
 */
static int spi_cnss_soft_reset(struct spi_cnss_priv *spi_drv)
{
	struct spi_transfer *xfer;
	int ret;
	u32 addr,val = 0;
	SPI_CNSS_DBG(spi_drv,"%s",__func__);

	/* Call read context info before soft reset with irq = false */

	if (spi_drv->protocol_version == SPI_PROTOCOL_VERSION_V2) {
		spi_drv->context_read_before_reset = true;
		ret = spi_cnss_read_context_info(spi_drv, false);
		if (ret < 0) {
			SPI_CNSS_ERR(spi_drv, "%s: read context info failed = %d\n", __func__, ret);
			spi_drv->context_read_before_reset = false;
			spi_drv->ipc_log_enable = false;
			return ret;
		}
		spi_drv->context_read_before_reset = false;
	}
	u8* soft_reset_buf = spi_cnss_kzalloc(spi_drv, IRQ_WRITE_SIZE);

	if (!soft_reset_buf) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError mem alloc failed\n",__func__);
		spi_drv->ipc_log_enable = false;
		return -ENOMEM;
	}
	soft_reset_buf[0] = SPI_WRITE_OPCODE;
	addr = cpu_to_be32(spi_drv->client.HCINT_BASE_ADDR);
	memcpy(&soft_reset_buf[1], &addr, ADDR_BYTES);
	val |= SOFT_RESET_IRQ;
	memcpy(&soft_reset_buf[5], &val, sizeof(u32));

	xfer = &spi_drv->spi_xfer1;
	spi_cnss_reinit_xfer(xfer, 1);

	xfer->tx_buf = soft_reset_buf;
	xfer->len = IRQ_WRITE_SIZE;
	xfer->speed_hz = spi_drv->spi_max_freq;

	ret = spi_cnss_single_transfer(spi_drv, &spi_drv->spi_msg1);
	if (ret < 0) {
		SPI_CNSS_ERR(spi_drv,"%s: write failed =  %d\n",__func__, ret);
		spi_drv->ipc_log_enable = false;
		goto end;
	}
	/*ret = spi_cnss_nop_cmd(spi_drv);
	if (ret < 0) {
		SPI_CNSS_ERR(spi_drv,"%s: NOP failed = %d\n",__func__, ret);
		spi_drv->ipc_log_enable = false;
	}*/
	if (atomic_read(&spi_drv->stale_irq_retry_fail_flag)) {
		atomic_set(&spi_drv->stale_irq_retry_fail_flag, 0);
	}
end:
	spi_cnss_kfree(spi_drv, (void **)&soft_reset_buf);
	return ret;
}

static void spi_cnss_reinit_xfer(struct spi_transfer* xfer, int size)
{
	int i;
	for(i = 0; i < size; i++) {
		xfer[i].tx_buf = NULL;
		xfer[i].rx_buf = NULL;
		xfer[i].len = 0;
	}
}

/**
 * prepare_notifiers: prepare HLEN and HCIRQ spi msg
 * @spi_drv: pointer to main spi_cnss struct
 * @xfer: pointer to spi transfer
 * @index: index to spi transfer array to be populated
 * @data_len: payload length
 * return: zero on success, non-zero otherwise
 */
#ifndef CONFIG_SPI_LOOPBACK_ENABLED
static int prepare_notifiers(struct spi_cnss_priv *spi_drv,
						struct spi_transfer *xfer, int index, int data_len)
{
	//prepare HLEN
	u8 cmnd = SPI_WRITE_OPCODE;
	u8 *txbuf, *txbuf1;
	u32 val = HOST_IRQ;
	int offset;
	u32 addr;//, len;
	if (spi_drv->mem_mngr.notifier_one == NULL ||
		spi_drv->mem_mngr.notifier_two == NULL) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError buffer is null!",__func__);
		spi_drv->ipc_log_enable = false;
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
	SPI_CNSS_DBG(spi_drv, "%s: hlen = %d\n",__func__, data_len);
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
	memcpy(txbuf1 + offset,&val, 4);
	return 0;
}
static int spi_cnss_build_transfer_v2(struct spi_cnss_priv *spi_drv,
			u8* tx_buf, u8* rx_buf, int payload_len, int len, bool update_hlen) {
	struct spi_transfer *xfer;
	int ret;
	SPI_CNSS_DBG(spi_drv,"%s\n",__func__);
	mutex_lock(&spi_drv->sleep_lock);
	SPI_CNSS_DBG(spi_drv,"%s: len = %d, payload = %d\n",__func__, len, payload_len);
	xfer = &spi_drv->spi_tx_xfer1;
	spi_cnss_reinit_xfer(xfer, 1);
	xfer->tx_buf = tx_buf;
	xfer->rx_buf = rx_buf;
	xfer->len = len;
	xfer->speed_hz = spi_drv->spi_max_freq;
	spi_drv->client.HBUF_LEN = update_hlen?payload_len:0;
#ifdef CONFIG_AGGRESSIVE_SLEEP
	if (spi_drv->client_state == ASLEEP && update_hlen && (!gpio_get_value(spi_drv->gpio))) {
		mod_timer(&spi_drv->client_sleep_timer, jiffies + msecs_to_jiffies(CLIENT_WAKE_TIME_OUT));
		spi_cnss_wakeup_sequence(spi_drv);
		if (spi_drv->client_state == AWAKE) {
			SPI_CNSS_DBG(spi_drv, "%s:reset mod timer to 100msec\n",__func__);
			mod_timer(&spi_drv->client_sleep_timer, jiffies + msecs_to_jiffies(SPI_CLIENT_SLEEP_TIME_MS));
		}
		SPI_CNSS_DBG(spi_drv, "%s: After wakeup sequence client state = %d\n",__func__, spi_drv->client_state);
		if (spi_drv->client_state == CLIENT_WAKEUP)
			spi_cnss_nop_cmd(spi_drv);
	} else if (update_hlen &&
		(spi_drv->client_state != AWAKE || gpio_get_value(spi_drv->gpio) || spi_drv->context_read_pending)) {
		SPI_CNSS_ERR(spi_drv, "%s: nop reason: client_state=%d(AWAKE=%d) gpio=%d context_read_pending=%d\n",
			__func__, spi_drv->client_state, AWAKE,
			gpio_get_value(spi_drv->gpio), spi_drv->context_read_pending);
		spi_cnss_nop_cmd(spi_drv);
		SPI_CNSS_DBG(spi_drv, "%s: After nop client state = %d\n",__func__, spi_drv->client_state);
	}
#endif
	//ret = spi_cnss_single_transfer(spi_drv);
	ret = spi_cnss_single_transfer(spi_drv, &spi_drv->spi_tx_msg1);
	if (ret < 0) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError SPI transaction failed\n",__func__);
	}
	mutex_unlock(&spi_drv->sleep_lock);
	return ret;
}
/**
 * spi_cnss_build_transfer: build spi tx msg
 * @spi_drv: pointer to main spi_cnss struct
 * @tx_buf: pointer to tx buffer
 * @rx_buf: pointer to rx buffer
 * @payload_len: payload length
 * @len: total length of tx buffer
 * return: zero on success, non-zero otherwise
 */
static int spi_cnss_build_transfer(struct spi_cnss_priv *spi_drv,
			u8* tx_buf, u8* rx_buf, int payload_len, int len, bool update_hlen)
{
	struct spi_transfer xfer[3] = {};
	//struct spi_device *spi;
	struct spi_cnss_user *user = NULL;
	int ret = 0, offset = 0, num_xfer = 0;
	mutex_lock(&spi_drv->sleep_lock);
	SPI_CNSS_DBG(spi_drv,"%s: len = %d, payload = %d\n",__func__, len, payload_len);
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
		SPI_CNSS_DBG(spi_drv,"%s: check sync_wait completion user_id = %d\n",__func__, user_id);
		if (completion_done(&user->sync_wait)) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError sync_wait completed abrubtly!",__func__);
		spi_drv->ipc_log_enable = false;
			BUG();
		}
	}
	ret = prepare_notifiers(spi_drv, xfer, offset, payload_len);
	if (ret < 0) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError failed prepare write notifier",__func__);
		mutex_unlock(&spi_drv->sleep_lock);
		spi_drv->ipc_log_enable = false;
		return ret;
	}
	num_xfer = 3;

	spi_drv->client.HBUF_LEN = update_hlen?payload_len:0;
	SPI_CNSS_DBG(spi_drv, "%s: HBUF_LEN = %d, client_state = %d\n",__func__, spi_drv->client.HBUF_LEN, spi_drv->client_state);
#ifdef CONFIG_AGGRESSIVE_SLEEP
	if (spi_drv->client_state == ASLEEP && update_hlen && (!gpio_get_value(spi_drv->gpio))) {
		mod_timer(&spi_drv->client_sleep_timer, jiffies + msecs_to_jiffies(CLIENT_WAKE_TIME_OUT));
		spi_cnss_wakeup_sequence(spi_drv);
		if (spi_drv->client_state == AWAKE) {
			SPI_CNSS_DBG(spi_drv, "%s:reset mod timer to 100msec\n",__func__);
			mod_timer(&spi_drv->client_sleep_timer, jiffies + msecs_to_jiffies(SPI_CLIENT_SLEEP_TIME_MS));
		}
		SPI_CNSS_DBG(spi_drv, "%s: After wakeup sequence client stat = %d\n",__func__, spi_drv->client_state);
		if (spi_drv->client_state == CLIENT_WAKEUP)
			spi_cnss_nop_cmd(spi_drv);
	} else if (update_hlen &&
		(spi_drv->client_state != AWAKE || gpio_get_value(spi_drv->gpio) || spi_drv->context_read_pending)) {
		SPI_CNSS_ERR(spi_drv, "%s: nop reason: client_state=%d(AWAKE=%d) gpio=%d context_read_pending=%d\n",
			__func__, spi_drv->client_state, AWAKE,
			gpio_get_value(spi_drv->gpio), spi_drv->context_read_pending);
		spi_cnss_nop_cmd(spi_drv);
		SPI_CNSS_DBG(spi_drv, "%s: After nop client stat = %d\n",__func__, spi_drv->client_state);
	}
#endif
	ret = spi_cnss_multi_transfer(spi_drv, xfer, num_xfer);
	if (ret < 0) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError SPI transaction failed\n",__func__);
		spi_drv->ipc_log_enable = false;
	}
	mutex_unlock(&spi_drv->sleep_lock);
	return ret;
}
#endif

/**
 * spi_cnss_prepare_xfer: prepare multi transfer from host to controller
 * @spi_drv: pointer to main spi_cnss struct
 * @usr_pkt: pointer to spi_cnss_packet
 * @cmd: command type
 * return: zero on success, non-zero otherwise
 */
static int spi_cnss_prepare_xfer(struct spi_cnss_priv *spi_drv,
				struct spi_cnss_packet *usr_pkt, enum cmd_type cmd)
{
	u8 *tx_buf = NULL;
	u8 *rx_buf = NULL;
	u8 cmnd;
	int alloc_size = 0;
	int offset = 0, ret;//, payload_len;//, len = 0;
	u32 addr, payload_len;
	if (spi_drv->mem_mngr.tx_payload == NULL) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError buffer is null\n",__func__);
		spi_drv->ipc_log_enable = false;
		return -ENOMEM;
	}
	if (cmd == USER_WRITE) {
		bool peri = false;
		u8 proto_ind = usr_pkt->user_req.proto_ind;
		u8 end_point = usr_pkt->user_req.end_point;
		SPI_CNSS_DBG(spi_drv,"%s: proto_ind = %d; end_point = %d\n",__func__, proto_ind, end_point);
		alloc_size = usr_pkt->user_req.data_len + PROTO_BYTE;
		if (is_peri_cmd(proto_ind)) {
			alloc_size++;
			peri = true;
		}
		if (spi_drv->protocol_version == SPI_PROTOCOL_VERSION_V1) {
			payload_len = alloc_size;
		}
		alloc_size += ((alloc_size % DATA_WORD_LEN)?
					DATA_WORD_LEN - (alloc_size % DATA_WORD_LEN) : 0);
		if (spi_drv->protocol_version == SPI_PROTOCOL_VERSION_V2) {
			payload_len = alloc_size/DATA_WORD_LEN; //payload is word
		}
		alloc_size += ADDR_BYTES + CMD_SIZE;
		if (spi_drv->protocol_version == SPI_PROTOCOL_VERSION_V2) {
			alloc_size += HLEN_MEM_SIZE;
		}
		alloc_size += ((alloc_size % DATA_WORD_LEN)?
					DATA_WORD_LEN - (alloc_size % DATA_WORD_LEN) : 0);
		tx_buf = spi_drv->mem_mngr.tx_payload;
		if (spi_drv->protocol_version == SPI_PROTOCOL_VERSION_V1) {
			memset(tx_buf, 0, spi_drv->client.HBUF_SIZE);
		} else {
			memset(tx_buf, 0, alloc_size);
		}
		cmnd = SPI_WRITE_OPCODE;
		memcpy(tx_buf + offset, &cmnd, sizeof(cmnd));
		offset += sizeof(cmnd);
		if (spi_drv->protocol_version == SPI_PROTOCOL_VERSION_V1) {
			addr = cpu_to_be32(spi_drv->client.HBUF_BASE_ADDR);
			memcpy(tx_buf+sizeof(cmnd), &addr, ADDR_BYTES);
			offset += ADDR_BYTES;
			memcpy(tx_buf+offset, &proto_ind, PROTO_BYTE);
			offset += PROTO_BYTE;
			if (peri) {
				memcpy(tx_buf+offset, &usr_pkt->user_req.end_point, PROTO_BYTE);
				offset += PROTO_BYTE;
			}
			memcpy(tx_buf+offset, usr_pkt->user_req.data_buf, usr_pkt->user_req.data_len);
		} else {
			addr = cpu_to_be32(spi_drv->client.HBUF_LEN_ADDR);
			memcpy(tx_buf+sizeof(cmnd), &addr, ADDR_BYTES);
			offset += ADDR_BYTES;
			memcpy(tx_buf+offset, &payload_len, sizeof(u32));
			offset += HLEN_MEM_SIZE;
			memcpy(tx_buf+offset, &proto_ind, PROTO_BYTE);
			offset += PROTO_BYTE;
			if (peri) {
				memcpy(tx_buf+offset, &usr_pkt->user_req.end_point, PROTO_BYTE);
				offset += PROTO_BYTE;
			}
			memcpy(tx_buf+offset, usr_pkt->user_req.data_buf, usr_pkt->user_req.data_len);
		}
#ifdef CONFIG_SPI_LOOPBACK_ENABLED
		spi_stub_driver_process_incoming_cmd(&tx_buf[5], rx_buf, payload_len);
		ret = 0;
#else
		if (spi_drv->protocol_version == SPI_PROTOCOL_VERSION_V1) {
			ret = spi_cnss_build_transfer(spi_drv, tx_buf, rx_buf, payload_len, alloc_size, true);
		} else {
			ret = spi_cnss_build_transfer_v2(spi_drv, tx_buf, rx_buf, payload_len, alloc_size, true);
		}
#endif
		return ret;
	}
	return 0;
}

/**
 * spi_cnss_clear_clen: clear clen after successful read
 * @spi_drv: pointer to main spi_cnss struct
 * return: zero on success, non-zero otherwise
 */
#ifndef CONFIG_SPI_LOOPBACK_ENABLED
static int spi_cnss_clear_clen(struct spi_cnss_priv *spi_drv)
{
	struct spi_transfer xfer[2] = {};
	u8 *txbuf,*txbuf1, offset = 0;
	int ret = 0;
	u32 addr, val = HOST_IRQ;
	u8 cmd = SPI_WRITE_OPCODE;
	SPI_CNSS_DBG(spi_drv,"%s\n",__func__);
	if (spi_drv->mem_mngr.clen_notifier_one == NULL ||
		spi_drv->mem_mngr.clen_notifier_two == NULL) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError buffer is null\n",__func__);
		spi_drv->ipc_log_enable = false;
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
	spi_cnss_reinit_xfer(xfer, 2);
	xfer[0].tx_buf = txbuf;
	xfer[0].len = NOTIFIER_WRITE_SIZE;
	xfer[0].speed_hz = spi_drv->spi_max_freq;
	xfer[0].cs_change = 1;
	xfer[1].tx_buf = txbuf1;
	xfer[1].len = IRQ_WRITE_SIZE;
	xfer[1].speed_hz = spi_drv->spi_max_freq;

	ret = spi_cnss_multi_transfer(spi_drv,xfer, 2);
	if (ret < 0) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError spi xfer failed to clear clen\n",__func__);
		spi_drv->ipc_log_enable = false;
	}
	return ret;
}
#endif

#ifdef CONFIG_AGGRESSIVE_SLEEP
static void spi_cnss_process_aggressive_sleep(struct spi_cnss_priv *spi_drv)
{
	/* Skip aggressive sleep if system is in suspend/resume transition */
	if (atomic_read(&spi_drv->check_resume_wait)) {
		SPI_CNSS_DBG(spi_drv,
			"%s: skip - system in suspend/resume transition\n", __func__);
		return;
	}

	if (!timer_pending(&spi_drv->client_sleep_timer)) {
		if (!spi_drv->context_read_pending && spi_drv->client.CBUF_LEN == 0 &&
			!gpio_get_value(spi_drv->gpio) && spi_drv->client_state == AWAKE && !spi_drv->write_pending) {
			SPI_CNSS_DBG(spi_drv, "%s\n",__func__);
			spi_cnss_send_byte_cmd(spi_drv, SLEEP_CMD_BYTE);
		}
	}

}
#endif
/**
 * spi_cnss_send_byte_cmd: send single byte cmd e.g
 * sleep proto byte to controller
 * @spi_drv: pointer to main spi_cnss struct
 * return: zero on success, non-zero otherwise
 */
#ifdef CONFIG_SLEEP
static int spi_cnss_send_byte_cmd_v2(struct spi_cnss_priv *spi_drv, int cmd)
{
	u32 addr;
	u8 *txbuf, len, offset;

	SPI_CNSS_DBG(spi_drv,"%s",__func__);
	if (spi_drv->client_state == ASLEEP) {
		return 1;
	}
	if (spi_drv->mem_mngr.single_byte_cmd_buf == NULL) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError buffer is null\n",__func__);
		return -ENOMEM;
	}
	memset(spi_drv->mem_mngr.single_byte_cmd_buf, 0, SINGLE_BUFFER_SIZE_V2);
	offset = 0;
	len = 1;
	txbuf = spi_drv->mem_mngr.single_byte_cmd_buf;
	txbuf[offset++] = SPI_WRITE_OPCODE;
	addr = cpu_to_be32(spi_drv->client.HBUF_LEN_ADDR);
	memcpy(&txbuf[offset], &addr, ADDR_BYTES);
	offset += ADDR_BYTES;
	memcpy(&txbuf[offset], &len, 1);
	offset += HLEN_MEM_SIZE;
	txbuf[offset] = cmd;
	if (cmd == SLEEP_CMD_BYTE) {
		spi_drv->client_state = ASLEEP;
	}
	return spi_cnss_build_transfer_v2(spi_drv, txbuf, NULL, 1, SINGLE_BUFFER_SIZE_V2, cmd != SLEEP_CMD_BYTE);

}
static int spi_cnss_send_byte_cmd(struct spi_cnss_priv *spi_drv, int cmd)
{
	u32 addr;
	u8 *txbuf;
	int ret;
	bool update_len = true;
	SPI_CNSS_DBG(spi_drv,"%s",__func__);
	if (spi_drv->client_state == ASLEEP) {
		return 1;
	}
#ifdef CONFIG_AGGRESSIVE_SLEEP
	if (!spi_drv->sleep_enabled && (cmd == SLEEP_CMD_BYTE)) {
		SPI_CNSS_DBG(spi_drv,"%s: sleep disabled by app",__func__);
		return -1;
	}
#endif
	if (spi_drv->mem_mngr.single_byte_cmd_buf == NULL) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError buffer is null\n",__func__);
		spi_drv->ipc_log_enable = false;
		return -ENOMEM;
	}
	if (spi_drv->protocol_version == SPI_PROTOCOL_VERSION_V2) {
		ret = spi_cnss_send_byte_cmd_v2(spi_drv, cmd);
	} else {
		txbuf = spi_drv->mem_mngr.single_byte_cmd_buf;
		txbuf[0] = SPI_WRITE_OPCODE;
		addr = cpu_to_be32(spi_drv->client.HBUF_BASE_ADDR);
		memcpy(&txbuf[1], &addr, ADDR_BYTES);
		txbuf[CMD_BYTE_OFFSET] = cmd;
		if (cmd == SLEEP_CMD_BYTE) {
			spi_drv->client_state = ASLEEP;
		}
		if (cmd == SLEEP_CMD_BYTE || cmd == PROTOCOL_SWITCH_CMD_BYTE) update_len = false;
		ret = spi_cnss_build_transfer(spi_drv, txbuf, NULL, 1, IRQ_WRITE_SIZE, update_len);
	}
	return ret;
}
#endif

/**
 * spi_cnss_read_len:read len from controller
 * @spi_drv: pointer to main spi_cnss struct
 * return: zero on success, non-zero otherwise
 */
static int spi_cnss_read_len(struct spi_cnss_priv *spi_drv)
{
	struct spi_transfer *xfer;
	u8 index;
	int ret = 0;
	u32 addr;
	SPI_CNSS_DBG(spi_drv,"%s\n",__func__);
	u8 *clen_rx_buf, *clen_tx_buf;
	u32 clen, hlen;

	if (spi_drv->mem_mngr.len_tx_buf == NULL ||
		spi_drv->mem_mngr.len_rx_buf == NULL) {
		ret = -ENOMEM;
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError buffer is null\n",__func__);
		goto err;
	}
	memset(spi_drv->mem_mngr.len_tx_buf, 0, FREAD_TX_SIZE + (2* FREAD_RX_SIZE));
	memset(spi_drv->mem_mngr.len_rx_buf, 0, FREAD_TX_SIZE + (2* FREAD_RX_SIZE));
	clen_rx_buf = spi_drv->mem_mngr.len_rx_buf;
	clen_tx_buf =  spi_drv->mem_mngr.len_tx_buf;
	xfer = &spi_drv->spi_xfer1;
	spi_cnss_reinit_xfer(xfer, 1);
	xfer->tx_buf = clen_tx_buf;
	xfer->rx_buf = clen_rx_buf;
	clen_tx_buf[0] = SPI_FREAD_OPCODE;
	addr = spi_drv->client.CBUF_LEN_ADDR;
	addr = cpu_to_be32(addr);
	memcpy(&clen_tx_buf[1], &addr, ADDR_BYTES);
	xfer->len = FREAD_TX_SIZE + (2* FREAD_RX_SIZE);
	xfer->speed_hz = spi_drv->spi_max_freq;
	//ret = spi_cnss_single_transfer(spi_drv);
	ret = spi_cnss_single_transfer(spi_drv, &spi_drv->spi_msg1);
	SPI_CNSS_DBG(spi_drv,"%s: spi xfer returned\n",__func__);
	if (ret < 0) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError spi xfer failed to read hlen\n",__func__);
		spi_drv->ipc_log_enable = false;
		goto err;
	}
	index = FREAD_TX_SIZE;
	clen = ((clen_rx_buf[index + 3]) << 24 |
					(clen_rx_buf[index + 2]) << 16 |
					(clen_rx_buf[index + 1]) << 8 |
					clen_rx_buf[index]);
	hlen = ((clen_rx_buf[index + 7]) << 24 |
					(clen_rx_buf[index + 6]) << 16 |
					(clen_rx_buf[index + 5]) << 8 |
					clen_rx_buf[index+4]);
	SPI_CNSS_DBG(spi_drv,"%s: CLEN = %d, HLEN = %d\n",__func__, clen, hlen);
	if (clen > spi_drv->client.CBUF_SIZE ||
		hlen > spi_drv->client.HBUF_SIZE) {
		SPI_CNSS_ERR(spi_drv,"%s: Incorrect clen/hlen from controller \n",__func__);
		return -EINVAL;
	}
	spi_drv->client.CBUF_LEN = clen;
	spi_drv->client.HBUF_LEN = hlen;
err:
	return ret;
}
static int spi_cnss_read_v2_crf(struct spi_cnss_priv *spi_drv)
{
	struct spi_transfer *xfer;
	int ret, index, len_index;
	u32 addr, clen, hlen;
	SPI_CNSS_DBG(spi_drv,"%s\n",__func__);
	u8 *clen_rx_buf, *clen_tx_buf;
	if (spi_drv->mem_mngr.len_tx_buf == NULL ||
		spi_drv->mem_mngr.len_rx_buf == NULL) {
		ret = -ENOMEM;
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError buffer is null\n",__func__);
		goto err;
	}
	memset(spi_drv->mem_mngr.len_tx_buf, 0, FREAD_TX_SIZE + (4* FREAD_RX_SIZE));
	memset(spi_drv->mem_mngr.len_rx_buf, 0, FREAD_TX_SIZE + (4* FREAD_RX_SIZE));
	clen_rx_buf = spi_drv->mem_mngr.len_rx_buf;
	clen_tx_buf =  spi_drv->mem_mngr.len_tx_buf;
	xfer = &spi_drv->spi_xfer1;
	spi_cnss_reinit_xfer(xfer, 1);
	xfer->tx_buf = clen_tx_buf;
	xfer->rx_buf = clen_rx_buf;
	clen_tx_buf[0] = SPI_FREAD_OPCODE;
	addr = spi_drv->client.buffer_pointer;
	addr = cpu_to_be32(addr);
	memcpy(&clen_tx_buf[1], &addr, ADDR_BYTES);
	xfer->len = (FREAD_TX_SIZE + (4* FREAD_RX_SIZE));
	xfer->speed_hz = spi_drv->spi_max_freq;
	//ret = spi_cnss_single_transfer(spi_drv);
	ret = spi_cnss_single_transfer(spi_drv, &spi_drv->spi_msg1);
	SPI_CNSS_DBG(spi_drv,"%s: spi xfer returned\n",__func__);
	if (ret < 0) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError spi xfer failed to read hlen\n",__func__);
		goto err;
	}
	index = FREAD_TX_SIZE + 4; //ignore 4 bytes of HCINT

	if (clen_rx_buf[index] && 0x01 == 1) {
		SPI_CNSS_DBG(spi_drv,"%s: interrupt to read client data\n",__func__);
	}
	len_index = FREAD_TX_SIZE + 2*SKIP_BYTES; //ignore 4 bytes of HCINT and 4 bytes of CHINT
	clen = ((clen_rx_buf[len_index + 3]) << 24 |
					(clen_rx_buf[len_index + 2]) << 16 |
					(clen_rx_buf[len_index + 1]) << 8 |
					clen_rx_buf[len_index]);
	if (clen_rx_buf[index] && 0x10 == 1) {
		SPI_CNSS_DBG(spi_drv,"%s: Ack for hbuf empty\n",__func__);
	}
	len_index = FREAD_TX_SIZE + 3*SKIP_BYTES; //ignore 4 bytes of HCINT, 4 bytes of CHINT and 4 bytes of CLEN
	hlen = ((clen_rx_buf[len_index + 3]) << 24 |
					(clen_rx_buf[len_index + 2]) << 16 |
					(clen_rx_buf[len_index + 1]) << 8 |
					clen_rx_buf[len_index]);
	/*
	 * V2 protocol: clen and hlen are in WORDS (DATA_WORD_LEN bytes each).
	 * CBUF_SIZE and HBUF_SIZE are always in BYTES (from context info).
	 * Convert to bytes before comparing to prevent a buffer overflow in
	 * __spi_cnss_read_msg() where xfer->len = FREAD_TX_SIZE + clen*DATA_WORD_LEN
	 * and rx_payload is only CBUF_SIZE + FREAD_TX_SIZE bytes.
	 */
	if ((clen * DATA_WORD_LEN) > spi_drv->client.CBUF_SIZE ||
	    (hlen * DATA_WORD_LEN) > spi_drv->client.HBUF_SIZE) {
		SPI_CNSS_ERR(spi_drv,
			"%s: SpiCnssError V2 clen/hlen too large: clen=%u words (%u bytes, max=%u), hlen=%u words (%u bytes, max=%u)\n",
			__func__,
			clen, clen * DATA_WORD_LEN, spi_drv->client.CBUF_SIZE,
			hlen, hlen * DATA_WORD_LEN, spi_drv->client.HBUF_SIZE);
		return -INVALID_CRF_TRIGGER_PANIC;
	}
	spi_drv->client.CBUF_LEN = clen;
	spi_drv->client.HBUF_LEN = hlen;
	SPI_CNSS_DBG(spi_drv,"%s: CLEN = %d, HLEN = %d\n",__func__, spi_drv->client.CBUF_LEN, spi_drv->client.HBUF_LEN);
err:
	return ret;
}
/**
 * spi_cnss_clear_irq: clear client to host irq
 * @spi_drv: pointer to main spi_cnss struct
 * return: zero on success, non-zero otherwise
 */
static int spi_cnss_clear_irq(struct spi_cnss_priv *spi_drv)
{
	struct spi_transfer *xfer;
	int ret = 0;
	u32 addr;
	bool local_alloc = false;
	SPI_CNSS_DBG(spi_drv,"%s\n",__func__);

	if (!spi_drv->client_irq_buf) {
		spi_drv->client_irq_buf = spi_cnss_kzalloc(spi_drv, IRQ_WRITE_SIZE);
		if (!spi_drv->client_irq_buf) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError mem alloc failed\n",__func__);
		spi_drv->ipc_log_enable = false;
			return -ENOMEM;
		}
		local_alloc = true;
	}
	memset(spi_drv->client_irq_buf, 0, IRQ_WRITE_SIZE);
	spi_drv->client_irq_buf[0] = SPI_WRITE_OPCODE;
	addr = spi_drv->client.CHINT_BASE_ADDR;
	addr = cpu_to_be32(addr);
	memcpy(&spi_drv->client_irq_buf[1], &addr, ADDR_BYTES);

	xfer = &spi_drv->spi_xfer1;
	spi_cnss_reinit_xfer(xfer, 1);
	xfer->tx_buf = spi_drv->client_irq_buf;
	xfer->len = IRQ_WRITE_SIZE;
	xfer->speed_hz = spi_drv->spi_max_freq;

	//ret = spi_cnss_single_transfer(spi_drv);
	ret = spi_cnss_single_transfer(spi_drv, &spi_drv->spi_msg1);
	SPI_CNSS_DBG(spi_drv,"%s spi xfer returned\n",__func__);
	if (ret < 0) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError spi xfer failed to clear clen\n",__func__);
		spi_drv->ipc_log_enable = false;
	}
	if (local_alloc)
		spi_cnss_kfree(spi_drv, (void **)&spi_drv->client_irq_buf);
	return ret;

}

/**
 * spi_cnss_wakeup_client: wake up controller
 * @spi_drv: pointer to main spi_cnss struct
 * return: zero on success, non-zero otherwise
 */
static int spi_cnss_wakeup_client(struct spi_cnss_priv *spi_drv, int retry)
{
	int i, ret = 0;
	int sanity_checker = retry/2;
	SPI_CNSS_INFO(spi_drv, "%s\n",__func__);
	if (spi_drv->client_init && spi_drv->client_state != ASLEEP) {
		SPI_CNSS_ERR(spi_drv,"%s: client is not asleep, bailing\n",__func__);
		return -EIO;
	}
	spi_drv->client_state = AWAKE_PENDING;
	for (i = 1; i <= retry; i++) {
	//Write NOP and wait for interrupt
		SPI_CNSS_DBG(spi_drv, "%s: writing NOP cmd: try = %d",__func__, i);
		reinit_completion(&spi_drv->wake_wait);
		ret = spi_cnss_nop_cmd(spi_drv);
		if (ret < 0) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError spi write failed = %d\n",__func__, ret);
		spi_drv->ipc_log_enable = false;
			return ret;
		}
		if (spi_drv->client_state == AWAKE_PENDING) {
			ret = wait_for_completion_timeout(&spi_drv->wake_wait, msecs_to_jiffies(NOP_XFER_TIMEOUT));
		}
		if (ret >= 0 && spi_drv->client_state == AWAKE) {
			SPI_CNSS_DBG(spi_drv, "%s: client awake\n",__func__);
			ret = spi_cnss_nop_cmd(spi_drv);
			break;
		}
		if ((i % sanity_checker == 0) && spi_drv->client_state != AWAKE) {
			SPI_CNSS_DBG(spi_drv, "%s: No ack for NOP, reading sanity reg\n",__func__);
			ret = spi_cnss_register_xfer(spi_drv, SPI_SLAVE_SANITY_REG, SPI_REGISTER_READ);
			if (ret == 0) {
				spi_drv->client_state = AWAKE;
				break;
			}
		}
	}
	if (spi_drv->client_state != AWAKE) {
		ret = spi_cnss_register_xfer(spi_drv, SPI_SLAVE_SANITY_REG, SPI_REGISTER_READ);
		if (ret < 0) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError Controller is in bad state or not powered on: %d\n",__func__, ret);
			spi_drv->client_state = ASLEEP;
			ret = -EIO;
		spi_drv->ipc_log_enable = false;
		}
	}
	return ret;
}

/**
 * __spi_cnss_read_msg: read client data from controller
 * @spi_drv: pointer to main spi_cnss struct
 * return: zero on success, non-zero otherwise
 */
static int __spi_cnss_read_msg(struct spi_cnss_priv *spi_drv)
{
	int i, read, ret = 0;
	u8 cmd = SPI_FREAD_OPCODE;
	u8 index = FREAD_TX_SIZE;
#ifdef CONFIG_SPI_LOOPBACK_ENABLED
	u8 length = 0;
#endif
	if (!spi_drv) {
		pr_err("%s: spi_drv is null or released\n",__func__);
		return -EINVAL;
	}
	read = spi_drv->usr_cnt;
	SPI_CNSS_DBG(spi_drv, "%s: active clients = %d\n",__func__, read);
	for (i = 0; i < MAX_DEV; i++) {
		if (spi_drv->user[i].is_active) { /*spi_drv->user[i].fifo_full*/
			spi_drv->user[i].fifo_full =
				(kfifo_len(&spi_drv->user[i].user_fifo) == MAX_CLIENT_PKTS);
			if (spi_drv->user[i].fifo_full) read--;
		}
	}
	SPI_CNSS_DBG(spi_drv, "%s: active clients = %d\n",__func__, read);
	if (read > 0) {
		//fifo available to read
		u8 *tx_buf, *rx_buf;
		struct spi_transfer *xfer;
		u32 addr;
		if (spi_drv->mem_mngr.rx_cmd_buf == NULL ||
			spi_drv->mem_mngr.rx_payload == NULL) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError buffer is null\n",__func__);
		spi_drv->ipc_log_enable = false;
			return -ENOMEM;
		}
		rx_buf = spi_drv->mem_mngr.rx_payload;
		tx_buf = spi_drv->mem_mngr.rx_cmd_buf;
		if (spi_drv->protocol_version == SPI_PROTOCOL_VERSION_V1) {
			memset(rx_buf, 0, CONTEXT_BUF_SIZE + FREAD_TX_SIZE);
			memset(tx_buf, 0, CONTEXT_BUF_SIZE + FREAD_TX_SIZE);
			memcpy(tx_buf, &cmd, sizeof(cmd));
			addr = cpu_to_be32(spi_drv->client.CBUF_BASE_ADDR);
			memcpy(tx_buf+sizeof(cmd), &addr, ADDR_BYTES);
#ifdef CONFIG_SPI_LOOPBACK_ENABLED
			length = spi_stub_driver_read(tx_buf, rx_buf);
			SPI_CNSS_INFO(spi_drv,"%s: read complete; length = %d\n", __func__, length);
			goto loop_back;
#endif
			xfer = &spi_drv->spi_xfer1;
			spi_cnss_reinit_xfer(xfer, 1);
			xfer->tx_buf = tx_buf;
			xfer->rx_buf = rx_buf;
			xfer->speed_hz = spi_drv->spi_max_freq;
			xfer->len = FREAD_TX_SIZE + spi_drv->client.CBUF_LEN;
		} else {
			memset(rx_buf, 0, spi_drv->client.CBUF_SIZE + FREAD_TX_SIZE);
			memset(tx_buf, 0 , spi_drv->client.CBUF_SIZE + FREAD_TX_SIZE);
			memcpy(tx_buf, &cmd, sizeof(cmd));
			addr = cpu_to_be32(spi_drv->client.CBUF_BASE_ADDR);
			memcpy(tx_buf+sizeof(cmd), &addr, ADDR_BYTES);
			xfer = &spi_drv->spi_xfer1;
			spi_cnss_reinit_xfer(xfer, 1);
			xfer->tx_buf = tx_buf;
			xfer->rx_buf = rx_buf;
			xfer->speed_hz = spi_drv->spi_max_freq;
			/* V2: CBUF_LEN is in words. Multiply by DATA_WORD_LEN to get bytes. */
			xfer->len = FREAD_TX_SIZE + (spi_drv->client.CBUF_LEN * DATA_WORD_LEN);
		}
		//ret = spi_cnss_single_transfer(spi_drv);
		ret = spi_cnss_single_transfer(spi_drv, &spi_drv->spi_msg1);
		if (ret < 0) {
			SPI_CNSS_ERR(spi_drv,"%s: spi transaction failed\n",__func__);
		spi_drv->ipc_log_enable = false;
			return ret;
		}
#ifdef CONFIG_SPI_LOOPBACK_ENABLED
loop_back:
		index = 0;
#endif
		SPI_CNSS_INFO(spi_drv,"%s: data valid, 1st = %x, 2nd = %x\n", __func__, rx_buf[index], rx_buf[index+1]);
		if(is_rx_data_valid(&rx_buf[index])) {
			int usr;
			bool crash_pkt = false;
			if (rx_buf[index] == 0xFF) {
				crash_pkt = true;
				usr = UWB;
			} else if (is_peri_cmd(rx_buf[index])) {
				usr = rx_buf[index + 1];
			} else {
				usr = get_usr(rx_buf[index]);
			}
			if (usr < 0 ||  usr >= MAX_DEV || !spi_drv->user[usr].is_active) {
				SPI_CNSS_ERR(spi_drv,"%s: Invalid or inactive user:%d. change host id to uwb\n", __func__, usr);
				usr = UWB;
//				return -EINVAL;
			}
			SPI_CNSS_INFO(spi_drv,"%s: data valid, usr = %d\n", __func__, usr);
			if (spi_drv->user[usr].fifo_full) {
				if (spi_drv->protocol_version == SPI_PROTOCOL_VERSION_V1) {
					SPI_CNSS_INFO(spi_drv,"%s: host buffer full, dont clear CBUF LEN\n", __func__);
					spi_drv->user[usr].read_pending = true;
				}
			} else {
#ifdef CONFIG_SPI_LOOPBACK_ENABLED
				spi_cnss_parse_and_enqueue(spi_drv, rx_buf, length, false);
				spi_drv->client.CBUF_LEN = 0;
#else
				//spi_cnss_parse_and_enqueue(spi_drv, rx_buf, spi_drv->client.CBUF_LEN);
				if (spi_drv->protocol_version == SPI_PROTOCOL_VERSION_V1) {
					spi_cnss_parse_and_enqueue(spi_drv, rx_buf, spi_drv->client.CBUF_LEN, crash_pkt);
					ret = spi_cnss_clear_clen(spi_drv);
					if(ret < 0) {
						SPI_CNSS_ERR(spi_drv,"%s: spi xfer to clear clen failed\n",__func__);
					} else {
						spi_drv->client.CBUF_LEN = 0;
					}
				} else {
					/* V2: CBUF_LEN is in words — convert to bytes for data_len. */
					spi_cnss_parse_and_enqueue(spi_drv, rx_buf, (spi_drv->client.CBUF_LEN * DATA_WORD_LEN), crash_pkt);
					spi_drv->client.CBUF_LEN = 0;
				}
#endif
				spi_drv->read_pending =  false;
			}
		} else {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError invalid data\n",__func__);
			spi_drv->read_pending = false;
		}
	}else {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError No active client, bailing\n",__func__);
		spi_drv->read_pending = false;
	}
	SPI_CNSS_DBG(spi_drv,"%s: return\n",__func__);
	return ret;
}

/**
 * spi_cnss_read_msg: kthread work function reader thread
 * @work: pointer to kthread work struct contained in spi_cnss driver struct
 */
static void spi_cnss_read_msg(struct kthread_work *work)
{
	struct spi_cnss_priv *spi_drv = container_of(work, struct spi_cnss_priv, read_msg);
	int ret = 0;
	SPI_CNSS_DBG(spi_drv, "%s: Enter\n",__func__);
	if (!spi_drv->usr_cnt) {
		SPI_CNSS_ERR(spi_drv,"%s: no user, clear CLEN\n",__func__);
		if (spi_drv->client.CBUF_LEN > 0) {
			spi_cnss_clear_clen(spi_drv);
			return;
		}
	}
	mutex_lock(&spi_drv->read_lock);
	if (spi_drv->client.CBUF_LEN > 0) {
		spi_drv->read_pending = true;
		ret = __spi_cnss_read_msg(spi_drv);
		SPI_CNSS_INFO(spi_drv, "%s:read complete\n",__func__);
		if (ret < 0) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError failed\n",__func__);
		spi_drv->ipc_log_enable = false;
		}
	} else {
		SPI_CNSS_DBG(spi_drv, "%s: CBUF LEN is cleared, ignore read request\n",__func__);
	}
	mutex_unlock(&spi_drv->read_lock);
#ifdef CONFIG_AGGRESSIVE_SLEEP
	if (spi_drv->sleep_enabled) {
		usleep_range(2000, 2100);
		/* After waking from usleep, check if system went through suspend */
		if (atomic_cmpxchg(&spi_drv->check_resume_wait, TRUE, FALSE) == TRUE) {
			SPI_CNSS_ERR(spi_drv,
				"%s: system was suspended, wait for resume\n", __func__);
			wait_for_completion_timeout(&spi_drv->resume_wait,
				msecs_to_jiffies(CLIENT_WAKE_TIME_OUT));
		}
		spi_cnss_process_aggressive_sleep(spi_drv);
	}
#endif
	SPI_CNSS_DBG(spi_drv, "%s: Exit\n",__func__);
}

/**
 * __spi_cnss_send_msg: process tx queue and send to controller
 * @spi_drv: pointer to main spi_cnss struct
 * @usr: pointer to user request
 * return: zero if success, non-zer otherwise
 */
static int __spi_cnss_send_msg(struct spi_cnss_priv *spi_drv, struct spi_cnss_user **usr)
{
	int ret = 0;
	int len = 0;
	struct spi_cnss_packet *user_pkt,*user_pkt_temp;
	//struct client_info client = spi_drv->client;

	if (list_empty(&spi_drv->tx_list)) {
		SPI_CNSS_ERR(spi_drv,"%s: no tx pending\n",__func__);
		spi_drv->ipc_log_enable = false;
		return -ENODATA;

	}
	mutex_lock(&spi_drv->read_lock);
	len = spi_drv->client.HBUF_LEN;
	mutex_unlock(&spi_drv->read_lock);
#ifdef CONFIG_AGGRESSIVE_SLEEP
	mod_timer(&spi_drv->client_sleep_timer, jiffies + msecs_to_jiffies(SPI_CLIENT_SLEEP_TIME_MS));
#endif
	if (len != 0) {
		unsigned long timeout = 0, xfer_timeout = 0;
		reinit_completion(&spi_drv->buff_wait);
		xfer_timeout = msecs_to_jiffies(SPI_IRQ_TIMEOUT);
		SPI_CNSS_DBG(spi_drv,"%s: waiting for oob\n",__func__);
		spi_drv->wait_to_notify = true;
		timeout = wait_for_completion_interruptible_timeout(&spi_drv->buff_wait, xfer_timeout);
		spi_drv->wait_to_notify = false;
		if (timeout <= 0 && spi_drv->client.HBUF_LEN != 0) {
			SPI_CNSS_ERR(spi_drv,"%s: couldnt get buffer free in time\n",__func__);
			list_for_each_entry_safe(user_pkt, user_pkt_temp, &spi_drv->tx_list, list) {
				*usr = &spi_drv->user[user_pkt->id];
		spi_drv->ipc_log_enable = false;
			}
			return -EBUSY;
		}
	}
	mutex_lock(&spi_drv->irq_lock);
	len = spi_drv->client.HBUF_LEN;
	SPI_CNSS_DBG(spi_drv,"%s: Read len again %d\n",__func__, len);
	if (len == 0 && !spi_drv->write_pending) {
		list_for_each_entry_safe(user_pkt, user_pkt_temp, &spi_drv->tx_list, list) {
			SPI_CNSS_DBG(spi_drv,"%s user id = %d\n",__func__, user_pkt->id);
			spi_drv->write_pending = true;
			user_id = user_pkt->id;
			ret = spi_cnss_prepare_xfer(spi_drv, user_pkt, USER_WRITE);
			spi_drv->write_pending = false;
			*usr = &spi_drv->user[user_id];
		}
	} else {
		SPI_CNSS_ERR(spi_drv,"%s: host buffer not available or write pending, wait for oob\n",__func__);
		ret = -EBUSY;
	}
	mutex_unlock(&spi_drv->irq_lock);
	return ret;
}

/**
 * spi_cnss_send_msg: kthread work function write thread
 * @work: pointer to kthread work struct
 */
static void spi_cnss_send_msg(struct kthread_work *work)
{
	struct spi_cnss_priv *spi_drv = container_of(work, struct spi_cnss_priv, send_msg);
	int ret = 0;
	struct spi_cnss_user *usr = NULL;
	if (!spi_drv) {
		pr_err("%s:SpiCnssError spi_drv is null\n",__func__);
		return;
	}
	SPI_CNSS_DBG(spi_drv, "%s: Enter \n",__func__);
	if (!spi_drv->client_init) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError spi_drv released\n",__func__);
		spi_drv->ipc_log_enable = false;
		return;
	}
	ret = __spi_cnss_send_msg(spi_drv, &usr);
	if (ret == 0) {
		SPI_CNSS_DBG(spi_drv, "%s: Sync wait completed\n",__func__);
	} else if (ret < 0) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError failed \n",__func__);
		atomic_set(&spi_drv->write_err_code, ret);
		spi_drv->ipc_log_enable = false;
	}
	if (usr)
		complete(&usr->sync_wait);
	SPI_CNSS_DBG(spi_drv, "%s: Exit\n",__func__);
}

static void spi_cnss_free_allocated_memory(struct spi_cnss_priv *spi_drv)
{
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.len_rx_buf);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.len_tx_buf);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.nop_cmd_buf);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.notifier_one);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.notifier_two);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.register_rx_buf);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.register_tx_buf);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.rx_cmd_buf);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.rx_payload);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.single_byte_cmd_buf);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.tx_payload);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.clen_notifier_one);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.clen_notifier_two);
}

#if 0
static int spi_cnss_reallocate_memory(struct spi_cnss_priv *spi_drv)
{
	int ret = 0;
	SPI_CNSS_ERR(spi_drv, "%s\n",__func__);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.tx_payload);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.rx_payload);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.notifier_one);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.notifier_two);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.single_byte_cmd_buf);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.rx_cmd_buf);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.len_rx_buf);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.len_tx_buf);

	spi_drv->mem_mngr.tx_payload = spi_cnss_kzalloc(spi_drv,
				spi_drv->client.HBUF_SIZE + 3*HLEN_MEM_SIZE);

	if (!spi_drv->mem_mngr.tx_payload) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssErrortx_payload failed\n",__func__);
		ret = -ENOMEM;
		goto err;
	}

	spi_drv->mem_mngr.rx_payload = spi_cnss_kzalloc(spi_drv, spi_drv->client.CBUF_SIZE + FREAD_TX_SIZE);
	if (!spi_drv->mem_mngr.rx_payload) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssErrorrx_payload failed\n",__func__);
		ret = -ENOMEM;
		goto err;
	}
	spi_drv->mem_mngr.rx_cmd_buf = spi_cnss_kzalloc(spi_drv, spi_drv->client.CBUF_SIZE + FREAD_TX_SIZE);
	if (!spi_drv->mem_mngr.rx_cmd_buf) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssErrorrx_cmd_buf failed\n",__func__);
		ret = -ENOMEM;
		goto err;
	}

	spi_drv->mem_mngr.single_byte_cmd_buf = spi_cnss_kzalloc(spi_drv, SINGLE_BUFFER_SIZE_V2);
	if (!spi_drv->mem_mngr.single_byte_cmd_buf) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssErrorsingle_byte_cmd_buf failed\n",__func__);
		ret = -ENOMEM;
		goto err;
	}

	spi_drv->mem_mngr.len_rx_buf = spi_cnss_kzalloc(spi_drv, FREAD_TX_SIZE + 4*FREAD_RX_SIZE);
	if (!spi_drv->mem_mngr.len_rx_buf) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssErrorlen_rx_byte failed\n",__func__);
		ret = -ENOMEM;
		goto err;
	}

	spi_drv->mem_mngr.len_tx_buf = spi_cnss_kzalloc(spi_drv, FREAD_TX_SIZE + 4*FREAD_RX_SIZE);
	if (!spi_drv->mem_mngr.len_tx_buf) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssErrorlen_tx_byte failed\n",__func__);
		ret = -ENOMEM;
		goto err;
	}
err:
	if (ret < 0) {
		spi_cnss_free_allocated_memory(spi_drv);
	}
	return ret;
}
#endif
static int spi_cnss_allocate_init_memory(struct spi_cnss_priv *spi_drv)
{
	int ret = 0;
	SPI_CNSS_DBG(spi_drv, "%s\n",__func__);

	if (!spi_drv->mem_mngr.nop_cmd_buf) {
		spi_drv->mem_mngr.nop_cmd_buf = spi_cnss_kzalloc(spi_drv, NOP_CMD_LEN);
		if (!spi_drv->mem_mngr.nop_cmd_buf) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssErrornop_cmd_buf failed\n",__func__);
			ret = -ENOMEM;
			goto err;
		}
	}

	if (!spi_drv->mem_mngr.rx_payload) {
		spi_drv->mem_mngr.rx_payload = spi_cnss_kzalloc(spi_drv, CONTEXT_BUF_SIZE + FREAD_TX_SIZE);
		if (!spi_drv->mem_mngr.rx_payload) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssErrorrx_payload failed\n",__func__);
			ret = -ENOMEM;
			goto err;
		}
	}
	if (!spi_drv->mem_mngr.register_tx_buf) {
		spi_drv->mem_mngr.register_tx_buf = spi_cnss_kzalloc(spi_drv, REG_TX_SIZE);
		if (!spi_drv->mem_mngr.register_tx_buf) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssErrorregister_tx_buf failed\n",__func__);
			ret = -ENOMEM;
			goto err;
		}
	}
	if (!spi_drv->mem_mngr.register_rx_buf) {
		spi_drv->mem_mngr.register_rx_buf = spi_cnss_kzalloc(spi_drv, REG_RX_SIZE);
		if (!spi_drv->mem_mngr.register_rx_buf) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssErrorregister_rx_buf failed\n",__func__);
			ret = -ENOMEM;
			goto err;
		}
	}
	if (!spi_drv->mem_mngr.rx_cmd_buf) {
		spi_drv->mem_mngr.rx_cmd_buf = spi_cnss_kzalloc(spi_drv, CONTEXT_BUF_SIZE + FREAD_TX_SIZE);
		if (!spi_drv->mem_mngr.rx_cmd_buf) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssErrorrx_cmd_buf failed\n",__func__);
			ret = -ENOMEM;
			goto err;
		}
	}
err:
	if (ret < 0) {
		spi_cnss_free_allocated_memory(spi_drv);
	}
	return ret;
}

static int spi_cnss_allocate_memory(struct spi_cnss_priv *spi_drv)
{
	int ret = 0;
	int alloc_size = 0;
	SPI_CNSS_DBG(spi_drv, "%s\n",__func__);

	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.rx_cmd_buf);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.rx_payload);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.len_tx_buf);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.len_rx_buf);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.notifier_one);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.notifier_two);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.clen_notifier_one);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.clen_notifier_two);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.tx_payload);
	spi_cnss_kfree(spi_drv, (void **)&spi_drv->mem_mngr.single_byte_cmd_buf);

	alloc_size = spi_drv->protocol_version == SPI_PROTOCOL_VERSION_V1?
		(FREAD_TX_SIZE):(3*HLEN_MEM_SIZE);

	spi_drv->mem_mngr.tx_payload = spi_cnss_kzalloc(spi_drv, spi_drv->client.HBUF_SIZE + alloc_size);
	if (!spi_drv->mem_mngr.tx_payload) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssErrortx_payload failed\n",__func__);
		ret = -ENOMEM;
		goto err;
	}
	spi_drv->mem_mngr.rx_payload = spi_cnss_kzalloc(spi_drv, spi_drv->client.CBUF_SIZE + FREAD_TX_SIZE);
	if (!spi_drv->mem_mngr.rx_payload) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssErrorrx_payload failed\n",__func__);
		ret = -ENOMEM;
		goto err;
	}

	if (spi_drv->protocol_version == SPI_PROTOCOL_VERSION_V1) {
		spi_drv->mem_mngr.notifier_one = spi_cnss_kzalloc(spi_drv, NOTIFIER_WRITE_SIZE);
		if (!spi_drv->mem_mngr.notifier_one) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssErrornotifier_one failed\n",__func__);
			ret = -ENOMEM;
			goto err;
		}

		spi_drv->mem_mngr.notifier_two = spi_cnss_kzalloc(spi_drv, NOTIFIER_WRITE_SIZE);
		if (!spi_drv->mem_mngr.notifier_two) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssErrornotifier_two failed\n",__func__);
			ret = -ENOMEM;
			goto err;
		}
		spi_drv->mem_mngr.clen_notifier_one = spi_cnss_kzalloc(spi_drv, NOTIFIER_WRITE_SIZE);
		if (!spi_drv->mem_mngr.clen_notifier_one) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssErrorclen_notifier_one failed\n",__func__);
			ret = -ENOMEM;
			goto err;
		}
		spi_drv->mem_mngr.clen_notifier_two = spi_cnss_kzalloc(spi_drv, NOTIFIER_WRITE_SIZE);
		if (!spi_drv->mem_mngr.clen_notifier_two) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssErrorclen_notifer_two failed\n",__func__);
			ret = -ENOMEM;
			goto err;
		}
	}
	/*spi_drv->mem_mngr.nop_cmd_buf = spi_cnss_kzalloc(spi_drv, NOP_CMD_LEN);
	if (!spi_drv->mem_mngr.nop_cmd_buf) {;
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssErrornop_cmd_buf failed\n",__func__);
		ret = -ENOMEM;
		goto err;

	}*/
	alloc_size = spi_drv->protocol_version == SPI_PROTOCOL_VERSION_V1?
		NOTIFIER_WRITE_SIZE:SINGLE_BUFFER_SIZE_V2;
	spi_drv->mem_mngr.single_byte_cmd_buf = spi_cnss_kzalloc(spi_drv, alloc_size);
	if (!spi_drv->mem_mngr.single_byte_cmd_buf) {
		SPI_CNSS_DBG(spi_drv, "%s:single_byte_cmd_buf failed\n",__func__);
		ret = -ENOMEM;
		goto err;
	}

	spi_drv->mem_mngr.rx_cmd_buf = spi_cnss_kzalloc(spi_drv, spi_drv->client.CBUF_SIZE + FREAD_TX_SIZE);
	if (!spi_drv->mem_mngr.rx_cmd_buf) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssErrorrx_cmd_buf failed\n",__func__);
		ret = -ENOMEM;
		goto err;
	}
	alloc_size = spi_drv->protocol_version == SPI_PROTOCOL_VERSION_V1?2:4;
	spi_drv->mem_mngr.len_tx_buf = spi_cnss_kzalloc(spi_drv,(FREAD_TX_SIZE + (alloc_size * FREAD_RX_SIZE)));
	if (!spi_drv->mem_mngr.len_tx_buf) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssErrorlen_tx_buf failed\n",__func__);
		ret = -ENOMEM;
		goto err;
	}

	spi_drv->mem_mngr.len_rx_buf = spi_cnss_kzalloc(spi_drv, (FREAD_TX_SIZE + (alloc_size * FREAD_RX_SIZE)));
	if (!spi_drv->mem_mngr.len_rx_buf) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssErrorlen_rx_buf failed\n",__func__);
		ret = -ENOMEM;
		goto err;

	}

	/*spi_drv->mem_mngr.register_tx_buf = spi_cnss_kzalloc(spi_drv, REG_TX_SIZE);
	if (!spi_drv->mem_mngr.register_tx_buf) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssErrorregister_tx_buf failed\n",__func__);
		ret = -ENOMEM;
		goto err;
	}
	spi_drv->mem_mngr.register_rx_buf = spi_cnss_kzalloc(spi_drv, REG_RX_SIZE);
	if (!spi_drv->mem_mngr.register_rx_buf) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssErrorregister_rx_buf failed\n",__func__);
		ret = -ENOMEM;
		goto err;
	}*/
err:
	if (ret < 0) {
		spi_cnss_free_allocated_memory(spi_drv);
		spi_drv->ipc_log_enable = false;
	}
	return ret;
}

/**
 * spi_cnss_read_context_info: read context info
 * @spi_drv: pointer to main spi_cnss struct
 * @is_irq: false when this function is invoked during controller init
 *          true when IRQ is triggered
 * return: zero if success, non-zer otherwise
 */
static int spi_cnss_read_context_info(struct spi_cnss_priv *spi_drv, bool is_irq)
{
	int ret = 0;
#ifndef CONFIG_SPI_LOOPBACK_ENABLED
	struct spi_transfer *xfer;
#endif
	SPI_CNSS_DBG(spi_drv,"%s\n",__func__);
	if (is_irq && !atomic_read(&protocol_switch_request)) {
		mutex_lock(&spi_drv->read_lock);
		if (spi_drv->client_state == CLIENT_WAKEUP ||
			spi_drv->client_state == ASLEEP) {
			spi_drv->client_state = AWAKE;
			spi_cnss_nop_cmd(spi_drv);
		}
		if (spi_drv->protocol_version == SPI_PROTOCOL_VERSION_V2) {
			/*
			 * Read CRF_V2.  After a successful read the controller
			 * should de-assert the IRQ (GPIO goes low).  If GPIO is
			 * still high we need to decide whether it is a STALE IRQ
			 * (same IRQ, controller slow to de-assert) or a NEW IRQ
			 * (controller fired again while we were reading).
			 *
			 * irq_seq is incremented by spi_cnss_irq() for every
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

			/*
			 * Unconditional trace of the IRQ sequence count on every
			 * entry into the V2 retry path, independent of which retry
			 * branch below ends up firing. Grep this single line to see
			 * exactly how many IRQs arrived and when, instead of piecing
			 * it together from the conditional stale/new-IRQ messages.
			 * is_irq is always true here (guarded by the outer "if
			 * (is_irq && ...)"), so it is not logged - it would add no
			 * information.
			 */
			SPI_CNSS_ERR(spi_drv, "%s: entry irq_seq=%u gpio=%d\n",
				__func__, atomic_read(&spi_drv->irq_seq),
				gpio_get_value(spi_drv->gpio));

			for (crf_retry = 0; crf_retry <= (int)spi_drv->crf_retry_max; crf_retry++) {
				if (crf_retry > 0)
					SPI_CNSS_ERR(spi_drv,
						"%s: stale IRQ retry: re-reading CRF_V2 (attempt %d/%d)\n",
						__func__, crf_retry + 1, (int)spi_drv->crf_retry_max + 1);

				/*
				 * Snapshot irq_seq BEFORE the SPI transfer so we
				 * can detect a new IRQ that arrives while the bus
				 * transaction is in flight.
				 */
				smp_rmb();
				seq_before = atomic_read(&spi_drv->irq_seq);

				ret = spi_cnss_read_v2_crf(spi_drv);
				SPI_CNSS_DBG(spi_drv, "%s: irq gpio=%d\n",
					  __func__, gpio_get_value(spi_drv->gpio));

				if (spi_drv->irq_disabled) {
					spi_drv->irq_disabled = false;
					enable_irq(spi_drv->irq);
				}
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
					SPI_CNSS_ERR(spi_drv,
						"%s: GPIO high but new IRQ arrived during CRF read "
						"(seq %u -> %u) - not stale, leaving for BH\n",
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

					SPI_CNSS_ERR(spi_drv,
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
						SPI_CNSS_ERR(spi_drv,
							"%s: IRQ went low after wait (attempt %d)\n",
							__func__, crf_retry + 1);
						atomic_inc(&spi_drv->stale_irq_retry_success_cnt);
						break;
					}

					smp_rmb();
					if (atomic_read(&spi_drv->irq_seq) != seq_before) {
						SPI_CNSS_ERR(spi_drv,
							"%s: new IRQ arrived during wait "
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
				 * Set the boolean failure flag (true=1) so the
				 * soft-reset path can detect this condition.
				 * The flag is cleared back to false in spi_cnss_open().
				 */
				atomic_set(&spi_drv->stale_irq_retry_fail_flag, 1);
				SPI_CNSS_ERR(spi_drv,
					"%s: IRQ still high after %u CRF read retries, "
					"proceeding (stale_irq_retry_fail_flag=true)\n",
					__func__, spi_drv->crf_retry_max);
				pr_err("%s: IRQ still high after %u CRF read retries, "
					"proceeding (stale_irq_retry_fail_flag=true)\n",
					__func__, spi_drv->crf_retry_max);
			}
		} else {
			spi_cnss_clear_irq(spi_drv);
			SPI_CNSS_INFO(spi_drv, "%s: irq enabled\n",__func__);
			if (spi_drv->irq_disabled) {
				spi_drv->irq_disabled = false;
				enable_irq(spi_drv->irq);
			}
			ret = spi_cnss_read_len(spi_drv);
			if (ret < 0) {
				spi_drv->ipc_log_enable = false;
				mutex_unlock(&spi_drv->read_lock);
				SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError read len failed\n",__func__);
				return ret;
			}

			if ((ret >= 0) && gpio_get_value(spi_drv->gpio)) {
				SPI_CNSS_ERR(spi_drv,"%s: IRQ failed to clear after wakeup, retrying",__func__);
				spi_cnss_clear_irq(spi_drv);//if Peri waking up from sleep misses first clear irq
				ret = spi_cnss_read_len(spi_drv);
				if (ret < 0) {
					SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError read len failed\n",__func__);
					spi_drv->ipc_log_enable = false;
					return ret;
				}
				spi_drv->state_transition = false;
			}
		}
		mutex_unlock(&spi_drv->read_lock);
	} else {
		u8 *txbuf,*rxbuf, cmd = 0;
		u32 addr = 0;
		u8 index =0;
		int proto_ver = 0;
		if (is_irq && atomic_read(&protocol_switch_request))  {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError protocol_switch_request\n",__func__);
			atomic_set(&protocol_switch_request, 0);
			atomic_set(&notify_proto_switch_pending, 1);
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError setting proto switch req to false = %d\n",__func__, atomic_read(&protocol_switch_request));
		}
		if (spi_drv->mem_mngr.rx_cmd_buf == NULL ||
			spi_drv->mem_mngr.rx_payload == NULL) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError buffer is null\n",__func__);
			spi_drv->ipc_log_enable = false;
			return -ENOMEM;
		}
		txbuf = spi_drv->mem_mngr.rx_cmd_buf;
		rxbuf = spi_drv->mem_mngr.rx_payload;
		//memset(txbuf, 0, CONTEXT_BUF_SIZE + FREAD_TX_SIZE);
		//memset(rxbuf, 0, CONTEXT_BUF_SIZE + FREAD_TX_SIZE);
		cmd |= SPI_FREAD_OPCODE;
		memcpy(txbuf, &cmd, sizeof(u8));
		addr |= SPI_CONTEXT_INFO_BASE;
		memcpy(txbuf+sizeof(cmd), &addr, ADDR_BYTES);
#ifdef CONFIG_SPI_LOOPBACK_ENABLED
		spi_stub_driver_process_incoming_cmd(txbuf, rxbuf, 9);
#else
		xfer = &spi_drv->spi_xfer1;
		spi_cnss_reinit_xfer(xfer, 1);
		xfer->tx_buf = txbuf;
		xfer->rx_buf = rxbuf;
		xfer->len = FREAD_TX_SIZE + CONTEXT_INFO_READ_SIZE;
		xfer->speed_hz = spi_drv->spi_max_freq;
		SPI_CNSS_DBG(spi_drv, "%s: calling single transfer\n",__func__);
		//ret = spi_cnss_single_transfer(spi_drv);
		ret = spi_cnss_single_transfer(spi_drv, &spi_drv->spi_msg1);
#endif
		if (ret < 0) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError context info read failed\n",__func__);
			spi_drv->ipc_log_enable = false;
			return ret;
		}
		if (spi_drv->context_read_before_reset) {
			proto_ver = spi_drv->protocol_version;
		}
		SPI_CNSS_DBG(spi_drv, "%s: calling single transfer\n",__func__);
		if (rxbuf != NULL) {
			index = FREAD_TX_SIZE;
			spi_drv->protocol_version = rxbuf[index++];
			//index++;//skip protocol version
			//spi_drv->client.buffer_pointer = 0;
			spi_drv->client.buffer_pointer = rxbuf[index+2] << 16 | rxbuf[index+1] << 8 | rxbuf[index];
			index += 3;
			spi_drv->client.HBUF_SIZE = (rxbuf[index+3] << 24 | rxbuf[index+2] << 16 | rxbuf[index+1] << 8 | rxbuf[index]);
			index +=4;
			spi_drv->client.CBUF_SIZE = (rxbuf[index+3] << 24 | rxbuf[index+2] << 16 | rxbuf[index+1] << 8 | rxbuf[index]);
			SPI_CNSS_ERR(spi_drv, "%s: spi_protocol_version = %d\n",__func__, spi_drv->protocol_version);
			if (spi_drv->protocol_version == SPI_PROTOCOL_VERSION_V2) {
				index += 4;
				spi_drv->client.HCINT_BASE_ADDR = (rxbuf[index+3] << 24 | rxbuf[index+2] << 16 | rxbuf[index+1] << 8 | rxbuf[index]);
				index += 4;
				spi_drv->client.CHINT_BASE_ADDR = (rxbuf[index+3] << 24 | rxbuf[index+2] << 16 | rxbuf[index+1] << 8 | rxbuf[index]);
				//spi_drv->client.HCINT_BASE_ADDR = spi_drv->client.buffer_pointer;
				//spi_drv->client.CHINT_BASE_ADDR = spi_drv->client.HCINT_BASE_ADDR + 4;
				spi_drv->client.CBUF_LEN_ADDR =  spi_drv->client.buffer_pointer + sizeof(u32) + sizeof(u32);
				spi_drv->client.HBUF_LEN_ADDR = spi_drv->client.CBUF_LEN_ADDR + sizeof(u32);
				spi_drv->client.HBUF_BASE_ADDR =  spi_drv->client.HBUF_LEN_ADDR + sizeof(u32);
				spi_drv->client.CBUF_BASE_ADDR = spi_drv->client.buffer_pointer + 0x80;
				if (!spi_drv->context_read_before_reset) {
					spi_cnss_allocate_memory(spi_drv);
				}
			} else if (spi_drv->protocol_version == SPI_PROTOCOL_VERSION_V1) {
				index += 4;
				spi_drv->client.HCINT_BASE_ADDR = (rxbuf[index+3] << 24 | rxbuf[index+2] << 16 | rxbuf[index+1] << 8 | rxbuf[index]);
				index += 4;
				spi_drv->client.CHINT_BASE_ADDR = (rxbuf[index+3] << 24 | rxbuf[index+2] << 16 | rxbuf[index+1] << 8 | rxbuf[index]);

				spi_drv->client.CBUF_LEN_ADDR = spi_drv->client.buffer_pointer;
				spi_drv->client.HBUF_LEN_ADDR = spi_drv->client.buffer_pointer + sizeof(u32);
				spi_drv->client.HBUF_BASE_ADDR = spi_drv->client.HBUF_LEN_ADDR + sizeof(u32);
				spi_drv->client.CBUF_BASE_ADDR = spi_drv->client.HBUF_BASE_ADDR + spi_drv->client.HBUF_SIZE;
				if (!spi_drv->context_read_before_reset && proto_ver != spi_drv->protocol_version) {
					spi_cnss_allocate_memory(spi_drv);
				}
			} else {
				SPI_CNSS_ERR(spi_drv,"Invalid spi protocol version %d\n", spi_drv->protocol_version);
				return -1;
			}
			SPI_CNSS_DBG(spi_drv,"%s: HBUF_SIZE = %x, CBUF_SIZE = %x\n", __func__, spi_drv->client.HBUF_SIZE, spi_drv->client.CBUF_SIZE);
			SPI_CNSS_DBG(spi_drv,"%s: buffer_pointer = %x, CBUF_LEN_ADDR = %x, HBUF_LEN_ADDR = %x\n",
				__func__, spi_drv->client.buffer_pointer, spi_drv->client.CBUF_LEN_ADDR,spi_drv->client.HBUF_LEN_ADDR);
			SPI_CNSS_DBG(spi_drv,"%s: HCINT_BASE_ADDR = %x, CHINT_BASE_ADDR = %x, HBUF_BASE_ADDR = %x, CBUF_BASE_ADDR = %x\n",
				__func__, spi_drv->client.HCINT_BASE_ADDR, spi_drv->client.CHINT_BASE_ADDR,spi_drv->client.HBUF_BASE_ADDR, spi_drv->client.CBUF_BASE_ADDR);

#ifndef CONFIG_SPI_LOOPBACK_ENABLED
			/* Skip recursive call if context_read_before_reset flag is true */
			if (!spi_drv->context_read_before_reset) {
				SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError calling context info read again\n",__func__);
				ret = spi_cnss_read_context_info(spi_drv, true);
				SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError calling context info read again returned\n",__func__);
				if (atomic_read(&notify_proto_switch_pending)) {
					atomic_set(&notify_proto_switch_pending, 0);
					complete(&spi_drv->sync_wait);
					//spi_cnss_notify_data_avail(switch_usr)
				}
			}
#endif
			spi_drv->client_init = true;
			ret = 0;
		}
	}
	return ret;
}
#ifdef CONFIG_AGGRESSIVE_SLEEP
static void spi_cnss_sleep_timeout_handler(struct timer_list *t)
{
#if (KERNEL_VERSION(6, 16, 0) > LINUX_VERSION_CODE)
        struct spi_cnss_priv *spi_drv = from_timer(spi_drv, t, client_sleep_timer);
#else
        struct spi_cnss_priv *spi_drv = timer_container_of(spi_drv, t, client_sleep_timer);
#endif

	SPI_CNSS_DBG(spi_drv, "%s\n",__func__);
	if (spi_drv->context_read_pending || spi_drv->read_pending || gpio_get_value(spi_drv->gpio) ||
		spi_drv->client_state == ASLEEP || spi_drv->write_pending ||
		timer_pending(&spi_drv->client_sleep_timer) || spi_drv->client_state == RESET) {
		SPI_CNSS_DBG(spi_drv, "%s: read pending or client asleep or resetting.Ignore sleep cmd\n",__func__);
		return;
	}


	queue_work(spi_drv->sleep_wq, &spi_drv->sleep_work);
}

static void spi_cnss_handle_sleep(struct work_struct *work)
{
	struct spi_cnss_priv *spi_drv = container_of(work, struct spi_cnss_priv, sleep_work);

	SPI_CNSS_DBG(spi_drv,"%s\n",__func__);
	mutex_lock(&spi_drv->state_lock);
	/* Skip sleep cmd if system is in suspend/resume transition */
	if (atomic_read(&spi_drv->check_resume_wait)) {
		SPI_CNSS_DBG(spi_drv,
			"%s: skip - system in suspend/resume transition\n", __func__);
		goto unlock;
	}
	if (spi_drv->context_read_pending || spi_drv->read_pending || gpio_get_value(spi_drv->gpio) ||
		spi_drv->client_state == ASLEEP || spi_drv->write_pending ||
		timer_pending(&spi_drv->client_sleep_timer) || spi_drv->client_state == RESET) {
		SPI_CNSS_DBG(spi_drv, "%s: read pending or client asleep or resetting.Ignore sleep cmd\n",__func__);
		goto unlock;
	}
	spi_cnss_send_byte_cmd(spi_drv, SLEEP_CMD_BYTE);
unlock:
	mutex_unlock(&spi_drv->state_lock);
}
#endif
void spi_cnss_wakeup_sequence(struct spi_cnss_priv *spi_drv)
{
	int ret = 0;
	ret = spi_cnss_wakeup_client(spi_drv, NUM_OF_TRIALS_DURING_TRANS);
	if (ret < 0 && (spi_drv->client_state == ASLEEP)) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError Failed to wakeup client\n",__func__);
		return;
	}
	if (ret != -1) {
		spi_drv->context_read_pending = true;
		spi_cnss_read_context_info(spi_drv, true);
		spi_drv->context_read_pending = false;
	}
}

/**
 * spi_cnss_handle_work: BH processing of IRQ
 * @work: pointer bottom half work struct
 * return: void
 */
#ifdef CONFIG_SPI_TIMING_OPTIMIZATION
static void spi_cnss_handle_work(struct kthread_work *work)
#else
static void spi_cnss_handle_work(struct work_struct *work)
#endif
{
	struct spi_cnss_priv *spi_drv = container_of(work, struct spi_cnss_priv, bh_work);
	int ret;
	bool none_scheduled = true;

	if (atomic_cmpxchg(&spi_drv->check_resume_wait, TRUE, FALSE) == TRUE) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError In suspend state. Wait for resume\n", __func__);
		ret = wait_for_completion_timeout(&spi_drv->resume_wait, msecs_to_jiffies(CLIENT_WAKE_TIME_OUT));
		if (ret < 0) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError System resume did not happen:\n", __func__);
			return;
		} else if (ret == 0) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError System resume didn't happen - timeout:\n", __func__);
		} else {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError System resumed\n", __func__);
		}
	}
#ifdef CONFIG_SPI_LOOPBACK_ENABLED
	spi_drv->client.CBUF_LEN = 275;
	kthread_queue_work(spi_drv->kreader, &spi_drv->read_msg);
	return;
#endif
	mutex_lock(&spi_drv->irq_lock);
	spi_drv->context_read_pending = true;
	ret = spi_cnss_read_context_info(spi_drv, true);
	spi_drv->context_read_pending = false;
	if (ret < 0) {
		SPI_CNSS_ERR(spi_drv,"%s: failed to read context info\n",__func__);
		mutex_unlock(&spi_drv->irq_lock);
		spi_drv->ipc_log_enable = false;
		return;
	}
	if (!spi_drv->client_init) {
		SPI_CNSS_ERR(spi_drv,"%s: client is turned off\n",__func__);
		mutex_unlock(&spi_drv->irq_lock);
		spi_drv->ipc_log_enable = false;
		return;
	}
	//check HLEN/CLEN
	if (spi_drv->client.CBUF_LEN > 0 && !spi_drv->read_pending) {
		int ret;
		SPI_CNSS_INFO(spi_drv, "%s: data available to read\n",__func__);
		none_scheduled = false;
		//kthread_queue_work(spi_drv->kreader, &spi_drv->read_msg);
		mutex_lock(&spi_drv->read_lock);
		spi_drv->read_pending = true;
		ret = __spi_cnss_read_msg(spi_drv);
		if (ret < 0) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError read failed\n",__func__);
		}
		mutex_unlock(&spi_drv->read_lock);
	}
	else if (spi_drv->read_pending) {
		SPI_CNSS_INFO(spi_drv,"%s: read pending, read not scheduled\n",__func__);
	}
	if (spi_drv->client.HBUF_LEN == 0 && !spi_drv->write_pending &&
		spi_drv->wait_to_notify) {
		SPI_CNSS_INFO(spi_drv, "%s: schedule write\n",__func__);
		none_scheduled = false;
		//kthread_queue_work(spi_drv->kwriter, &spi_drv->send_msg);
		complete(&spi_drv->buff_wait);
	}
	mutex_unlock(&spi_drv->irq_lock);
#ifdef CONFIG_AGGRESSIVE_SLEEP
	if (none_scheduled && spi_drv->sleep_enabled) {
		usleep_range(2000, 2200);
		/* Check suspend state before aggressive sleep */
		if (atomic_read(&spi_drv->check_resume_wait)) {
			SPI_CNSS_DBG(spi_drv,
				"%s: skip aggressive sleep - system in suspend\n", __func__);
		} else {
			SPI_CNSS_DBG(spi_drv, "%s:None scheduled, send sleep\n",__func__);
			spi_cnss_process_aggressive_sleep(spi_drv);
		}
	}
#endif
}

/* spi_cnss_irq: ISR to handle OOB interrupt */
static irqreturn_t spi_cnss_irq(int irq, void *data)
{
	struct spi_cnss_priv *spi_drv = data;
	//Read HLEN/CLEN and then schedule work
	SPI_CNSS_INFO(spi_drv, "%s\n",__func__);
	if (!gpio_get_value(spi_drv->gpio)) {
		SPI_CNSS_INFO(spi_drv, "%s: stale irq.Igonore it \n",__func__);
		return IRQ_HANDLED;
	}
	spi_drv->irq_disabled = true;
	disable_irq_nosync(spi_drv->irq);
	if (!spi_drv->client_init ||
		spi_drv->client_state == AWAKE_PENDING) {
		SPI_CNSS_INFO(spi_drv, "%s: power on ack\n",__func__);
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
	 * Bump the IRQ sequence counter so that spi_cnss_read_context_info()
	 * can tell whether a GPIO-high seen after a CRF read belongs to
	 * THIS new IRQ (not stale) or to the same IRQ it just tried to
	 * clear (stale/stuck).  Must be visible before BH work is queued.
	 */
	atomic_inc(&spi_drv->irq_seq);
	smp_wmb();

#ifdef CONFIG_SPI_TIMING_OPTIMIZATION
	kthread_queue_work(spi_drv->bh_worker, &spi_drv->bh_work);
#else
	queue_work(spi_drv->bh_work_wq, &spi_drv->bh_work);
#endif
	return IRQ_HANDLED;
}
/**
 * spi_cnss_transfer: will schedule write thread
 * @spi_drv: pointer to spi_cnss main struct
 * @usr: pointer to user request struct
 * @len: payload length
 * return: len if success, ETIMEDOUT if tx fails
 */
static int spi_cnss_transfer(struct spi_cnss_priv *spi_drv,
										struct spi_cnss_user *usr, size_t len)
{
	unsigned long timeout = 0, xfer_timeout = 0;

	reinit_completion(&usr->sync_wait);
	kthread_queue_work(spi_drv->kwriter, &spi_drv->send_msg);

	xfer_timeout = msecs_to_jiffies(XFER_TIMEOUT);
	SPI_CNSS_DBG(spi_drv, "%s: waiting on sync_wait\n",__func__);
	timeout = wait_for_completion_timeout(
				&usr->sync_wait, xfer_timeout);
	if (timeout <= 0) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError err timeout for sync_wait\n",__func__);
		spi_drv->ipc_log_enable = false;
		return -ETIMEDOUT;
	}
	SPI_CNSS_DBG(spi_drv, "%s: sync_wait complete with len = %lu\n",__func__, len);
	return len;
}

/**
 * spi_cnss_register_xfer: register read/write
 * @spi_drv: pointer to spi_cnss main struct
 * @reg: register address
 * @opcode: read/write
 * return: zero if success, non-zeor otherwise
 */

static int spi_cnss_register_xfer(struct spi_cnss_priv *spi_drv, u8 reg, u8 opcode)
{
	int ret = 0;
	u8 *tx_buf, *rx_buf;
#ifndef CONFIG_SPI_LOOPBACK_ENABLED
	struct spi_transfer *xfer = NULL;
#endif
	if (spi_drv->mem_mngr.register_tx_buf == NULL ||
		spi_drv->mem_mngr.register_rx_buf == NULL) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError buffer is null",__func__);
		spi_drv->ipc_log_enable = false;
		return -ENOMEM;
	}
	tx_buf = spi_drv->mem_mngr.register_tx_buf;
	rx_buf = spi_drv->mem_mngr.register_rx_buf;
	memset(tx_buf, 0, REG_TX_SIZE);
	memset(rx_buf, 0, REG_RX_SIZE);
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
	spi_cnss_reinit_xfer(xfer, 1);
	xfer->tx_buf = tx_buf;
	if (reg == SPI_SLAVE_CONFIG_REG &&
		opcode == SPI_REGISTER_WRITE) {
		xfer->rx_buf = NULL;
	} else {
		xfer->rx_buf = rx_buf;
	}
	xfer->len = REG_TX_SIZE;
	xfer->speed_hz = spi_drv->spi_max_freq;
	//ret = spi_cnss_single_transfer(spi_drv);
	ret = spi_cnss_single_transfer(spi_drv, &spi_drv->spi_msg1);
#endif
	if (ret < 0) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError reg rd/wr failed = %d\n",__func__, ret);
		spi_drv->ipc_log_enable = false;
	} else {
		u8 index = REGISTER_READ_SIZE;
		int val = (rx_buf[index] << 24 | rx_buf[index+1] << 16 | rx_buf[index+2] << 8 | rx_buf[index+3]);
		SPI_CNSS_DBG(spi_drv, "%s: reg = %x", __func__, reg);
		SPI_CNSS_DBG(spi_drv, "%s: value = %x\n",__func__, val);
		if (reg == SPI_SLAVE_CONFIG_REG && opcode == SPI_REGISTER_READ) {
			val = val & 0xF0FFFFFF;
			slave_config |= val;
		}
		else if (reg == SPI_SLAVE_SANITY_REG ) {
			if (val == 0xdeadbeef) {
				spi_drv->client_state = AWAKE;
				ret = 0;
			} else {
				SPI_CNSS_ERR(spi_drv,"%s: sanity reg val incorrect.Either controller in bad state or not powered on\n",__func__);
				ret = -EIO;
			}
		}
	}
	return ret;
}
#ifndef CONFIG_SPI_LOOPBACK_ENABLED
static int spi_cnss_switch_mode(struct spi_cnss_priv *spi_drv)
{
	int ret = 0;
	u8 *tx_buf;
	struct spi_transfer *xfer = NULL;
	uint8_t cmd[8] = {0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04};

	SPI_CNSS_ERR(spi_drv, "%s:Entered",__func__);
	if (spi_drv->mem_mngr.register_tx_buf == NULL) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError buffer is null",__func__);
		spi_drv->ipc_log_enable = false;
		return -ENOMEM;
	}

	tx_buf = spi_drv->mem_mngr.register_tx_buf;
	memset(tx_buf, 0, REG_TX_SIZE);
	memcpy(tx_buf, cmd, 8);

	xfer = &spi_drv->spi_xfer1;
	spi_cnss_reinit_xfer(xfer, 1);
	xfer->tx_buf = tx_buf;
	xfer->rx_buf = NULL;
	xfer->len = 8;
	xfer->speed_hz = spi_drv->spi_max_freq;
	//ret = spi_cnss_single_transfer(spi_drv);
	ret = spi_cnss_single_transfer(spi_drv, &spi_drv->spi_msg1);
	SPI_CNSS_ERR(spi_drv, "%s:Exit",__func__);
	return ret;
}

static int spi_cnss_switch_transport_mode(struct spi_cnss_priv *spi_drv)
{
	int i, ret;

	/* Check SOC type - only perform transport mode switch for GANGES */
	if (spi_drv->soc != UWB_SOC_GANGES) {
		SPI_CNSS_DBG(spi_drv, "%s: SOC type is not GANGES, skipping transport mode switch\n", __func__);
		return 0;
	}

	ret = spi_cnss_switch_mode(spi_drv);
	if (ret < 0) {
		SPI_CNSS_ERR(spi_drv,"%s:spi cnss switch mode cmd failed\n",__func__);
		return ret;
	}
	for (i = 0; i < 5; i++) {
		msleep(100);
		spi_cnss_nop_cmd(spi_drv);
		SPI_CNSS_ERR(spi_drv,"%s:read slave sanity reg cnt = %d\n",__func__, i);
		ret = spi_cnss_register_xfer(spi_drv, SPI_SLAVE_SANITY_REG, SPI_REGISTER_READ);
		if (ret == 0) {
			SPI_CNSS_ERR(spi_drv,"%s:successfully switched to SPI mode\n",__func__);
			return ret;
		}
	}
	return ret;
}
#endif
/**
 * spi_cnss_controller_init: controller initialization during uwb on
 * @spi_drv: pointer to spi_cnss main struct
 * return: zero if success, non-zeor otherwise
 */
static int spi_cnss_controller_init(struct spi_cnss_priv *spi_drv)
{

	int ret = 0;
	SPI_CNSS_DBG(spi_drv, "%s\n",__func__);

#ifdef CONFIG_SPI_LOOPBACK_ENABLED
	spi_drv->client_state = AWAKE;
	test_drv = spi_drv;
	spi_stub_driver_reg_cb(notification_to_schedule_wq);
#else
	spi_drv->irq_disabled = false;
	enable_irq(spi_drv->irq);
	/*
	 * Mark this IRQ as a wakeup source so the MSM GIC does not mask it
	 * during system suspend (deep sleep).  Without this, the UWB controller
	 * asserting the IRQ line while MSM is in deep sleep is silently ignored
	 * until the next unrelated wakeup event, causing 1-5 second delays in
	 * spi_cnss_irq() being called.  enable_irq_wake() tells the kernel to
	 * keep this IRQ unmasked in the GIC wakeup domain so it can wake the system.
	 */
	enable_irq_wake(spi_drv->irq);

	if (gpio_get_value(spi_drv->gpio)) {
		SPI_CNSS_ERR(spi_drv, "%s: irq gpio is high which should not suppose to be high",
			__func__);
		pr_err("%s: irq gpio is high which should not suppose to be high\n",__func__);
	}

	ret = spi_cnss_wakeup_client(spi_drv, NUM_OF_TRIALS_DURING_OPEN);

	if (ret < 0 && gpio_get_value(spi_drv->gpio)) {
		ret = spi_cnss_register_xfer(spi_drv, SPI_SLAVE_SANITY_REG, SPI_REGISTER_READ);
		if (ret < 0) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError Controller is in bad state or not powered on: %d\n",__func__, ret);
			spi_drv->client_state = ASLEEP;
			ret = -EIO;
			goto error;
		} else {
			spi_drv->client_state = AWAKE;
		}
	}
#endif
	if (spi_drv->client_state != AWAKE) {
		SPI_CNSS_ERR(spi_drv, "%s: SpiCnssError no wake up irq .Send protcol switch command", __func__);
		ret = spi_cnss_switch_transport_mode(spi_drv);
		if (ret < 0) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError SPI mode switch failed\n",__func__);
			spi_drv->client_state = ASLEEP;
			goto error;
		}
		spi_drv->client_state = AWAKE;
	}
	if (spi_drv->client_state == AWAKE) {
		SPI_CNSS_DBG(spi_drv,"%s:read slave sanity reg\n",__func__);
		ret = spi_cnss_register_xfer(spi_drv, SPI_SLAVE_SANITY_REG, SPI_REGISTER_READ);
		if (ret < 0) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError Client awake , Send protcol switch command\n",__func__);
			ret = spi_cnss_switch_transport_mode(spi_drv);
			if (ret < 0) {
				SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError SPI mode switch failed\n",__func__);
				goto error;
			}
		}
		ret = spi_cnss_register_xfer(spi_drv, SPI_SLAVE_DEVICE_ID_REG, SPI_REGISTER_READ);
		if (ret < 0) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError SPI_SLAVE_DEVICE_ID_REG read failed: %d\n",__func__, ret);
			goto error;
		}
		SPI_CNSS_DBG(spi_drv,"%s: slave dev id read\n",__func__);
		ret = spi_cnss_register_xfer(spi_drv, SPI_SLAVE_STATUS_REG, SPI_REGISTER_READ);
		if (ret < 0) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError SPI_SLAVE_STATUS_REG read failed: %d\n",__func__, ret);
			goto error;
		}
		SPI_CNSS_DBG(spi_drv,"%s:status reg read\n",__func__);
		ret = spi_cnss_register_xfer(spi_drv, SPI_SLAVE_CONFIG_REG, SPI_REGISTER_READ);
		if (ret < 0) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError SPI_SLAVE_CONFIG_REG read failed: %d\n",__func__, ret);
			goto error;
		}

		ret = spi_cnss_register_xfer(spi_drv, SPI_SLAVE_CONFIG_REG, SPI_REGISTER_WRITE);
		if (ret < 0) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError SPI_SLAVE_CONFIG_REG write failed: %d\n",__func__, ret);
			goto error;
		}

		ret = spi_cnss_register_xfer(spi_drv, SPI_SLAVE_CONFIG_REG, SPI_REGISTER_READ);
		if (ret < 0) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError SPI_SLAVE_CONFIG_REG read failed: %d\n",__func__, ret);
			goto error;
		}

		SPI_CNSS_DBG(spi_drv,"%s:read slave sanity reg\n",__func__);
		ret = spi_cnss_register_xfer(spi_drv, SPI_SLAVE_SANITY_REG, SPI_REGISTER_READ);
		if (ret < 0) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError init failed, bailing out\n",__func__);
			goto error;
		}
		SPI_CNSS_DBG(spi_drv,"%s:slave config written\n",__func__);
		ret = spi_cnss_read_context_info(spi_drv, false);
		if (ret < 0) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError spi_cnss_read_context_info, init failed: %d\n",__func__, ret);
			goto error;
		}
		return ret;
	}
error:
	spi_drv->ipc_log_enable = false;
	return ret;
}
static int spi_cnss_open(struct inode *inode, struct file *filp)
{
	struct spi_cnss_priv *spi_drv;
	struct spi_cnss_user *usr;
	struct cdev *cdev;
	struct spi_cnss_chrdev *spi_cnss_cdev;
	int rc = 0, ret=0;

	rc = iminor(inode);
	if (rc >= MAX_DEV) {
		pr_err("%s Err spi dev minor:%d\n", __func__, rc);
		return -ENODEV;
	}

	cdev = inode->i_cdev;
	spi_cnss_cdev = container_of(cdev, struct spi_cnss_chrdev, c_dev[rc]);
	if (!spi_cnss_cdev) {
		pr_err("%s: chrdev is null\n",__func__);
		return -EINVAL;
	}
	spi_drv = container_of(spi_cnss_cdev, struct spi_cnss_priv, chrdev);
	if (!spi_drv) {
		pr_err("%s: spi_cnss is null\n",__func__);
		return -ENODEV;
	}
	SPI_CNSS_ERR(spi_drv, "%s rc =%d PID =%d\n", __func__, rc, current->pid);
	#ifdef CONFIG_SPI_TIMING_OPTIMIZATION
			SPI_CNSS_ERR(spi_drv, "SPI Timing Optimization: ENABLED (using kthread workers with SCHED_FIFO)\n");
	#else
			SPI_CNSS_ERR(spi_drv, "SPI Timing Optimization: DISABLED (using legacy workqueue)\n");
	#endif
	mutex_lock(&spi_drv->state_lock);
	usr = &spi_drv->user[rc];
	if (usr->is_active) {
		SPI_CNSS_ERR(spi_drv, "%s SpiCnssError spi open without release\n", __func__);
		ret = -EBUSY;
		goto end;
	}
	if (!spi_drv->ipc_log_enable) {
		spi_drv->ipc_log_enable = true;
	}
	ret = spi_cnss_allocate_init_memory(spi_drv);
	if (ret < 0) {
		goto end;
	}
	if (!spi_drv->client_irq_buf) {
		spi_drv->client_irq_buf = spi_cnss_kzalloc(spi_drv, IRQ_WRITE_SIZE);
		if (!spi_drv->client_irq_buf) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError client_irq_buf mem alloc failed\n", __func__);
			ret = -ENOMEM;
			goto end;
		}
	}
	if (!spi_drv->client_init) {
		spi_drv->client_state = ASLEEP;
		spi_drv->context_read_before_reset = false;
		atomic_set(&spi_drv->check_resume_wait, FALSE);
		/*
		 * Reset per-session tunable parameters to their defaults on every
		 * open() so that a previous session's overrides do not bleed into
		 * the next UWB-on cycle.
		 *
		 * nop_cmd_len  : restored to NOP_CMD_LEN (100 bytes).  The buffer
		 *                was (re-)allocated by spi_cnss_allocate_init_memory()
		 *                above, so it is safe to set the length back to default.
		 * crf_retry_max: restored to WRITE_RETRY (2).
		 * irq_seq      : reset to 0 so stale-IRQ detection starts from a
		 *                clean baseline for this session.
		 */
		spi_drv->nop_cmd_len   = NOP_CMD_LEN;
		spi_drv->crf_retry_max = WRITE_RETRY;
		atomic_set(&spi_drv->irq_seq, 0);
		/*
		 * Clear the stale-IRQ retry failure flag so each UWB-on session
		 * starts with a clean slate.
		 */
		atomic_set(&spi_drv->stale_irq_retry_fail_flag, 0);
		SPI_CNSS_DBG(spi_drv, "%s: nop_cmd_len=%u crf_retry_max=%u irq_seq reset stale_fail_flag cleared\n",
			  __func__, spi_drv->nop_cmd_len, spi_drv->crf_retry_max);
		ret = spi_cnss_controller_init(spi_drv);
		if (ret < 0) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError spi_cnss_controller_init failed\n", __func__);
			spi_cnss_kfree(spi_drv, (void **)&spi_drv->client_irq_buf);
			/*
			 * Undo enable_irq_wake() and enable_irq() that were called
			 * inside spi_cnss_controller_init().  Both must be released
			 * on every error path to avoid leaving the IRQ permanently
			 * marked as a wakeup source and to balance the enable/disable
			 * reference counts.
			 */
			disable_irq_wake(spi_drv->irq);
			disable_irq(spi_drv->irq);
			spi_drv->irq_disabled = true;
			spi_drv->client_init = false;
			spi_cnss_free_allocated_memory(spi_drv);
			goto end;
		}
	}
	usr->id = rc;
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

/**
 * validate_dump_header_size: Validate minimum size for header
 * @spi_drv: pointer to main spi_cnss struct
 * @data_len: length of data received
 * return: zero if valid, -EINVAL otherwise
 */
static int validate_dump_header_size(struct spi_cnss_priv *spi_drv, u32 data_len)
{
	if (data_len < sizeof(struct kernel_dump_header)) {
		SPI_CNSS_ERR(spi_drv, "UWBDDR: %s: Data too small for header\n", __func__);
		return -EINVAL;
	}
	SPI_CNSS_DBG(spi_drv, "UWBDDR: %s: Header size validation passed\n", __func__);
	return 0;
}
/**
 * validate_dump_magic_and_version: Validate magic number and version
 * @spi_drv: pointer to main spi_cnss struct
 * @header: pointer to dump header
 * return: zero if valid, -EINVAL otherwise
 */
static int validate_dump_magic_and_version(struct spi_cnss_priv *spi_drv,
                                            struct kernel_dump_header *header)
{
    if (header->magic != KERNEL_DUMP_MAGIC) {
		SPI_CNSS_ERR(spi_drv, "UWBDDR: %s: Invalid magic number: 0x%08X, expected: 0x%08X\n",
			__func__, header->magic, KERNEL_DUMP_MAGIC);
		return -EINVAL;
    }
    if (header->version != KERNEL_DUMP_VERSION) {
		SPI_CNSS_ERR(spi_drv, "UWBDDR: %s: Unsupported version: %d, expected: %d\n",
			__func__, header->version, KERNEL_DUMP_VERSION);
		return -EINVAL;
    }

	SPI_CNSS_DBG(spi_drv, "UWBDDR: %s: Magic and version validation passed - Magic: 0x%08X, Version: %d\n",
	             __func__, header->magic, header->version);
	return 0;
}

/**
 * validate_dump_total_size: Validate total dump size
 * @spi_drv: pointer to main spi_cnss struct
 * @data_len: length of data received
 * @header: pointer to dump header
 * return: zero if valid, -EINVAL otherwise
 */
static int validate_dump_total_size(struct spi_cnss_priv *spi_drv,
				    u32 data_len,
				    struct kernel_dump_header *header)
{
	u64 header_size = sizeof(struct kernel_dump_header);
	u64 metadata_size = (u64)header->num_files *
		sizeof(struct kernel_dump_file_entry);
	u64 expected_size = header->total_dump_size;

	SPI_CNSS_DBG(spi_drv,
		     "UWBDDR: %s: Validating size - Received: %u, Expected: %llu\n",
		     __func__, data_len, expected_size);
	if (expected_size < header_size + metadata_size) {
		SPI_CNSS_ERR(spi_drv,
			     "UWBDDR: %s: Invalid dump layout: total %llu smaller than header+metadata %llu\n",
			     __func__, expected_size, header_size + metadata_size);
		return -EINVAL;
	}
	SPI_CNSS_DBG(spi_drv, "UWBDDR: %s: Header: %llu, Metadata: %llu, Data: %llu\n",
		     __func__, header_size, metadata_size,
		     expected_size - header_size - metadata_size);
	if (data_len != expected_size) {
		SPI_CNSS_ERR(spi_drv,
			     "UWBDDR: %s: Invalid total size: received %u, expected %llu\n",
			     __func__, data_len, expected_size);
		return -EINVAL;
	}

	SPI_CNSS_DBG(spi_drv, "UWBDDR: %s: Size validation passed\n", __func__);
	return 0;
}

/**
 * log_dump_file_metadata: Log individual file information
 * @spi_drv: pointer to main spi_cnss struct
 * @data_buf: pointer to dump data buffer
 * @header: pointer to dump header
 * return: void
 */
static void log_dump_file_metadata(struct spi_cnss_priv *spi_drv,
                                    void *data_buf,
                                    struct kernel_dump_header *header)
{
	struct kernel_dump_file_entry *file_entries;
	u32 header_size = sizeof(struct kernel_dump_header);
	int i;
	file_entries = (struct kernel_dump_file_entry *)((u8 *)data_buf + header_size);
	SPI_CNSS_DBG(spi_drv, "UWBDDR: %s: Valid structured dump - Magic: 0x%08X, Version: %d, Files: %d, Total size: %llu\n",
	             __func__, header->magic, header->version, header->num_files, header->total_dump_size);
	for (i = 0; i < header->num_files; i++) {
		SPI_CNSS_DBG(spi_drv, "UWBDDR: %s: File %d: %s, size: %llu bytes, offset: %llu, status: %u\n",
			__func__, i, file_entries[i].file_name,
			file_entries[i].file_size, file_entries[i].file_offset, file_entries[i].status);
	}
}
/**
 * store_dump_to_ddr: Store structured dump to DDR memory
 * @spi_drv: pointer to main spi_cnss struct
 * @data_buf: pointer to dump data buffer
 * @data_len: length of data to store
 * return: zero on success
 */
static int store_dump_to_ddr(struct spi_cnss_priv *spi_drv,
			     const void __user *data_buf,
			     u32 data_len)
{
	if (!spi_cnss_mem_base) {
		SPI_CNSS_ERR(spi_drv, "UWBDDR: %s: DDR dump memory is not allocated\n",
			     __func__);
		return -ENOMEM;
	}

	SPI_CNSS_DBG(spi_drv, "UWBDDR: %s: Storing dump to DDR memory at %p\n",
	             __func__, spi_cnss_mem_base);
	if (copy_from_user(spi_cnss_mem_base, data_buf, data_len)) {
		SPI_CNSS_ERR(spi_drv, "UWBDDR: %s: Failed to copy dump from userspace\n",
			     __func__);
		return -EFAULT;
	}

	SPI_CNSS_DBG(spi_drv, "UWBDDR: %s: Structured dump stored successfully at %p, size: %u bytes\n",
	             __func__, spi_cnss_mem_base, data_len);

	SPI_CNSS_DBG(spi_drv, "UWBDDR: %s: Global dump pointer available for external tools at: %p\n",
	             __func__, spi_cnss_mem_base);

	return 0;
}
/**
 * spi_cnss_handle_ddr_dump_write: Handle DDR dump write request
 * @spi_drv: pointer to main spi_cnss struct
 * @user_req: pointer to user request
 * return: data length on success, negative error code otherwise
 */
static int spi_cnss_handle_ddr_dump_write(struct spi_cnss_priv *spi_drv,
					  struct spi_usr_request *user_req)
{
	struct kernel_dump_header stack_header;
	struct kernel_dump_header *header;
	void *new_mem_base;
	size_t dump_size;
	int ret;

	SPI_CNSS_DBG(spi_drv, "UWBDDR: ========== %s: Processing structured dump, size: %u bytes ==========\n",
		     __func__, user_req->data_len);
	SPI_CNSS_DBG(spi_drv, "UWBDDR: %s: Step 1 - Validating header size\n", __func__);
	ret = validate_dump_header_size(spi_drv, user_req->data_len);
	if (ret < 0) {
		SPI_CNSS_ERR(spi_drv, "UWBDDR: %s: FAILED at step 1 - header size validation\n", __func__);
		return ret;
	}
	SPI_CNSS_DBG(spi_drv, "UWBDDR: %s: Step 2 - Parsing header\n", __func__);
	if (copy_from_user(&stack_header, user_req->data_buf, sizeof(stack_header))) {
		SPI_CNSS_ERR(spi_drv, "UWBDDR: %s: FAILED at step 2 - header copy from userspace\n",
			     __func__);
		return -EFAULT;
	}
	header = &stack_header;
	SPI_CNSS_DBG(spi_drv, "UWBDDR: %s: Step 3 - Validating magic and version\n", __func__);
	ret = validate_dump_magic_and_version(spi_drv, header);
	if (ret < 0) {
		SPI_CNSS_ERR(spi_drv, "UWBDDR: %s: FAILED at step 3 - magic/version validation\n", __func__);
		return ret;
	}
	SPI_CNSS_DBG(spi_drv, "UWBDDR: %s: Step 4 - Validating total size\n", __func__);
	ret = validate_dump_total_size(spi_drv, user_req->data_len, header);
	if (ret < 0) {
		SPI_CNSS_ERR(spi_drv, "UWBDDR: %s: FAILED at step 4 - total size validation\n", __func__);
		return ret;
	}

	SPI_CNSS_DBG(spi_drv, "UWBDDR: %s: Step 5 - Allocating dump memory\n", __func__);
	dump_size = (size_t)stack_header.total_dump_size;
	mutex_lock(&spi_drv->mem_lock);
	if (spi_cnss_mem_base) {
		SPI_CNSS_DBG(spi_drv, "UWBDDR: %s: Replacing previous dump buffer at %p\n",
			     __func__, spi_cnss_mem_base);
		vfree(spi_cnss_mem_base);
		spi_cnss_mem_base = NULL;
	}

	new_mem_base = vmalloc(dump_size);
	if (!new_mem_base) {
		mutex_unlock(&spi_drv->mem_lock);
		SPI_CNSS_ERR(spi_drv,
			     "UWBDDR: %s: FAILED at step 5 - dump buffer allocation for %llu bytes\n",
			     __func__, stack_header.total_dump_size);
		return -ENOMEM;
	}
	spi_cnss_mem_base = new_mem_base;

	SPI_CNSS_DBG(spi_drv, "UWBDDR: %s: Step 6 - Storing dump to DDR memory\n", __func__);
	ret = store_dump_to_ddr(spi_drv, user_req->data_buf, user_req->data_len);
	if (ret < 0) {
		vfree(spi_cnss_mem_base);
		spi_cnss_mem_base = NULL;
		mutex_unlock(&spi_drv->mem_lock);
		SPI_CNSS_ERR(spi_drv, "UWBDDR: %s: FAILED at step 6 - storing to DDR\n", __func__);
		return ret;
	}
	user_req->data_buf = spi_cnss_mem_base;
	header = (struct kernel_dump_header *)spi_cnss_mem_base;
	SPI_CNSS_DBG(spi_drv, "UWBDDR: %s: Step 7 - Logging file metadata\n", __func__);
	log_dump_file_metadata(spi_drv, spi_cnss_mem_base, header);
	mutex_unlock(&spi_drv->mem_lock);
	SPI_CNSS_DBG(spi_drv, "UWBDDR: ========== %s: SUCCESS - Dump processing completed, returned: %u bytes ==========\n",
		     __func__, user_req->data_len);
	return user_req->data_len;
}
static ssize_t spi_cnss_write(struct file *filp, const char __user *buf, size_t len, loff_t *f_pos)
{
	struct spi_cnss_priv *spi_drv;
	struct spi_cnss_user *usr;
	struct spi_usr_request *user_req;
	struct spi_cnss_packet user_pkt;
	void *data_buf = NULL;
	int ret,rc;
	int err_code = 0;
	int length_check = 0;

	if (!filp || !buf || !len | !filp->private_data) {
		pr_err("%s: Null pointer\n", __func__);
		return -EINVAL;
	}
	usr = filp->private_data;
	spi_drv = container_of(usr, struct spi_cnss_priv, user[usr->id]);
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
	SPI_CNSS_DBG(spi_drv, "%s PID =%d\n", __func__, current->pid);
	if (len != sizeof(struct spi_usr_request)) {
		SPI_CNSS_ERR(spi_drv, "%sInvalid write request length: %lu, expected: %lu\n",
								__func__, len, sizeof(struct spi_usr_request));
		spi_drv->ipc_log_enable = false;
		return -EINVAL;
	}
	if (copy_from_user(user_req, buf, len)) {
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError copy_from_user err\n",__func__);
		spi_drv->ipc_log_enable = false;
		return -EFAULT;
	}
	if (user_req->proto_ind != HCI_PACKET_TYPE_CRASH_EVT) {
		length_check = is_peri_cmd(user_req->proto_ind)?2:1;//2 bytes  for peri and 1 for uci
		if (spi_drv->client.HBUF_SIZE < length_check ||
			user_req->data_len > (spi_drv->client.HBUF_SIZE - length_check)) {
			//2 bytes for proto byte and host id
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError invalid payload length: %d\n",__func__, user_req->data_len);
			return -EINVAL;
		}
	}
	SPI_CNSS_DBG(spi_drv,"%s command = %d, len = %d, user bit = %d \n",
				__func__, user_req->cmd, user_req->data_len, user_req->reserved[0]);
	spi_drv->sleep_enabled = (user_req->reserved[0] & SPI_SLEEP_CMD_BIT);
	if (spi_drv->ipc_log_enable) {
		spi_drv->ipc_log_enable = !(user_req->reserved[0] & SPI_CNSS_IPC_LOG_BIT);
	}
	if (user_req->cmd == USER_WRITE) {
		if (user_req->proto_ind == HCI_PACKET_TYPE_CRASH_EVT) {
			ret = spi_cnss_handle_ddr_dump_write(spi_drv, user_req);
			if (ret < 0) {
				spi_drv->ipc_log_enable = false;
			}
			return len;
		}

		data_buf = spi_cnss_kzalloc(spi_drv, user_req->data_len);
		if (!data_buf) {
			SPI_CNSS_ERR(spi_drv,"%s: buffer alloc failed\n",__func__);
			spi_drv->ipc_log_enable = false;
			return -ENOMEM;
		}
		if (copy_from_user(data_buf, user_req->data_buf, user_req->data_len)) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError data buffer copy failed\n",__func__);
			spi_drv->ipc_log_enable = false;
			spi_cnss_kfree(spi_drv,(void**)&data_buf);
			return -EFAULT;
		}
		user_req->data_buf = data_buf;
		spi_cnss_prepare_data_log(spi_drv, "spi write", (char *)data_buf,
								user_req->data_len, 0, user_req->data_len);
	} else if (user_req->cmd == SRESET) {
#ifdef CONFIG_SLEEP
		ret = pm_runtime_get_sync(spi_drv->dev);
		if (ret < 0) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError Err pm get sync = %d, continue NMI\n",__func__,ret);
		}
#endif
		ret = spi_cnss_soft_reset(spi_drv);
		if (ret >= 0) ret = len;
		goto end;
	} else if (user_req->cmd == PROTOCOL_SWITCH) {
		unsigned long timeout = 0, xfer_timeout = 0;
		if (spi_drv->protocol_version > SPI_PROTOCOL_VERSION_V1) {
			SPI_CNSS_ERR(spi_drv, "%s: Higher protocol version is already enabled\n",__func__);
			ret = len;
			return ret;
		}
		switch_usr = usr;
		atomic_set(&protocol_switch_request, 1);
		reinit_completion(&spi_drv->sync_wait);

#ifdef CONFIG_SLEEP
				ret = pm_runtime_get_sync(spi_drv->dev);
				if (ret < 0) {
					SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError Err pm get sync, with err = %d\n",__func__,ret);
					pm_runtime_put_noidle(spi_drv->dev);
					pm_runtime_set_suspended(spi_drv->dev);
					return ret;
				}
#endif
		ret = spi_cnss_send_byte_cmd(spi_drv, PROTOCOL_SWITCH_CMD_BYTE);
		xfer_timeout = msecs_to_jiffies(500);
		timeout = wait_for_completion_timeout(
				&spi_drv->sync_wait, xfer_timeout);
		if (timeout <= 0) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError err timeout for sync_wait\n",__func__);
			return -ETIMEDOUT;
		}
		ret = len;
		SPI_CNSS_ERR(spi_drv, "%s: protocol switch sync_wait completed, returning len = %d\n",__func__, ret);
		goto end;
	} else if (user_req->cmd == SET_NOP_LEN) {
		/*
		 * Runtime-tunable NOP buffer length.  Valid range: [1, 99].
		 * Equivalent to BT's BTSPI_SET_NOP_LEN ioctl (0xBC03).
		 * Value is passed in data_len field of spi_usr_request.
		 *
		 * Returns directly (not via "end:") since this command never
		 * touches the SPI bus and must not be paired with the
		 * unconditional pm_runtime_put_autosuspend() at "end:", which
		 * would put without a matching get and underflow usage_count.
		 */
		if (user_req->data_len == 0 || user_req->data_len >= NOP_CMD_LEN) {
			SPI_CNSS_ERR(spi_drv, "%s: invalid nop_cmd_len %u, must be [1,%u]\n",
				     __func__, user_req->data_len, NOP_CMD_LEN - 1);
			ret = -EINVAL;
			goto end;
		}
		spi_drv->nop_cmd_len = user_req->data_len;
		SPI_CNSS_DBG(spi_drv, "%s: nop_cmd_len set to %u\n",
			__func__, user_req->data_len);
		return len;
	} else if (user_req->cmd == SET_CRF_RETRY) {
		/*
		 * Runtime-tunable CRF_V2 stale-IRQ retry count.
		 * Equivalent to BT's BTSPI_SET_CRF_RETRY ioctl (0xBC04).
		 * Value is passed in data_len field of spi_usr_request.
		 *
		 * See SET_NOP_LEN comment above: return directly, skip "end:".
		 */
		if (user_req->data_len == 0 || user_req->data_len > 16) {
			SPI_CNSS_ERR(spi_drv, "%s: invalid crf_retry_max %u, must be [1,16]\n",
				     __func__, user_req->data_len);
			ret = -EINVAL;
			goto end;
		}
		spi_drv->crf_retry_max = user_req->data_len;
		SPI_CNSS_DBG(spi_drv, "%s: crf_retry_max set to %u\n",
			     __func__, user_req->data_len);
		return len;
	} else if (user_req->cmd == SET_MAX_FREQ) {
		/*
		 * Runtime-tunable SPI clock frequency.
		 * Equivalent to BT's BTSPI_SET_MAX_FREQ ioctl (0xBC05).
		 * Value is passed in data_len field of spi_usr_request, in Hz.
		 * A value of 0 means keep the current driver default.
		 *
		 * See SET_NOP_LEN comment above: return directly, skip "end:".
		 */
		spi_drv->spi_max_freq = (u32)user_req->data_len * 1000000;
		SPI_CNSS_DBG(spi_drv, "%s: spi_max_freq set to %u Hz\n",
			__func__, spi_drv->spi_max_freq);
		return len;
	} else {
		SPI_CNSS_ERR(spi_drv,"%s: command not handled\n",__func__);
		return -EINVAL;

	}
#ifdef CONFIG_SLEEP
		ret = pm_runtime_get_sync(spi_drv->dev);
		if (ret < 0) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError Err pm get sync, with err = %d\n",__func__,ret);
			pm_runtime_put_noidle(spi_drv->dev);
			pm_runtime_set_suspended(spi_drv->dev);
			spi_cnss_kfree(spi_drv, (void **)&data_buf);
			return ret;
		}
#endif

	mutex_lock(&spi_drv->queue_lock);
	list_add_tail(&user_pkt.list, &spi_drv->tx_list);
	ret = spi_cnss_transfer(spi_drv, &spi_drv->user[rc], len);
	err_code = atomic_read(&spi_drv->write_err_code);
	if ((ret != -ETIMEDOUT) && (err_code < 0)) {
		ret = err_code;
		SPI_CNSS_ERR(spi_drv,"%s: Write Failure=%d\n",__func__, ret);
		spi_drv->ipc_log_enable = false;
	}
	if (data_buf) {
		spi_cnss_kfree(spi_drv, (void **)&data_buf);
	}
	list_del(&user_pkt.list);
	mutex_unlock(&spi_drv->queue_lock);
end:
#ifdef CONFIG_SLEEP
	if (spi_drv) {
		pm_runtime_mark_last_busy(spi_drv->dev);
		pm_runtime_put_autosuspend(spi_drv->dev);
	}
#endif
	return ret;
}

static ssize_t spi_cnss_read(struct file *filp, char __user *buf, size_t count, loff_t *ppos)
{
	struct spi_cnss_user *usr;
	struct spi_cnss_priv *spi_drv;
	struct spi_client_request cp;
	int ret;//,status;
	if (!filp || !filp->private_data) {
		pr_err("%s Err Null pointer\n", __func__);
		return -EINVAL;
	}
	usr = filp->private_data;
	spi_drv = container_of(usr, struct spi_cnss_priv, user[usr->id]);
	if (!spi_drv) {
		pr_err("%s: spi_drv is null\n",__func__);
		return -EINVAL;
	}
	if (!spi_drv->client_init) {
		pr_err("%s: controller is not initialized\n",__func__);
		return -EINVAL;
	}
	if (copy_from_user(&cp, buf, sizeof(struct spi_client_request)) != 0) {
		SPI_CNSS_ERR(spi_drv,"%s: copy from user failed\n",__func__);
		spi_drv->ipc_log_enable = false;
		return -EFAULT;
	}
#ifdef CONFIG_SPI_LOOPBACK_ENABLED
	if (!atomic_read(&usr->rx_avail))
#ifdef CONFIG_SPI_TIMING_OPTIMIZATION
		kthread_queue_work(spi_drv->bh_worker, &spi_drv->bh_work);
#else
		queue_work(spi_drv->bh_work_wq, &spi_drv->bh_work);
#endif
#endif
	if (spi_drv->ipc_log_enable) {
		spi_drv->ipc_log_enable = !(cp.reserved[0] & SPI_CNSS_IPC_LOG_BIT);
	}

	if (cp.cmd == PROTOCOL_VERSION_READ) {
		SPI_CNSS_ERR(spi_drv,"%s: Read spi protocol version\n",__func__);
		//atomic_dec(&usr->rx_avail);
		cp.data_len = 1;
		ret = copy_to_user(buf, &cp, sizeof(struct spi_client_request));
		if (ret) {
			SPI_CNSS_ERR(spi_drv,"%s: copy to user cp failed\n",__func__);
			return -EAGAIN;
		}
		ret = copy_to_user(cp.data_buf, &spi_drv->protocol_version, 1);
		if (ret) {
			SPI_CNSS_ERR(spi_drv,"%s: copy to user proto version failed\n",__func__);
			return -EAGAIN;
		}
		return (sizeof(struct spi_client_request) - ret);
	}

	if (cp.cmd == STALE_IRQ_FLAG_READ) {
		/*
		 * Return the stale_irq_retry_fail_flag value (0 or 1) to user
		 * space via the existing read() interface — no ioctl needed.
		 * User space sets cmd=STALE_IRQ_FLAG_READ and data_buf to a
		 * u32 pointer, then calls read().
		 */
		u32 fail_flag = (u32)atomic_read(&spi_drv->stale_irq_retry_fail_flag);
		SPI_CNSS_DBG(spi_drv, "%s: Read stale_irq_retry_fail_flag=%u\n",
			     __func__, fail_flag);
		cp.data_len = sizeof(u32);
		ret = copy_to_user(buf, &cp, sizeof(struct spi_client_request));
		if (ret) {
			SPI_CNSS_ERR(spi_drv, "%s: copy to user cp failed\n", __func__);
			return -EAGAIN;
		}
		ret = copy_to_user(cp.data_buf, &fail_flag, sizeof(u32));
		if (ret) {
			SPI_CNSS_ERR(spi_drv, "%s: copy to user fail_flag failed\n", __func__);
			return -EAGAIN;
		}
		return (sizeof(struct spi_client_request) - ret);
	}
	ret = wait_event_interruptible(usr->readq, atomic_read(&usr->rx_avail));

	if (ret < 0) {
		SPI_CNSS_ERR(spi_drv,"%s: Err wait interrupt ret=%d\n",__func__, ret);
		spi_drv->ipc_log_enable = false;
	}
	mutex_lock(&spi_drv->read_lock);
	if (atomic_read(&usr->rx_avail) > 0) {
		struct spi_client_request tmp_pkt;
		atomic_dec(&usr->rx_avail);
		SPI_CNSS_DBG(spi_drv,"%s: data available to read\n",__func__);
		ret = kfifo_get(&usr->user_fifo, &tmp_pkt);
		mutex_unlock(&spi_drv->read_lock);
		if (!ret) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError fifo is empty (?)\n",__func__);
			return -EAGAIN;
		}
		cp.data_len = tmp_pkt.data_len;
		cp.proto_ind = tmp_pkt.proto_ind;
		cp.end_point = tmp_pkt.end_point;
		cp.flow_id = tmp_pkt.flow_id;
		SPI_CNSS_DBG(spi_drv,"%s: data_len = %d, proto_ind= %x, endpoint= %d, flow_id= %d spi cnss ipc= %d\n",
					__func__, cp.data_len, cp.proto_ind, cp.end_point, cp.flow_id, spi_drv->ipc_log_enable);
		if (cp.reserved[1] > 0 && cp.data_len > cp.reserved[1]) {
			SPI_CNSS_ERR(spi_drv,"%s: data_len %u exceeds user buffer %u, dropping packet\n",
					__func__, cp.data_len, cp.reserved[1]);
			spi_cnss_delete_packet(spi_drv, tmp_pkt.data_buf, usr);
			mutex_unlock(&spi_drv->read_lock);
			return -EMSGSIZE;
		}
		ret = copy_to_user(buf, &cp, sizeof(struct spi_client_request));
		if (ret) {
			SPI_CNSS_ERR(spi_drv,"%s: copy to user cp failed\n",__func__);
		spi_drv->ipc_log_enable = false;
			return -EAGAIN;
		}
		ret = copy_to_user(cp.data_buf, (void *)&tmp_pkt.data_buf[tmp_pkt.flow_id], cp.data_len);
		if (ret) {
			SPI_CNSS_ERR(spi_drv,"%s: copy to user databuf failed\n",__func__);
		spi_drv->ipc_log_enable = false;
			return -EAGAIN;
		}
		spi_cnss_prepare_data_log(spi_drv, "spi read", (char *)&tmp_pkt.data_buf[tmp_pkt.flow_id],
					cp.data_len, 0, cp.data_len);
		//spi_cnss_kfree(spi_drv, (void **)&tmp_pkt.data_buf);
		spi_cnss_delete_packet(spi_drv,tmp_pkt.data_buf, usr);
		ret = (sizeof(struct spi_client_request) - ret);
	} else {
		mutex_unlock(&spi_drv->read_lock);
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError No client packet avaiable, spurious read request",__func__);
		spi_drv->ipc_log_enable = false;
		return -EINVAL;
	}
	return ret;
}

static __poll_t spi_cnss_poll(struct file *filp, poll_table *wait)
{
	struct spi_cnss_priv *spi_drv;
	struct spi_cnss_user *usr;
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
	spi_drv = container_of(usr, struct spi_cnss_priv, user[usr->id]);
	if (!spi_drv) {
		pr_err("%s: spi drv is null\n",__func__);
		return -EINVAL;
	}
	if (!spi_drv->client_init) {
		pr_err("%s: controller is not initialized\n",__func__);
		return -ENODEV;
	}
	SPI_CNSS_DBG(spi_drv, "%s PID =%d\n", __func__, current->pid);
	poll_wait(filp, &usr->readwq, wait);
	SPI_CNSS_DBG(spi_drv, "%s: after poll wait", __func__);
	if (atomic_read(&usr->rx_avail)) {
		mask = (POLLIN|POLLRDNORM);
		SPI_CNSS_DBG(spi_drv,"%s: rx data available", __func__);
	}
	return mask;
}

static int spi_cnss_release(struct inode *inode, struct file *filp)
{
	struct spi_cnss_user *usr;
	struct spi_cnss_priv *spi_drv = NULL;
	int ret;

	if (!filp || !filp->private_data) {
		pr_err("%s Err Null pointer\n", __func__);
		return -EINVAL;
	}
	usr = filp->private_data;
	if (!usr) {
		pr_err("%s: private data is null\n",__func__);
		return -EINVAL;
	}
	spi_drv = container_of(usr, struct spi_cnss_priv, user[usr->id]);
	if (!spi_drv) {
		pr_err("%s: driver data is null\n",__func__);
		return -EINVAL;
	}
	SPI_CNSS_ERR(spi_drv, "%s PID =%d\n", __func__, current->pid);
	mutex_lock(&spi_drv->state_lock);
	if (spi_drv->write_pending || spi_drv->read_pending || spi_drv->context_read_pending) {
		SPI_CNSS_ERR(spi_drv,"%s: spi transfer in progress\n",__func__);
		usleep_range(500000, 1000000);
	}
	usr->is_active = false;
	spi_drv->usr_cnt--;
	SPI_CNSS_DBG(spi_drv, "%s usr_cnt = %d\n", __func__, spi_drv->usr_cnt);
	if (spi_drv->usr_cnt == 0) {
#ifdef CONFIG_SLEEP
		if (spi_drv->client_state == ASLEEP) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError Client asleep. Waking it up\n",__func__);
			spi_cnss_wakeup_sequence(spi_drv);
			if (spi_drv->client_state != ASLEEP) {
				SPI_CNSS_DBG(spi_drv, "%s: wakeup client success\n",__func__);
			} else {
				SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError Failed to wakeup client\n",__func__);
			}
		}
		/*
		 * Remove wakeup capability before disabling the IRQ.
		 * Paired with enable_irq_wake() in spi_cnss_open().
		 */
		disable_irq_wake(spi_drv->irq);
		disable_irq(spi_drv->irq);
		spi_drv->irq_disabled = true;
		/*
		 * For SPI V1 only: clear CLEN so the controller does not
		 * attempt to send data after the host has closed the device.
		 * V2 does not use CLEN (it uses CRF instead), so skip it.
		 * Equivalent to BT's btspi_clear_clen() guard in btspi_release().
		 */
		if (spi_drv->protocol_version != SPI_PROTOCOL_VERSION_V2) {
			ret = spi_cnss_clear_clen(spi_drv);
			if (ret < 0) {
				SPI_CNSS_ERR(spi_drv,
					"%s: spi xfer to clear clen failed\n",
					__func__);
				mutex_unlock(&spi_drv->state_lock);
				return ret;
			}
		}
		// Wait for 100 msec before sending reset cmd byte.
		msleep(100);
		spi_drv->client_state = RESET;
		SPI_CNSS_DBG(spi_drv, "%s:Sending RESET_CMD_BYTE\n",__func__);
		ret = spi_cnss_send_byte_cmd(spi_drv, RESET_CMD_BYTE);
		if (ret < 0) {
			SPI_CNSS_ERR(spi_drv,"%s: failed to send reset indication cmd\n",__func__);
			spi_drv->client_state = AWAKE;
		}
		// Wait for 100 msec after sending reset cmd byte.
		msleep(100);
		ret = pm_runtime_suspend(spi_drv->dev);
		SPI_CNSS_DBG(spi_drv, "%s: pm_runtime_suspend status = %d\n",__func__,ret);
#endif
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError Before fifo size = %d\n",__func__, kfifo_len(&usr->user_fifo));
		kfifo_free(&usr->user_fifo);
		SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError After fifo size = %d\n",__func__, kfifo_len(&usr->user_fifo));

		spi_cnss_kfree(spi_drv, (void **)&spi_drv->client_irq_buf);
		spi_cnss_free_allocated_memory(spi_drv);
		spi_drv->client_irq_buf = NULL;
		spi_drv->client_init = false;
		spi_drv->sleep_enabled = false;
		atomic_set(&usr->rx_avail, 0);
#ifdef CONFIG_AGGRESSIVE_SLEEP
#if (KERNEL_VERSION(6, 15, 0) > LINUX_VERSION_CODE)
		del_timer_sync(&spi_drv->client_sleep_timer);
#else
		timer_delete_sync(&spi_drv->client_sleep_timer);
#endif
#endif
	}
	SPI_CNSS_ERR(spi_drv,"%s: memory alloc = %d\n",__func__, atomic_read(&spi_drv->spi_alloc_cnt));
#ifdef CONFIG_SPI_LOOPBACK_ENABLED
	spi_stub_driver_unreg_cb();
#endif
	mutex_unlock(&spi_drv->state_lock);
	return 0;
}

static struct file_operations spi_cnss_fops = {
	.owner   = THIS_MODULE,
	.open    = spi_cnss_open,
	.read    = spi_cnss_read,
	.write   = spi_cnss_write,
	.poll    = spi_cnss_poll,
	.release = spi_cnss_release,
};

/**
 * spi_cnss_create_chrdev: allocate 2 char devices
 * @spi_drv: pointer to spi_cnss main struct
 * return: zero if success, non-zeor otherwise
 */
static int spi_cnss_create_chrdev(struct spi_cnss_priv *spi_drv)
{
	int ret = 0, i;

	pr_info("%s PID =%d\n", __func__, current->pid);

	ret = alloc_chrdev_region(&spi_drv->chrdev.spidev, 0, MAX_DEV,"spicnssdev");
	if (ret < 0) {
		pr_err("%s ret: %d\n", __func__, ret);
		return ret;
	}
	spi_cnss_cdev_major = MAJOR(spi_drv->chrdev.spidev);
	spi_drv->chrdev.spi_cnss_class = class_create("spicnssdev");
	if (IS_ERR(spi_drv->chrdev.spi_cnss_class)) {
		SPI_CNSS_ERR(spi_drv, "%s err: %ld\n", __func__, PTR_ERR(spi_drv->chrdev.spi_cnss_class));
		ret = PTR_ERR(spi_drv->chrdev.spi_cnss_class);
		goto error_class_create;
	}
	for (i = 0; i < MAX_DEV; i++) {
		cdev_init(&spi_drv->chrdev.c_dev[i], &spi_cnss_fops);
		spi_drv->chrdev.c_dev[i].owner = THIS_MODULE;
		spi_drv->chrdev.major = spi_cnss_cdev_major;
		spi_drv->chrdev.minor = i;
		ret = cdev_add(&spi_drv->chrdev.c_dev[i], MKDEV(spi_cnss_cdev_major,i), 1);
		if (ret < 0) {
			printk("%d",ret);
			SPI_CNSS_ERR(spi_drv, "%s ret: %d\n", __func__, ret);
			goto error_device_add;
		}
		if (i == UWB_MINOR_DEV_NUM) {
			spi_drv->chrdev.class_dev = device_create(spi_drv->chrdev.spi_cnss_class, NULL,
								MKDEV(spi_cnss_cdev_major,i),
								NULL, "spiuwb");
		} else {
			spi_drv->chrdev.class_dev = device_create(spi_drv->chrdev.spi_cnss_class, NULL,
								MKDEV(spi_cnss_cdev_major,i),
								NULL, "spibt");
		}
		if (IS_ERR(spi_drv->chrdev.class_dev)) {
			ret = PTR_ERR(spi_drv->chrdev.class_dev);
			SPI_CNSS_ERR(spi_drv, "%s ret: %d\n", __func__, ret);
			goto error_device_create;
		}
	}
	return 0;
error_device_create:
	class_destroy(spi_drv->chrdev.spi_cnss_class);
error_device_add:
	for (i = 0; i < MAX_DEV; i++) {
		cdev_del(&spi_drv->chrdev.c_dev[i]);
	}
error_class_create:
	unregister_chrdev_region(MKDEV(spi_cnss_cdev_major, 0), MINORMASK);
	return ret;
}
static int spi_cnss_probe(struct spi_device *spi)
{
	struct spi_cnss_priv *spi_drv;
	int ret = 0;
	struct device_node *node;
	struct device *dev = &spi->dev;
	int i;

	if (dev == NULL) {
		pr_err("%s dev is null\n", __func__);
		return -ENODEV;
	}
	spi_drv = devm_kzalloc(&spi->dev, sizeof(*spi_drv), GFP_KERNEL);
	if (!spi_drv) {
		pr_err("%s No Memory\n", __func__);
		return -ENOMEM;
	}

	spi_drv->spi = spi;
	spi_drv->dev = &spi->dev;
	node = spi_drv->spi->dev.of_node;
	spi_drv->ipc_log_enable = true;

	/* Check compatible string and set SOC type */
	if (!node) {
		/* No device tree node - default to GANGES */
		spi_drv->soc = UWB_SOC_GANGES;
		dev_warn(dev, "No device tree node found, defaulting to UWB_SOC_GANGES\n");
	} else if (of_device_is_compatible(node, "qcom,spi-cnss")) {
		spi_drv->soc = UWB_SOC_GANGES;
		dev_info(dev, "SOC type: UWB_SOC_GANGES\n");
	} else if (of_device_is_compatible(node, "qcom,spi-cnss-fig")) {
		spi_drv->soc = UWB_SOC_CONGO;
		dev_info(dev, "SOC type: UWB_SOC_CONGO\n");
	} else {
		/* Default to GANGES if compatible string not recognized */
		spi_drv->soc = UWB_SOC_GANGES;
		dev_warn(dev, "Unknown compatible string, defaulting to UWB_SOC_GANGES\n");
	}
	spi_drv->ddr_dump_region_index = 0;
	SPI_CNSS_DBG(spi_drv, "%s PID =%d\n", __func__, current->pid);
	spi_drv->gpio = of_get_named_gpio(node, "qcom,irq-gpio", 0);
	SPI_CNSS_DBG(spi_drv, "%s: gpio = %d\n",__func__, spi_drv->gpio);
	gpio_direction_input(spi_drv->gpio);
	spi_drv->irq = gpio_to_irq(spi_drv->gpio);
	SPI_CNSS_DBG(spi_drv, "%s: irq = %d\n",__func__, spi_drv->irq);
	irq_set_status_flags(spi_drv->irq, IRQ_NOAUTOEN);
	SPI_CNSS_DBG(spi_drv, "%s: device name = %s\n",__func__,dev_name(dev));
	ret = devm_request_irq(dev, spi_drv->irq, spi_cnss_irq,
				IRQF_TRIGGER_HIGH | IRQF_ONESHOT, dev_name(dev), spi_drv);
	if (ret) {
		dev_err(dev, "IRQ request failed %d\n", ret);
		return ret;
	}
	/*
	 * Mark the device as wakeup-capable so the PM core allows
	 * enable_irq_wake() to succeed and registers the IRQ with the
	 * wakeup domain of the GIC.
	 */
	device_init_wakeup(dev, true);

	if (of_property_read_u32(node , "spi-max-freq",
					&spi_drv->spi_max_freq)) {
		SPI_CNSS_ERR(spi_drv, "SPI max freq not specified\n");
		spi_drv->spi_max_freq = 10000000;
	}
	SPI_CNSS_DBG(spi_drv, "%s: spi-max-freq = %d\n",__func__, spi_drv->spi_max_freq);
	ret = spi_cnss_create_chrdev(spi_drv);
	if (ret) {
		goto probe_err;
	}
	spi_drv->usr_cnt = 0;
	spi_drv->client_init = false;
	init_waitqueue_head(&spi_drv->readq);
	INIT_LIST_HEAD(&spi_drv->tx_list);
	INIT_LIST_HEAD(&spi_drv->rx_list);
	mutex_init(&spi_drv->queue_lock);
	mutex_init(&spi_drv->xfer_lock);
	mutex_init(&spi_drv->state_lock);
	mutex_init(&spi_drv->read_lock);
	mutex_init(&spi_drv->irq_lock);
	mutex_init(&spi_drv->mem_lock);
	mutex_init(&spi_drv->sleep_lock);
	spi_message_init(&spi_drv->spi_msg1);
	spi_message_add_tail(&spi_drv->spi_xfer1, &spi_drv->spi_msg1);
	spi_message_init(&spi_drv->spi_tx_msg1);
	spi_message_add_tail(&spi_drv->spi_tx_xfer1, &spi_drv->spi_tx_msg1);

	/* Dedicated NOP message/transfer - never shared with other SPI paths */
	spi_message_init(&spi_drv->spi_nop_msg);
	spi_message_add_tail(&spi_drv->spi_xfer_nop, &spi_drv->spi_nop_msg);

#ifdef CONFIG_SPI_TIMING_OPTIMIZATION
	struct sched_param param;
	/* Writer thread - Priority 85 (highest for time-critical UWB ranging commands) */
	param.sched_priority = SPI_RT_PRIORITY_WRITER;
	spi_drv->kwriter = kthread_create_worker(0, "kthread_spi_cnss_writer");
	if (IS_ERR(spi_drv->kwriter)) {
		SPI_CNSS_ERR(spi_drv, "%s failed to create writer worker thread",__func__);
		return PTR_ERR(spi_drv->kwriter);
	}
	sched_setscheduler(spi_drv->kwriter->task, SCHED_FIFO, &param);
	kthread_init_work(&spi_drv->send_msg, spi_cnss_send_msg);
	param.sched_priority = SPI_RT_PRIORITY_READER;
	spi_drv->kreader = kthread_create_worker(0, "kthread_spi_cnss_reader");
	if (IS_ERR(spi_drv->kreader)) {
		SPI_CNSS_ERR(spi_drv, "%s failed to create reader worker thread",__func__);
		ret = PTR_ERR(spi_drv->kreader);
		goto kwriter_err;
	}
	sched_setscheduler(spi_drv->kreader->task, SCHED_FIFO, &param);
	kthread_init_work(&spi_drv->read_msg, spi_cnss_read_msg);
#else
	spi_drv->kwriter = kthread_create_worker(0, "kthread_spi_cnss_writer");
	if (IS_ERR(spi_drv->kwriter)) {
		SPI_CNSS_ERR(spi_drv, "%s failed to create writer worker thread",__func__);
		return PTR_ERR(spi_drv->kwriter);
	}
	kthread_init_work(&spi_drv->send_msg, spi_cnss_send_msg);

	spi_drv->kreader = kthread_create_worker(0, "kthread_spi_cnss_reader");
	if (IS_ERR(spi_drv->kreader)) {
		SPI_CNSS_ERR(spi_drv, "%s failed to create reader worker thread",__func__);
		return PTR_ERR(spi_drv->kreader);
	}
	kthread_init_work(&spi_drv->read_msg, spi_cnss_read_msg);
#endif

	init_completion(&spi_drv->sync_wait);
	init_completion(&spi_drv->wake_wait);
	init_completion(&spi_drv->buff_wait);
	init_completion(&spi_drv->resume_wait);
	atomic_set(&spi_drv->check_resume_wait, FALSE);

	spi_drv->client_state = ASLEEP;

	/*
	 * nop_cmd_len defaults to NOP_CMD_LEN (100 bytes) matching the buffer
	 * allocated in spi_cnss_allocate_init_memory().
	 */
	spi_drv->nop_cmd_len = NOP_CMD_LEN;

	/*
	 * crf_retry_max: maximum CRF_V2 re-read retries for stale/stuck IRQ.
	 * Defaults to WRITE_RETRY (2).
	 */
	spi_drv->crf_retry_max = WRITE_RETRY;

	/* Initialize IRQ sequence counter (0 = no IRQ seen yet) */
	atomic_set(&spi_drv->irq_seq, 0);

	/* Initialize stale-IRQ retry success counter */
	atomic_set(&spi_drv->stale_irq_retry_success_cnt, 0);

	/* Initialize stale-IRQ retry failure flag (0 = no failure yet) */
	atomic_set(&spi_drv->stale_irq_retry_fail_flag, 0);

#ifdef CONFIG_SPI_TIMING_OPTIMIZATION
	param.sched_priority = SPI_RT_PRIORITY_BH_WORKER;
	spi_drv->bh_worker = kthread_create_worker(0, "kthread_spi_cnss_bh");
	if (IS_ERR(spi_drv->bh_worker)) {
		SPI_CNSS_ERR(spi_drv, "%s failed to create bh worker thread", __func__);
		ret = PTR_ERR(spi_drv->bh_worker);
		goto kreader_err;
	}
	sched_setscheduler(spi_drv->bh_worker->task, SCHED_FIFO, &param);
	kthread_init_work(&spi_drv->bh_work, spi_cnss_handle_work);
#else
	spi_drv->bh_work_wq = alloc_workqueue("%s", WQ_UNBOUND|WQ_HIGHPRI, 1, dev_name(dev));
	if (!spi_drv->bh_work_wq) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError falied to alloc workqueue", __func__);
			ret = -ENOMEM;
			goto kreader_err;
	}
	INIT_WORK(&spi_drv->bh_work,spi_cnss_handle_work);
#endif
	spi_drv->ipc = ipc_log_context_create(15, dev_name(dev), 0);
	if (!spi_drv->ipc && IS_ENABLED(CONFIG_IPC_LOGGING)) {
		dev_err(dev, "Error creating IPC logs\n");
	}
#ifdef CONFIG_AGGRESSIVE_SLEEP
	spi_drv->sleep_wq = alloc_workqueue("spi_sleep_wq",WQ_UNBOUND|WQ_HIGHPRI, 0);
	if (!spi_drv->sleep_wq) {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError falied to alloc spi sleep workqueue", __func__);
#ifndef CONFIG_SPI_TIMING_OPTIMIZATION
			destroy_workqueue(spi_drv->bh_work_wq);
#else
			kthread_destroy_worker(spi_drv->bh_worker);
#endif
			return -ENOMEM;
	}
	INIT_WORK(&spi_drv->sleep_work, spi_cnss_handle_sleep);
	timer_setup(&spi_drv->client_sleep_timer, spi_cnss_sleep_timeout_handler, 0);
#endif
	for (i = 0; i < MAX_DEV; i++) {
		spi_drv->user[i].is_active = false;
	}
	dev_dbg(dev, "SPI CNSS driver probe successful\n");
	spi_set_drvdata(spi, spi_drv);
	SPI_CNSS_INFO(spi_drv, "%s: probe successful\n", __func__);
#ifdef CONFIG_SLEEP
	pm_runtime_enable(spi_drv->dev);
	pm_runtime_set_autosuspend_delay(spi_drv->dev, SPI_AUTOSUSPEND_DELAY);
	pm_runtime_use_autosuspend(spi_drv->dev);
#endif
	return 0;

#ifdef CONFIG_SPI_TIMING_OPTIMIZATION
kreader_err:
	kthread_destroy_worker(spi_drv->kreader);
kwriter_err:
	kthread_destroy_worker(spi_drv->kwriter);
#endif
probe_err:
	SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError probe failed with err = %d\n", __func__, ret);
	return ret;
}

static void spi_cnss_remove(struct spi_device *spi)
{
	struct spi_cnss_priv *spi_drv;
	int i;

	spi_drv = spi_get_drvdata(spi);
	SPI_CNSS_DBG(spi_drv, "%s PID =%d\n", __func__, current->pid);

	/* Undo device_init_wakeup() set in spi_cnss_probe() */
	device_init_wakeup(spi_drv->dev, false);

	mutex_lock(&spi_drv->mem_lock);
	if (spi_cnss_mem_base) {
		vfree(spi_cnss_mem_base);
		spi_cnss_mem_base = NULL;
	}
	mutex_unlock(&spi_drv->mem_lock);
#ifdef CONFIG_SLEEP
	pm_runtime_disable(spi_drv->dev);
#endif
	kthread_destroy_worker(spi_drv->bh_worker);
#ifdef CONFIG_AGGRESSIVE_SLEEP
	destroy_workqueue(spi_drv->sleep_wq);
#endif
	kthread_destroy_worker(spi_drv->kwriter);
	kthread_destroy_worker(spi_drv->kreader);
	for (i = 0; i < MAX_DEV; i++) {
		device_destroy(spi_drv->chrdev.spi_cnss_class, MKDEV(spi_cnss_cdev_major, i));
		cdev_del(&spi_drv->chrdev.c_dev[i]);
	}
	class_unregister(spi_drv->chrdev.spi_cnss_class);
	unregister_chrdev_region(MKDEV(spi_cnss_cdev_major, 0), MINORMASK);
	class_destroy(spi_drv->chrdev.spi_cnss_class);
	devm_kfree(&spi->dev, spi_drv);
	spi_set_drvdata(spi, NULL);
}

static void spi_cnss_shutdown(struct spi_device *spi)
{
	spi_cnss_remove(spi);
	pr_err("%s PID =%d\n", __func__, current->pid);
}
static bool spi_cnss_client_sleep(struct spi_cnss_priv *spi_drv)
{
	bool status = false;

	if (!spi_drv->read_pending && spi_drv->client.CBUF_LEN == 0 && !spi_drv->write_pending
		&& spi_drv->client_state == AWAKE && !gpio_get_value(spi_drv->gpio)
		&& !spi_drv->context_read_pending && spi_drv->client_state != RESET) {
		status = true;
	}
	SPI_CNSS_DBG(spi_drv,"%s status:%d\n",__func__, status);
	return status;
}
static int spi_cnss_runtime_suspend(struct device *dev)
{
#ifdef CONFIG_SLEEP
	int ret = 0;
	struct spi_device *spi = to_spi_device(dev);
	struct spi_cnss_priv *spi_drv = spi_get_drvdata(spi);
	if (!spi_drv) {
		pr_err("%s: spi_drv is null\n",__func__);
		return 0;
	}
	SPI_CNSS_DBG(spi_drv,"%s\n",__func__);
	if (spi_cnss_client_sleep(spi_drv)) {
		SPI_CNSS_ERR(spi_drv,"%s: putting client to sleep\n",__func__);
		ret = spi_cnss_send_byte_cmd(spi_drv, SLEEP_CMD_BYTE);
		if (ret < 0) {
			SPI_CNSS_ERR(spi_drv,"%s: failed to send sleep cmd\n",__func__);
			spi_drv->client_state = AWAKE;
		}
	} else if ((spi_drv->client_state == ASLEEP) || (spi_drv->client_state == RESET)) {
		SPI_CNSS_DBG(spi_drv,"%s:client asleep or getting reset\n",__func__);
		return 0;
	} else {
		SPI_CNSS_INFO(spi_drv,"%s: read/write pending or client asleep, returning busy\n",__func__);
		return -EBUSY;
	}
#endif
	SPI_CNSS_ERR(spi_drv, "%s PID=%d\n", __func__, current->pid);
	return 0;
}

static int spi_cnss_runtime_resume(struct device *dev)
{
#ifdef CONFIG_SLEEP
	struct spi_device *spi = to_spi_device(dev);
	struct spi_cnss_priv *spi_drv = spi_get_drvdata(spi);

	if (!spi_drv) {
		pr_err("%s: spi_drv is null\n",__func__);
		return 0;
	}
	SPI_CNSS_ERR(spi_drv, "%s \n", __func__);
	if (spi_drv->usr_cnt == 0) {
		pr_err("%s: no active clients\n",__func__);
		return 0;
	}
	if (spi_drv->client_state == AWAKE) {
		SPI_CNSS_DBG(spi_drv, "%s: client already awake, no wakeup needed\n",__func__);
		return 0;
	}
	if (spi_drv->client_state == ASLEEP) {
		spi_cnss_wakeup_sequence(spi_drv);
		if (spi_drv->client_state == AWAKE) {
			SPI_CNSS_DBG(spi_drv, "%s: wakeup client success\n",__func__);
			return 0;
		} else {
			SPI_CNSS_ERR(spi_drv, "%s:SpiCnssError Failed to wakeup client\n",__func__);
			spi_drv->ipc_log_enable = false;
			return -1;
		}
	}
	return 0;
#endif
	SPI_CNSS_ERR(spi_drv, "%s PID=%d\n", __func__, current->pid);
	return 0;
}

static int spi_cnss_suspend(struct device *dev)
{
#ifdef CONFIG_SLEEP
	int ret = 0;

	struct spi_device *spi = to_spi_device(dev);
	struct spi_cnss_priv *spi_drv = spi_get_drvdata(spi);

	if (!spi_drv) {
		pr_err("%s: spi_drv is null\n",__func__);
		return 0;
	}

	SPI_CNSS_ERR(spi_drv, "%s\n", __func__);
	if (!pm_runtime_status_suspended(spi_drv->dev)) {
		ret = spi_cnss_runtime_suspend(dev);
		if (ret != 0)
			SPI_CNSS_ERR(spi_drv, "%s runtime suspend failed\n", __func__);
	}
	if (ret == 0 && spi_drv->usr_cnt > 0) {
		atomic_set(&spi_drv->check_resume_wait, TRUE);
		reinit_completion(&spi_drv->resume_wait);
	}
#endif
	return ret;
}

static int spi_cnss_resume(struct device *dev)
{
#ifdef CONFIG_SLEEP
	struct spi_device *spi = to_spi_device(dev);
	struct spi_cnss_priv *spi_drv = spi_get_drvdata(spi);


	if (!spi_drv) {
		pr_err("%s: spi_drv is null\n",__func__);
		return 0;
	}
	SPI_CNSS_ERR(spi_drv, "%s \n", __func__);
	if (spi_drv->usr_cnt == 0) {
		SPI_CNSS_INFO(spi_drv, "%s: no active clients\n",__func__);
		return 0;
	}
	complete(&spi_drv->resume_wait);
	return 0;
#endif
	SPI_CNSS_ERR(spi_drv, "%s PID=%d\n", __func__, current->pid);
	return 0;
}

static const struct dev_pm_ops spi_cnss_pm = {
	SET_RUNTIME_PM_OPS(spi_cnss_runtime_suspend,
			   spi_cnss_runtime_resume, NULL)
	SET_SYSTEM_SLEEP_PM_OPS(spi_cnss_suspend,
				spi_cnss_resume)
};
static const struct of_device_id spi_cnss_of_match[] = {
	{.compatible = "qcom,spi-cnss", },
	{.compatible = "qcom,spi-cnss-fig", },
	{}
};
static struct spi_driver spi_cnss_driver = {
	.driver = {
			.name = "spi-cnss",
			.of_match_table = spi_cnss_of_match,
			.pm = &spi_cnss_pm,
	},
	.probe = spi_cnss_probe,
	.remove = spi_cnss_remove,
	.shutdown =  spi_cnss_shutdown,
};

module_spi_driver(spi_cnss_driver);
MODULE_DESCRIPTION("spi cnss driver");
MODULE_LICENSE("GPL v2");
