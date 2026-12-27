/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MT6895_APU_H
#define _MT6895_APU_H

#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/workqueue.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/semaphore.h>
#include <linux/thermal.h>
#include <linux/wait.h>
#include "apu-fw.h"

#define APU_IPI_SIZE	256
#define APU_MDLA	2
#define APU_MVPU	6

/* reviser/2.0/common/reviser_msg.h */
struct reviser_msg {
	u32 cmd, option, ack, sn;
	u32 data[12];
};

struct apu {
	struct device *dev, *data;
	struct regulator *vapu;
	void __iomem *mbox, *rpc;
	int irq, wdt;
	struct miscdevice misc;
	struct debugfs_blob_wrapper log;
	struct dentry *log_file, *vlm_file, *opp_file;
	struct thermal_cooling_device *cdev;
	u32 opp_limit;
	unsigned long cooling_state;
	/* The remote retains the IOVA, but the pages are disposable scratch. */
	struct dma_iova_state vlm;
	struct list_head vlm_pages;
	struct delayed_work vlm_reclaim;
	u32 vlm_bytes;
	struct config_v1 *cfg;
	dma_addr_t cfg_da, stat_da;
	u8 *rx, *tx;
	u32 segment;
	/* Discovery runs once. Only inbox publication is single-threaded. */
	struct mutex open_lock, tx_lock;
	struct semaphore slots;
	struct list_head pending;
	atomic64_t job_id;
	/* Interrupt thread and submitter share the mailbox and power state. */
	struct mutex lock;
	struct completion boot, service;
	struct completion reviser_ns, reviser_done, mdla_ns, mdla_done;
	struct reviser_msg reviser_reply;
	bool configured;
	wait_queue_head_t idle;
	bool started, powered, locked, failed, ready;
	u32 serial;
	u64 seq, session;
	struct mdw_hs_out info;
	struct mdw_hs_out engines[64];
	struct mdw_hs_out mem[MDW_MEM_TYPE_MAX];
};

extern const struct file_operations apu_fops;
int apu_xfer(struct apu *apu, struct mdw_ipi_msg *msg);

#endif
