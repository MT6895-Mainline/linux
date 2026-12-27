// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2020-2021 MediaTek Inc.
 *
 * MT6895 secure APUSYS RV. Port of apusys_rv/2.0/mt6895_plat.c,
 * apu_config.c, apu_ipi.c, apu_deepidle.c and power/3.0/mt6895.
 * LK owns firmware loading. Never map the secure image from Linux.
 */
#include <linux/arm-smccc.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/sched/clock.h>
#include <linux/soc/mediatek/mt6895-apu.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/unaligned.h>

#include "apu.h"

#define MTK_SIP_APUSYS_CONTROL	MTK_SIP_SMC_CMD(0x51e)
#define RPC_TOP_SEL		0x004
#define RPC_STATUS		0x014
#define RPC_PWR_RDY		0x044
#define RPC_COLD		0x1800531e
#define RPC_WARM		0x192b531e
#define INBOX			0x000
#define OUTBOX			0x020
#define HOST_CONFIG		0x048
#define INBOX_IRQ		0x0c0
#define OUTBOX_IRQ		0x0c4
#define INBOX_MASK		0x0d0
#define ACX0_LIMIT_OPP		0x428
#define APU_OPP_MAX		0
#define APU_OPP_MIN		6
#define APU_OPP_UNLIMIT		0x3f
#define APU_OPP_LIMIT_THERMAL	0
#define APU_OPP_LIMIT_DEBUG	2
#define PLAT_CFG		0x438
#define DRV_CFG			0x43c
#define PWR_FLOW		0x440
#define IPI_TIMEOUT		msecs_to_jiffies(10000)

enum apu_op {
	DEVAPC_INIT_RCX = 7,
	RV_SETUP_REVISER,
	RV_RESET_MP,
	RV_SETUP_BOOT,
	RV_START_MP,
	RV_STOP_MP,
	RV_DISABLE_WDT,
	RV_CLEAR_WDT,
	PWR_RCX = 26,
};

enum { AFC_EN, WAKEUP_RPC, CG_EN };
enum { IDLE_LOCK = 0x5a00, IDLE_UNLOCK, IDLE_POWER_DOWN };

struct apu_request {
	struct list_head node;
	struct completion done;
	struct mdw_ipi_msg *msg;
};

struct idle_msg {
	u32 cmd;
	u32 ack;
};

struct mdla_msg {
	u32 type;
	u16 field;
	u16 write;
	u64 value;
};

struct ns_msg {
	char name[32];
	u32 addr;
};

static int apu_smc(struct apu *apu, enum apu_op op, u32 arg)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_APUSYS_CONTROL, op, arg, 0, 0, 0, 0, 0, &res);
	if ((int)res.a0 < 0) {
		dev_err(apu->dev, "SMC %u/%u failed (%d)\n", op, arg, (int)res.a0);
		return -EIO;
	}
	return 0;
}

/* MT6895 has one MVPU and one software preemption level. */
static int apu_config_init(struct apu *apu)
{
	struct device *dev = apu->dev;
	struct apu_ipi_config *ipi;
	struct logger_init_info *logger;
	struct mvpu_preempt_data *mvpu;
	struct config_v1 *cfg;
	struct config_v1_entry_table table = {
		.user_entry = {
			offsetof(struct config_v1, user0_data),
			offsetof(struct config_v1, user1_data),
			offsetof(struct config_v1, user2_data),
			offsetof(struct config_v1, user3_data),
			offsetof(struct config_v1, user4_data),
			offsetof(struct config_v1, user5_data),
		},
	};
	dma_addr_t da;

	cfg = dmam_alloc_coherent(dev, PAGE_SIZE, &apu->cfg_da, GFP_KERNEL);
	if (!cfg)
		return -ENOMEM;
	apu->cfg = cfg;
	cfg->header_magic = 0xc0de0101;
	cfg->header_rev = 1;
	cfg->entry_offset = offsetof(struct config_v1, entry_tbl);
	cfg->config_size = sizeof(*cfg);
	memcpy(cfg->entry_tbl, &table, sizeof(table));

	ipi = (void *)cfg->user0_data;
	apu->rx = dmam_alloc_coherent(dev, PAGE_SIZE, &da, GFP_KERNEL);
	if (!apu->rx)
		return -ENOMEM;
	apu->tx = apu->rx + APU_IPI_SIZE;
	ipi->out_buf_da = da;
	ipi->in_buf_da = da + APU_IPI_SIZE;

	logger = (void *)cfg->user3_data;
	apu->log.size = SZ_1M;
	apu->log.data = dmam_alloc_coherent(dev, apu->log.size, &da, GFP_KERNEL);
	if (!apu->log.data)
		return -ENOMEM;
	logger->iova = lower_32_bits(da);
	logger->iova_h = upper_32_bits(da);

	mvpu = (void *)cfg->user5_data;
	if (!dmam_alloc_coherent(dev, SZ_128K, &da, GFP_KERNEL))
		return -ENOMEM;
	mvpu->itcm_buffer_core_0[0] = da;
	if (!dmam_alloc_coherent(dev, SZ_512K, &da, GFP_KERNEL))
		return -ENOMEM;
	mvpu->l1_buffer_core_0[0] = da;
	if (!dmam_alloc_coherent(dev, PAGE_SIZE, &apu->stat_da, GFP_KERNEL))
		return -ENOMEM;
	return 0;
}

static int apu_wake(struct apu *apu)
{
	u32 val = readl(apu->rpc + RPC_TOP_SEL);
	int ret;

	if (val != RPC_COLD && val != RPC_WARM) {
		dev_err(apu->dev, "missing LK RPC setup (%#x)\n", val);
		return -EIO;
	}

	reinit_completion(&apu->boot);
	apu->cfg->time_offset = sched_clock();
	dma_wmb();
	writel(~BIT_U32(3), apu->mbox + INBOX_MASK);
	writel(apu->opp_limit, apu->mbox + ACX0_LIMIT_OPP);
	if (!apu->started) {
		writel(0, apu->mbox + DRV_CFG);
		writel((apu->segment & 0xf) << 8, apu->mbox + PLAT_CFG);
		writel(apu->cfg_da, apu->mbox + HOST_CONFIG);
		writel(readl(apu->mbox + OUTBOX_IRQ), apu->mbox + OUTBOX_IRQ);
	}

	ret = apu_smc(apu, PWR_RCX, AFC_EN);
	if (ret)
		return ret;
	ret = apu_smc(apu, PWR_RCX, WAKEUP_RPC);
	if (ret)
		return ret;
	ret = readl_poll_timeout(apu->rpc + RPC_PWR_RDY, val, val & BIT(0), 50, 10000);
	if (ret)
		return ret;
	ret = readl_poll_timeout(apu->rpc + RPC_STATUS, val, val & BIT(29), 50, 10000);
	if (ret)
		return ret;
	ret = apu_smc(apu, PWR_RCX, CG_EN);
	if (ret)
		return ret;

	/* RPC switches the rail. Hold the regulator reference until deep idle. */
	ret = regulator_enable(apu->vapu);
	if (ret)
		return ret;
	ret = mt6895_apu_iommu_get(apu->dev);
	if (ret)
		goto disable;
	ret = mt6895_apu_iommu_get(apu->data);
	if (ret)
		goto put_code;
	apu->powered = true;
	if (apu->started)
		return 0;

	for (enum apu_op op = DEVAPC_INIT_RCX; op <= RV_START_MP; op++) {
		ret = apu_smc(apu, op, 0);
		if (ret)
			goto put_data;
	}

	/* The remote keeps the config DMA addresses even across deep idle.
	 * There is no detach protocol. Keep them valid until reboot.
	 */
	__module_get(THIS_MODULE);
	apu->started = true;
	enable_irq(apu->irq);
	enable_irq(apu->wdt);
	return 0;

put_data:
	apu->powered = false;
	mt6895_apu_iommu_put(apu->data);
put_code:
	mt6895_apu_iommu_put(apu->dev);
disable:
	regulator_disable(apu->vapu);
	return ret;
}

/* The firmware saves the Reviser table over deep idle. Reserve its 32-bit
 * IOVA for the device lifetime and back it only while processing jobs.
 */
#define VLM_CONTEXTS	15
#define VLM_SIZE	(SZ_8M + SZ_4M)
#define VLM_BYTES	(VLM_SIZE * VLM_CONTEXTS)
#define VLM_IDLE_MS	1000

static void apu_vlm_unmap(struct apu *apu, size_t bytes)
{
	struct folio *folio, *next;

	if (bytes)
		dma_iova_unlink(apu->dev, &apu->vlm, 0, bytes, DMA_BIDIRECTIONAL, 0);
	list_for_each_entry_safe(folio, next, &apu->vlm_pages, lru) {
		list_del(&folio->lru);
		folio_put(folio);
		cond_resched();
	}
	WRITE_ONCE(apu->vlm_bytes, 0);
}

static void apu_vlm_reclaim(struct work_struct *work)
{
	struct apu *apu = container_of(to_delayed_work(work), struct apu, vlm_reclaim);

	guard(mutex)(&apu->lock);
	/* IDLE_POWER_DOWN confirmed RPC off. Never unmap a running job,
	 * including one whose completion may have been lost.
	 */
	if (!apu->powered && !apu->failed && list_empty(&apu->pending))
		apu_vlm_unmap(apu, apu->vlm_bytes);
}

static int apu_vlm_map(struct apu *apu)
{
	size_t mapped = 0;
	unsigned int order = get_order(SZ_1M);
	int ret;

	/* A pending request excludes reclaim, tx_lock excludes another map.
	 * Do not stall the mailbox thread while allocating zeroed pages.
	 */
	lockdep_assert_held(&apu->tx_lock);
	while (mapped < VLM_BYTES) {
		struct folio *folio;

		folio = folio_alloc(GFP_KERNEL | __GFP_ZERO | __GFP_NORETRY |
				    __GFP_NOWARN, order);
		if (!folio) {
			if (order) {
				order = order > get_order(SZ_64K) ? get_order(SZ_64K) : 0;
				continue;
			}
			ret = -ENOMEM;
			goto unwind;
		}
		ret = dma_iova_link(apu->dev, &apu->vlm, page_to_phys(&folio->page), mapped,
				    folio_size(folio), DMA_BIDIRECTIONAL, 0);
		if (ret) {
			folio_put(folio);
			goto unwind;
		}
		list_add_tail(&folio->lru, &apu->vlm_pages);
		mapped += folio_size(folio);
		cond_resched();
	}
	ret = dma_iova_sync(apu->dev, &apu->vlm, 0, mapped);
	if (ret)
		goto unwind;
	WRITE_ONCE(apu->vlm_bytes, mapped);
	return 0;

unwind:
	apu_vlm_unmap(apu, mapped);
	return ret;
}

static void apu_vlm_free_iova(void *data)
{
	struct apu *apu = data;

	cancel_delayed_work_sync(&apu->vlm_reclaim);
	apu_vlm_unmap(apu, apu->vlm_bytes);
	dma_iova_free(apu->dev, &apu->vlm);
}

static int apu_vlm_bytes_get(void *data, u64 *bytes)
{
	struct apu *apu = data;

	*bytes = READ_ONCE(apu->vlm_bytes);
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(apu_vlm_fops, apu_vlm_bytes_get, NULL, "%llu\n");

static int apu_sleep(struct apu *apu)
{
	int ret;
	u32 val;

	mt6895_apu_iommu_put(apu->data);
	mt6895_apu_iommu_put(apu->dev);
	/* The remote makes the sleep request exactly once. */
	writel(1, apu->mbox + PWR_FLOW);
	ret = readl_poll_timeout(apu->rpc + RPC_PWR_RDY, val, !(val & 1), 50, 500000);
	if (ret)
		return ret;
	ret = readl_poll_timeout(apu->rpc + RPC_STATUS, val, val & 1, 50, 10000);
	if (ret)
		return ret;
	apu->powered = false;
	ret = regulator_disable(apu->vapu);
	if (!ret && apu->vlm_bytes)
		mod_delayed_work(system_dfl_wq, &apu->vlm_reclaim,
				 msecs_to_jiffies(VLM_IDLE_MS));
	return ret;
}

static u32 apu_sum(const u8 *buf, size_t len)
{
	u32 sum = 0;

	while (len >= 4) {
		sum += get_unaligned_le32(buf);
		len -= 4;
		buf += 4;
	}
	for (size_t i = 0; i < len; i++)
		sum += (u32)buf[i] << (8 * i);
	return sum;
}

static int apu_send(struct apu *apu, u32 id, const void *buf, size_t len)
{
	u32 val;
	int ret;

	lockdep_assert_held(&apu->lock);
	if (!apu->powered || len > APU_IPI_SIZE)
		return -EINVAL;
	writel(~BIT_U32(3), apu->mbox + INBOX_MASK);
	ret = readl_poll_timeout(apu->mbox + INBOX_IRQ, val, !(val & BIT(3)), 10, 1000000);
	if (ret) {
		dev_err(apu->dev, "inbox busy for IPI %u after %u messages\n", id, apu->serial);
		return ret;
	}
	memcpy(apu->tx, buf, len);
	dma_wmb();
	writel(id, apu->mbox + INBOX);
	writel(len, apu->mbox + INBOX + 4);
	writel(apu->serial++, apu->mbox + INBOX + 8);
	writel(apu_sum(buf, len), apu->mbox + INBOX + 12);
	return 0;
}

static void apu_fault(struct apu *apu, int error)
{
	struct apu_request *req;

	lockdep_assert_held(&apu->lock);
	if (apu->failed)
		return;
	dev_err(apu->dev, "APU stopped responding (%d), reboot required\n", error);
	WRITE_ONCE(apu->failed, true);
	complete_all(&apu->boot);
	complete_all(&apu->reviser_ns);
	complete_all(&apu->mdla_ns);
	complete_all(&apu->mdla_done);
	complete_all(&apu->reviser_done);
	complete_all(&apu->service);
	list_for_each_entry(req, &apu->pending, node)
		complete_all(&req->done);
	wake_up_all(&apu->idle);
}

static int apu_idle(struct apu *apu, struct idle_msg *msg)
{
	int ret;

	msg->ack = 0;
	switch (msg->cmd) {
	case IDLE_LOCK:
		if (!list_empty(&apu->pending))
			msg->ack = 1;
		else
			apu->locked = true;
		break;
	case IDLE_POWER_DOWN:
		if (!apu->locked || !list_empty(&apu->pending))
			return -EPROTO;
		break;
	case IDLE_UNLOCK:
		break;
	default:
		return -EPROTO;
	}

	ret = apu_send(apu, APU_IPI_DEEP_IDLE, msg, sizeof(*msg));
	if (!ret && msg->cmd == IDLE_POWER_DOWN)
		ret = apu_sleep(apu);
	if (msg->cmd != IDLE_LOCK) {
		apu->locked = false;
		wake_up_all(&apu->idle);
	}
	return ret;
}

static int apu_reply(struct apu *apu, const struct mdw_ipi_msg *msg)
{
	struct apu_request *req;

	list_for_each_entry(req, &apu->pending, node) {
		if (req->msg->sync_id != msg->sync_id)
			continue;
		if (req->msg->id != msg->id)
			return -EPROTO;
		*req->msg = *msg;
		complete(&req->done);
		return 0;
	}
	return -EPROTO;
}

static irqreturn_t apu_irq(int irq, void *priv)
{
	struct apu *apu = priv;
	union {
		u8 bytes[APU_IPI_SIZE];
		struct ns_msg ns;
		struct idle_msg idle;
		struct mdla_msg engine;
		struct reviser_msg reviser;
		struct mdw_ipi_msg msg;
	} rx;
	u32 status, id, len, sum;
	u64 stamp;
	int ret = 0;

	/* The outbox is independent of the inbox. Acknowledge after taking
	 * a private copy, before a concurrent transmitter waits on the IRQ.
	 */
	status = readl(apu->mbox + OUTBOX_IRQ);
	id = readl(apu->mbox + OUTBOX);
	len = readl(apu->mbox + OUTBOX + 4);
	sum = readl(apu->mbox + OUTBOX + 12);
	if (status != GENMASK(3, 0) || len > sizeof(rx.bytes)) {
		writel(status, apu->mbox + OUTBOX_IRQ);
		mutex_lock(&apu->lock);
		ret = -EPROTO;
		goto out;
	}
	dma_rmb();
	memcpy(rx.bytes, apu->rx, len);
	writel(status, apu->mbox + OUTBOX_IRQ);
	mutex_lock(&apu->lock);
	if (apu_sum(rx.bytes, len) != sum) {
		ret = -EBADMSG;
		goto out;
	}

	switch (id) {
	case APU_IPI_INIT:
		if (!completion_done(&apu->service))
			dev_info(apu->dev, "APU firmware %.*s\n", (int)len, rx.bytes);
		complete(&apu->boot);
		break;
	case APU_IPI_NS_SERVICE:
		if (len < sizeof(rx.ns))
			break;
		switch (rx.ns.addr) {
		case APU_IPI_MIDDLEWARE:
			complete_all(&apu->service);
			break;
		case APU_IPI_REVISER_RPMSG:
			complete_all(&apu->reviser_ns);
			break;
		case APU_IPI_MDLA_TX:
			complete_all(&apu->mdla_ns);
			break;
		}
		break;
	case APU_IPI_REVISER_RPMSG:
		if (len != sizeof(rx.reviser)) {
			ret = -EPROTO;
			break;
		}
		apu->reviser_reply = rx.reviser;
		complete(&apu->reviser_done);
		break;
	case APU_IPI_MDLA_TX:
		if (len != sizeof(rx.engine))
			ret = -EPROTO;
		else
			complete(&apu->mdla_done);
		break;
	case APU_IPI_MDLA_RX:
	case APU_IPI_MVPU_RX:
		if (len == sizeof(rx.engine)) {
			ret = apu_send(apu, id, &rx.engine, len);
			dev_warn_ratelimited(apu->dev, "engine IPI %u event %u/%u\n",
					     id, rx.engine.type, rx.engine.field);
		}
		break;
	case APU_IPI_TIMESYNC:
		stamp = sched_clock();
		ret = apu_send(apu, id, &stamp, sizeof(stamp));
		break;
	case APU_IPI_DEEP_IDLE:
		ret = len == sizeof(rx.idle) ? apu_idle(apu, &rx.idle) : -EPROTO;
		break;
	case APU_IPI_MIDDLEWARE:
		ret = len == sizeof(rx.msg) ? apu_reply(apu, &rx.msg) : -EPROTO;
		break;
	default:
		dev_dbg(apu->dev, "unsolicited IPI %u (%u bytes)\n", id, len);
	}
out:
	if (ret)
		apu_fault(apu, ret);
	mutex_unlock(&apu->lock);
	return IRQ_HANDLED;
}

static irqreturn_t apu_watchdog(int irq, void *priv)
{
	struct apu *apu = priv;

	disable_irq_nosync(irq);
	mutex_lock(&apu->lock);
	apu_smc(apu, RV_DISABLE_WDT, 0);
	apu_smc(apu, RV_CLEAR_WDT, 0);
	apu_fault(apu, -EIO);
	mutex_unlock(&apu->lock);
	return IRQ_HANDLED;
}

/* Never wait for the threaded IRQ with the mailbox mutex held. */
static int apu_wait(struct apu *apu, struct completion *done, const char *phase)
{
	unsigned long completed;

	mutex_unlock(&apu->lock);
	completed = wait_for_completion_timeout(done, IPI_TIMEOUT);
	mutex_lock(&apu->lock);
	if (!completed) {
		dev_err(apu->dev, "%s timeout\n", phase);
		return -ETIMEDOUT;
	}
	return apu->failed ? -EIO : 0;
}

enum {
	REVISER_HANDSHAKE = 1,
	REVISER_DEFAULT_IOVA = 0x23,
	REVISER_SET = 1,
	MDLA_ADDR = 7,
	MDLA_DBG = 2,
	MDLA_BACKUP = 3,
	MDLA_DBG_SIZE = 6,
	MDLA_BACKUP_SIZE = 7,
};

static int reviser_xfer(struct apu *apu, struct reviser_msg *msg)
{
	int ret;

	reinit_completion(&apu->reviser_done);
	ret = apu_send(apu, APU_IPI_REVISER_RPMSG, msg, sizeof(*msg));
	if (ret)
		return ret;
	ret = apu_wait(apu, &apu->reviser_done, "reviser");
	if (ret)
		return ret;
	if (apu->reviser_reply.cmd != msg->cmd || apu->reviser_reply.ack)
		return -EPROTO;
	return 0;
}

static int apu_configure_engines(struct apu *apu)
{
	struct reviser_msg req = { .cmd = REVISER_HANDSHAKE };
	struct mdla_msg mdla[] = {
		{ MDLA_ADDR, MDLA_BACKUP, 1, 0 },
		{ MDLA_ADDR, MDLA_BACKUP_SIZE, 1, SZ_8K },
		{ MDLA_ADDR, MDLA_DBG, 1, 0 },
		{ MDLA_ADDR, MDLA_DBG_SIZE, 1, SZ_4K },
	};
	dma_addr_t da = apu->vlm.addr, backup, debug;
	u32 sn;
	int ret;

	ret = apu_wait(apu, &apu->reviser_ns, "reviser announcement");
	if (ret)
		return ret;
	ret = reviser_xfer(apu, &req);
	if (ret)
		return ret;
	if (apu->reviser_reply.data[1] != VLM_CONTEXTS)
		return -EPROTO;
	sn = apu->reviser_reply.sn;
	dev_info(apu->dev, "Reviser version %#x contexts %u\n",
		 apu->reviser_reply.data[0], apu->reviser_reply.data[1]);

	/* Allow the interrupt thread to reply to idle and time-sync IPIs. */
	mutex_unlock(&apu->lock);
	if (!dmam_alloc_coherent(apu->dev, SZ_8K, &backup, GFP_KERNEL) ||
	    !dmam_alloc_coherent(apu->dev, SZ_4K, &debug, GFP_KERNEL))
		ret = -ENOMEM;
	mutex_lock(&apu->lock);
	if (ret || apu->failed)
		return ret ?: -EIO;

	for (u32 i = 0; i < VLM_CONTEXTS; i++) {
		req = (struct reviser_msg) {
			.cmd = REVISER_DEFAULT_IOVA, .option = REVISER_SET, .sn = sn++,
			.data = { i, lower_32_bits(da), upper_32_bits(da) },
		};
		ret = reviser_xfer(apu, &req);
		if (ret)
			return ret;
		da += VLM_SIZE;
	}

	ret = apu_wait(apu, &apu->mdla_ns, "MDLA announcement");
	if (ret)
		return ret;
	mdla[0].value = backup;
	mdla[2].value = debug;
	for (int i = 0; i < ARRAY_SIZE(mdla); i++) {
		/* Wait without holding the IRQ thread off. The firmware
		 * cannot drain the next inbox until its reply is acknowledged.
		 */
		reinit_completion(&apu->mdla_done);
		ret = apu_send(apu, APU_IPI_MDLA_TX, &mdla[i], sizeof(mdla[i]));
		if (!ret)
			ret = apu_wait(apu, &apu->mdla_done, "MDLA address");
		if (ret)
			return ret;
	}
	apu->configured = true;
	return 0;
}

int apu_xfer(struct apu *apu, struct mdw_ipi_msg *msg)
{
	struct apu_request req = { .msg = msg };
	int ret;

	ret = down_interruptible(&apu->slots);
	if (ret)
		return ret;
	init_completion(&req.done);
	INIT_LIST_HEAD(&req.node);
	mutex_lock(&apu->tx_lock);
	mutex_lock(&apu->lock);
	while (apu->locked && !apu->failed) {
		mutex_unlock(&apu->lock);
		ret = wait_event_timeout(apu->idle, !READ_ONCE(apu->locked) ||
					 READ_ONCE(apu->failed), IPI_TIMEOUT);
		mutex_lock(&apu->lock);
		if (!ret) {
			ret = -ETIMEDOUT;
			goto fail;
		}
	}
	if (apu->failed) {
		ret = -EIO;
		goto unlock_tx;
	}

	msg->sync_id = ++apu->seq;
	list_add_tail(&req.node, &apu->pending);
	/* Discovery is metadata-only. Restore scratch before a warm wake
	 * so the saved Reviser addresses never alias unrelated buffers.
	 */
	if (msg->id == MDW_IPI_APU_CMD && !apu->vlm_bytes) {
		mutex_unlock(&apu->lock);
		ret = apu_vlm_map(apu);
		mutex_lock(&apu->lock);
		if (ret)
			goto unlock_tx;
		if (apu->failed) {
			ret = -EIO;
			goto unlock_tx;
		}
	}
	if (!apu->powered) {
		ret = apu_wake(apu);
		if (ret)
			goto fail;
		ret = apu_wait(apu, &apu->boot, "RV boot");
		if (ret)
			goto fail;
		ret = apu_wait(apu, &apu->service, "middleware announcement");
		if (ret)
			goto fail;
	}

	if (msg->id == MDW_IPI_APU_CMD && !apu->configured) {
		ret = apu_configure_engines(apu);
		if (ret)
			goto fail;
	}

	ret = apu_send(apu, APU_IPI_MIDDLEWARE, msg, sizeof(*msg));
	if (ret)
		goto fail;
	mutex_unlock(&apu->tx_lock);
	ret = apu_wait(apu, &req.done, "middleware response");
	if (ret) {
		apu_fault(apu, ret);
		goto out;
	}
	switch (msg->ret) {
	case MDW_IPI_MSG_STATUS_OK:
		ret = 0;
		break;
	case MDW_IPI_MSG_STATUS_BUSY:
		ret = -EBUSY;
		break;
	case MDW_IPI_MSG_STATUS_TIMEOUT:
		ret = -ETIME;
		break;
	default:
		ret = -EREMOTEIO;
	}
	goto out;
fail:
	apu_fault(apu, ret);
unlock_tx:
	mutex_unlock(&apu->tx_lock);
out:
	list_del(&req.node);
	mutex_unlock(&apu->lock);
	up(&apu->slots);
	return ret;
}

static u32 apu_pack_opp_limit(int max_opp, u32 type)
{
	u32 v = (max_opp < 0) ? APU_OPP_UNLIMIT : (u32)clamp(max_opp, APU_OPP_MAX, APU_OPP_MIN);

	if (max_opp < 0)
		return U32_MAX;
	return (v << 0) | (APU_OPP_UNLIMIT << 6) |
	       (v << 12) | (APU_OPP_UNLIMIT << 18) |
	       ((type & 0xff) << 24);
}

static void apu_set_opp_limit_locked(struct apu *apu, u32 val)
{
	apu->opp_limit = val;
	if (apu->powered && apu->mbox && !apu->failed)
		writel(val, apu->mbox + ACX0_LIMIT_OPP);
}

static int apu_get_max_state(struct thermal_cooling_device *cdev, unsigned long *state)
{
	*state = APU_OPP_MIN;
	return 0;
}

static int apu_get_cur_state(struct thermal_cooling_device *cdev, unsigned long *state)
{
	struct apu *apu = cdev->devdata;

	guard(mutex)(&apu->lock);
	*state = apu->cooling_state;
	return 0;
}

static int apu_set_cur_state(struct thermal_cooling_device *cdev, unsigned long state)
{
	struct apu *apu = cdev->devdata;
	int max_opp;

	if (state > APU_OPP_MIN)
		return -EINVAL;
	guard(mutex)(&apu->lock);
	apu->cooling_state = state;
	max_opp = (state == 0) ? -1 : (int)state;
	apu_set_opp_limit_locked(apu, apu_pack_opp_limit(max_opp, APU_OPP_LIMIT_THERMAL));
	return 0;
}

static const struct thermal_cooling_device_ops apu_cooling_ops = {
	.get_max_state = apu_get_max_state,
	.get_cur_state = apu_get_cur_state,
	.set_cur_state = apu_set_cur_state,
};

static int apu_opp_show(struct seq_file *m, void *unused)
{
	struct apu *apu = m->private;

	guard(mutex)(&apu->lock);
	seq_printf(m, "0x%08x (state=%lu)\n", apu->opp_limit, apu->cooling_state);
	return 0;
}

static int apu_opp_open(struct inode *inode, struct file *file)
{
	return single_open(file, apu_opp_show, inode->i_private);
}

static ssize_t apu_opp_write(struct file *file, const char __user *buf,
			     size_t count, loff_t *ppos)
{
	struct seq_file *m = file->private_data;
	struct apu *apu = m->private;
	char kbuf[16];
	int val;

	if (count >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, count))
		return -EFAULT;
	kbuf[count] = '\0';
	if (kstrtoint(strim(kbuf), 0, &val))
		return -EINVAL;
	if (val < -1 || val > APU_OPP_MIN)
		return -EINVAL;

	guard(mutex)(&apu->lock);
	apu->cooling_state = (val <= 0) ? 0 : (unsigned long)val;
	apu_set_opp_limit_locked(apu, apu_pack_opp_limit(val, APU_OPP_LIMIT_DEBUG));
	return count;
}

static const struct file_operations apu_opp_fops = {
	.owner = THIS_MODULE,
	.open = apu_opp_open,
	.read = seq_read,
	.write = apu_opp_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int apu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct platform_device *data;
	struct device_node *np;
	struct apu *apu;
	int ret;

	if (!device_iommu_mapped(dev))
		return dev_err_probe(dev, -ENODEV, "APU requires translated DMA\n");
	if (of_device_is_compatible(dev->of_node, "mediatek,mt6895-apu-data")) {
		ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(34));
		if (!ret)
			platform_set_drvdata(pdev, dev);
		return ret;
	}

	/* The RV firmware stores code-domain addresses in 32-bit fields. */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	/*
	 * MVPU protection ranges use 32-bit exclusive ends. A mapping
	 * ending at 4 GiB disappears from the runtime's range table and
	 * faults on access. Exclude the last page from the code domain
	 * before allocating any IOVAs, including on module reload.
	 */
	dev->bus_dma_limit = min_not_zero(dev->bus_dma_limit, (u64)U32_MAX - PAGE_SIZE);
	apu = devm_kzalloc(dev, sizeof(*apu), GFP_KERNEL);
	if (!apu)
		return -ENOMEM;
	apu->dev = dev;
	np = of_parse_phandle(dev->of_node, "mediatek,data", 0);
	if (!np)
		return -EINVAL;
	data = of_find_device_by_node(np);
	of_node_put(np);
	if (!data)
		return -EPROBE_DEFER;
	apu->data = &data->dev;
	ret = -EPROBE_DEFER;
	if (platform_get_drvdata(data) == apu->data &&
	    device_link_add(dev, apu->data, DL_FLAG_AUTOREMOVE_CONSUMER))
		ret = 0;
	put_device(&data->dev);
	if (ret)
		return dev_err_probe(dev, ret, "waiting for APU data domain\n");

	apu->vapu = devm_regulator_get(dev, "vapu");
	if (IS_ERR(apu->vapu))
		return dev_err_probe(dev, PTR_ERR(apu->vapu), "vapu\n");
	ret = nvmem_cell_read_u32(dev, "segment", &apu->segment);
	if (ret)
		return dev_err_probe(dev, ret, "APU segment\n");

	apu->opp_limit = U32_MAX;
	apu->mbox = devm_platform_ioremap_resource_byname(pdev, "mbox");
	if (IS_ERR(apu->mbox))
		return PTR_ERR(apu->mbox);
	apu->rpc = devm_platform_ioremap_resource_byname(pdev, "rpc");
	if (IS_ERR(apu->rpc))
		return PTR_ERR(apu->rpc);

	mutex_init(&apu->open_lock);
	mutex_init(&apu->tx_lock);
	sema_init(&apu->slots, 2);
	INIT_LIST_HEAD(&apu->pending);
	mutex_init(&apu->lock);
	init_completion(&apu->boot);
	init_completion(&apu->service);
	init_completion(&apu->reviser_ns);
	init_completion(&apu->mdla_ns);
	init_completion(&apu->mdla_done);
	init_completion(&apu->reviser_done);
	init_waitqueue_head(&apu->idle);

	apu->irq = platform_get_irq_byname(pdev, "mbox");
	if (apu->irq < 0)
		return apu->irq;
	apu->wdt = platform_get_irq_byname(pdev, "wdt");
	if (apu->wdt < 0)
		return apu->wdt;
	ret = devm_request_threaded_irq(dev, apu->irq, NULL, apu_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN, "apu-mbox", apu);
	if (ret)
		return ret;
	ret = devm_request_threaded_irq(dev, apu->wdt, NULL, apu_watchdog,
					IRQF_ONESHOT | IRQF_NO_AUTOEN, "apu-wdt", apu);
	if (ret)
		return ret;

	ret = apu_config_init(apu);
	if (ret)
		return ret;
	INIT_LIST_HEAD(&apu->vlm_pages);
	INIT_DELAYED_WORK(&apu->vlm_reclaim, apu_vlm_reclaim);
	if (!dma_iova_try_alloc(dev, &apu->vlm, 0, VLM_BYTES))
		return dev_err_probe(dev, -ENOMEM, "cannot reserve Reviser IOVA\n");
	ret = devm_add_action_or_reset(dev, apu_vlm_free_iova, apu);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, apu);
	apu->misc.minor = MISC_DYNAMIC_MINOR;
	apu->misc.name = "apusys";
	apu->misc.mode = 0600;
	apu->misc.fops = &apu_fops;
	apu->misc.parent = dev;
	ret = misc_register(&apu->misc);
	if (ret)
		return ret;
	apu->log_file = debugfs_create_blob("mt6895-apu-log", 0400, NULL, &apu->log);
	apu->vlm_file = debugfs_create_file("mt6895-apu-vlm-bytes", 0400, NULL, apu,
					    &apu_vlm_fops);
	apu->opp_file = debugfs_create_file("mt6895-apu-opp-limit", 0600, NULL, apu,
					    &apu_opp_fops);
	apu->cdev = devm_thermal_of_cooling_device_register(dev, 0, "mt6895-apu",
							    apu, &apu_cooling_ops);
	if (IS_ERR(apu->cdev)) {
		dev_warn(dev, "thermal cooling unavailable (%ld)\n", PTR_ERR(apu->cdev));
		apu->cdev = NULL;
	}
	return 0;
}

static void apu_remove(struct platform_device *pdev)
{
	struct apu *apu = platform_get_drvdata(pdev);

	if (of_device_is_compatible(pdev->dev.of_node, "mediatek,mt6895-apu-data"))
		return;
	debugfs_remove(apu->opp_file);
	debugfs_remove(apu->vlm_file);
	debugfs_remove(apu->log_file);
	misc_deregister(&apu->misc);
}

static const struct of_device_id apu_of_match[] = {
	{ .compatible = "mediatek,mt6895-apu-data" },
	{ .compatible = "mediatek,mt6895-apusys-rv" },
	{}
};
MODULE_DEVICE_TABLE(of, apu_of_match);

static struct platform_driver apu_driver = {
	.probe = apu_probe,
	.remove = apu_remove,
	.driver = {
		.name = "mt6895-apusys",
		.of_match_table = apu_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(apu_driver);

MODULE_DESCRIPTION("MediaTek MT6895 APUSYS RV and middleware v2");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
MODULE_IMPORT_NS("DMA_BUF_HEAP");
