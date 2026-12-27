// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2016 MediaTek Inc.
 *
 * MT6895 shared memory handshake between MD1, the AP and the SCP.
 */
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/random.h>
#include <linux/workqueue.h>

#include "ccci_config.h"
#include "ccci_common_config.h"
#include "ccci_fsm_internal.h"
#include "md_sys1_platform.h"
#include "modem_sys.h"
#include "scp_ipi.h"

#define CCIF2_AP_BASE		0x1023c000
#define CCIF2_MD_BASE		0x1023d000
#define CCIF2_SRAM		0x100
#define SCP_DRAM_OFFSET		0x50000000
#define CONAP_SHMEM_SIZE	SZ_128K

enum conap_cmd {
	CONAP_INIT = 0,
	CONAP_DRV_QUERY = 2,
	CONAP_DRV_QUERY_ACK = 3,
};

struct conap_msg {
	u16 driver;
	u16 cmd;
	u16 total_size;
	u16 size;
	u32 param[2];
};

/* Serialize IPI, notifier and FSM events. IPI callbacks run in IRQ context. */
enum scp_event_type {
	SCP_START,
	SCP_SHUTDOWN,
	SCP_STATE_CHANGED,
	MD_STATE_CHANGED,
	MD_SHM_ACK,
	CONAP_QUERY,
};

struct scp_event {
	struct work_struct work;
	enum scp_event_type type;
	u32 value;
};

static struct clk_bulk_data ccif2_clks[] = {
	{ .id = "infra-ccif2-ap" },
	{ .id = "infra-ccif2-md" },
};

static struct workqueue_struct *scp_wq;
static struct ccci_smem_region *ccism;
static void __iomem *ccif2_ap, *ccif2_md;
static u32 boot_key[2];
static u32 conap_addr;
static u32 conap_rx[8];
static struct ccci_ipi_msg ccci_rx;
static bool ccci_registered, conap_registered, clocks_on;
static int scp_state = SCP_CCCI_STATE_INVALID;
static unsigned int hs2_tries;
static void scp_event_work(struct work_struct *work);

static int queue_scp_event(enum scp_event_type type, u32 value)
{
	struct workqueue_struct *wq = smp_load_acquire(&scp_wq);
	struct scp_event *event;

	if (!wq)
		return -ENODEV;
	event = kmalloc(sizeof(*event), GFP_ATOMIC);
	if (!event)
		return -ENOMEM;
	INIT_WORK(&event->work, scp_event_work);
	event->type = type;
	event->value = value;
	queue_work(wq, &event->work);
	return 0;
}

static int ccci_ipi_handler(unsigned int id, void *priv, void *data,
			    unsigned int len)
{
	const struct ccci_ipi_msg *msg = data;

	if (len != sizeof(*msg) || msg->md_id != MD_SYS1 ||
	    msg->op_id != CCCI_OP_SCP_STATE)
		return -EINVAL;
	return queue_scp_event(SCP_STATE_CHANGED, msg->data[0]);
}

static int conap_ipi_handler(unsigned int id, void *priv, void *data,
			     unsigned int len)
{
	const struct conap_msg *msg = data;

	if (len < sizeof(*msg))
		return -EINVAL;
	if (msg->cmd == CONAP_DRV_QUERY)
		return queue_scp_event(CONAP_QUERY, msg->param[0]);
	return 0;
}

static void scp_send(int pin, void *msg, size_t size)
{
	int ret, i;

	for (i = 0; i < 10; i++) {
		ret = mtk_ipi_send(&scp_ipidev, pin, 0, msg, size / sizeof(u32), 1);
		if (ret != IPI_PIN_BUSY)
			break;
		usleep_range(500, 1000);
	}
	if (ret != IPI_ACTION_DONE)
		pr_warn_ratelimited("ccci: SCP IPI %d failed: %d\n", pin, ret);
}

static void conap_send(enum conap_cmd cmd, u32 arg0, u32 arg1)
{
	struct conap_msg msg = {
		.cmd = cmd,
		.total_size = sizeof(msg.param),
		.size = sizeof(msg.param),
		.param = { arg0, arg1 },
	};

	scp_send(IPI_OUT_SCP_CONNSYS, &msg, sizeof(msg));
}

static void ccci_send(enum ccci_ipi_op_id op, u32 value)
{
	struct ccci_ipi_msg msg = {
		.md_id = MD_SYS1,
		.op_id = op,
		.data = { value },
	};

	scp_send(IPI_OUT_APCCCI_0, &msg, sizeof(msg));
}

static int ccif2_enable(void)
{
	int ret;

	if (clocks_on)
		return 0;
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(ccif2_clks), ccif2_clks);
	if (ret)
		pr_err("ccci: cannot enable CCIF2 clocks: %d\n", ret);
	else
		clocks_on = true;
	return ret;
}

static void ccif2_disable(void)
{
	if (clocks_on)
		clk_bulk_disable_unprepare(ARRAY_SIZE(ccif2_clks), ccif2_clks);
	clocks_on = false;
}

static void write_ccism_header(void __iomem *base, u32 scp_addr)
{
	void __iomem *sram = base + CCIF2_SRAM;

	writel(boot_key[0], sram);
	writel(boot_key[1], sram + 4);
	writel(scp_addr, sram + 8);
	writel(lower_32_bits(ccism->base_md_view_phy), sram + 12);
	writel(ccism->size, sram + 16);
}

static void publish_ccism(bool initial)
{
	u32 ap_addr = lower_32_bits(ccism->base_ap_view_phy);
	u32 scp_addr = ap_addr + SCP_DRAM_OFFSET;

	if (ccif2_enable())
		return;
	memset_io(ccism->base_ap_view_vir, 0, ccism->size);
	write_ccism_header(ccif2_md, scp_addr);
	write_ccism_header(ccif2_ap, scp_addr);
	/* Both SRAM windows must be visible before notifying the SCP. */
	mb();
	ccci_send(CCCI_OP_SHM_INIT, initial ? scp_addr : ap_addr);
}

/* HS2 requires the AP address. Stop retrying as soon as the ring is ready. */
static void hs2_work_fn(struct work_struct *work);
static DECLARE_DELAYED_WORK(hs2_work, hs2_work_fn);

static void hs2_work_fn(struct work_struct *work)
{
	if (ccci_fsm_get_md_state(MD_SYS1) != BOOT_WAITING_FOR_HS2 ||
	    scp_state == SCP_CCCI_STATE_INVALID)
		return;
	ccci_send(CCCI_OP_SHM_INIT, lower_32_bits(ccism->base_ap_view_phy));
	if (++hs2_tries < 3)
		queue_delayed_work(scp_wq, &hs2_work, msecs_to_jiffies(300));
}

static void sync_md_state(enum MD_STATE state)
{
	int ret;

	cancel_delayed_work(&hs2_work);
	if (scp_state == SCP_CCCI_STATE_INVALID)
		return;
	if (state == BOOT_WAITING_FOR_HS2) {
		if (ccif2_enable())
			return;
		hs2_tries = 0;
		queue_delayed_work(scp_wq, &hs2_work, msecs_to_jiffies(50));
	} else if (state == READY) {
		if (ccif2_enable())
			return;
		ret = ccci_port_send_msg_to_md(MD_SYS1, CCCI_SYSTEM_TX,
					       CCISM_SHM_INIT, 0, 1);
		if (ret < 0)
			pr_err("ccci: CCISM init request failed: %d\n", ret);
	}
	ccci_send(CCCI_OP_MD_STATE, ccci_fsm_get_md_state_for_user(MD_SYS1));
}

static void scp_start(void)
{
	enum MD_STATE state;
	int ret;

	if (!ccci_registered) {
		ret = mtk_ipi_register(&scp_ipidev, IPI_IN_APCCCI_0,
				       ccci_ipi_handler, NULL, &ccci_rx);
		if (ret != IPI_ACTION_DONE) {
			pr_err("ccci: SCP IPI registration failed: %d\n", ret);
			return;
		}
		ccci_registered = true;
	}
	scp_state = SCP_CCCI_STATE_BOOTING;
	/* The SCP needs the shared region before MD1 can acknowledge INIT. */
	publish_ccism(true);
	if (!conap_registered) {
		ret = mtk_ipi_register(&scp_ipidev, IPI_IN_SCP_CONNSYS,
				       conap_ipi_handler, NULL, conap_rx);
		if (ret != IPI_ACTION_DONE)
			pr_warn("ccci: ConAP IPI registration failed: %d\n", ret);
		else
			conap_registered = true;
	}
	if (conap_registered)
		conap_send(CONAP_INIT, conap_addr, CONAP_SHMEM_SIZE);
	state = ccci_fsm_get_md_state(MD_SYS1);
	if (state == READY || state == BOOT_WAITING_FOR_HS2)
		sync_md_state(state);
}

static void sync_scp_state(u32 state)
{
	int ret;

	if (scp_state == SCP_CCCI_STATE_INVALID)
		return;
	switch (state) {
	case SCP_CCCI_STATE_BOOTING:
		if (scp_state == SCP_CCCI_STATE_RBREADY)
			scp_start();
		break;
	case SCP_CCCI_STATE_RBREADY:
		cancel_delayed_work(&hs2_work);
		if (ccci_fsm_get_md_state(MD_SYS1) == READY) {
			ret = md_ccif_send_sram_msg(MD_SYS1, CCISM_SHM_INIT_DONE);
			if (ret < 0)
				pr_err("ccci: CCISM completion failed: %d\n", ret);
		}
		ccci_send(CCCI_OP_MD_STATE, ccci_fsm_get_md_state_for_user(MD_SYS1));
		break;
	case SCP_CCCI_STATE_STOP:
		cancel_delayed_work(&hs2_work);
		ccif2_disable();
		break;
	default:
		return;
	}
	scp_state = state;
}

static void scp_event_work(struct work_struct *work)
{
	struct scp_event *event = container_of(work, struct scp_event, work);

	switch (event->type) {
	case SCP_START:
		scp_start();
		break;
	case SCP_SHUTDOWN:
		scp_state = SCP_CCCI_STATE_INVALID;
		cancel_delayed_work(&hs2_work);
		ccif2_disable();
		break;
	case SCP_STATE_CHANGED:
		sync_scp_state(event->value);
		break;
	case MD_STATE_CHANGED:
		sync_md_state(event->value);
		break;
	case MD_SHM_ACK:
		if (scp_state != SCP_CCCI_STATE_INVALID &&
		    ccci_fsm_get_md_state(MD_SYS1) == READY)
			publish_ccism(false);
		break;
	case CONAP_QUERY:
		if (scp_state != SCP_CCCI_STATE_INVALID)
			conap_send(CONAP_DRV_QUERY_ACK, event->value, 1);
		break;
	}
	kfree(event);
}

void ccci_scp_md_state_sync(enum MD_STATE state)
{
	queue_scp_event(MD_STATE_CHANGED, state);
}

int fsm_ccism_init_ack_handler(int md_id, int data)
{
	if (md_id != MD_SYS1)
		return -EINVAL;
	return queue_scp_event(MD_SHM_ACK, 0);
}

static int fsm_sim_type_handler(int md_id, int data)
{
	ccci_get_per_md_data(md_id)->sim_type = data;
	return 0;
}

static int apsync_event(struct notifier_block *nb, unsigned long event, void *ptr)
{
	if (event == SCP_EVENT_READY)
		queue_scp_event(SCP_START, 0);
	else if (event == SCP_EVENT_STOP)
		queue_scp_event(SCP_SHUTDOWN, 0);
	return NOTIFY_DONE;
}

static struct notifier_block apsync_notifier = {
	.notifier_call = apsync_event,
};

static int ccci_scp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct workqueue_struct *wq;
	struct device_node *node;
	struct resource res;
	int ret;

	if (!fsm_get_entity_by_md_id(MD_SYS1))
		return -EPROBE_DEFER;
	if (scp_wq)
		return -EBUSY;
	ccism = ccci_md_get_smem_by_user_id(MD_SYS1, SMEM_USER_CCISM_SCP);
	if (!ccism || !ccism->base_ap_view_vir || !ccism->size)
		return dev_err_probe(dev, -ENODEV, "CCISM region unavailable\n");

	/* MT6895 reserves the last 128 KiB of connectivity EMI for ConAP. */
	node = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!node)
		return -EINVAL;
	ret = of_address_to_resource(node, 0, &res);
	of_node_put(node);
	if (ret || resource_size(&res) < CONAP_SHMEM_SIZE || upper_32_bits(res.end))
		return dev_err_probe(dev, -EINVAL, "invalid connectivity EMI\n");
	conap_addr = res.end + 1 - CONAP_SHMEM_SIZE;
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(ccif2_clks), ccif2_clks);
	if (ret)
		return dev_err_probe(dev, ret, "CCIF2 clocks unavailable\n");
	ccif2_ap = devm_ioremap(dev, CCIF2_AP_BASE, SZ_4K);
	ccif2_md = devm_ioremap(dev, CCIF2_MD_BASE, SZ_4K);
	if (!ccif2_ap || !ccif2_md)
		return -ENOMEM;
	wq = alloc_ordered_workqueue("ccci_scp", 0);
	if (!wq)
		return -ENOMEM;
	get_random_bytes(boot_key, sizeof(boot_key));
	smp_store_release(&scp_wq, wq);
	register_ccci_sys_call_back(MD_SYS1, CCISM_SHM_INIT_ACK,
				    fsm_ccism_init_ack_handler);
	register_ccci_sys_call_back(MD_SYS1, MD_SIM_TYPE, fsm_sim_type_handler);
	scp_A_register_notify(&apsync_notifier);
	return 0;
}

static const struct of_device_id ccci_scp_of_ids[] = {
	{ .compatible = "mediatek,ccci_md_scp" },
	{}
};

static struct platform_driver ccci_scp_driver = {
	.driver = {
		.name = "ccci_md_scp",
		.of_match_table = ccci_scp_of_ids,
		.suppress_bind_attrs = true,
	},
	.probe = ccci_scp_probe,
};
builtin_platform_driver(ccci_scp_driver);
