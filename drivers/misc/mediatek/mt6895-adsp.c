// SPDX-License-Identifier: GPL-2.0
/*
 * MT6895 HiFi3 A audio decoder. The bootloader supplies the firmware.
 * Wire formats follow MediaTek's adsp/v2, audio_ipi/v4 and audio_dsp
 * offload task. Its PCM return channel is independent of the AFE mixer.
 */
#include <linux/arm-smccc.h>
#include <linux/clk.h>
#include <linux/compat.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/uaccess.h>
#include <asm/cacheflush.h>
#include <uapi/linux/mt6895-adsp.h>

#define ADSP_SIP	MTK_SIP_SMC_CMD(0x52b)
#define SYS_CLEAR	3
#define CORE_START	4
#define CORE_STOP	5

#define SPM_WAKE	0x5c
#define SLEEP_STATUS	0x158
#define CORE_IDLE	(BIT(0) | BIT(2))
#define SYS_STATUS	0x7ff8
#define MBOX_TX		0x6000
#define MBOX_RX		0x7000
#define MBOX_SET	0x100
#define MBOX_CLR	0x10c

#define IPI_AUDIO	9
#define IPI_READY	13
#define IPI_SUSPEND	21
#define IPI_WAKE	23

#define SCENE_DECODE	2
#define SCENE_CONTROL	27
#define TASK_OPEN	1
#define TASK_CLOSE	2
#define TASK_PARAMS	4
#define TASK_TX_MEM	5
#define TASK_RX_MEM	6
#define TASK_COPY	10
#define TASK_START	15
#define TASK_STOP	16
#define TASK_DRAINED	23
#define TASK_ERROR	24
#define TASK_INIT	25
#define TASK_DRAIN	0x303
#define TASK_VOLUME	0x304
#define TASK_CODEC	0x307
#define TASK_INFO	0x308
#define DMA_INIT	0xadd0
#define DMA_UPDATE	0xadd1

/* Offsets in the dedicated no-map ADSP shared region. The firmware has
 * 32 scenes with two 384-byte DMA descriptors each, after a 128-byte header.
 * Each descriptor has separate 128-byte cache lines for geometry, rd, wr.
 */
#define DMA_SIZE	SZ_2M
#define DMA_LAYOUT	(128 + 32 * 768)
#define DMA_RX		(128 + (SCENE_DECODE * 2 + 1) * 384)
#define DMA_WR		(DMA_RX + 256)
#define PCM_OFFSET	SZ_64K
#define PCM_SIZE	(DMA_SIZE - PCM_OFFSET)
#define MSG_OFFSET	0x400000
#define BS_OFFSET	0x440000
#define BS_SIZE		SZ_512K

struct adsp_buffer {
	u64 base, end, read, write, size, count;
	u32 format, rate, channels, direction;
	u32 start, stop, period, periods;
	u32 hardware, memif, irq, memory, ignore_irq;
};

struct adsp {
	struct miscdevice misc;
	struct kref ref;
	struct mutex lock;
	struct device *dev;
	void __iomem *regs, *dtcm, *mem;
	void *messages;
	s32 *pcm;
	phys_addr_t phys;
	struct clk *clk, *pll, *low;
	int irq;
	bool initialized, failed;
	struct completion ready, ack, drained, suspended;
	u32 pending;
	bool decode_error;
	atomic64_t batches[2];
};

static int adsp_smc(u32 op)
{
	struct arm_smccc_res res;

	arm_smccc_smc(ADSP_SIP, op, 0, 0, 0, 0, 0, 0, &res);
	return res.a0 ? -EIO : 0;
}

static irqreturn_t adsp_irq(int irq, void *data)
{
	struct adsp *d = data;
	void __iomem *rx = d->regs + MBOX_RX;
	u32 id, len, tag, msg, status;

	if (!(readl(rx + MBOX_CLR) & 1))
		return IRQ_NONE;
	id = readl(rx);
	len = readl(rx + 4);
	tag = readl(rx + 16);
	msg = readl(rx + 20);
	writel(1, rx + MBOX_CLR);
	status = readl(d->regs + SPM_WAKE);
	writel(status & ~1, d->regs + SPM_WAKE);

	if (id == IPI_READY && len == 4 && !tag)
		complete(&d->ready);
	else if (id == IPI_SUSPEND && len == 4 && !tag)
		complete(&d->suspended);
	else if (id == IPI_AUDIO && len >= 16 && len <= 240 &&
		 (tag & 0xffffff) == (SCENE_DECODE << 16 | 0x8888)) {
		u32 cmd = msg >> 16;

		if ((msg & 0xff00) == 0x200 && cmd == READ_ONCE(d->pending))
			complete(&d->ack);
		else if (cmd == TASK_DRAINED || cmd == TASK_ERROR) {
			if (cmd == TASK_ERROR)
				WRITE_ONCE(d->decode_error, true);
			complete(&d->drained);
		}
	}
	return IRQ_HANDLED;
}

/* Only the host-defined messages below may reach the firmware. */
static int adsp_tx(struct adsp *d, u32 id, const u32 *data, size_t len)
{
	void __iomem *tx = d->regs + MBOX_TX;
	u32 value;
	int ret;

	ret = readl_poll_timeout(tx + MBOX_SET, value, !(value & 1), 10, 20000);
	if (ret)
		return ret;
	writel(id, tx);
	writel(len, tx + 4);
	writel(0xffff0000, tx + 8);
	writel(0xdeadbeef, tx + 12);
	__iowrite32_copy(tx + 16, data, len / 4);
	writel(1, tx + MBOX_SET);
	return 0;
}

static int adsp_msg(struct adsp *d, u32 cmd, bool ack, u32 a, u32 b,
		    const void *payload)
{
	u32 scene = cmd >= DMA_INIT ? SCENE_CONTROL : SCENE_DECODE;
	u32 msg[12] = { 0x21008888 | scene << 16,
			cmd << 16 | ack << 8 | !!payload, a, b };
	int ret;

	if (WARN_ON_ONCE(payload && (a > sizeof(msg) - 16 || a % 4)))
		return -EINVAL;
	if (payload)
		memcpy(msg + 4, payload, a);
	if (ack) {
		reinit_completion(&d->ack);
		WRITE_ONCE(d->pending, cmd);
	}
	ret = adsp_tx(d, IPI_AUDIO, msg, 16 + (payload ? a : 0));
	if (!ret && ack && !wait_for_completion_timeout(&d->ack, HZ / 2))
		ret = -ETIMEDOUT;
	return ret;
}

static int adsp_init_dma(struct adsp *d)
{
	u64 region[2] = { d->phys, DMA_SIZE };
	u64 desc[4] = { d->phys + MSG_OFFSET, 0, 1024, 0 };
	int ret;

	memset_io(d->mem, 0, PCM_OFFSET);
	writel(d->phys, d->mem);
	writel(DMA_SIZE, d->mem + 16);
	writel(PCM_OFFSET, d->mem + DMA_RX);
	writel(PCM_SIZE, d->mem + DMA_RX + 4);
	writel(DMA_LAYOUT, d->mem + DMA_LAYOUT);
	writel(DMA_LAYOUT + 128, d->mem + DMA_LAYOUT + 4);
	ret = adsp_msg(d, DMA_INIT, false, sizeof(region), 0, region);
	if (ret)
		return ret;
	/* The controller dispatches DMA setup asynchronously to its own task. */
	usleep_range(2000, 2500);
	ret = adsp_msg(d, DMA_UPDATE, false, SCENE_DECODE, 0, NULL);
	if (ret)
		return ret;
	usleep_range(2000, 2500);
	ret = adsp_msg(d, TASK_INIT, false, sizeof(desc), 0, NULL);
	if (ret)
		return ret;
	ret = adsp_msg(d, TASK_TX_MEM, false, sizeof(desc), 0, desc);
	if (ret)
		return ret;
	desc[0] += 1024;
	return adsp_msg(d, TASK_RX_MEM, false, sizeof(desc), 0, desc);
}

static int adsp_boot(struct adsp *d)
{
	u32 unlock = 2;
	int ret;

	reinit_completion(&d->ready);
	enable_irq(d->irq);
	if (!d->initialized) {
		ret = adsp_smc(SYS_CLEAR);
		if (ret)
			return ret;
	}
	ret = adsp_smc(CORE_START);
	if (ret)
		return ret;
	if (!wait_for_completion_timeout(&d->ready, HZ))
		return -ETIMEDOUT;
	if (d->initialized)
		return 0;
	ret = adsp_tx(d, IPI_WAKE, &unlock, sizeof(unlock));
	if (!ret)
		ret = adsp_init_dma(d);
	if (!ret)
		d->initialized = true;
	return ret;
}

static int adsp_sleep(struct adsp *d)
{
	u32 value, zero = 0;
	int ret;

	reinit_completion(&d->suspended);
	ret = adsp_tx(d, IPI_SUSPEND, &zero, sizeof(zero));
	if (ret)
		return ret;
	if (!wait_for_completion_timeout(&d->suspended, HZ / 2))
		return -ETIMEDOUT;
	ret = readl_poll_timeout(d->dtcm + SYS_STATUS, value, value == 1, 20, 20000);
	if (ret)
		return ret;
	return readl_poll_timeout(d->regs + SLEEP_STATUS, value,
				  (value & CORE_IDLE) == CORE_IDLE, 20, 20000);
}

static int adsp_run(struct adsp *d, const struct mt6895_adsp_decode *req)
{
	u64 addr = d->phys + MSG_OFFSET;
	u64 bs = d->phys + BS_OFFSET;
	struct adsp_buffer buf = {
		.base = bs, .end = bs + BS_SIZE, .read = bs, .write = bs,
		.size = BS_SIZE, .format = 2, .rate = req->rate,
		.channels = 2, .memory = 1,
	};
	u32 bitrate = div_u64((u64)req->bytes * 8 * req->rate,
			      req->frames * (req->codec ? 1024 : 1152));
	int ret;

	reinit_completion(&d->drained);
	WRITE_ONCE(d->decode_error, false);
	writel(0, d->mem + DMA_RX + 128);
	writel(0, d->mem + DMA_WR);
	ret = adsp_msg(d, TASK_OPEN, true, 0, 0, NULL);
	if (ret)
		return ret;
	ret = adsp_msg(d, TASK_INFO, false, bitrate, req->rate, NULL);
	if (ret)
		return ret;
	memcpy(d->messages, &buf, sizeof(buf));
	ret = adsp_msg(d, TASK_PARAMS, true, sizeof(addr), 0, &addr);
	if (ret)
		return ret;
	ret = adsp_msg(d, TASK_CODEC, true, req->codec, req->codec, NULL);
	if (ret)
		return ret;
	/* Q24 unity. PipeWire applies the actual playback volume. */
	ret = adsp_msg(d, TASK_VOLUME, false, BIT(24), BIT(24), NULL);
	if (ret)
		return ret;
	ret = adsp_msg(d, TASK_START, false, 1, 0, NULL);
	if (ret)
		return ret;
	buf.write += req->bytes;
	buf.count = req->bytes;
	memcpy(d->messages, &buf, sizeof(buf));
	ret = adsp_msg(d, TASK_COPY, false, sizeof(addr), 0, &addr);
	if (ret)
		return ret;
	ret = adsp_msg(d, TASK_DRAIN, false, sizeof(buf.write), 0, &buf.write);
	if (ret)
		return ret;
	if (!wait_for_completion_timeout(&d->drained, HZ))
		return -ETIMEDOUT;
	ret = adsp_msg(d, TASK_STOP, true, 1, 0, NULL);
	if (!ret)
		ret = adsp_msg(d, TASK_CLOSE, true, 0, 0, NULL);
	if (!ret && READ_ONCE(d->decode_error))
		ret = -EBADMSG;
	return ret;
}

static int adsp_decode(struct adsp *d, const struct mt6895_adsp_decode *req,
		       const void *input, s16 *output, size_t samples)
{
	/* The AAC decoder has one frame of delay. Both codecs emit signed
	 * 24-bit samples in 32-bit slots, padded to the next mixer block.
	 */
	size_t skip = req->codec == MT6895_ADSP_AAC_LC ? 2048 : 0;
	size_t needed = (samples + skip) * sizeof(s32);
	unsigned long pcm = (unsigned long)d->pcm;
	u32 written;
	int ret, sleep_ret, stop_ret;

	if (d->failed)
		return -EIO;
	ret = pm_runtime_resume_and_get(d->dev);
	if (ret < 0)
		return ret;
	ret = clk_prepare_enable(d->clk);
	if (ret)
		goto put;
	ret = clk_set_parent(d->clk, d->pll);
	if (ret)
		goto disable;

	ret = adsp_boot(d);
	if (!ret) {
		/* The carveout has no linear map. Clean this batch before giving
		 * the non-coherent DSP ownership of its dedicated PCM pages.
		 */
		memset(d->pcm, 0, needed);
		dcache_clean_inval_poc(pcm, pcm + needed);
		memcpy(d->messages + (BS_OFFSET - MSG_OFFSET), input, req->bytes);
		ret = adsp_run(d, req);
	}
	sleep_ret = d->initialized ? adsp_sleep(d) : -EIO;
	disable_irq(d->irq);
	stop_ret = adsp_smc(CORE_STOP);
	if (sleep_ret || stop_ret || (ret && ret != -EBADMSG)) {
		d->failed = true;
		dev_err(d->dev, "decoder stopped: task %d sleep %d stop %d\n",
			ret, sleep_ret, stop_ret);
		ret = -EIO;
	}
	clk_set_parent(d->clk, d->low);
	if (ret)
		goto disable;

	written = readl(d->mem + DMA_WR);
	if (written < needed || written > PCM_SIZE) {
		ret = -EBADMSG;
		goto disable;
	}
	dcache_inval_poc(pcm, pcm + needed);
	for (size_t i = 0; i < samples; i++)
		output[i] = clamp_t(s32, d->pcm[skip + i] >> 8, S16_MIN, S16_MAX);
	atomic64_inc(&d->batches[req->codec]);
disable:
	clk_disable_unprepare(d->clk);
put:
	pm_runtime_put_sync(d->dev);
	return ret;
}

static void adsp_release(struct kref *ref)
{
	kfree(container_of(ref, struct adsp, ref));
}

static int adsp_open(struct inode *inode, struct file *file)
{
	struct adsp *d = container_of(file->private_data, struct adsp, misc);

	kref_get(&d->ref);
	file->private_data = d;
	return 0;
}

static int adsp_close(struct inode *inode, struct file *file)
{
	struct adsp *d = file->private_data;

	kref_put(&d->ref, adsp_release);
	return 0;
}

static long adsp_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct adsp *d = file->private_data;
	struct mt6895_adsp_decode req;
	size_t samples;
	int ret;

	if (cmd != MT6895_ADSP_DECODE)
		return -ENOTTY;
	if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
		return -EFAULT;
	if (req.codec > MT6895_ADSP_AAC_LC || !req.frames ||
	    req.frames > MT6895_ADSP_MAX_FRAMES || !req.bytes ||
	    req.bytes > MT6895_ADSP_MAX_BYTES ||
	    (req.rate != 44100 && req.rate != 48000))
		return -EINVAL;

	void *input __free(kvfree) = vmemdup_user(u64_to_user_ptr(req.input), req.bytes);

	if (IS_ERR(input))
		return PTR_ERR(input);
	samples = 2 * req.frames * (req.codec == MT6895_ADSP_MP3 ? 1152 : 1024);
	s16 *output __free(kvfree) = kvmalloc_array(samples, sizeof(s16), GFP_KERNEL);

	if (!output)
		return -ENOMEM;
	if (mutex_lock_interruptible(&d->lock))
		return -ERESTARTSYS;
	ret = d->dev ? adsp_decode(d, &req, input, output, samples) : -ENODEV;
	mutex_unlock(&d->lock);
	if (!ret && copy_to_user(u64_to_user_ptr(req.output), output, samples * sizeof(s16)))
		return -EFAULT;
	return ret;
}

static const struct file_operations adsp_fops = {
	.owner = THIS_MODULE,
	.open = adsp_open,
	.release = adsp_close,
	.unlocked_ioctl = adsp_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static ssize_t batches_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct adsp *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "mp3 %lld aac_lc %lld\n",
			  atomic64_read(&d->batches[0]), atomic64_read(&d->batches[1]));
}
static DEVICE_ATTR_RO(batches);

static void adsp_put(void *data)
{
	struct adsp *d = data;

	kref_put(&d->ref, adsp_release);
}

static int adsp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *node;
	struct resource res;
	struct adsp *d;
	int ret;

	d = kzalloc_obj(*d);
	if (!d)
		return -ENOMEM;
	kref_init(&d->ref);
	ret = devm_add_action_or_reset(dev, adsp_put, d);
	if (ret)
		return ret;
	d->dev = dev;
	platform_set_drvdata(pdev, d);
	mutex_init(&d->lock);
	init_completion(&d->ready);
	init_completion(&d->ack);
	init_completion(&d->drained);
	init_completion(&d->suspended);
	d->regs = devm_platform_ioremap_resource_byname(pdev, "cfg");
	if (IS_ERR(d->regs))
		return PTR_ERR(d->regs);
	d->dtcm = devm_platform_ioremap_resource_byname(pdev, "dtcm");
	if (IS_ERR(d->dtcm))
		return PTR_ERR(d->dtcm);
	node = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!node)
		return -ENODEV;
	ret = of_property_read_bool(node, "no-map") ?
		of_address_to_resource(node, 0, &res) : -EINVAL;
	of_node_put(node);
	if (ret || resource_size(&res) < BS_OFFSET + BS_SIZE || res.end > U32_MAX)
		return -EINVAL;
	d->phys = res.start;
	/* Separate mappings, without aliases. Control and bitstream are
	 * write-combined. PCM is read in bulk after the DSP has stopped.
	 */
	d->mem = devm_ioremap_wc(dev, res.start, PCM_OFFSET);
	if (!d->mem)
		return -ENOMEM;
	d->pcm = devm_memremap(dev, res.start + PCM_OFFSET, PCM_SIZE, MEMREMAP_WB);
	if (IS_ERR(d->pcm))
		return PTR_ERR(d->pcm);
	d->messages = devm_memremap(dev, res.start + MSG_OFFSET,
				    BS_OFFSET + BS_SIZE - MSG_OFFSET, MEMREMAP_WC);
	if (IS_ERR(d->messages))
		return PTR_ERR(d->messages);
	d->clk = devm_clk_get(dev, "adsp");
	if (IS_ERR(d->clk))
		return PTR_ERR(d->clk);
	d->pll = devm_clk_get(dev, "pll");
	if (IS_ERR(d->pll))
		return PTR_ERR(d->pll);
	d->low = devm_clk_get(dev, "low");
	if (IS_ERR(d->low))
		return PTR_ERR(d->low);
	d->irq = platform_get_irq(pdev, 0);
	if (d->irq < 0)
		return d->irq;
	ret = devm_request_irq(dev, d->irq, adsp_irq, IRQF_NO_AUTOEN, dev_name(dev), d);
	if (ret)
		return ret;
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = device_create_file(dev, &dev_attr_batches);
	if (ret)
		return ret;
	d->misc.minor = MISC_DYNAMIC_MINOR;
	d->misc.name = "mt6895-adsp";
	d->misc.parent = dev;
	d->misc.fops = &adsp_fops;
	ret = misc_register(&d->misc);
	if (ret)
		device_remove_file(dev, &dev_attr_batches);
	return ret;
}

static void adsp_remove(struct platform_device *pdev)
{
	struct adsp *d = platform_get_drvdata(pdev);

	misc_deregister(&d->misc);
	device_remove_file(&pdev->dev, &dev_attr_batches);
	guard(mutex)(&d->lock);
	d->dev = NULL;
}

static const struct of_device_id adsp_match[] = {
	{ .compatible = "mediatek,mt6895-adsp-decoder" },
	{}
};
MODULE_DEVICE_TABLE(of, adsp_match);

static struct platform_driver adsp_driver = {
	.probe = adsp_probe,
	.remove = adsp_remove,
	.driver = {
		.name = "mt6895-adsp",
		.of_match_table = adsp_match,
	},
};
module_platform_driver(adsp_driver);

MODULE_DESCRIPTION("MediaTek MT6895 HiFi3 MP3 and AAC-LC accelerator");
MODULE_LICENSE("GPL");
