// SPDX-License-Identifier: GPL-2.0-only
/* Stateful V4L2 decoding through the MT6895 VCP firmware. */
#include <linux/atomic.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/iommu.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/slab.h>
#include <linux/sizes.h>
#include <linux/soc/mediatek/mtk-mml.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-vmalloc.h>
#include <media/videobuf2-dma-sg.h>
#include "mtk_vcp_vdec_hw.h"
#include "mtk_vcp_vdec_bitstream.h"

#define DEC_SURFACES 36

/* Vendor V4L2_CID_MPEG_MTK_OPERATION_RATE is MTK_BASE+16, the control the
 * downstream decoder carries a client's declared decode rate in. MTK_BASE is
 * (V4L2_CTRL_CLASS_MPEG | 0x2000), which is numerically V4L2_CTRL_CLASS_CODEC,
 * so this is the same number downstream uses.
 */
#define V4L2_CID_MPEG_MTK_DECODE_OPERATION_RATE	(V4L2_CTRL_CLASS_CODEC | 0x2010)
/* Highest rate the control accepts. The panel is 144 Hz and the vendor table
 * tops out at 240, so this leaves room without admitting an absurd request.
 */
#define DEC_OPERATION_RATE_MAX			1000

static bool vdec_caps_dump;
module_param_named(caps_dump, vdec_caps_dump, bool, 0644);
MODULE_PARM_DESC(caps_dump, "dump the firmware decoder capability tables on session boot");

static bool mml_detile = true;
module_param(mml_detile, bool, 0644);
MODULE_PARM_DESC(mml_detile, "Use MML for MM21 to NV12 when available");

static bool direct_dbg;
module_param_named(direct_dbg, direct_dbg, bool, 0644);
MODULE_PARM_DESC(direct_dbg, "trace the direct (tiled) capture handover");

/* VP8 uses synchronous bitstream/frame pairing; VP9 chroma follows luma
 * in the shared surface allocation. Both use the verified MM21 layout.
 * HEIF remains unadvertised until a working firmware output is verified.
 */
struct vdec_codec {
	u32 fourcc;
	u32 vcp_fourcc;
	u32 codec_id;
	struct v4l2_frmsize_stepwise size;
};

static const struct vdec_codec vdec_codecs[] = {
	{ V4L2_PIX_FMT_H264, v4l2_fourcc('H', '2', '6', '4'), VCP_VDEC_H264,
	  { 16, 4096, 16, 16, 4096, 16 } },
	{ V4L2_PIX_FMT_HEVC, v4l2_fourcc('H', '2', '6', '5'), VCP_VDEC_H265,
	  { 16, 4096, 16, 16, 4096, 16 } },
	{ V4L2_PIX_FMT_VP9, v4l2_fourcc('V', 'P', '9', '0'), VCP_VDEC_VP9,
	  { 16, 4096, 16, 16, 4096, 16 } },
	{ V4L2_PIX_FMT_VP8, v4l2_fourcc('V', 'P', '8', '0'), VCP_VDEC_VP8,
	  { 16, 2048, 16, 16, 1088, 32 } },
	{ V4L2_PIX_FMT_MPEG2, v4l2_fourcc('M', 'P', 'G', '2'), VCP_VDEC_MPEG12,
	  { 16, 2048, 16, 16, 1088, 32 } },
	{ V4L2_PIX_FMT_MPEG4, v4l2_fourcc('M', 'P', 'G', '4'), VCP_VDEC_MPEG4,
	  { 16, 2048, 16, 16, 1088, 32 } },
	{ V4L2_PIX_FMT_H263, v4l2_fourcc('H', '2', '6', '3'), VCP_VDEC_H263,
	  { 16, 1408, 16, 16, 1152, 32 } },
	/* Upstream V4L2 spells AV1 'AV01' while the firmware table spells it
	 * 'AV10'; the vcp_fourcc column carries the firmware spelling.
	 */
	{ V4L2_PIX_FMT_AV1, v4l2_fourcc('A', 'V', '1', '0'), VCP_VDEC_AV1,
	  { 16, 4096, 16, 16, 4096, 32 } },
};

static const struct vdec_codec *vdec_codec_by_fourcc(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(vdec_codecs); i++)
		if (vdec_codecs[i].fourcc == fourcc)
			return &vdec_codecs[i];
	return NULL;
}

/* CAPTURE geometry follows whatever the decoded stream turns out to be, so it
 * accepts the union of the ranges the supported codecs publish.
 */
static const struct v4l2_frmsize_stepwise vdec_capture_size = {
	16, 4096, 16, 16, 4096, 16,
};

/* Round a requested dimension down to a step the firmware accepts, inside the
 * range the codec publishes.
 */
static u32 vdec_dimension(u32 v, u32 min, u32 max, u32 step)
{
	v = clamp_t(u32, v, min, max);
	return min + (v - min) / step * step;
}

struct vdec_ctx;
struct vdec_dev {
	struct device *dev, *bs_dev, *ube_dev;
	struct mtk_vcp *vcp;
	struct mtk_vcp_vdec_hw *hw;
	struct mtk_mml_client *mml;
	struct video_device video;
	struct v4l2_device v4l2;
	struct v4l2_m2m_dev *m2m;
	struct workqueue_struct *queue, *convert_queue;
	struct mutex lock;
	struct list_head ctx_list;
	struct mtk_vcp_vdec_engine *engine;
};
struct vdec_surface {
	/* plane[0] owns the entire allocation; plane[1] is a chroma view.
	 * In direct mode there is no allocation at all: the slot is only a
	 * handle on the CAPTURE buffer the firmware writes that frame into,
	 * so sgt stays NULL and vb names the client's buffer.
	 */
	struct mtk_vcp_mem plane[2];
	struct sg_table *sgt;
	struct vb2_v4l2_buffer *vb; /* direct mode: buffer held in this slot */
	u64 cookie;
	bool queued; /* direct mode: recorded, awaiting the START that names it */
	bool free, pending;
};
struct vdec_pending {
	u32 surface;
	u64 timestamp;
	u64 fw_done_ns;
};
/* perf_frames arms ktime staging splits for the next N delivered frames
 * (0 = off). Re-arm by writing the count again through sysfs; each write
 * resets the consumed counter. Disabled by default; the counter saturates
 * at the requested sample count.
 */
static int perf_frames;
static atomic_t perf_used = ATOMIC_INIT(0);
static int perf_set(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_int(val, kp);

	if (!ret)
		atomic_set(&perf_used, 0);
	return ret;
}
static const struct kernel_param_ops perf_ops = {
	.set = perf_set, .get = param_get_int,
};
module_param_cb(perf_frames, &perf_ops, &perf_frames, 0644);
MODULE_PARM_DESC(perf_frames, "trace ktime splits for the next N delivered frames");
static bool perf_sample(void)
{
	int limit = READ_ONCE(perf_frames);

	return limit > 0 && atomic_read(&perf_used) < limit &&
	       atomic_inc_return(&perf_used) <= limit;
}

struct vdec_ctx {
	struct list_head list;
	struct v4l2_fh fh;
	struct v4l2_ctrl_handler controls;
	struct vdec_dev *dev;
	struct mtk_vcp_vdec *decoder;
	struct v4l2_pix_format_mplane src_fmt, dst_fmt;
	u32 codec_id;
	struct vcp_vdec_picture pic;
	struct mtk_vcp_mem bs;
	void *bs_snapshot;
	struct vdec_surface surfaces[DEC_SURFACES];
	struct vdec_pending pending[DEC_SURFACES];
	u32 pool_count, pending_read, pending_count, sequence, source_sequence;
	u64 next_cookie, source_cookie;
	u32 header_changed; /* saved across an interrupted header release wait */
	u32 operation_rate; /* client's declared decode rate, 0 = no hint */
	bool direct_capture; /* CAPTURE holds the firmware's tiled frame buffer */
	bool direct_logged; /* frame-buffer mapping reported once per session */
	struct work_struct work;
	/* Only one linear conversion may be outstanding per context. */
	struct work_struct convert_work;
	struct vdec_surface *converting;
	struct vb2_v4l2_buffer *convert_dst;
	u64 convert_ready_ns;
	wait_queue_head_t wait;
	atomic_t notification;
	bool booted, initialized, header, stopping, failed, orphan, released;
	bool source_done, draining, drained;
	bool eos_sent; /* end-of-stream published for the current drain */
	bool submitted;   /* head OUTPUT buffer handed to firmware, release pending */
	bool last_pending; /* previous capture sequence still needs its LAST marker */
	bool wait_capture; /* new sequence waits for the client to restart CAPTURE */
	u32 bs_bytes; /* length of the access unit in bs_snapshot */
	/* Codec configuration (SPS/PPS) arriving as its own access unit. The
	 * firmware only starts producing pictures when the parameter sets come
	 * with the first picture, so they are replayed in front of it.
	 */
	u8 sps_pps[8192];
	u32 sps_pps_len;
	/* The header pass of a codec whose firmware pairs a frame buffer with
	 * every START has to name one, even though the geometry is not known
	 * yet.  A small internal surface stands in for it.
	 */
	bool probe_done;
	struct vdec_surface probe;
	u64 probe_cookie;
	/* The firmware announces the geometry of every session's first picture,
	 * even when it is the geometry the session was rebuilt for.  The flag
	 * records that the picture was already parsed, so the announcement is
	 * not mistaken for a new midstream resolution change.
	 */
	bool primed;
	u32 prev_dst_size[2], prev_dst_planes; /* CAPTURE geometry before the change */
};

static struct vdec_ctx *file_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct vdec_ctx, fh);
}

/* Session and queue tracing is opt-in through dynamic debug. */
#define VCPDBG(fmt, ...) pr_debug("VCPDBG:%s: " fmt, __func__, ##__VA_ARGS__)

static void vdec_state(struct vdec_ctx *c, const char *tag)
{
	struct v4l2_m2m_ctx *m = c->fh.m2m_ctx;

	if (!m) {
		VCPDBG("state %s: no m2m context\n", tag);
		return;
	}
	VCPDBG("state %s: hdr=%d boot=%d init=%d stop=%d fail=%d orph=%d done=%d drn=%d drnd=%d sub=%d lastp=%d waitcap=%d pool=%u pend=%u rd=%u seq=%u sseq=%u srcq=%u dstq=%u stopd=%d dst=%ux%u pic=%ux%u stride=%u/%u\n",
	       tag, c->header, c->booted, c->initialized, c->stopping,
	       c->failed, c->orphan, c->source_done, c->draining, c->drained,
	       c->submitted, c->last_pending, c->wait_capture, c->pool_count,
	       c->pending_count, c->pending_read, c->sequence, c->source_sequence,
	       v4l2_m2m_num_src_bufs_ready(m), v4l2_m2m_num_dst_bufs_ready(m),
	       v4l2_m2m_has_stopped(m), c->dst_fmt.width, c->dst_fmt.height,
	       c->pic.width, c->pic.height, c->pic.stride, c->pic.buffer_height);
}
static bool is_output(enum v4l2_buf_type type)
{
	return type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
}
static bool valid_type(enum v4l2_buf_type type)
{
	return is_output(type) || type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
}
static struct v4l2_pix_format_mplane *queue_format(struct vdec_ctx *c, enum v4l2_buf_type type)
{
	return is_output(type) ? &c->src_fmt : &c->dst_fmt;
}

static int codec_power(void *priv, unsigned int core, bool on)
{
	struct vdec_ctx *c = priv;

	return mtk_vcp_vdec_hw_power(c->dev->hw, core, on);
}
static int codec_wait(void *priv, unsigned int core)
{
	struct vdec_ctx *c = priv;

	return mtk_vcp_vdec_hw_wait(c->dev->hw, core);
}
static int codec_alloc(void *priv, u32 type, size_t size, struct mtk_vcp_mem *mem)
{
	struct vdec_ctx *c = priv;

	return mtk_vcp_vdec_hw_alloc(c->dev->hw, type, size, mem);
}
static void codec_free(void *priv, u32 type, struct mtk_vcp_mem *mem)
{
	struct vdec_ctx *c = priv;

	mtk_vcp_vdec_hw_free(c->dev->hw, type, mem);
}
static void codec_notify(void *priv)
{
	struct vdec_ctx *c = priv;

	atomic_inc(&c->notification);
	wake_up(&c->wait);
}
static const struct mtk_vcp_vdec_ops codec_ops = {
	.power = codec_power, .wait_irq = codec_wait,
	.alloc = codec_alloc, .free = codec_free, .notify = codec_notify,
};

static int session_teardown(struct vdec_ctx *c);
static u32 capture_stride(const struct vdec_ctx *c);

/* Ask the firmware which formats it can decode and refuse a session whose
 * negotiated format is not among them. A stream the firmware cannot handle
 * makes it stop answering and resets the VCP core, so the mismatch has to
 * fail the session here instead of reaching the decoder.
 */
static int vdec_check_caps(struct vdec_ctx *c)
{
	const struct vdec_codec *k = vdec_codec_by_fourcc(c->src_fmt.pixelformat);
	struct vcp_vdec_cap_framesize *sizes;
	struct vcp_vdec_cap_format *fmts;
	bool found = false;
	int ret, i;

	if (!k)
		return -EINVAL;
	fmts = kzalloc(sizeof(*fmts) * VCP_VDEC_CAPS, GFP_KERNEL);
	sizes = kzalloc(sizeof(*sizes) * VCP_VDEC_CAPS, GFP_KERNEL);
	if (!fmts || !sizes) {
		ret = -ENOMEM;
		goto out;
	}
	ret = mtk_vcp_vdec_query_cap(c->decoder, VCP_VDEC_CAP_SUPPORTED_FORMATS,
				     fmts, sizeof(*fmts) * VCP_VDEC_CAPS);
	if (ret) {
		/* An unknown capability table cannot safely authorize a codec. */
		dev_err(c->dev->dev, "VDEC format query failed: %d\n", ret);
		goto out;
	}
	for (i = 0; i < VCP_VDEC_CAPS && le32_to_cpu(fmts[i].fourcc); i++) {
		u32 fourcc = le32_to_cpu(fmts[i].fourcc);

		if (vdec_caps_dump)
			dev_info(c->dev->dev,
				 "VDEC cap fmt[%d]: fourcc=%p4cc type=%u planes=%u\n", i,
				 &fourcc, le32_to_cpu(fmts[i].type),
				 le32_to_cpu(fmts[i].num_planes));
		if (fourcc == k->vcp_fourcc)
			found = true;
	}
	if (!found) {
		dev_err(c->dev->dev,
			"VDEC format %p4cc is not in the firmware format table\n",
			&k->fourcc);
		ret = -EINVAL;
		goto out;
	}
	ret = mtk_vcp_vdec_query_cap(c->decoder, VCP_VDEC_CAP_FRAME_SIZES, sizes,
				     sizeof(*sizes) * VCP_VDEC_CAPS);
	if (ret) {
		dev_err(c->dev->dev, "VDEC frame size query failed: %d\n", ret);
		goto out;
	}
	for (i = 0; i < VCP_VDEC_CAPS && vdec_caps_dump &&
	     le32_to_cpu(sizes[i].fourcc); i++)
		dev_info(c->dev->dev,
			 "VDEC cap size[%d]: fourcc=%p4cc profile=%u level=%u %ux%u..%ux%u step %ux%u\n",
			 i, &sizes[i].fourcc, le32_to_cpu(sizes[i].profile),
			 le32_to_cpu(sizes[i].level),
			 le32_to_cpu(sizes[i].stepwise.min_width),
			 le32_to_cpu(sizes[i].stepwise.min_height),
			 le32_to_cpu(sizes[i].stepwise.max_width),
			 le32_to_cpu(sizes[i].stepwise.max_height),
			 le32_to_cpu(sizes[i].stepwise.step_width),
			 le32_to_cpu(sizes[i].stepwise.step_height));
out:
	kfree(fmts);
	kfree(sizes);
	return ret;
}

static int session_claim(struct vdec_ctx *c)
{
	int ret;

	/* Re-entrant: the bridge re-claims the same context on every STOP/START
	 * or STREAMON cycle. Adding the same list node twice corrupts the list,
	 * and a second VCP reference would leak the boot count, so an already
	 * claimed context is a no-op. Several *different* sessions still share
	 * the VCP; the list tracks them for recovery and system suspend.
	 */
	if (!list_empty(&c->list))
		return 0;
	ret = mtk_vcp_claim(c->dev->vcp, c);
	if (ret)
		return ret;
	list_add_tail(&c->list, &c->dev->ctx_list);
	return 0;
}

static void session_release(struct vdec_ctx *c)
{
	if (list_empty(&c->list))
		return;
	list_del_init(&c->list);
	mtk_vcp_release(c->dev->vcp, c);
}

static int session_boot(struct vdec_ctx *c)
{
	int ret;

	/* Device ownership is already held by the caller. */
	if (c->decoder)
		return 0;
	VCPDBG("boot: creating session, vcp offline=%d\n",
	       mtk_vcp_is_offline(c->dev->vcp));
	c->decoder = mtk_vcp_vdec_create(c->dev->engine, &codec_ops, c);
	if (IS_ERR(c->decoder)) {
		ret = PTR_ERR(c->decoder);
		c->decoder = NULL;
		session_release(c);
		VCPDBG("boot: decoder create failed: %d\n", ret);
		return ret;
	}
	VCPDBG("boot: decoder created\n");
	ret = mtk_vcp_boot(c->dev->vcp);
	if (ret) {
		dev_info(c->dev->dev, "session boot failed: %d\n", ret);
		VCPDBG("boot: vcp boot failed: %d, offline=%d\n", ret,
		       mtk_vcp_is_offline(c->dev->vcp));
		goto rollback;
	}
	c->booted = true;
	VCPDBG("boot: vcp running, offline=%d\n",
	       mtk_vcp_is_offline(c->dev->vcp));
	/* The firmware probes the codec of the session during INIT, so the id
	 * the CHECK_CODEC_ID handshake expects has to be set first.
	 */
	ret = mtk_vcp_vdec_set_codec(c->decoder, c->codec_id);
	if (ret) {
		dev_info(c->dev->dev, "session codec %#x rejected: %d\n",
			 c->codec_id, ret);
		goto rollback;
	}
	ret = mtk_vcp_vdec_init(c->decoder);
	if (ret) {
		dev_info(c->dev->dev, "session init failed: %d\n", ret);
		VCPDBG("boot: vdec init failed: %d\n", ret);
		goto rollback;
	}
	c->initialized = true;
	ret = vdec_check_caps(c);
	if (ret)
		goto rollback;
	c->bs.size = c->src_fmt.plane_fmt[0].sizeimage;
	c->bs_snapshot = kvmalloc(c->bs.size, GFP_KERNEL);
	if (!c->bs_snapshot) {
		ret = -ENOMEM;
		goto rollback;
	}
	c->bs.cpu = dma_alloc_coherent(c->dev->bs_dev, c->bs.size, &c->bs.dma, GFP_KERNEL);
	VCPDBG("boot: bitstream mapping size=%zu cpu=%px dma=%pad\n",
	       c->bs.size, c->bs.cpu, &c->bs.dma);
	if (c->bs.cpu) {
		vdec_state(c, "booted");
		return 0;
	}
	ret = -ENOMEM;
rollback:
	/* A session without a usable bitstream mapping, or with a format the
	 * firmware does not decode, must not be left half initialized: a later
	 * CAPTURE restart would otherwise reuse it.
	 */
	{
		int err = session_teardown(c);

		if (err)
			return err;
		session_release(c);
	}
	VCPDBG("boot: rolled back, ret=%d\n", ret);
	return ret;
}

static int session_start(struct vdec_ctx *c)
{
	if (c->orphan || READ_ONCE(c->failed))
		return -EIO;
	/* A retained session is only usable once firmware and bitstream DMA
	 * both exist.
	 */
	if (c->decoder) {
		VCPDBG("start: retained session init=%d bs=%px\n",
		       c->initialized, c->bs.cpu);
		return c->initialized && c->bs.cpu ? 0 : -EIO;
	}
	/* OUTPUT normally reserved the engine; keep the worker check idempotent. */
	{
		int ret = session_claim(c);

		if (ret)
			return ret;
	}
	return session_boot(c);
}

/* Direct capture keeps CAPTURE buffers that are no longer on the m2m ready
 * list, because they are the firmware's frame buffers. Any path that ends the
 * session has to take them back or vb2 refuses to release the queue.
 */
static unsigned int release_direct_slots(struct vdec_ctx *c)
{
	unsigned int i, dropped = 0;

	if (!c->direct_capture)
		return 0;
	for (i = 0; i < c->pool_count; i++) {
		struct vdec_surface *s = &c->surfaces[i];

		if (!s->vb)
			continue;
		v4l2_m2m_buf_done(s->vb, VB2_BUF_STATE_ERROR);
		s->vb = NULL;
		s->queued = false;
		s->pending = false;
		/* The slot is free again for the next stream to fill. A firmware
		 * session that outlives the capture restart still holds the old
		 * cookie; its release is dropped when it arrives.
		 */
		s->cookie = 0;
		s->free = true;
		dropped++;
	}
	c->pending_count = 0;
	c->pending_read = 0;
	return dropped;
}

/* Tears down firmware, VCP, hardware and DMA, but keeps device ownership
 * so the caller can immediately boot a replacement session.
 */
static int session_teardown(struct vdec_ctx *c)
{
	int ret = 0, stopped, i;

	flush_work(&c->convert_work);
	release_direct_slots(c);
	if (!c->decoder)
		return 0;
	VCPDBG("teardown: init=%d boot=%d orphan=%d\n", c->initialized,
	       c->booted, c->orphan);
	/* Before sequence parsing, service2 has no frame queue. Sending its
	 * null FRAME_BUFFER flush at that point crashes xaga firmware. Stop
	 * the VCP and use the reset cleanup path for such partial sessions.
	 */
	if (c->initialized && c->booted && c->header)
		ret = mtk_vcp_vdec_deinit(c->decoder);
	else
		ret = -EIO;
	if (!ret)
		c->initialized = false;
	stopped = c->booted ? mtk_vcp_shutdown(c->dev->vcp) : 0;
	/* A successful shutdown consumes our reference even if later hardware
	 * cleanup fails, or another codec keeps the VCP online.
	 */
	if (!stopped)
		c->booted = false;
	/* hw_stop() powers down the shared VDEC block and recovers its engines,
	 * so only the last session on the VCP may run it. While another session
	 * keeps the VCP up, this one retires only its own firmware instance.
	 */
	if (stopped || (ret && !mtk_vcp_is_offline(c->dev->vcp)) ||
	    (mtk_vcp_is_offline(c->dev->vcp) &&
	     mtk_vcp_vdec_hw_stop(c->dev->hw))) {
		VCPDBG("teardown: retain (deinit=%d shutdown=%d offline=%d)\n",
		       ret, stopped, mtk_vcp_is_offline(c->dev->vcp));
		goto retain;
	}
	stopped = mtk_vcp_vdec_destroy(c->decoder, !!ret);
	if (stopped) {
		VCPDBG("teardown: destroy failed: %d\n", stopped);
		goto retain;
	}
	c->decoder = NULL;
	c->booted = false;
	c->initialized = false;
	if (c->bs.cpu)
		dma_free_coherent(c->dev->bs_dev, c->bs.size, c->bs.cpu, c->bs.dma);
	memset(&c->bs, 0, sizeof(c->bs));
	kvfree(c->bs_snapshot);
	c->bs_snapshot = NULL;
	for (i = 0; i < DEC_SURFACES; i++) {
		struct vdec_surface *s = &c->surfaces[i];

		if (s->plane[0].cpu)
			dma_vunmap_noncontiguous(c->dev->dev, s->plane[0].cpu);
		if (s->sgt)
			dma_free_noncontiguous(c->dev->dev, s->plane[0].size,
					       s->sgt, DMA_BIDIRECTIONAL);
	}
	if (c->probe.sgt) {
		dma_free_noncontiguous(c->dev->dev, c->probe.plane[0].size,
				       c->probe.sgt, DMA_BIDIRECTIONAL);
		memset(&c->probe, 0, sizeof(c->probe));
	}
	c->probe_cookie = 0;
	c->probe_done = false;
	memset(c->surfaces, 0, sizeof(c->surfaces));
	c->pool_count = 0;
	c->pending_count = 0;
	c->pending_read = 0;
	if (c->orphan) {
		c->orphan = false;
		module_put(THIS_MODULE);
	}
	VCPDBG("teardown: complete\n");
	return 0;
retain:
	WRITE_ONCE(c->failed, true);
	if (!c->orphan) {
		c->orphan = true;
		__module_get(THIS_MODULE);
		dev_err(c->dev->dev, "decoder shutdown uncertain; retaining session and DMA\n");
	}
	return -EIO;
}

static int session_stop(struct vdec_ctx *c)
{
	int ret = session_teardown(c);

	VCPDBG("stop: teardown=%d\n", ret);
	if (ret)
		return ret;
	session_release(c);
	return 0;
}

/* The file is gone and its worker has finished. Retry only the recorded
 * cleanup; teardown still requires confirmed firmware and hardware stop.
 * Called under the video device mutex before creating another file context.
 */
static int recover_released_session(struct vdec_dev *d)
{
	struct vdec_ctx *c, *tmp;

	list_for_each_entry_safe(c, tmp, &d->ctx_list, list) {
		int ret;

		if (!c->released)
			continue;
		ret = session_stop(c);
		if (ret)
			return ret;
		kfree(c);
	}
	return 0;
}

static dma_addr_t plane_dma(const struct sg_table *sgt, size_t need);

/* Hand the firmware a capture buffer for the header pass.  Codecs whose frame
 * buffers it drives itself (HEVC reports input_driven = NON_INPUT_DRIVEN)
 * expect a frame with every START, including the one that only parses the
 * sequence header.  The client's buffers are still at the minimal geometry
 * here, which is enough: nothing is written into it before the resolution
 * change has been handled.
 */
static int probe_surface(struct vdec_ctx *c)
{
	struct vb2_v4l2_buffer *vb = v4l2_m2m_next_dst_buf(c->fh.m2m_ctx);
	struct sg_table *y, *uv;
	dma_addr_t dma_y, dma_uv;
	u32 width, height;

	if (vb && vb->vb2_buf.num_planes >= 2) {
		y = vb2_dma_sg_plane_desc(&vb->vb2_buf, 0);
		uv = vb2_dma_sg_plane_desc(&vb->vb2_buf, 1);
		if (!y || !uv)
			return -EINVAL;
		dma_y = plane_dma(y, vb2_plane_size(&vb->vb2_buf, 0));
		dma_uv = plane_dma(uv, vb2_plane_size(&vb->vb2_buf, 1));
		if (dma_y && dma_uv) {
			VCPDBG("probe: client buffer %u dma=%pad/%pad\n",
			       vb->vb2_buf.index, &dma_y, &dma_uv);
			goto queue;
		}
	}

	/* The client only queues capture buffers once it knows the stream
	 * geometry, so the header pass allocates a surface of its own.  It has
	 * to have the geometry the firmware is about to report, otherwise the
	 * START is rejected: the CAPTURE format already carries the client's
	 * picture size padded to the driver's 16x32 step.
	 */
	width = c->dst_fmt.width;
	height = c->dst_fmt.height;
	if (!width || !height)
		return -EINVAL;
	if (!c->probe.sgt || c->probe.plane[0].size != (size_t)width * height * 3 / 2) {
		if (c->probe.sgt) {
			dma_free_noncontiguous(c->dev->dev, c->probe.plane[0].size,
					       c->probe.sgt, DMA_BIDIRECTIONAL);
			memset(&c->probe, 0, sizeof(c->probe));
		}
		c->probe.plane[0].size = (size_t)width * height * 3 / 2;
		c->probe.sgt = dma_alloc_noncontiguous(c->dev->dev, c->probe.plane[0].size,
						       DMA_BIDIRECTIONAL, GFP_KERNEL, 0);
		if (!c->probe.sgt)
			return -ENOMEM;
		c->probe.plane[0].dma = sg_dma_address(c->probe.sgt->sgl);
	}
	dma_y = c->probe.plane[0].dma;
	dma_uv = dma_y + (dma_addr_t)width * height;
	VCPDBG("probe: internal %ux%u surface dma=%pad/%pad\n", width, height, &dma_y,
	       &dma_uv);

queue:
	c->probe_cookie = ++c->next_cookie;
	return mtk_vcp_vdec_frame(c->decoder, c->probe_cookie, 0, dma_y, dma_uv);
}

static int collect_events(struct vdec_ctx *c)
{
	struct vcp_vdec_event event;
	int ret;
	unsigned int i;

	/* The firmware publishes finished pictures in its display ring instead
	 * of an IPI when it drives the frame buffers, so poll it before
	 * draining the event list.
	 */
	if (c->decoder) {
		ret = mtk_vcp_vdec_collect(c->decoder);
		if (ret) {
			VCPDBG("events: ring poll failed: %d\n", ret);
			return ret;
		}
	}

	while (!(ret = mtk_vcp_vdec_event(c->decoder, &event))) {
		VCPDBG("event: type=%d cookie=%#llx source_cookie=%#llx\n",
		       event.type, event.cookie, c->source_cookie);
		if (direct_dbg)
			pr_info("VCPDR: event type=%d cookie=%#llx src=%#llx pend=%u\n",
				event.type, event.cookie, c->source_cookie,
				c->pending_count);
		if (event.cookie == c->probe_cookie && c->probe_cookie) {
			VCPDBG("event: probe frame released\n");
			continue;
		}
		if (event.type == VCP_VDEC_FREE_BITSTREAM) {
			if (event.cookie != c->source_cookie) {
				/* An OUTPUT STREAMOFF (a seek) tears the session
				 * down while the firmware may still release the
				 * access unit it was decoding.  That release
				 * belongs to a cookie nobody waits for any more;
				 * treating it as a protocol error failed every
				 * playback that seeked.
				 */
				VCPDBG("event: stale FREE_BITSTREAM cookie %#llx (current %#llx)\n",
				       event.cookie, c->source_cookie);
				continue;
			}
			c->source_done = true;
			continue;
		}
		for (i = 0; i < c->pool_count; i++)
			if (c->surfaces[i].cookie == event.cookie)
				break;
		if (i == c->pool_count) {
			if (direct_dbg) {
				unsigned int k;

				pr_info("VCPDR: unknown cookie %#llx type=%d pool=%u pending=%u\n",
					event.cookie, event.type, c->pool_count,
					c->pending_count);
				for (k = 0; k < c->pool_count && k < 24; k++)
					pr_info("VCPDR:  slot %u cookie %#llx vb=%d q=%d free=%d pend=%d\n",
						k, c->surfaces[k].cookie,
						!!c->surfaces[k].vb,
						c->surfaces[k].queued,
						c->surfaces[k].free,
						c->surfaces[k].pending);
			}
			/* A capture restart or an OUTPUT STREAMOFF can leave
			 * the firmware still holding a cookie the driver has
			 * already reclaimed.  Releasing something nobody owns
			 * any more is not a protocol error.
			 */
			VCPDBG("event: stale cookie %#llx type=%d, pool=%u\n",
			       event.cookie, event.type, c->pool_count);
			continue;
		}
		if (event.type == VCP_VDEC_FREE_FRAME) {
			c->surfaces[i].free = true;
			continue;
		}
		if (c->pending_count == DEC_SURFACES || c->surfaces[i].pending) {
			VCPDBG("event: overflow, pending=%u surface=%u\n",
			       c->pending_count, i);
			return -EOVERFLOW;
		}
		/* DISPLAY carries the timestamp of this picture, after firmware
		 * reordering. A submission FIFO attaches a future reference's PTS
		 * to a B picture. Preserve zero, duplicates and discontinuities:
		 * timestamps are caller metadata, not a sort key or a clock.
		 */
		u64 timestamp = event.timestamp;

		c->surfaces[i].pending = true;
		c->pending[(c->pending_read + c->pending_count++) % DEC_SURFACES] =
			(struct vdec_pending){ .surface = i, .timestamp = timestamp,
						.fw_done_ns = ktime_get_ns() };
		VCPDBG("event: display surface=%u pending=%u ts=%llu\n", i,
		       c->pending_count, timestamp);
	}
	if (ret != -EAGAIN)
		VCPDBG("events: stopped with %d\n", ret);
	return ret == -EAGAIN ? 0 : ret;
}

/* MM21: 16x32 luma tiles and 16x16 interleaved chroma tiles in raster order.
 * MT2T luma: the same 16x32 grid at 10 bits per sample. Each 16x4 slab
 * stores 16 LSB bytes then 64 MSB bytes; LSB byte k packs samples
 * four vertical samples at bits 1:0 through 7:6; MSBs are row-major.
 * Thus MSB index is row * 16 + col, but LSB pair is col * 4 + row.
 * MT2T chroma: U and V share one grid of 8x4 row-major groups. Group
 * (gx, gy) covers columns 8 * (gx / 4)..+7 and rows 16 * gy + 4 * (gx % 4)
 * ..+3 with the same geometry for U and V. Each 80-byte group stores 8
 * U LSB bytes interleaved with 8 V LSB bytes ([U0 V0 U1 V1 ...]), then
 * 32 U MSB bytes interleaved with 32 V MSB bytes; even bytes belong to U,
 * odd bytes to V. Cell (i, j) is MSB index j * 8 + i and LSB pair
 * k = i * 4 + j of its own plane (MSBs remain row-major).
 */
static void detile(void *destination, const void *source, u32 src_stride,
		   u32 dst_stride, u32 height, u32 tile_h)
{
	u32 x, y;

	for (y = 0; y < height; y++)
		for (x = 0; x < src_stride; x += 16) {
			u32 offset = (y / tile_h * (src_stride / 16) + x / 16) * tile_h * 16;

			memcpy(destination + y * dst_stride + x,
			       source + offset + y % tile_h * 16, 16);
		}
}

static void detile_10_chroma(__le16 *dst_uv, const u8 *source, u32 stride,
			       u32 buffer_height)
{
	u32 wc = stride / 2, hc = buffer_height / 2;
	u32 groups_per_row = wc / 2, slabs = hc / 16;
	u32 s, gx;

	for (s = 0; s < slabs; s++) {
		for (gx = 0; gx < groups_per_row; gx += 4) {
			u32 c0 = (gx / 4) * 8, r0 = s * 16;
			unsigned int p, j, i;

			if (c0 + 8 > wc || r0 + 16 > hc)
				continue;
			for (p = 0; p < 4; p++) {
				u8 group[80];
				u32 rr = r0 + p * 4;

				/* Unpack from cached stack memory, not repeated byte
				 * reads of the coherent firmware allocation.
				 */
				memcpy(group, source + (s * groups_per_row + gx + p) * 80,
				       sizeof(group));
				for (j = 0; j < 4; j++) {
					for (i = 0; i < 8; i++) {
						unsigned int k = j * 8 + i;
						unsigned int low = i * 4 + j;
						u32 u = (u32)group[16 + 2 * k] << 2 |
							((group[2 * (low / 4)] >>
							  (2 * (low % 4))) & 3);
						u32 v = (u32)group[17 + 2 * k] << 2 |
							((group[2 * (low / 4) + 1] >>
							  (2 * (low % 4))) & 3);
						__le16 *cell = dst_uv +
							(rr + j) * stride +
							(c0 + i) * 2;

						cell[0] = cpu_to_le16(u << 6);
						cell[1] = cpu_to_le16(v << 6);
					}
				}
			}
		}
	}
}

static void detile_10_plane(__le16 *destination, const u8 *source, u32 words,
			    u32 xstep, u32 grid_w, u32 grid_h)
{
	u32 tx, ty, y;

	for (ty = 0; ty < grid_h; ty += 32) {
		for (tx = 0; tx < grid_w; tx += 16) {
			const u8 *tile = source +
				((ty / 32 * (grid_w / 16) + tx / 16) * 32 * 16 * 10 / 8);

			for (y = 0; y < 32; y += 4) {
				u8 group[80];
				const u8 *lsb = group;
				const u8 *msb = lsb + 16;
				unsigned int r, x;

				memcpy(group, tile + (y / 4 * 80), sizeof(group));
				for (r = 0; r < 4; r++) {
					for (x = 0; x < 16; x++) {
						unsigned int k = r * 16 + x;
						u32 low = x * 4 + r;
						u32 value = (u32)msb[k] << 2 |
							((lsb[low / 4] >> (2 * (low % 4))) & 3);

						destination[(ty + y + r) * words +
							  (tx + x) * xstep] =
							cpu_to_le16(value << 6);
					}
				}
			}
		}
	}
}

/* A capture buffer can only receive the picture it was sized for. After a
 * midstream resolution change the queue still holds buffers of the previous
 * picture; writing the new one there runs past the end of the mapping.
 */
static bool capture_fits(const struct vdec_ctx *c, struct vb2_v4l2_buffer *vb)
{
	size_t luma = c->pic.size[0], chroma = c->pic.size[1];

	/* Direct capture hands the firmware's own MM21/MT2T tiles straight to
	 * the client, so the buffer only has to hold the two tiled planes -
	 * there is no linear form to convert into.
	 */
	if (c->direct_capture)
		return vb2_plane_size(&vb->vb2_buf, 0) >= luma &&
		       vb2_plane_size(&vb->vb2_buf, 1) >= chroma;
	/* P010 output is larger than the MT2T tiles it is converted from. */
	if (c->pic.fourcc == V4L2_PIX_FMT_MT2T)
		return vb2_plane_size(&vb->vb2_buf, 0) >=
			(size_t)c->pic.stride * c->pic.buffer_height * 3;
	/* Linear output may have more row padding than the firmware tiles. */
	luma = (size_t)capture_stride(c) * c->pic.buffer_height;
	chroma = luma / 2;
	if (c->dst_fmt.num_planes == 1)
		return vb2_plane_size(&vb->vb2_buf, 0) >= luma + chroma;
	return vb2_plane_size(&vb->vb2_buf, 0) >= luma &&
	       vb2_plane_size(&vb->vb2_buf, 1) >= chroma;
}

/* CPU fallback CAPTURE is written by the detiler and read by DMA-BUF importers.
 * A persistent GPU/display mapping does not remap (or clean) each frame.
 * Transfer cache ownership around every CPU write, before publishing DONE.
 */
static int capture_sync(struct vb2_buffer *vb, bool for_cpu)
{
	unsigned int i;
	int ret = 0, err;

	for (i = 0; i < vb->num_planes; i++) {
		struct sg_table *sgt = vb2_dma_sg_plane_desc(vb, i);

		/* Imported allocations may need exporter-specific cache or vmap
		 * maintenance in addition to the attachment's DMA mapping.
		 */
		if (vb->memory == VB2_MEMORY_DMABUF) {
			struct dma_buf *dbuf = vb->planes[i].dbuf;

			if (for_cpu)
				err = dma_buf_begin_cpu_access(dbuf, DMA_BIDIRECTIONAL);
			else
				err = dma_buf_end_cpu_access(dbuf, DMA_BIDIRECTIONAL);
			if (err && for_cpu) {
				while (i--)
					dma_buf_end_cpu_access(vb->planes[i].dbuf,
							       DMA_BIDIRECTIONAL);
				return err;
			}
			if (!ret)
				ret = err;
			continue;
		}
		if (for_cpu)
			dma_sync_sgtable_for_cpu(vb->vb2_queue->dev, sgt,
						DMA_BIDIRECTIONAL);
		else
			dma_sync_sgtable_for_device(vb->vb2_queue->dev, sgt,
						   DMA_BIDIRECTIONAL);
	}
	return ret;
}

static void surface_cpu_access(struct vdec_ctx *c, struct vdec_surface *s)
{
	dma_sync_sgtable_for_cpu(c->dev->dev, s->sgt, DMA_BIDIRECTIONAL);
	invalidate_kernel_vmap_range(s->plane[0].cpu, s->plane[0].size);
}

/* Direct capture: the picture already sits in the buffer the firmware wrote,
 * so there is no tile walk to do - only the CAPTURE buffer to hand back.
 */
static int deliver_frames_direct(struct vdec_ctx *c)
{
	unsigned int delivered = 0;

	VCPDBG("deliver^: in pending=%u dstq=%u\n", c->pending_count,
	       v4l2_m2m_num_dst_bufs_ready(c->fh.m2m_ctx));
	while (c->pending_count) {
		struct vdec_pending *p = &c->pending[c->pending_read];
		struct vdec_surface *s = &c->surfaces[p->surface];
		struct vb2_v4l2_buffer *vb = s->vb;

		if (!vb || !capture_fits(c, vb)) {
			/* The client withdrew the buffer, or it was sized for a
			 * geometry that no longer applies: drop the picture.
			 */
			VCPDBG("deliver^: slot %u %s, dropping\n", p->surface,
			       vb ? "too small" : "has no buffer");
			if (vb) {
				s->vb = NULL;
				v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
			}
			s->pending = false;
			c->pending_read = (c->pending_read + 1) % DEC_SURFACES;
			c->pending_count--;
			continue;
		}
		/* The firmware wrote the tiles; the CPU never touched them, so
		 * an imported dma-buf only has to be handed on. A CPU mapping
		 * still needs the cache invalidated before userspace reads it.
		 */
		if (vb->vb2_buf.memory == VB2_MEMORY_MMAP)
			capture_sync(&vb->vb2_buf, true);
		vb->vb2_buf.timestamp = p->timestamp;
		vb->field = V4L2_FIELD_NONE;
		vb->sequence = c->sequence++;
		vb2_set_plane_payload(&vb->vb2_buf, 0, c->pic.size[0]);
		if (c->dst_fmt.num_planes > 1)
			vb2_set_plane_payload(&vb->vb2_buf, 1, c->pic.size[1]);
		s->vb = NULL;
		s->pending = false;
		c->pending_read = (c->pending_read + 1) % DEC_SURFACES;
		c->pending_count--;
		VCPDBG("deliver^: slot %u seq=%u left=%u\n", p->surface,
		       vb->sequence, c->pending_count);
		v4l2_m2m_buf_done(vb, VB2_BUF_STATE_DONE);
		delivered++;
	}
	if (direct_dbg && delivered)
		pr_info("VCPDR: delivered=%u pend=%u\n", delivered,
			c->pending_count);
	return 0;
}

static bool deliver_mml(struct vdec_ctx *c, struct vdec_surface *s, struct vb2_buffer *vb)
{
	struct mtk_mml_mm21_frame frame = {
		.src = { s->plane[0].dma, s->plane[1].dma },
		.width = c->pic.stride,
		.height = c->pic.buffer_height,
		.pitch = capture_stride(c),
		.fps = READ_ONCE(c->operation_rate),
	};
	size_t y = (size_t)frame.pitch * frame.height;
	size_t uv = y / 2, first = vb->num_planes == 1 ? y + uv : y;
	u64 start;

	if (!c->dev->mml || c->pic.fourcc != V4L2_PIX_FMT_MM21 ||
	    c->pic.size[0] < (size_t)frame.width * frame.height ||
	    c->pic.size[1] < (size_t)frame.width * frame.height / 2 ||
	    vb2_plane_size(vb, 0) < first)
		return false;
	frame.dst[0] = plane_dma(vb2_dma_sg_plane_desc(vb, 0), first);
	if (!frame.dst[0])
		return false;
	if (vb->num_planes == 1) {
		frame.dst[1] = frame.dst[0] + y;
	} else {
		if (vb2_plane_size(vb, 1) < uv)
			return false;
		frame.dst[1] = plane_dma(vb2_dma_sg_plane_desc(vb, 1), uv);
		if (!frame.dst[1])
			return false;
	}
	start = ktime_get_ns();
	if (mtk_mml_mm21_to_nv12(c->dev->mml, &frame))
		return false;
	if (perf_sample())
		pr_info("VCPERF seq=%u mml_us=%llu\n", to_vb2_v4l2_buffer(vb)->sequence,
			(ktime_get_ns() - start) / 1000);
	vb2_set_plane_payload(vb, 0, first);
	if (vb->num_planes == 2)
		vb2_set_plane_payload(vb, 1, uv);
	return true;
}

static int deliver_cpu(struct vdec_ctx *c, struct vdec_surface *s,
		       struct vb2_v4l2_buffer *vb, u64 ready_ns)
{
	int ret;

	ret = capture_sync(&vb->vb2_buf, true);
	if (ret)
		return ret;
	if (c->pic.fourcc == V4L2_PIX_FMT_MT2T) {
		/* 10-bit output as standard single-plane P010. Luma
		 * detiles from plane 0; U and V share plane 1 with one
		 * 8x4 row-major group per 80 bytes and land interleaved
		 * in the P010 chroma plane.
		 */
		__le16 *base = vb2_plane_vaddr(&vb->vb2_buf, 0);
		u32 stride = c->pic.stride, bh = c->pic.buffer_height;
		size_t y_words = (size_t)stride * bh;
		size_t total = (y_words + y_words / 2) * 2;

		if (!base || vb2_plane_size(&vb->vb2_buf, 0) < total) {
			capture_sync(&vb->vb2_buf, false);
			return -EFAULT;
		}
		surface_cpu_access(c, s);
		if (perf_sample()) {
			u64 t0 = ktime_get_ns(), t1, t2;

			detile_10_plane(base, s->plane[0].cpu, stride,
					1, stride, bh);
			t1 = ktime_get_ns();
			detile_10_chroma(base + y_words, s->plane[1].cpu,
					 stride, bh);
			t2 = ktime_get_ns();
			pr_info("VCPERF seq=%u ready_us=%llu y_us=%llu c_us=%llu\n",
				vb->sequence, (t0 - ready_ns) / 1000,
				(t1 - t0) / 1000, (t2 - t1) / 1000);
		} else {
			detile_10_plane(base, s->plane[0].cpu, stride,
					1, stride, bh);
			detile_10_chroma(base + y_words, s->plane[1].cpu,
					 stride, bh);
		}
		vb2_set_plane_payload(&vb->vb2_buf, 0, total);
	} else {
		u32 pitch = capture_stride(c), bh = c->pic.buffer_height;
		size_t ysize = (size_t)pitch * bh;
		bool single = vb->vb2_buf.num_planes == 1;
		void *y = vb2_plane_vaddr(&vb->vb2_buf, 0);
		void *uv = single && y ? y + ysize : NULL;
		bool trace = perf_sample();
		u64 t0 = 0, t1 = 0;

		if (!single)
			uv = vb2_plane_vaddr(&vb->vb2_buf, 1);
		if (!y || !uv) {
			capture_sync(&vb->vb2_buf, false);
			return -EFAULT;
		}
		surface_cpu_access(c, s);
		if (trace)
			t0 = ktime_get_ns();
		detile(y, s->plane[0].cpu, c->pic.stride, pitch, bh, 32);
		if (trace)
			t1 = ktime_get_ns();
		detile(uv, s->plane[1].cpu, c->pic.stride, pitch, bh / 2, 16);
		if (trace)
			pr_info("VCPERF seq=%u ready_us=%llu y_us=%llu c_us=%llu\n",
				vb->sequence, (t0 - ready_ns) / 1000,
				(t1 - t0) / 1000, (ktime_get_ns() - t1) / 1000);
		vb2_set_plane_payload(&vb->vb2_buf, 0, single ? ysize * 3 / 2 : ysize);
		if (!single)
			vb2_set_plane_payload(&vb->vb2_buf, 1, ysize / 2);
	}
	/* The firmware may still retain this picture as a reference. */
	dma_sync_sgtable_for_device(c->dev->dev, s->sgt, DMA_BIDIRECTIONAL);
	return capture_sync(&vb->vb2_buf, false);
}

/* The VCP can decode the next picture while MML reads this one. Keep
 * the private source out of the firmware free list until conversion finishes.
 * Only this worker completes the removed CAPTURE buffer.
 */
static void convert_work(struct work_struct *work)
{
	struct vdec_ctx *c = container_of(work, struct vdec_ctx, convert_work);
	struct vb2_v4l2_buffer *vb = c->convert_dst;
	struct vdec_surface *s = READ_ONCE(c->converting);
	int ret = 0;

	if (!deliver_mml(c, s, &vb->vb2_buf))
		ret = deliver_cpu(c, s, vb, c->convert_ready_ns);
	smp_store_release(&c->converting, NULL);
	v4l2_m2m_buf_done(vb, ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
}

static int deliver_frames(struct vdec_ctx *c)
{
	struct vb2_v4l2_buffer *vb;

	if (c->direct_capture)
		return deliver_frames_direct(c);
	VCPDBG("deliver: in pending=%u dstq=%u\n", c->pending_count,
	       v4l2_m2m_num_dst_bufs_ready(c->fh.m2m_ctx));
	while (c->pending_count && (vb = v4l2_m2m_next_dst_buf(c->fh.m2m_ctx))) {
		struct vdec_pending *p = &c->pending[c->pending_read];
		struct vdec_surface *s = &c->surfaces[p->surface];
		int ret;

		/* Preserve display order across the asynchronous and CPU paths. */
		flush_work(&c->convert_work);
		v4l2_m2m_dst_buf_remove(c->fh.m2m_ctx);
		if (!capture_fits(c, vb)) {
			v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
			continue;
		}
		vb->vb2_buf.timestamp = p->timestamp;
		vb->field = V4L2_FIELD_NONE;
		vb->sequence = c->sequence++;
		s->pending = false;
		c->pending_read = (c->pending_read + 1) % DEC_SURFACES;
		c->pending_count--;
		if (c->pic.fourcc == V4L2_PIX_FMT_MM21 && c->dev->mml &&
		    READ_ONCE(mml_detile)) {
			WRITE_ONCE(c->converting, s);
			c->convert_dst = vb;
			c->convert_ready_ns = p->fw_done_ns;
			queue_work(c->dev->convert_queue, &c->convert_work);
			continue;
		}
		ret = deliver_cpu(c, s, vb, p->fw_done_ns);
		v4l2_m2m_buf_done(vb, ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
		if (ret)
			return ret;
	}
	return 0;
}

/* The firmware writes a whole tiled frame at one address, so a CAPTURE plane
 * has to be a single contiguous device range even though vb2 allocated it as
 * scattered pages. dma-iommu normally hands back contiguous DMA addresses for
 * the whole mapping; verify that instead of assuming it, and report the layout
 * once so a failure is diagnosable from the console.
 */
static dma_addr_t plane_dma(const struct sg_table *sgt, size_t need)
{
	struct scatterlist *sg;
	dma_addr_t base = 0, expect = 0;
	size_t total = 0;
	int i;

	if (!sgt)
		return 0;
	for_each_sg(sgt->sgl, sg, sgt->nents, i) {
		dma_addr_t addr = sg_dma_address(sg);
		unsigned int len = sg_dma_len(sg);

		if (!i)
			base = addr;
		else if (addr != expect)
			return 0;
		expect = addr + len;
		total += len;
	}
	return total >= need ? base : 0;
}

/* Direct capture: hand the firmware one queued CAPTURE buffer as the target of
 * the next access unit. The NON_INPUT_DRIVEN protocol names a single frame
 * buffer per START, so one pending slot at a time is what the exchange wants;
 * keeping the slot busy is what the linear path's private pool used to do.
 */
static int queue_surfaces_direct(struct vdec_ctx *c)
{
	/* A few slots are deliberately left unused. The client hands its CAPTURE
	 * buffers over as frame buffers, so if all of them are absorbed there is
	 * none left in the driver's queue to carry the LAST marker when the
	 * stream drains - and the client is blocked waiting for exactly that.
	 */
	unsigned int limit = c->pool_count > 6 ? c->pool_count - 4 : c->pool_count;
	/* The firmware needs one frame buffer beyond its DPB as a write target:
	 * with exactly DPB surfaces absorbed it stops making progress and the
	 * whole session times out (-110), which then takes the VCP down. A
	 * client whose pool only just clears the "have >= dpb + 3" check - a
	 * 12-buffer ffmpeg readback session against dpb=8 - lands exactly on
	 * that edge. Give up part of the reserve rather than starve it, but
	 * always keep two slots back, one for the LAST marker at drain.
	 */
	unsigned int room = c->pool_count > 2 ? c->pool_count - 2 : c->pool_count;
	unsigned int i, absorbed = 0;

	if (limit < c->pic.dpb + 2 && room > limit)
		limit = room;

	for (i = 0; i < limit; i++) {
		struct vdec_surface *s = &c->surfaces[i];
		struct vb2_v4l2_buffer *vb;
		struct sg_table *y, *uv;
		dma_addr_t dma_y, dma_uv;
		int ret;

		if (s->vb || s->pending || !s->free)
			continue;
		vb = v4l2_m2m_next_dst_buf(c->fh.m2m_ctx);
		if (!vb)
			return 0;
		if (!capture_fits(c, vb)) {
			/* Left over from the previous geometry: hand it back so
			 * the client can replace it.
			 */
			v4l2_m2m_dst_buf_remove(c->fh.m2m_ctx);
			v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
			continue;
		}
		y = vb2_dma_sg_plane_desc(&vb->vb2_buf, 0);
		uv = vb2_dma_sg_plane_desc(&vb->vb2_buf, 1);
		if (!y || !uv)
			return -EINVAL;
		dma_y = plane_dma(y, c->pic.size[0]);
		dma_uv = plane_dma(uv, c->pic.size[1]);
		if (!dma_y || !dma_uv) {
			dev_err(c->dev->dev,
				"direct capture: plane not contiguous (y nents=%u uv nents=%u)\n",
				y->nents, uv->nents);
			return -EINVAL;
		}
		if (!c->direct_logged) {
			c->direct_logged = true;
			dev_info(c->dev->dev,
				 "direct frame buffer: y nents=%u dma=%pad len=%u need=%u, uv nents=%u dma=%pad len=%u need=%u\n",
				 y->nents, &dma_y, sg_dma_len(y->sgl),
				 c->pic.size[0], uv->nents, &dma_uv,
				 sg_dma_len(uv->sgl), c->pic.size[1]);
		}
		v4l2_m2m_dst_buf_remove(c->fh.m2m_ctx);
		s->vb = vb;
		s->free = false;
		s->cookie = ++c->next_cookie;
		ret = mtk_vcp_vdec_frame(c->decoder, s->cookie, i, dma_y, dma_uv);
		if (ret) {
			VCPDBG("surfaces^: slot %u failed: %d\n", i, ret);
			s->vb = NULL;
			s->free = true;
			s->cookie = 0;
			return ret;
		}
		s->queued = true;
		absorbed++;
		VCPDBG("surfaces^: slot %u buf %u cookie=%#llx\n", i,
		       vb->vb2_buf.index, s->cookie);
	}
	if (direct_dbg)
		pr_info("VCPDR: absorbed=%u seq=%u q=(%u,%u,%u,%u) pend=%u\n",
			absorbed, c->source_sequence,
			c->surfaces[0].queued, c->surfaces[1].queued,
			c->surfaces[0].free, c->surfaces[1].free,
			c->pending_count);
	return 0;
}

static int queue_surfaces(struct vdec_ctx *c)
{
	unsigned int i;
	int ret;

	if (c->direct_capture)
		return queue_surfaces_direct(c);
	for (i = 0; i < c->pool_count; i++) {
		struct vdec_surface *s = &c->surfaces[i];

		if (!s->free || s->pending || s == smp_load_acquire(&c->converting))
			continue;
		s->free = false;
		s->cookie = ++c->next_cookie;
		ret = mtk_vcp_vdec_frame(c->decoder, s->cookie, i,
					 s->plane[0].dma, s->plane[1].dma);
		if (ret) {
			VCPDBG("surfaces: queue frame %u failed: %d\n", i, ret);
			return ret;
		}
		VCPDBG("surfaces: queued %u cookie=%#llx\n", i, s->cookie);
	}
	return 0;
}

static bool surfaces_idle(struct vdec_ctx *c)
{
	unsigned int i;

	if (c->pending_count)
		return false;
	for (i = 0; i < c->pool_count; i++)
		if (!c->surfaces[i].free) {
			VCPDBG("surfaces_idle: %u of %u still owned by firmware\n", i,
			       c->pool_count);
			return false;
		}
	return true;
}

/* Ends the capture sequence that belongs to the previous resolution. The last
 * buffer handed to the client must carry V4L2_BUF_FLAG_LAST; it may be empty
 * and is therefore not tied to a firmware frame. When the client has no
 * capture buffer queued yet the marker is deferred until one arrives.
 */
static int finish_old_sequence(struct vdec_ctx *c)
{
	struct v4l2_m2m_ctx *m = c->fh.m2m_ctx;
	struct vb2_v4l2_buffer *dst = v4l2_m2m_dst_buf_remove(m);

	if (!dst) {
		c->last_pending = true;
		VCPDBG("last: no capture buffer available, deferring the LAST marker\n");
		return 0;
	}
	vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
	if (c->dst_fmt.num_planes > 1)
		vb2_set_plane_payload(&dst->vb2_buf, 1, 0);
	dst->sequence = c->sequence++;
	v4l2_m2m_last_buffer_done(m, dst);
	c->last_pending = false;
	return 0;
}

static int parse_headers(struct vdec_ctx *c, struct vb2_v4l2_buffer *src);

static int read_source(struct vdec_ctx *c, struct vb2_buffer *vb, void *snapshot);
static dma_addr_t plane_dma(const struct sg_table *sgt, size_t need);

/* Snapshot a queued OUTPUT buffer so its access unit can be inspected before
 * it reaches the firmware.
 */
static int snapshot_au(struct vdec_ctx *c, struct vb2_v4l2_buffer *src)
{
	struct vb2_plane *p = &src->vb2_buf.planes[0];
	u32 bytes = p->bytesused - p->data_offset;
	int ret;

	if (!c->bs_snapshot || !bytes || bytes > c->bs.size)
		return -EINVAL;
	ret = read_source(c, &src->vb2_buf, c->bs_snapshot);
	if (ret)
		return ret;
	c->bs_bytes = bytes;
	return 0;
}

/* Remember a configuration-only access unit so it can be replayed in front of
 * the next picture. H.264 parameter sets are tens of bytes; an HEVC
 * configuration packet (VPS/SPS/PPS and their extensions) reaches a few KB.
 */
static void cache_config_au(struct vdec_ctx *c)
{
	u32 room = sizeof(c->sps_pps) - c->sps_pps_len;

	if (!c->bs_bytes || c->bs_bytes > room) {
		VCPDBG("config: %u bytes do not fit the replay buffer\n",
		       c->bs_bytes);
		return;
	}
	memcpy(c->sps_pps + c->sps_pps_len, c->bs_snapshot, c->bs_bytes);
	c->sps_pps_len += c->bs_bytes;
	VCPDBG("config: cached %u bytes, total %u\n", c->bs_bytes, c->sps_pps_len);
}

/* True when the access unit in the snapshot carries at least one coded slice.
 * A configuration packet (SPS/PPS only, which is how the framework delivers
 * the codec configuration) describes the geometry but has nothing to decode:
 * the firmware parses it and then never releases the bitstream, so the header
 * pass has to consume it instead of waiting for a release.
 */
static bool au_has_slice(struct vdec_ctx *c)
{
	const u8 *p = c->bs_snapshot;
	size_t len = c->bs_bytes;
	size_t i;
	unsigned int type;

	if (!p || !len)
		return true;

	if (c->src_fmt.pixelformat != V4L2_PIX_FMT_H264 &&
	    c->src_fmt.pixelformat != V4L2_PIX_FMT_HEVC)
		/* The other codecs are handed whole frames by the container. */
		return true;

	for (i = 0; i + 3 < len; i++) {
		if (p[i] || p[i + 1] || p[i + 2] != 1)
			continue;
		if (c->src_fmt.pixelformat == V4L2_PIX_FMT_HEVC) {
			/* nal_unit_type is bits 1..6 of the two byte header. */
			type = (p[i + 3] >> 1) & 0x3f;
			if (type <= 31)
				return true;
		} else {
			type = p[i + 3] & 0x1f;
			if (type >= 1 && type <= 5)
				return true;
		}
		i += 2;
	}

	return false;
}

/* True when the CAPTURE queue has already been renegotiated to the geometry the
 * firmware just described.  The header pass publishes SOURCE_CHANGE before the
 * first picture of a sequence is decoded, so a client that stopped and
 * restarted CAPTURE after that event is already holding buffers of the new
 * sequence; a second restart would never come and the stream would stall.
 */
static bool capture_matches_picture(struct vdec_ctx *c)
{
	if (!c->pic.stride || !c->pic.buffer_height)
		return false;

	return c->dst_fmt.width == capture_stride(c) &&
	       c->dst_fmt.height == c->pic.buffer_height;
}

/* Midstream resolution change. The old pictures are drained and delivered, the
 * capture sequence that belongs to them is terminated with a LAST buffer, and
 * the session is rebuilt for the geometry the new sequence describes. The new
 * resolution is only decoded once the client restarts CAPTURE, as the stateful
 * decoder specification requires. Already-decoded but undelivered tail frames
 * may be lost if the application stopped queueing capture buffers.
 */
static int res_change_restart(struct vdec_ctx *c, struct vb2_v4l2_buffer *src)
{
	struct v4l2_m2m_ctx *m = c->fh.m2m_ctx;
	unsigned long deadline;
	int seq, ret;

	dev_info(c->dev->dev, "res_change: draining old resolution\n");
	vdec_state(c, "res_change/in");
	ret = mtk_vcp_vdec_reset(c->decoder, true);
	if (ret) {
		VCPDBG("res_change: drain reset failed: %d\n", ret);
		return ret;
	}
	/* The flush dropped the queued access unit inside firmware; its release
	 * is not delivered any more.
	 */
	c->submitted = false;
	c->source_done = false;
	/* Pull already-decoded references without waiting for resources that
	 * a drain never returns; the flush below reclaims those.
	 */
	deadline = jiffies + msecs_to_jiffies(500);
	seq = atomic_read(&c->notification);
	for (;;) {
		ret = collect_events(c);
		if (!ret)
			ret = deliver_frames(c);
		if (ret)
			return ret;
		if (READ_ONCE(c->stopping))
			return -ECANCELED;
		if (time_after_eq(jiffies, deadline))
			break;
		wait_event_timeout(c->wait,
				   atomic_read(&c->notification) != seq ||
				   READ_ONCE(c->stopping),
				   msecs_to_jiffies(20));
		seq = atomic_read(&c->notification);
	}
	/* Drain does not return unused queued resources; a flush reclaims
	 * them and drops the queued new-resolution access unit, which the
	 * next job resubmits through the header path.
	 */
	VCPDBG("res_change: drain done, pending=%u\n", c->pending_count);
	ret = mtk_vcp_vdec_reset(c->decoder, false);
	if (ret) {
		VCPDBG("res_change: flush reset failed: %d\n", ret);
		return ret;
	}
	deadline = jiffies + msecs_to_jiffies(2000);
	seq = atomic_read(&c->notification);
	for (;;) {
		ret = collect_events(c);
		if (!ret)
			ret = deliver_frames(c);
		if (ret)
			return ret;
		if (surfaces_idle(c))
			break;
		if (READ_ONCE(c->stopping))
			return -ECANCELED;
		if (time_after_eq(jiffies, deadline)) {
			VCPDBG("res_change: surfaces never went idle\n");
			return -ETIMEDOUT;
		}
		wait_event_timeout(c->wait,
				   atomic_read(&c->notification) != seq ||
				   READ_ONCE(c->stopping),
				   msecs_to_jiffies(20));
		seq = atomic_read(&c->notification);
	}
	VCPDBG("res_change: surfaces idle, rebuilding the session\n");
	ret = session_teardown(c);
	if (ret) {
		VCPDBG("res_change: teardown failed: %d\n", ret);
		return ret;
	}
	ret = session_boot(c);
	if (ret) {
		VCPDBG("res_change: session reboot failed: %d\n", ret);
		return ret;
	}
	dev_info(c->dev->dev, "res_change: session rebuilt\n");
	c->header = false;
	m->ignore_cap_streaming = true;
	/* Queries issued after the SOURCE_CHANGE event must describe the stream
	 * that follows it, so the new sequence is parsed before it is published.
	 */
	/* Remember what the capture queue is still sized for: the client may
	 * have to re-queue a buffer it allocated for that geometry before the
	 * deferred LAST marker of the old sequence can be handed out.
	 */
	c->prev_dst_planes = c->dst_fmt.num_planes;
	c->prev_dst_size[0] = c->dst_fmt.plane_fmt[0].sizeimage;
	c->prev_dst_size[1] = c->dst_fmt.plane_fmt[1].sizeimage;
	if (src) {
		ret = parse_headers(c, src);
		if (ret && ret != -EAGAIN) {
			VCPDBG("res_change: header reparse failed: %d\n", ret);
			return ret;
		}
	}
	c->primed = true;
	/* The new resolution is decoded once the client restarts CAPTURE, as the
	 * stateful decoder specification requires.  When CAPTURE is already
	 * sized for it - the client handled the SOURCE_CHANGE published by the
	 * header pass and re-queued buffers of the new sequence - there is no old
	 * capture sequence left to terminate and the stream simply continues.
	 */
	c->wait_capture = !capture_matches_picture(c);
	if (!c->wait_capture)
		c->last_pending = false;
	vdec_state(c, "res_change/out");
	if (!c->wait_capture)
		return 0;
	return finish_old_sequence(c);
}

static int allocate_surfaces(struct vdec_ctx *c)
{
	size_t bytes = (size_t)c->pic.size[0] + c->pic.size[1];
	unsigned int i;

	if (c->direct_capture) {
		struct vb2_queue *q = v4l2_m2m_get_vq(c->fh.m2m_ctx,
						     V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
		unsigned int have = q ? vb2_get_num_buffers(q) : 0;

		/* The reference frames now live in the client's buffers, so it
		 * has to have queued at least as many as the firmware holds. A
		 * client with more is fine: the surplus just stays queued.
		 */
		if (have < c->pic.dpb + 3) {
			dev_err(c->dev->dev,
				"direct capture needs %u buffers for dpb=%u, have %u\n",
				c->pic.dpb + 3, c->pic.dpb, have);
			return -EINVAL;
		}
		c->pool_count = min_t(unsigned int, have, DEC_SURFACES);
		for (i = 0; i < c->pool_count; i++) {
			struct vdec_surface *s = &c->surfaces[i];

			s->sgt = NULL;
			s->vb = NULL;
			s->cookie = 0;
			s->queued = false;
			s->free = true;
			s->pending = false;
		}
		dev_info(c->dev->dev,
			 "direct capture: %u slots for %u buffers, dpb=%u\n",
			 c->pool_count, have, c->pic.dpb);
		return 0;
	}

	c->pool_count = c->pic.dpb + 3;
	if (c->pool_count > DEC_SURFACES ||
	    (u64)c->pool_count * bytes > SZ_256M)
		return -E2BIG;
	for (i = 0; i < c->pool_count; i++) {
		struct vdec_surface *s = &c->surfaces[i];

		/* The IOMMU provides one contiguous device address, while the CPU
		 * gets cached pages for detiling. Firmware-owned work buffers keep
		 * their coherent allocations; only display surfaces use this path.
		 */
		s->plane[0].size = bytes;
		s->sgt = dma_alloc_noncontiguous(c->dev->dev, bytes,
						DMA_BIDIRECTIONAL, GFP_KERNEL, 0);
		if (!s->sgt)
			return -ENOMEM;
		s->plane[0].dma = sg_dma_address(s->sgt->sgl);
		if (s->plane[0].dma >= BIT_ULL(34) ||
		    bytes > BIT_ULL(34) - s->plane[0].dma)
			return -ERANGE;
		s->plane[0].cpu = dma_vmap_noncontiguous(c->dev->dev, bytes, s->sgt);
		if (!s->plane[0].cpu)
			return -ENOMEM;
		dma_sync_sgtable_for_cpu(c->dev->dev, s->sgt, DMA_BIDIRECTIONAL);
		memset(s->plane[0].cpu, 0, bytes);
		flush_kernel_vmap_range(s->plane[0].cpu, bytes);
		dma_sync_sgtable_for_device(c->dev->dev, s->sgt, DMA_BIDIRECTIONAL);
		s->plane[1].cpu = s->plane[0].cpu + c->pic.size[0];
		s->plane[1].dma = s->plane[0].dma + c->pic.size[0];
		s->plane[1].size = c->pic.size[1];
		s->free = true;
	}
	return 0;
}

/* Firmware tiles use the coded stride. Both MML and CPU conversion must
 * write linear rows at the negotiated 64-byte pitch (e.g. 864 -> 896).
 */
static u32 capture_stride(const struct vdec_ctx *c)
{
	return ALIGN(c->pic.stride, 64);
}

static void picture_format(struct vdec_ctx *c, struct v4l2_pix_format_mplane *f,
			   bool tiled)
{
	bool ten_bit = c->pic.fourcc == V4L2_PIX_FMT_MT2T;
	u32 stride = capture_stride(c);

	f->width = stride;
	f->height = c->pic.buffer_height;
	f->field = V4L2_FIELD_NONE;
	f->colorspace = c->src_fmt.colorspace;
	f->xfer_func = c->src_fmt.xfer_func;
	f->ycbcr_enc = c->src_fmt.ycbcr_enc;
	f->quantization = c->src_fmt.quantization;
	if (tiled) {
		f->pixelformat = ten_bit ? V4L2_PIX_FMT_MT2T : V4L2_PIX_FMT_MM21;
		f->num_planes = 2;
		f->plane_fmt[0].bytesperline = c->pic.stride;
		f->plane_fmt[1].bytesperline = c->pic.stride;
		f->plane_fmt[0].sizeimage = c->pic.size[0];
		f->plane_fmt[1].sizeimage = c->pic.size[1];
	} else if (ten_bit) {
		f->pixelformat = V4L2_PIX_FMT_P010;
		f->num_planes = 1;
		f->plane_fmt[0].bytesperline = stride * 2;
		f->plane_fmt[0].sizeimage =
			(size_t)stride * c->pic.buffer_height * 3;
	} else if (f->pixelformat == V4L2_PIX_FMT_NV12) {
		f->pixelformat = V4L2_PIX_FMT_NV12;
		f->num_planes = 1;
		f->plane_fmt[0].bytesperline = stride;
		f->plane_fmt[0].sizeimage =
			(size_t)stride * c->pic.buffer_height * 3 / 2;
	} else {
		f->pixelformat = V4L2_PIX_FMT_NV12M;
		f->num_planes = 2;
		f->plane_fmt[0].bytesperline = stride;
		f->plane_fmt[1].bytesperline = stride;
		f->plane_fmt[0].sizeimage = (size_t)stride * c->pic.buffer_height;
		f->plane_fmt[1].sizeimage =
			(size_t)stride * c->pic.buffer_height / 2;
	}
}

static void capture_format(struct vdec_ctx *c)
{
	picture_format(c, &c->dst_fmt, c->direct_capture);
}

/* vmalloc memops maps imported OUTPUT but does not acquire CPU ownership.
 * Queue-time inspection and the worker's private snapshot each need their own
 * read interval, including exporter cache maintenance and fence waiting.
 */
static int read_source(struct vdec_ctx *c, struct vb2_buffer *vb, void *snapshot)
{
	struct vb2_plane *p = &vb->planes[0];
	struct dma_buf *dbuf = vb->memory == VB2_MEMORY_DMABUF ? p->dbuf : NULL;
	const u8 *data;
	u32 bytes;
	int ret = 0, end_ret;

	if (p->data_offset > p->bytesused || p->bytesused > vb2_plane_size(vb, 0))
		return -EINVAL;
	bytes = p->bytesused - p->data_offset;
	if (bytes < (c->src_fmt.pixelformat == V4L2_PIX_FMT_VP9 ? 1 : 4))
		return -EINVAL;
	if (dbuf) {
		ret = dma_buf_begin_cpu_access(dbuf, DMA_FROM_DEVICE);
		if (ret)
			return ret;
	}
	data = vb2_plane_vaddr(vb, 0);
	if (!data)
		ret = -EINVAL;
	else if (snapshot)
		memcpy(snapshot, data + p->data_offset, bytes);
	else
		ret = vcp_vdec_bitstream_guard(c->src_fmt.pixelformat,
					       data + p->data_offset, bytes);
	if (dbuf) {
		end_ret = dma_buf_end_cpu_access(dbuf, DMA_FROM_DEVICE);
		if (!ret)
			ret = end_ret;
	}
	if (!ret && snapshot)
		ret = vcp_vdec_bitstream_guard(c->src_fmt.pixelformat, snapshot, bytes);
	return ret;
}

static int submit_source(struct vdec_ctx *c, struct vb2_v4l2_buffer *src, u32 *changed)
{
	struct vb2_plane *p = &src->vb2_buf.planes[0];
	u32 bytes = p->bytesused - p->data_offset;
	bool sample = c->header && READ_ONCE(perf_frames) > 0 &&
		c->source_sequence < READ_ONCE(perf_frames);
	u64 begin = sample ? ktime_get_ns() : 0, rpc;
	int ret;
	u64 fb_cookie = 0;

	/* Annex B needs a start code and NAL header; VP9 may carry a one-byte
	 * show_existing_frame. Both queue-time and DMA snapshot guards apply.
	 */
	if (!c->bs.cpu || !c->bs_snapshot || !bytes || bytes > c->bs.size ||
	    (bytes < 4 && c->src_fmt.pixelformat != V4L2_PIX_FMT_VP9))
		return -EINVAL;
	/* Validate a private cached snapshot, then publish those same bytes.
	 * No CPU reads from write-combined DMA memory, and userspace cannot
	 * change the SPS between validation and the final DMA copy.
	 */
	ret = read_source(c, &src->vb2_buf, c->bs_snapshot);
	if (ret)
		return ret;
	c->bs_bytes = bytes;
	if (c->sps_pps_len) {
		/* The firmware needs the parameter sets with the picture it is
		 * asked to decode, not only from the header pass.
		 */
		if (c->sps_pps_len + bytes > c->bs.size)
			return -EINVAL;
		memcpy(c->bs.cpu, c->sps_pps, c->sps_pps_len);
		memcpy(c->bs.cpu + c->sps_pps_len, c->bs_snapshot, bytes);
		c->bs_bytes = c->sps_pps_len + bytes;
		c->sps_pps_len = 0;
	} else {
		memcpy(c->bs.cpu, c->bs_snapshot, bytes);
	}
	c->source_cookie = ++c->next_cookie;
	c->source_done = false;
	VCPDBG("submit: bytes=%u offset=%u cookie=%#llx\n", bytes,
	       p->data_offset, c->source_cookie);
	dma_wmb();

	rpc = sample ? ktime_get_ns() : 0;
	ret = mtk_vcp_vdec_start(c->decoder, c->source_cookie, c->bs.dma,
				 c->bs_bytes, c->bs.size, src->vb2_buf.timestamp,
				 changed, &fb_cookie);
	/* The frame buffer this access unit named now belongs to the firmware;
	 * it comes back as a FREE_FRAME event. Match it by cookie: the IPC
	 * layer's slot numbering is its own, not this frontend's.
	 */
	if (!ret && c->direct_capture && fb_cookie) {
		unsigned int k;

		for (k = 0; k < c->pool_count; k++)
			if (c->surfaces[k].cookie == fb_cookie) {
				c->surfaces[k].queued = false;
				break;
			}
	}
	if (sample)
		pr_info("VCPERF submit=%u snapshot_us=%llu rpc_us=%llu\n",
			c->source_sequence, (rpc - begin) / 1000,
			(ktime_get_ns() - rpc) / 1000);
	return ret;
}

/* Keep the current cookie and DMA bytes until firmware releases the parse
 * input. CAPTURE STREAMOFF may interrupt this wait without ending the session;
 * submitted/header_changed let the next worker resume without another START.
 */
static int wait_header_source(struct vdec_ctx *c)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(5000);
	int ret;

	for (;;) {
		int seq = atomic_read(&c->notification);

		ret = collect_events(c);
		if (ret)
			return ret;
		if (READ_ONCE(c->stopping))
			return -ECANCELED;
		if (c->source_done)
			return 0;
		if (time_after_eq(jiffies, deadline))
			return -ETIMEDOUT;
		wait_event_timeout(c->wait, atomic_read(&c->notification) != seq ||
				   READ_ONCE(c->stopping), msecs_to_jiffies(20));
	}
}

/* Default decode rate for a picture the client declared no rate for.
 *
 * The request is a pixel rate, so it needs a frame rate, and this frontend
 * does not parse the stream's VUI. Without a hint the rate comes from here:
 * the vendor decoder's own default for this SoC - its max-op-rate-table in the
 * MT6895 device tree - with the 120 fps tier widened to cover this panel's
 * 2560x1600 and 3200x2000 modes, which the vendor table leaves at 60 because
 * it buckets them with 4K. Everything up to 1920x1088 provisions for 180 fps,
 * which is the 416 MHz step (measured fastest for 1080p; 594 MHz is *slower*
 * there because the per-frame costs dominate above it). Up to 3200x2000
 * provisions for 120, which saturates the 660 MHz step. 4K provisions for 60,
 * the 594 MHz step H.264 already lands on.
 *
 * A client that knows better - a high-refresh panel, playback above 1x, a
 * benchmark - overrides this through the operation-rate control, exactly as
 * the vendor decoder does: the table is consulted only while that control is
 * unset. Nothing here is a measurement of the stream; it is provisioning, and
 * the raising direction is the only one with evidence behind it.
 */
static const struct {
	u32 max_pixels;
	u32 fps;
} vdec_default_op_rate[] = {
	{ 2088960, 180 },	/* 1920x1088 */
	{ 6400000, 120 },	/* 3200x2000 and 2560x1600 */
	{ 8847360, 60 },	/* 3840x2304 / 4096x2160 */
	{ 35389440, 5 },
};

/* Never provision below the floor the port was measured with: 60 for H.264 and
 * 75 for HEVC/MT2T, the 1.25 complexity allowance the 4K steps were chosen
 * with.
 */
static u32 vdec_codec_floor_fps(const struct vdec_ctx *c)
{
	return (c->codec_id == VCP_VDEC_H265 ||
		c->pic.fourcc == V4L2_PIX_FMT_MT2T) ? 75 : 60;
}

/* The rate the OPP request falls back to when the client declared none. */
static u32 vdec_floor_fps(const struct vdec_ctx *c)
{
	u32 floor = vdec_codec_floor_fps(c);
	u64 area = (u64)c->pic.width * c->pic.height;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(vdec_default_op_rate); i++)
		if (area <= vdec_default_op_rate[i].max_pixels)
			return max(floor, vdec_default_op_rate[i].fps);
	return floor;
}

static u32 vdec_perf_fps(const struct vdec_ctx *c)
{
	unsigned long top = mtk_vcp_vdec_hw_top_hz(c->dev->hw);
	u32 floor = vdec_codec_floor_fps(c);
	u32 fps = c->operation_rate ? max(c->operation_rate, floor) :
				      vdec_floor_fps(c);
	u64 area = (u64)c->pic.width * c->pic.height;

	/* set_perf() matches W*H*fps against the OPP table, so a hint above the
	 * top step is rejected with -ERANGE and takes the whole session down.
	 * Saturate it at the top step instead: as much as the rail has is what
	 * the client was asking for, and refusing to play is strictly worse. A
	 * geometry that cannot fit even at the floor is left alone, so it still
	 * fails in set_perf exactly as it did before this control existed.
	 */
	if (top && area) {
		u64 fits = top / area;

		if (fps > fits && fits >= floor)
			fps = (u32)fits;
	}
	return fps;
}

static int vdec_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct vdec_ctx *c = container_of(ctrl->handler, struct vdec_ctx, controls);
	u32 width, height;
	int ret;

	switch (ctrl->id) {
	case V4L2_CID_MPEG_MTK_DECODE_OPERATION_RATE:
		WRITE_ONCE(c->operation_rate, ctrl->val);
		break;
	default:
		return 0;
	}

	/* Before the first header parse the geometry is not known yet and
	 * parse_headers() sizes the request from the stored value. Once the
	 * stream runs, the request has to be revised in place - and a rate the
	 * rail cannot serve has to fail here rather than be accepted and then
	 * silently decoded below it.
	 */
	if (!c->header)
		return 0;
	width = c->pic.width;
	height = c->pic.height;
	if (!width || !height)
		return 0;
	ret = mtk_vcp_vdec_hw_set_perf(c->dev->hw, width, height,
				       vdec_perf_fps(c));
	if (ret)
		dev_warn(c->dev->dev,
			 "operation rate %u: no step for %ux%u: %d\n",
			 c->operation_rate, width, height, ret);
	return ret;
}

static const struct v4l2_ctrl_ops vdec_ctrl_ops = {
	.s_ctrl = vdec_s_ctrl,
};

/* Hands the pending OUTPUT buffer to firmware for sequence parsing and
 * publishes the geometry it describes. Returns 0 once the picture is known,
 * -EAGAIN when the buffer did not carry a complete sequence, or a negative
 * error. The access unit itself is not consumed: the decode pass submits it
 * again.
 */
static int parse_headers(struct vdec_ctx *c, struct vb2_v4l2_buffer *src)
{
	const struct v4l2_event event = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	};
	int ret;
	u32 perf_fps;
	bool publish;

	if (!c->submitted) {
		ret = submit_source(c, src, &c->header_changed);
		if (ret) {
			dev_info(c->dev->dev, "header submit failed: %d\n", ret);
			return ret;
		}
		c->submitted = true;
	}
	ret = wait_header_source(c);
	if (ret)
		return ret;
	/* The parse pass is not the decode pass that follows it. */
	c->submitted = false;
	VCPDBG("parse: changed=%#x\n", c->header_changed);
	if (c->header_changed & (BIT(2) | BIT(3)))
		return -EPIPE;
	if (!(c->header_changed & BIT(0))) {
		VCPDBG("parse: no picture yet, need another access unit\n");
		return -EAGAIN;
	}
	ret = mtk_vcp_vdec_picture(c->decoder, &c->pic);
	VCPDBG("parse: picture %ux%u dpb=%u stride=%u bh=%u ret=%d\n",
	       c->pic.width, c->pic.height, c->pic.dpb, c->pic.stride,
	       c->pic.buffer_height, ret);
	/* The picture geometry is known from here on. H.264 carries its frame rate
	 * in the VUI, which this frontend does not parse, so the request falls
	 * back to the resolution default table (never below the codec floor)
	 * unless the client declared a rate through the operation-rate control;
	 * whether that workload has an operating point at all is decided by the
	 * DVFSRC table. The step is asked for before any capture buffer is
	 * published, so a stream the rail cannot serve fails the session instead
	 * of decoding at a step nobody was granted.
	 */
	if (!ret) {
		/* HEVC and MT2T/Main10 need the next multimedia step at 4K60.
		 * The plain pixel-rate request lands at 594 MHz because
		 * 3840*2160*60 is below that OPP; measured HEVC throughput there
		 * is only about 49 fps. vdec_codec_floor_fps() keeps that 1.25
		 * complexity allowance as its floor, and the resolution default
		 * table (or the client's declared rate) lifts the request above
		 * it.
		 */
		perf_fps = vdec_perf_fps(c);
		ret = mtk_vcp_vdec_hw_set_perf(c->dev->hw, c->pic.width,
					       c->pic.height, perf_fps);
		if (!ret && perf_fps > vdec_codec_floor_fps(c)) {
			u32 want = c->operation_rate ? c->operation_rate :
						      vdec_floor_fps(c);

			dev_info(c->dev->dev,
				 "%s %u -> %u fps for the %ux%u OPP request%s\n",
				 c->operation_rate ? "operation rate" : "default rate",
				 want, perf_fps, c->pic.width, c->pic.height,
				 perf_fps < want ? " (clamped to the top step)" : "");
		}
	}
	if (!ret)
		ret = allocate_surfaces(c);
	if (ret) {
		VCPDBG("parse: picture/perf/surfaces failed: %d\n", ret);
		return ret;
	}
	VCPDBG("parse: surfaces allocated, pool=%u\n", c->pool_count);
	{
		/* The client only has to renegotiate CAPTURE when the geometry
		 * actually moved. Republishing for a sequence the client has
		 * already handled makes a client that restarts CAPTURE on every
		 * SOURCE_CHANGE renegotiate forever - which the tiled path's
		 * session restart would otherwise provoke on each restart.
		 */
		struct v4l2_pix_format_mplane prev = c->dst_fmt;

		capture_format(c);
		publish = prev.pixelformat != c->dst_fmt.pixelformat ||
			  prev.width != c->dst_fmt.width ||
			  prev.height != c->dst_fmt.height ||
			  prev.num_planes != c->dst_fmt.num_planes ||
			  prev.plane_fmt[0].sizeimage !=
				  c->dst_fmt.plane_fmt[0].sizeimage;
	}
	c->header = true;
	c->fh.m2m_ctx->ignore_cap_streaming = false;
	if (publish)
		v4l2_event_queue_fh(&c->fh, &event);
	dev_info(c->dev->dev, "header parsed: %ux%u dpb=%u surfaces=%u\n",
		 c->pic.width, c->pic.height, c->pic.dpb, c->pool_count);
	return 0;
}

static void decode_work(struct work_struct *work)
{
	struct vdec_ctx *c = container_of(work, struct vdec_ctx, work);
	struct v4l2_m2m_ctx *m = c->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src;
	unsigned long deadline;
	u32 changed;
	int ret = 0;

	vdec_state(c, "work/in");
	if (READ_ONCE(c->stopping))
		goto finish;
	ret = session_start(c);
	if (ret) {
		VCPDBG("work: session_start failed: %d\n", ret);
		goto error;
	}
	VCPDBG("work: session ready\n");
	/* Direct capture: a CAPTURE STREAMOFF took the firmware session with it
	 * because the frame buffers were the client's. Rebuild the frame table
	 * from the geometry already parsed rather than re-parsing (which would
	 * publish another SOURCE_CHANGE for a change the client has handled).
	 */
	if (c->direct_capture && c->header && !c->pool_count) {
		ret = allocate_surfaces(c);
		if (ret) {
			VCPDBG("work: frame table rebuild failed: %d\n", ret);
			goto error;
		}
	}
	/* A resolution change ends the previous capture sequence before any frame
	 * of the new one is decoded; the marker may have been deferred until a
	 * capture buffer became available.
	 */
	if (READ_ONCE(c->last_pending)) {
		VCPDBG("work: deferred LAST marker, finishing the old sequence\n");
		ret = finish_old_sequence(c);
		if (ret)
			goto error;
		goto finish;
	}
	if (READ_ONCE(c->wait_capture)) {
		VCPDBG("work: waiting for the client to restart CAPTURE\n");
		goto finish;
	}
	src = v4l2_m2m_next_src_buf(m);
	if (!c->header) {
		if (!src) {
			VCPDBG("work: header pass, nothing queued on OUTPUT\n");
			goto finish;
		}
		/* HEVC firmware rejects a parameter-set-only access unit; it wants
		 * the sequence header and the first picture in one buffer, which
		 * is also how the VA-API clients feed it.
		 */
		if (c->codec_id == VCP_VDEC_H265) {
			ret = snapshot_au(c, src);
			if (ret) {
				VCPDBG("work: access unit snapshot failed: %d\n", ret);
				goto error;
			}
			if (!au_has_slice(c)) {
				VCPDBG("work: holding the sequence header for the first picture\n");
				cache_config_au(c);
				src = v4l2_m2m_src_buf_remove(m);
				v4l2_m2m_buf_done(src, VB2_BUF_STATE_DONE);
				goto finish;
			}
		}
		VCPDBG("work: header pass over output buffer %u\n", src->vb2_buf.index);
		if (c->codec_id == VCP_VDEC_H265 && !c->probe_done) {
			ret = probe_surface(c);
			if (!ret)
				c->probe_done = true;
			else
				VCPDBG("work: no probe frame for the header pass: %d\n", ret);
		}
		ret = parse_headers(c, src);
		if (ret == -ECANCELED)
			goto finish;
		if (ret == -EAGAIN) {
			/* Incomplete sequence headers are consumed before
			 * capture starts.
			 */
			VCPDBG("work: incomplete sequence, consuming the buffer\n");
			src = v4l2_m2m_src_buf_remove(m);
			v4l2_m2m_buf_done(src, VB2_BUF_STATE_DONE);
			ret = 0;
		}
		if (ret) {
			VCPDBG("work: header pass failed: %d\n", ret);
			goto error;
		}
		if (!au_has_slice(c)) {
			VCPDBG("work: configuration-only access unit, consuming it\n");
			cache_config_au(c);
			src = v4l2_m2m_src_buf_remove(m);
			v4l2_m2m_buf_done(src, VB2_BUF_STATE_DONE);
		}
		goto finish;
	}
	ret = collect_events(c);
	if (!ret)
		ret = deliver_frames(c);
	if (ret) {
		VCPDBG("work: event delivery failed: %d\n", ret);
		goto error;
	}
	if (src && !c->drained) {
		/* Codec configuration arrives as its own access unit (SPS and
		 * PPS one buffer each); neither carries a picture, so the
		 * firmware would reject it or hold it forever.
		 */
		ret = snapshot_au(c, src);
		if (ret) {
			VCPDBG("work: access unit snapshot failed: %d\n", ret);
			goto error;
		}
		if (!au_has_slice(c)) {
			VCPDBG("work: configuration-only access unit, consuming it\n");
			cache_config_au(c);
			src = v4l2_m2m_src_buf_remove(m);
			v4l2_m2m_buf_done(src, VB2_BUF_STATE_DONE);
			goto finish;
		}
		ret = queue_surfaces(c);
		if (ret) {
			VCPDBG("work: queueing surfaces failed: %d\n", ret);
			goto error;
		}
		if (!c->submitted) {
			/* An earlier job may have handed this buffer to firmware
			 * before STREAMOFF interrupted the wait for its release;
			 * resubmitting it would decode the access unit twice.
			 */
			ret = submit_source(c, src, &changed);
			if (ret) {
				VCPDBG("work: submit failed: %d\n", ret);
				goto error;
			}
			c->submitted = true;
			VCPDBG("work: submitted, changed=%#x\n", changed);
			if (changed & (BIT(2) | BIT(3))) {
				VCPDBG("work: firmware reports a stream error\n");
				ret = -EPIPE;
				goto error;
			}
			if (changed & BIT(0)) {
				if (READ_ONCE(c->primed)) {
					/* The session was just rebuilt for the
					 * geometry this picture describes: the
					 * firmware announces it again on the
					 * decode pass.  The surfaces are already
					 * sized for it, so keep decoding.
					 */
					WRITE_ONCE(c->primed, false);
					VCPDBG("work: geometry re-announced, continuing\n");
				} else {
					ret = res_change_restart(c, src);
					if (ret) {
						VCPDBG("work: resolution change failed: %d\n",
						       ret);
						goto error;
					}
					goto finish;
				}
			}
		}
		deadline = jiffies + msecs_to_jiffies(5000);
		while (!c->source_done) {
			int seq = atomic_read(&c->notification);

			ret = collect_events(c);
			if (!ret)
				ret = deliver_frames(c);
			if (ret) {
				VCPDBG("work: wait loop delivery failed: %d\n", ret);
				goto error;
			}
			if (c->source_done)
				break;
			if (READ_ONCE(c->stopping)) {
				VCPDBG("work: stopped while waiting for the bitstream\n");
				goto finish;
			}
			/* A drain (V4L2_DEC_CMD_STOP) can arrive while the firmware
			 * still holds this access unit: it is part of the reorder
			 * tail, so it only comes out once the firmware is flushed.
			 * The client is blocked waiting for exactly those frames
			 * (end of stream, or a seek that flushed the decoder), and
			 * the normal drain path below cannot run while a source
			 * buffer is still queued -- without this the two deadlock.
			 * Flush here and give the firmware a moment to release the
			 * bitstream before the shared release path hands it back.
			 */
			if (READ_ONCE(c->draining)) {
				unsigned long release;

				VCPDBG("work: drain with a held AU, flushing firmware\n");
				ret = mtk_vcp_vdec_reset(c->decoder, true);
				if (ret)
					goto error;
				ret = collect_events(c);
				if (!ret)
					ret = deliver_frames(c);
				if (ret)
					goto error;
				release = jiffies + msecs_to_jiffies(200);
				while (!c->source_done &&
				       time_before(jiffies, release)) {
					ret = collect_events(c);
					if (!ret)
						ret = deliver_frames(c);
					if (ret)
						goto error;
					if (c->source_done)
						break;
					wait_event_timeout(c->wait,
						atomic_read(&c->notification) != seq ||
						READ_ONCE(c->stopping),
						msecs_to_jiffies(10));
				}
				c->drained = true;
				break;
			}
			if (time_after_eq(jiffies, deadline)) {
				VCPDBG("work: timed out waiting for the bitstream release, submitted=%d notification=%d\n",
				       c->submitted, atomic_read(&c->notification));
				ret = -ETIMEDOUT;
				goto error;
			}
			wait_event_timeout(c->wait, atomic_read(&c->notification) != seq ||
						   READ_ONCE(c->stopping), msecs_to_jiffies(20));
		}
		c->submitted = false;
		src = v4l2_m2m_src_buf_remove(m);
		src->sequence = c->source_sequence++;
		v4l2_m2m_buf_done(src, VB2_BUF_STATE_DONE);
		VCPDBG("work: source done, seq=%u pending=%u\n", src->sequence,
		       c->pending_count);
	}
	if (c->draining && !c->drained && !v4l2_m2m_num_src_bufs_ready(m)) {
		VCPDBG("work: draining, flushing firmware\n");
		ret = mtk_vcp_vdec_reset(c->decoder, true);
		if (!ret)
			ret = collect_events(c);
		if (!ret)
			ret = deliver_frames(c);
		if (ret)
			goto error;
		c->drained = true;
		VCPDBG("work: drained, pending=%u\n", c->pending_count);
	}
	if (c->drained && !c->pending_count) {
		struct vb2_v4l2_buffer *dst = v4l2_m2m_dst_buf_remove(m);
		const struct v4l2_event event = { .type = V4L2_EVENT_EOS };

		flush_work(&c->convert_work);
		VCPDBG("work: drain complete, dst=%s\n", dst ? "available" : "none");
		if (dst) {
			vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
			if (c->dst_fmt.num_planes > 1)
				vb2_set_plane_payload(&dst->vb2_buf, 1, 0);
			dst->sequence = c->sequence++;
			v4l2_m2m_last_buffer_done(m, dst);
		} else {
			/* Direct capture drains with every CAPTURE buffer still
			 * in the client's hands, because those buffers are the
			 * firmware's frame buffers and were taken as they were
			 * queued. Waiting for one before publishing EOS deadlocks
			 * against a client that is waiting for exactly that
			 * event: tell it the stream ended, defer the LAST marker,
			 * and hand it out when the client queues a buffer.
			 */
			WRITE_ONCE(c->last_pending, true);
		}
		/* EOS is a property of the stream, not of the last buffer. */
		if (!c->eos_sent) {
			c->eos_sent = true;
			v4l2_event_queue_fh(&c->fh, &event);
		}
	}
	goto finish;
error:
	dev_err(c->dev->dev, "decode failed: %d\n", ret);
	vdec_state(c, "work/error");
	WRITE_ONCE(c->failed, true);
	vb2_queue_error(v4l2_m2m_get_src_vq(m));
	vb2_queue_error(v4l2_m2m_get_dst_vq(m));
finish:
	v4l2_m2m_job_finish(c->dev->m2m, m);
	VCPDBG("work: job finished\n");
}

static void device_run(void *priv)
{
	struct vdec_ctx *c = priv;

	vdec_state(c, "device_run");
	queue_work(c->dev->queue, &c->work);
}
/* Direct capture has no private pool, so a job is only worth scheduling when
 * the firmware already has a frame buffer named for it, or the client's
 * CAPTURE queue can supply the next one. Needing a queued CAPTURE buffer only
 * applies while filling a slot: an access unit can run on a slot that is
 * already handed over even with the CAPTURE queue momentarily empty, which is
 * exactly what happens once every client buffer is the firmware's.
 */
static bool direct_slot_queued(const struct vdec_ctx *c)
{
	unsigned int i;

	for (i = 0; i < c->pool_count; i++)
		if (c->surfaces[i].queued)
			return true;
	return false;
}

static bool direct_slot_free(const struct vdec_ctx *c)
{
	unsigned int i;

	for (i = 0; i < c->pool_count; i++) {
		const struct vdec_surface *s = &c->surfaces[i];

		if (!s->vb && s->free && !s->pending)
			return true;
	}
	return false;
}

static int job_ready(void *priv)
{
	struct vdec_ctx *c = priv;
	struct v4l2_m2m_ctx *m = c->fh.m2m_ctx;
	bool src = v4l2_m2m_num_src_bufs_ready(m), dst = v4l2_m2m_num_dst_bufs_ready(m);
	bool fits = dst ? capture_fits(c, v4l2_m2m_next_dst_buf(m)) : false;
	int ready;

	if (READ_ONCE(c->stopping) || READ_ONCE(c->failed))
		ready = 0;
	/* The capture sequence of the previous resolution still needs its LAST
	 * marker, which only needs a capture buffer to hand out.
	 */
	else if (READ_ONCE(c->last_pending))
		ready = dst;
	/* A resolution change suspends decoding until the client restarts
	 * CAPTURE, as the stateful decoder protocol requires.
	 */
	else if (READ_ONCE(c->wait_capture))
		ready = 0;
	else if (!READ_ONCE(c->header))
		ready = src;
	/* Decoding ahead of a capture renegotiation would hand the current
	 * picture to buffers sized for the previous resolution; the header
	 * pass already told the application about the change, so wait for it
	 * to stop and restart the capture queue with matching buffers.
	 */
	else if (dst && !fits)
		ready = 0;
	/* Draining has to be decided before the tiled path schedules its own
	 * work: the firmware is flushed, then the client is handed one LAST
	 * buffer to close the sequence. Falling through to the direct branch
	 * instead would never publish the end-of-stream event.
	 */
	else if (READ_ONCE(c->draining) && !READ_ONCE(c->drained) && !src)
		ready = 1;
	else if (READ_ONCE(c->drained))
		ready = !READ_ONCE(c->pending_count) && dst;
	/* A frame that is only waiting to be handed back does not need another
	 * CAPTURE buffer; an access unit does. An empty frame table means a
	 * CAPTURE restart dropped the session and the worker has to refill it.
	 */
	else if (c->direct_capture)
		ready = READ_ONCE(c->pending_count) ||
			(src && (!c->pool_count || direct_slot_queued(c) ||
				 (dst && direct_slot_free(c))));
	else if (READ_ONCE(c->pending_count) && dst)
		ready = 1;
	else
		ready = src && dst;
	if (direct_dbg && !ready && c->direct_capture && READ_ONCE(c->header))
		pr_info("VCPDR: idle src=%u dst=%u pend=%u lastp=%d waitcap=%d drain=%d drained=%d pool=%u q=%d free=%d\n",
			src, dst, READ_ONCE(c->pending_count),
			READ_ONCE(c->last_pending), READ_ONCE(c->wait_capture),
			READ_ONCE(c->draining), READ_ONCE(c->drained),
			c->pool_count, direct_slot_queued(c),
			direct_slot_free(c));

	VCPDBG("job_ready: src=%u dst=%u fits=%d hdr=%d lastp=%d waitcap=%d pend=%u drn=%d drnd=%d stop=%d fail=%d sub=%d -> %d\n",
	       src, dst, fits, READ_ONCE(c->header), READ_ONCE(c->last_pending),
	       READ_ONCE(c->wait_capture), READ_ONCE(c->pending_count),
	       READ_ONCE(c->draining), READ_ONCE(c->drained),
	       READ_ONCE(c->stopping), READ_ONCE(c->failed), c->submitted, ready);
	return ready;
}
static void job_abort(void *priv)
{
	struct vdec_ctx *c = priv;

	vdec_state(c, "job_abort");
	WRITE_ONCE(c->stopping, true);
	wake_up(&c->wait);
}
static const struct v4l2_m2m_ops m2m_ops = {
	.device_run = device_run, .job_ready = job_ready, .job_abort = job_abort,
};

static int queue_setup(struct vb2_queue *q, unsigned int *buffers,
		       unsigned int *planes, unsigned int sizes[], struct device *alloc_devs[])
{
	struct vdec_ctx *c = vb2_get_drv_priv(q);
	struct v4l2_pix_format_mplane *f = queue_format(c, q->type);
	unsigned int i;

	if (*planes) {
		if (*planes != f->num_planes)
			return -EINVAL;
		for (i = 0; i < *planes; i++)
			if (sizes[i] < f->plane_fmt[i].sizeimage)
				return -EINVAL;
		VCPDBG("queue_setup: %u bufs, %u planes accepted\n", *buffers,
		       *planes);
		return 0;
	}
	*planes = f->num_planes;
	for (i = 0; i < *planes; i++)
		sizes[i] = f->plane_fmt[i].sizeimage;
	VCPDBG("queue_setup: %u bufs, configuring %u planes (%ux%u size=%u/%u)\n",
	       *buffers, *planes, f->width, f->height, sizes[0],
	       *planes > 1 ? sizes[1] : 0);
	return 0;
}
static int buffer_prepare(struct vb2_buffer *vb)
{
	struct vdec_ctx *c = vb2_get_drv_priv(vb->vb2_queue);
	struct v4l2_pix_format_mplane *f = queue_format(c, vb->type);
	unsigned int i;
	int ret;

	for (i = 0; i < f->num_planes; i++) {
		u32 need = f->plane_fmt[i].sizeimage;

		/* The capture queue still holds buffers allocated for the previous
		 * geometry: the client has to be able to hand them back to receive
		 * the LAST marker of that sequence, and the new geometry only starts
		 * once it restarts the queue. Nothing is written into a buffer that
		 * does not fit, deliver_frames() rejects those instead.
		 */
		if (!is_output(vb->type) &&
		    (READ_ONCE(c->last_pending) || READ_ONCE(c->wait_capture)) &&
		    i < c->prev_dst_planes && c->prev_dst_size[i] < need)
			need = c->prev_dst_size[i];
		if (vb2_plane_size(vb, i) < need) {
			VCPDBG("prepare: %s buf %u plane %u too small: have=%lu need=%u, geometry %ux%u\n",
			       is_output(vb->type) ? "output" : "capture",
			       vb->index, i, vb2_plane_size(vb, i), need,
			       f->width, f->height);
			return -EINVAL;
		}
	}
	if (is_output(vb->type) &&
	    (vb->planes[0].data_offset > vb2_get_plane_payload(vb, 0) ||
	     vb2_get_plane_payload(vb, 0) > vb2_plane_size(vb, 0) ||
	     vb2_get_plane_payload(vb, 0) - vb->planes[0].data_offset <
	     (c->src_fmt.pixelformat == V4L2_PIX_FMT_VP9 ? 1 : 4))) {
		VCPDBG("prepare: output buf %u bad offset/payload\n", vb->index);
		return -EINVAL;
	}
	if (is_output(vb->type)) {
		ret = read_source(c, vb, NULL);
		if (ret)
			return ret;
	}
	VCPDBG("prepare: %s buf %u ok, %ux%u planes=%u\n",
	       is_output(vb->type) ? "output" : "capture", vb->index,
	       f->width, f->height, f->num_planes);
	return 0;
}
static void buffer_queue(struct vb2_buffer *vb)
{
	struct vdec_ctx *c = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(c->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
	VCPDBG("queue: %s buf %u queued ts=%llu (srcq=%u dstq=%u)\n",
	       is_output(vb->type) ? "output" : "capture", vb->index,
	       vb->timestamp,
	       v4l2_m2m_num_src_bufs_ready(c->fh.m2m_ctx),
	       v4l2_m2m_num_dst_bufs_ready(c->fh.m2m_ctx));
}

/* LAST sets the mem2mem has_stopped flag, which suppresses all further
 * scheduling. A completed drain additionally leaves the firmware waiting for a
 * restart, while a resolution change already rebuilt the session, so only the
 * mem2mem state is cleared in that case.
 */
static int resume_streaming(struct vdec_ctx *c)
{
	struct v4l2_m2m_ctx *m = c->fh.m2m_ctx;
	int ret;

	VCPDBG("resume: has_stopped=%d drained=%d\n",
	       v4l2_m2m_has_stopped(m), c->drained);
	if (!v4l2_m2m_has_stopped(m))
		return 0;
	if (READ_ONCE(c->drained) && c->decoder) {
		/* LAST disables scheduling; join the worker before resetting. */
		flush_work(&c->work);
		ret = mtk_vcp_vdec_reset(c->decoder, false);
		if (ret) {
			VCPDBG("resume: firmware reset failed: %d\n", ret);
			return ret;
		}
		ret = collect_events(c);
		if (ret) {
			VCPDBG("resume: event collection failed: %d\n", ret);
			return ret;
		}
	}
	/* A stopped queue owns no more buffers; the last one was already
	 * dequeued or is being discarded by the queue restart.
	 */
	vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(m));
	VCPDBG("resume: mem2mem stopped state cleared\n");
	return 0;
}

static int start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct vdec_ctx *c = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vb;
	int ret;

	VCPDBG("start_streaming: %s count=%u\n",
	       is_output(q->type) ? "output" : "capture", count);
	/* CAPTURE restart must not revive a failed firmware session. OUTPUT
	 * STREAMOFF tears it down; only then may OUTPUT start clear the fault.
	 */
	if (c->orphan || (READ_ONCE(c->failed) &&
			  (!is_output(q->type) || c->decoder))) {
		ret = -EIO;
		goto return_buffers;
	}
	WRITE_ONCE(c->stopping, false);
	if (is_output(q->type)) {
		/* Reserve before returning success, even before a worker boots VCP.
		 * Encoders use the same reservation, in either startup order.
		 */
		ret = session_claim(c);
		if (ret)
			goto return_buffers;
		WRITE_ONCE(c->failed, false);
		c->draining = false;
		c->drained = false;
		c->eos_sent = false;
		c->submitted = false;
		c->wait_capture = false;
		v4l2_m2m_clear_state(c->fh.m2m_ctx);
		vdec_state(c, "start_streaming/output");
		return 0;
	}
	/* Restarting CAPTURE is how a client resumes after a drain or after a
	 * resolution change. Clear the software and firmware drain state so the
	 * queued OUTPUT buffers are scheduled again.
	 */
	c->wait_capture = false;
	ret = resume_streaming(c);
	if (ret) {
		VCPDBG("start_streaming: resume failed: %d\n", ret);
		WRITE_ONCE(c->failed, true);
		goto return_buffers;
	}
	c->draining = false;
	c->drained = false;
	c->eos_sent = false;
	v4l2_m2m_clear_state(c->fh.m2m_ctx);
	vdec_state(c, "start_streaming/capture");
	return 0;
return_buffers:
	/* vb2 requires every buffer handed to a failed STREAMON back. */
	while ((vb = is_output(q->type) ?
		v4l2_m2m_src_buf_remove(c->fh.m2m_ctx) :
		v4l2_m2m_dst_buf_remove(c->fh.m2m_ctx)))
		v4l2_m2m_buf_done(vb, VB2_BUF_STATE_QUEUED);
	return ret;
}
static void stop_streaming(struct vb2_queue *q)
{
	struct vdec_ctx *c = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vb;
	unsigned int dropped = 0;

	VCPDBG("stop_streaming: %s entry\n",
	       is_output(q->type) ? "output" : "capture");
	vdec_state(c, "stop_streaming/in");
	WRITE_ONCE(c->stopping, true);
	wake_up(&c->wait);
	flush_work(&c->work);
	flush_work(&c->convert_work);
	/* Direct capture holds CAPTURE buffers that are no longer on the m2m
	 * ready list, because they are the firmware's frame buffers. STREAMOFF
	 * has to take them back or vb2 refuses to release the queue - and since
	 * the firmware's frame table is those same buffers, a session that had
	 * already absorbed them cannot outlive the queue. Drop it; the worker
	 * refills the table from the picture already parsed, so no new
	 * SOURCE_CHANGE is published.
	 */
	{
		unsigned int held = release_direct_slots(c);

		if (held) {
			dropped += held;
			session_teardown(c);
			/* The firmware's frame table died with the queue; the
			 * worker re-parses so it is refilled before the next
			 * access unit. The geometry is unchanged, so no new
			 * SOURCE_CHANGE is published for it.
			 */
			c->header = false;
		}
	}
	if (!is_output(q->type)) {
		/* Capture re-setup (e.g. after SOURCE_CHANGE) keeps the
		 * firmware session alive; output STREAMOFF or release ends it.
		 */
		while ((vb = v4l2_m2m_dst_buf_remove(c->fh.m2m_ctx))) {
			v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
			dropped++;
		}
		VCPDBG("stop_streaming: capture, dropped=%u lastp=%d waitcap=%d\n",
		       dropped, c->last_pending, c->wait_capture);
		/* Restarting CAPTURE abandons the old capture sequence, so its
		 * deferred LAST marker must not be handed out on the first
		 * buffer of the new one.
		 */
		if (READ_ONCE(c->last_pending)) {
			WRITE_ONCE(c->last_pending, false);
			VCPDBG("stop_streaming: capture, dropping the deferred LAST marker\n");
		}
		return;
	}
	session_stop(c);
	while ((vb = v4l2_m2m_src_buf_remove(c->fh.m2m_ctx))) {
		v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
		dropped++;
	}
	while ((vb = v4l2_m2m_dst_buf_remove(c->fh.m2m_ctx))) {
		v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
		dropped++;
	}
	c->header = false;
	c->fh.m2m_ctx->ignore_cap_streaming = true;
	VCPDBG("stop_streaming: output, dropped=%u lastp=%d waitcap=%d\n",
	       dropped, c->last_pending, c->wait_capture);
	vdec_state(c, "stop_streaming/out");
}
static const struct vb2_ops queue_ops = {
	.queue_setup = queue_setup, .buf_prepare = buffer_prepare, .buf_queue = buffer_queue,
	.start_streaming = start_streaming, .stop_streaming = stop_streaming,
};
static int queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct vdec_ctx *c = priv;
	struct vb2_queue *q;
	int i, ret;

	for (i = 0; i < 2; i++) {
		q = i ? dst : src;
		q->type = i ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE :
			      V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
		/* CAPTURE can be imported by display/GPU clients; OUTPUT accepts
		 * imported compressed bitstreams as well.
		 */
		q->io_modes = VB2_MMAP | VB2_DMABUF;
		q->drv_priv = c;
		q->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
		q->ops = &queue_ops;
		q->mem_ops = i ? &vb2_dma_sg_memops : &vb2_vmalloc_memops;
		/* CAPTURE has CPU writes as well as external device reads. */
		q->bidirectional = !!i;
		q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		q->lock = &c->dev->lock;
		q->dev = c->dev->dev;
		/* Preserve zero so buf_prepare rejects it; drain uses DEC_CMD_STOP. */
		q->allow_zero_bytesused = 1;
		/* CAPTURE is sized to the client's surface count plus a reserve,
		 * so the firmware always has somewhere to deliver a reorder
		 * tail. The framework default (VB2_MAX_FRAME, 32) is reached by
		 * VLC's own pool and leaves no slack: measured CREATE_BUFS
		 * failing at 32 buffers, which is what stopped a V4L2 drain from
		 * completing at a seek (the vendor flush reset needs the drain).
		 * The core sizes bufs[]/bufs_bitmap from this, and reqbufs and
		 * create_bufs clamp to it, so no VB2_MAX_FRAME / VIDEO_MAX_FRAME
		 * change is needed.
		 */
		if (i)
			q->max_num_buffers = 64;
		ret = vb2_queue_init(q);
		if (ret)
			return ret;
	}
	return 0;
}

static int querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "mtk-vcp-dec", sizeof(cap->driver));
	strscpy(cap->card, "MT6895 VCP decoder", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:mt6895-vcp-dec", sizeof(cap->bus_info));
	return 0;
}
static int enum_format(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (!valid_type(f->type))
		return -EINVAL;
	if (is_output(f->type)) {
		if (f->index >= ARRAY_SIZE(vdec_codecs))
			return -EINVAL;
		f->pixelformat = vdec_codecs[f->index].fourcc;
		/* Coded OUTPUT formats drive codec detection (including
		 * v4l2-compliance stateful-codec identification).
		 */
		f->flags = V4L2_FMT_FLAG_COMPRESSED;
		return 0;
	}
	if (f->index == 0) {
		f->pixelformat = V4L2_PIX_FMT_NV12M;
	} else if (f->index == 1) {
		f->pixelformat = V4L2_PIX_FMT_NV12;
	} else if (f->index == 2) {
		f->pixelformat = V4L2_PIX_FMT_P010;
	} else if (f->index == 3) {
		/* The firmware's own 8-bit tile layout: the frame is delivered
		 * exactly as the decoder wrote it, with no CPU conversion.
		 */
		f->pixelformat = V4L2_PIX_FMT_MM21;
	} else if (f->index == 4) {
		f->pixelformat = V4L2_PIX_FMT_MT2T;
	} else {
		return -EINVAL;
	}
	f->flags = (f->pixelformat == V4L2_PIX_FMT_MM21 ||
		    f->pixelformat == V4L2_PIX_FMT_MT2T) ?
		V4L2_FMT_FLAG_COMPRESSED : 0;
	return 0;
}
static int get_format(struct file *file, void *priv, struct v4l2_format *f)
{
	if (!valid_type(f->type))
		return -EINVAL;
	f->fmt.pix_mp = *queue_format(file_ctx(file), f->type);
	return 0;
}
static int try_format(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vdec_ctx *c = file_ctx(file);
	struct v4l2_pix_format_mplane *p = &f->fmt.pix_mp;
	u32 size = p->plane_fmt[0].sizeimage;

	if (!valid_type(f->type))
		return -EINVAL;
	if (!is_output(f->type) && c->header) {
		/* The geometry parsed by firmware is fixed, but a client that
		 * negotiates CAPTURE after the first SOURCE_CHANGE may still pick
		 * either of the supported layouts for it.
		 */
		picture_format(c, p, p->pixelformat == V4L2_PIX_FMT_MM21 ||
				    p->pixelformat == V4L2_PIX_FMT_MT2T);
		return 0;
	}
	p->field = V4L2_FIELD_NONE;
	memset(p->plane_fmt, 0, sizeof(p->plane_fmt));
	memset(p->reserved, 0, sizeof(p->reserved));
	if (is_output(f->type)) {
		const struct vdec_codec *k;

		k = vdec_codec_by_fourcc(p->pixelformat);
		if (!k) {
			k = &vdec_codecs[0];
			p->pixelformat = k->fourcc;
		}
		p->width = vdec_dimension(p->width, k->size.min_width,
					  k->size.max_width, k->size.step_width);
		p->height = vdec_dimension(p->height, k->size.min_height,
					   k->size.max_height, k->size.step_height);
		p->num_planes = 1;
		p->plane_fmt[0].sizeimage = clamp_t(u32, size ?: SZ_4M, SZ_64K, SZ_16M);
	} else {
		p->width = vdec_dimension(p->width, vdec_capture_size.min_width,
					  vdec_capture_size.max_width,
					  vdec_capture_size.step_width);
		p->height = vdec_dimension(p->height, vdec_capture_size.min_height,
					   vdec_capture_size.max_height,
					   vdec_capture_size.step_height);
		if (p->pixelformat != V4L2_PIX_FMT_NV12M &&
		    p->pixelformat != V4L2_PIX_FMT_NV12 &&
		    p->pixelformat != V4L2_PIX_FMT_P010 &&
		    p->pixelformat != V4L2_PIX_FMT_MM21 &&
		    p->pixelformat != V4L2_PIX_FMT_MT2T)
			p->pixelformat = V4L2_PIX_FMT_NV12M;
		p->colorspace = c->src_fmt.colorspace;
		p->xfer_func = c->src_fmt.xfer_func;
		p->ycbcr_enc = c->src_fmt.ycbcr_enc;
		p->quantization = c->src_fmt.quantization;
		if (p->pixelformat == V4L2_PIX_FMT_MM21 ||
		    p->pixelformat == V4L2_PIX_FMT_MT2T) {
			/* Tiles: the same 16x32 grid the firmware writes, so
			 * the plane sizes have to match its picture exactly.
			 */
			size_t luma = (size_t)p->width * p->height;

			if (p->pixelformat == V4L2_PIX_FMT_MT2T)
				luma = luma * 5 / 4;
			p->num_planes = 2;
			p->plane_fmt[0].bytesperline = p->width;
			p->plane_fmt[1].bytesperline = p->width;
			p->plane_fmt[0].sizeimage = luma;
			p->plane_fmt[1].sizeimage = luma / 2;
		} else if (p->pixelformat == V4L2_PIX_FMT_P010) {
			p->num_planes = 1;
			p->plane_fmt[0].bytesperline = p->width * 2;
			p->plane_fmt[0].sizeimage = (size_t)p->width * p->height * 3;
		} else if (p->pixelformat == V4L2_PIX_FMT_NV12) {
			p->num_planes = 1;
			p->plane_fmt[0].bytesperline = p->width;
			p->plane_fmt[0].sizeimage = p->width * p->height * 3 / 2;
		} else {
			p->num_planes = 2;
			p->plane_fmt[0].bytesperline = p->width;
			p->plane_fmt[1].bytesperline = p->width;
			p->plane_fmt[0].sizeimage = p->width * p->height;
			p->plane_fmt[1].sizeimage = p->width * p->height / 2;
		}
	}
	return 0;
}
static int set_format(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vdec_ctx *c = file_ctx(file);
	u32 requested = f->fmt.pix_mp.pixelformat;
	int ret;

	if (!valid_type(f->type))
		return -EINVAL;
	if (vb2_is_busy(v4l2_m2m_get_vq(c->fh.m2m_ctx, f->type)))
		return -EBUSY;
	/* The tiled layouts are the firmware's own frame buffer, so choosing
	 * one switches the whole delivery path, not just the reported format.
	 */
	if (!is_output(f->type))
		c->direct_capture = requested == V4L2_PIX_FMT_MM21 ||
				    requested == V4L2_PIX_FMT_MT2T;
	ret = try_format(file, priv, f);
	if (!ret) {
		*queue_format(c, f->type) = f->fmt.pix_mp;
		if (is_output(f->type)) {
			u32 fourcc = f->fmt.pix_mp.pixelformat;

			c->codec_id = vdec_codec_by_fourcc(fourcc)->codec_id;
			c->dst_fmt.colorspace = c->src_fmt.colorspace;
			c->dst_fmt.xfer_func = c->src_fmt.xfer_func;
			c->dst_fmt.ycbcr_enc = c->src_fmt.ycbcr_enc;
			c->dst_fmt.quantization = c->src_fmt.quantization;
		}
	}
	return ret;
}
static int get_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct vdec_ctx *c = file_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE && s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
		return -EINVAL;
	s->r = (struct v4l2_rect){ .width = c->dst_fmt.width, .height = c->dst_fmt.height };
	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE:
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		if (c->header && c->pic.crop_width && c->pic.crop_height)
			s->r = (struct v4l2_rect){ c->pic.crop_left, c->pic.crop_top,
						 c->pic.crop_width, c->pic.crop_height };
		return 0;
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		return 0;
	default:
		return -EINVAL;
	}
}
static int enum_framesizes(struct file *file, void *priv, struct v4l2_frmsizeenum *s)
{
	const struct vdec_codec *k;

	if (s->index)
		return -EINVAL;
	if (s->pixel_format == V4L2_PIX_FMT_NV12M ||
	    s->pixel_format == V4L2_PIX_FMT_NV12 ||
	    s->pixel_format == V4L2_PIX_FMT_P010) {
		s->type = V4L2_FRMSIZE_TYPE_STEPWISE;
		s->stepwise = vdec_capture_size;
		return 0;
	}
	k = vdec_codec_by_fourcc(s->pixel_format);
	if (!k)
		return -EINVAL;
	s->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	s->stepwise = k->size;
	return 0;
}
static int subscribe_event(struct v4l2_fh *fh, const struct v4l2_event_subscription *s)
{
	if (s->type == V4L2_EVENT_SOURCE_CHANGE)
		return v4l2_src_change_event_subscribe(fh, s);
	if (s->type == V4L2_EVENT_EOS)
		return v4l2_event_subscribe(fh, s, 2, NULL);
	return v4l2_ctrl_subscribe_event(fh, s);
}
static int decoder_cmd(struct file *file, void *priv, struct v4l2_decoder_cmd *cmd)
{
	struct vdec_ctx *c = file_ctx(file);
	int ret = v4l2_m2m_ioctl_try_decoder_cmd(file, priv, cmd);

	VCPDBG("decoder_cmd: cmd=%u\n", cmd->cmd);
	if (ret)
		return ret;
	if (READ_ONCE(c->failed) || c->orphan)
		return -EIO;
	if (cmd->cmd == V4L2_DEC_CMD_STOP) {
		c->draining = true;
		vdec_state(c, "decoder_cmd/stop");
	} else if (cmd->cmd == V4L2_DEC_CMD_START) {
		if (READ_ONCE(c->draining) && !v4l2_m2m_has_stopped(c->fh.m2m_ctx)) {
			VCPDBG("decoder_cmd: START while draining and not stopped\n");
			return -EBUSY;
		}
		ret = resume_streaming(c);
		if (ret) {
			VCPDBG("decoder_cmd: resume failed: %d\n", ret);
			return ret;
		}
		c->draining = false;
		c->drained = false;
		c->wait_capture = false;
		v4l2_m2m_clear_state(c->fh.m2m_ctx);
		vdec_state(c, "decoder_cmd/start");
	} else {
		return -EINVAL;
	}
	v4l2_m2m_try_schedule(c->fh.m2m_ctx);
	VCPDBG("decoder_cmd: done, ret=%d\n", ret);
	return 0;
}
static const struct v4l2_ioctl_ops ioctl_ops = {
	.vidioc_querycap = querycap,
	.vidioc_enum_fmt_vid_cap = enum_format, .vidioc_enum_fmt_vid_out = enum_format,
	.vidioc_g_fmt_vid_cap_mplane = get_format, .vidioc_g_fmt_vid_out_mplane = get_format,
	.vidioc_try_fmt_vid_cap_mplane = try_format, .vidioc_try_fmt_vid_out_mplane = try_format,
	.vidioc_s_fmt_vid_cap_mplane = set_format, .vidioc_s_fmt_vid_out_mplane = set_format,
	.vidioc_enum_framesizes = enum_framesizes, .vidioc_g_selection = get_selection,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs, .vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf, .vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf, .vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon, .vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_decoder_cmd = decoder_cmd, .vidioc_try_decoder_cmd = v4l2_m2m_ioctl_try_decoder_cmd,
	.vidioc_subscribe_event = subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static int vdec_open(struct file *file)
{
	struct vdec_dev *d = video_drvdata(file);
	struct vdec_ctx *c;
	struct v4l2_format f = {};
	struct v4l2_ctrl *ctrl;
	int ret;

	if (mutex_lock_interruptible(&d->lock))
		return -ERESTARTSYS;
	ret = recover_released_session(d);
	if (ret)
		goto unlock;
	c = kzalloc_obj(*c);
	if (!c) {
		ret = -ENOMEM;
		goto unlock;
	}
	c->dev = d;
	INIT_LIST_HEAD(&c->list);
	c->next_cookie = 0x1000;
	INIT_WORK(&c->work, decode_work);
	INIT_WORK(&c->convert_work, convert_work);
	init_waitqueue_head(&c->wait);
	atomic_set(&c->notification, 0);
	v4l2_fh_init(&c->fh, &d->video);
	file->private_data = &c->fh;
	v4l2_ctrl_handler_init(&c->controls, 2);
	ctrl = v4l2_ctrl_new_std(&c->controls, NULL, V4L2_CID_MIN_BUFFERS_FOR_CAPTURE, 1, 64, 1, 2);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	{
		struct v4l2_ctrl_config op_rate_cfg = {
			.ops = &vdec_ctrl_ops,
			.id = V4L2_CID_MPEG_MTK_DECODE_OPERATION_RATE,
			.name = "Video decode operation rate",
			.type = V4L2_CTRL_TYPE_INTEGER,
			.min = 0,
			.max = DEC_OPERATION_RATE_MAX,
			.step = 1,
			.def = 0,
		};

		v4l2_ctrl_new_custom(&c->controls, &op_rate_cfg, NULL);
	}
	if (c->controls.error) {
		ret = c->controls.error;
		goto free;
	}
	c->fh.ctrl_handler = &c->controls;
	f.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	f.fmt.pix_mp.width = 1920;
	f.fmt.pix_mp.height = 1088;
	try_format(file, NULL, &f);
	c->src_fmt = f.fmt.pix_mp;
	c->codec_id = vdec_codec_by_fourcc(c->src_fmt.pixelformat)->codec_id;
	f.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	try_format(file, NULL, &f);
	c->dst_fmt = f.fmt.pix_mp;
	c->fh.m2m_ctx = v4l2_m2m_ctx_init(d->m2m, c, queue_init);
	if (IS_ERR(c->fh.m2m_ctx)) {
		ret = PTR_ERR(c->fh.m2m_ctx);
		goto free;
	}
	c->fh.m2m_ctx->ignore_cap_streaming = true;
	v4l2_m2m_set_src_buffered(c->fh.m2m_ctx, true);
	v4l2_m2m_set_dst_buffered(c->fh.m2m_ctx, true);
	v4l2_fh_add(&c->fh, file);
	mutex_unlock(&d->lock);
	VCPDBG("open: new context %px, source %ux%u\n", c, c->src_fmt.width,
	       c->src_fmt.height);
	return 0;
free:
	v4l2_ctrl_handler_free(&c->controls);
	v4l2_fh_exit(&c->fh);
	kfree(c);
unlock:
	mutex_unlock(&d->lock);
	return ret;
}
static int vdec_release(struct file *file)
{
	struct vdec_ctx *c = file_ctx(file);
	struct vdec_dev *d = c->dev;

	mutex_lock(&d->lock);
	vdec_state(c, "release/in");
	WRITE_ONCE(c->stopping, true);
	wake_up(&c->wait);
	v4l2_m2m_ctx_release(c->fh.m2m_ctx);
	flush_work(&c->work);
	session_stop(c);
	v4l2_ctrl_handler_free(&c->controls);
	v4l2_fh_del(&c->fh, file);
	v4l2_fh_exit(&c->fh);
	if (!c->orphan)
		kfree(c);
	else
		c->released = true;
	mutex_unlock(&d->lock);
	VCPDBG("release: done\n");
	return 0;
}
static const struct v4l2_file_operations file_ops = {
	.owner = THIS_MODULE, .open = vdec_open, .release = vdec_release,
	.poll = v4l2_m2m_fop_poll, .mmap = v4l2_m2m_fop_mmap, .unlocked_ioctl = video_ioctl2,
};

static void put_device_action(void *data)
{
	put_device(data);
}
static struct device *get_dma_device(struct device *dev, const char *property)
{
	struct device_node *node = of_parse_phandle(dev->of_node, property, 0);
	struct platform_device *p;
	int ret;

	if (!node)
		return ERR_PTR(-EINVAL);
	p = of_find_device_by_node(node);
	of_node_put(node);
	if (!p)
		return ERR_PTR(-EPROBE_DEFER);
	ret = devm_add_action_or_reset(dev, put_device_action, &p->dev);
	if (ret)
		return ERR_PTR(ret);
	if (!device_is_bound(&p->dev))
		return ERR_PTR(-EPROBE_DEFER);
	return &p->dev;
}
static void put_vcp(void *data)
{
	mtk_vcp_put(data);
}
static int vdec_probe(struct platform_device *pdev)
{
	struct vdec_dev *d;
	int ret;

	d = devm_kzalloc(&pdev->dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	d->dev = &pdev->dev;
	mutex_init(&d->lock);
	INIT_LIST_HEAD(&d->ctx_list);
	d->bs_dev = get_dma_device(d->dev, "mediatek,vcp-vdec-dma");
	if (IS_ERR(d->bs_dev))
		return PTR_ERR(d->bs_dev);
	d->ube_dev = get_dma_device(d->dev, "mediatek,vdec-ube-dma");
	if (IS_ERR(d->ube_dev))
		return PTR_ERR(d->ube_dev);
	d->vcp = mtk_vcp_get(d->dev);
	if (IS_ERR(d->vcp))
		return PTR_ERR(d->vcp);
	ret = devm_add_action_or_reset(d->dev, put_vcp, d->vcp);
	if (ret)
		return ret;
	d->hw = mtk_vcp_vdec_hw_create(pdev, d->vcp, d->ube_dev);
	if (IS_ERR(d->hw))
		return PTR_ERR(d->hw);
	d->mml = devm_mtk_mml_get(d->dev);
	if (d->mml) {
		/* decode_work is a reclaim worker and waits for this queue. */
		d->convert_queue = devm_alloc_ordered_workqueue(d->dev, "mtk-vcp-detile",
							       WQ_MEM_RECLAIM);
		if (!d->convert_queue)
			d->mml = NULL;
	}
	d->queue = alloc_ordered_workqueue("mtk-vcp-vdec", WQ_MEM_RECLAIM | WQ_FREEZABLE);
	if (!d->queue)
		return -ENOMEM;
	ret = v4l2_device_register(d->dev, &d->v4l2);
	if (ret)
		goto work;
	d->m2m = v4l2_m2m_init(&m2m_ops);
	if (IS_ERR(d->m2m)) {
		ret = PTR_ERR(d->m2m);
		goto v4l2;
	}
	strscpy(d->video.name, "mtk-vcp-dec", sizeof(d->video.name));
	d->video.fops = &file_ops;
	d->video.ioctl_ops = &ioctl_ops;
	d->video.release = video_device_release_empty;
	d->video.v4l2_dev = &d->v4l2;
	d->video.lock = &d->lock;
	d->video.vfl_dir = VFL_DIR_M2M;
	d->video.device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	video_set_drvdata(&d->video, d);
	platform_set_drvdata(pdev, d);
	d->engine = mtk_vcp_vdec_engine_create(d->dev, d->vcp);
	if (IS_ERR(d->engine)) {
		ret = PTR_ERR(d->engine);
		goto m2m;
	}
	ret = video_register_device(&d->video, VFL_TYPE_VIDEO, -1);
	if (ret) {
		mtk_vcp_vdec_engine_destroy(d->engine);
		goto m2m;
	}
	dev_info(d->dev, "VCP decoder registered as /dev/video%d\n", d->video.num);
	return 0;
m2m:
	v4l2_m2m_release(d->m2m);
v4l2:
	v4l2_device_unregister(&d->v4l2);
work:
	destroy_workqueue(d->queue);
	return ret;
}
static void vdec_remove(struct platform_device *pdev)
{
	struct vdec_dev *d = platform_get_drvdata(pdev);

	video_unregister_device(&d->video);
	mtk_vcp_vdec_engine_destroy(d->engine);
	v4l2_m2m_release(d->m2m);
	v4l2_device_unregister(&d->v4l2);
	destroy_workqueue(d->queue);
}
static const struct of_device_id vdec_match[] = {
	{ .compatible = "mediatek,mt6895-vcodec-dec" }, {}
};
MODULE_DEVICE_TABLE(of, vdec_match);
static int vdec_suspend(struct device *dev)
{
	struct vdec_dev *d = dev_get_drvdata(dev);

	/* Firmware sessions and retained DMA cannot survive system suspend. */
	return list_empty(&d->ctx_list) ? 0 : -EBUSY;
}
static DEFINE_SIMPLE_DEV_PM_OPS(vdec_pm_ops, vdec_suspend, NULL);
static struct platform_driver vdec_driver = {
	.probe = vdec_probe, .remove = vdec_remove,
	.driver = { .name = "mtk-vcp-dec", .of_match_table = vdec_match,
		    .suppress_bind_attrs = true, .pm = pm_sleep_ptr(&vdec_pm_ops) },
};
static int dma_probe(struct platform_device *pdev)
{
	struct iommu_domain *domain = iommu_get_domain_for_dev(&pdev->dev);
	bool ube = of_device_is_compatible(pdev->dev.of_node, "mediatek,mt6895-vdec-ube-dma");

	if (!domain || !domain->geometry.force_aperture ||
	    domain->geometry.aperture_start != (ube ? 0x20000000ULL : 0x110000000ULL) ||
	    domain->geometry.aperture_end != (ube ? 0x32bfffffULL : 0x12fffffffULL))
		return -EINVAL;
	return dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(34));
}
static const struct of_device_id dma_match[] = {
	{ .compatible = "mediatek,mt6895-vcp-vdec-dma" },
	{ .compatible = "mediatek,mt6895-vdec-ube-dma" }, {}
};
MODULE_DEVICE_TABLE(of, dma_match);
static struct platform_driver dma_driver = {
	.probe = dma_probe,
	.driver = {
		.name = "mtk-vcp-vdec-dma",
		.of_match_table = dma_match,
		.suppress_bind_attrs = true,
	},
};
static struct platform_driver * const vdec_drivers[] = {
	&dma_driver,
	&vdec_driver,
};

static int __init vdec_init(void)
{
	return platform_register_drivers(vdec_drivers, ARRAY_SIZE(vdec_drivers));
}
static void __exit vdec_exit(void)
{
	platform_unregister_drivers(vdec_drivers, ARRAY_SIZE(vdec_drivers));
}
module_init(vdec_init);
module_exit(vdec_exit);
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
MODULE_DESCRIPTION("MediaTek MT6895 VCP stateful V4L2 decoder");
