// SPDX-License-Identifier: GPL-2.0-only
/* MML adaptor for clients with device-mapped video planes. */
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/jiffies.h>
#include <linux/soc/mediatek/mtk-mml.h>
#include <linux/vmalloc.h>

#include "mtk-mml-color.h"
#include "mtk-mml-core.h"

/* One cached configuration per MML device, serialized by ctx_mutex. */
struct mml_m2m {
	struct mml_frame_config cfg;
	struct mml_tile_cache tiles[MML_PIPE_CNT];
	struct mml_task *task;
	struct completion done;
};

static struct mml_tile_cache *m2m_tiles(struct mml_task *task, u32 pipe)
{
	struct mml_m2m *ctx = task->ctx;

	return &ctx->tiles[pipe];
}

/* Pipe 0 is configured on the caller's worker. The completion work cannot
 * run until both pipes have finished, so pipe 1 can share its queue.
 */
static void m2m_queue(struct mml_task *task, u32 pipe)
{
	queue_work(task->config->wq_done, &task->work_config[pipe]);
}

static void m2m_frame_done(struct mml_task *task)
{
	struct mml_m2m *ctx = task->ctx;

	complete(&ctx->done);
}

static const struct mml_task_ops m2m_ops = {
	.queue = m2m_queue,
	.frame_done = m2m_frame_done,
	.get_tile_cache = m2m_tiles,
};

void mml_m2m_destroy(struct mml_m2m *ctx)
{
	unsigned int i, j;

	if (!ctx)
		return;
	mml_core_deinit_config(&ctx->cfg);
	mml_core_destroy_task(ctx->task);
	for (i = 0; i < MML_PIPE_CNT; i++) {
		for (j = 0; j < ARRAY_SIZE(ctx->tiles[i].func_list); j++)
			kfree(ctx->tiles[i].func_list[j]);
		vfree(ctx->tiles[i].tiles);
	}
	kfree(ctx);
}

static struct mml_m2m *m2m_create(struct mml_dev *mml, const struct mtk_mml_mm21_frame *f)
{
	struct mml_m2m *ctx;
	struct mml_frame_info *info;
	struct mml_frame_dest *dst;
	struct mml_task *task;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return ERR_PTR(-ENOMEM);
	task = mml_core_create_task();
	if (IS_ERR(task)) {
		kfree(ctx);
		return ERR_CAST(task);
	}
	init_completion(&ctx->done);
	mml_core_init_config(&ctx->cfg);
	if (!ctx->cfg.wq_done) {
		mml_core_destroy_task(task);
		kfree(ctx);
		return ERR_PTR(-ENOMEM);
	}
	ctx->task = task;
	task->ctx = ctx;
	task->config = &ctx->cfg;
	ctx->cfg.mml = mml;
	ctx->cfg.task_ops = &m2m_ops;
	info = &ctx->cfg.info;
	info->mode = MML_MODE_MML_DECOUPLE;
	info->dest_cnt = 1;
	info->src = (struct mml_frame_data) {
		.format = MML_FMT_BLK,
		.width = f->width, .height = f->height,
		.y_stride = mml_color_get_min_y_stride(MML_FMT_BLK, f->width),
		.uv_stride = mml_color_get_min_uv_stride(MML_FMT_BLK, f->width),
		.vert_stride = f->height, .plane_cnt = 2,
	};
	dst = &info->dest[0];
	dst->data = (struct mml_frame_data) {
		.format = MML_FMT_NV12,
		.width = f->width, .height = f->height,
		.y_stride = f->pitch, .uv_stride = f->pitch,
		.vert_stride = f->height, .plane_cnt = 2,
	};
	dst->compose.width = f->width;
	dst->compose.height = f->height;
	dst->crop.r = dst->compose;
	task->buf.dest_cnt = 1;
	task->buf.src.cnt = 2;
	task->buf.dest[0].cnt = 2;
	return ctx;
}

static bool m2m_plane_valid(dma_addr_t addr, u32 size)
{
	return addr && IS_ALIGNED(addr, 16) && addr <= DMA_BIT_MASK(34) - (size - 1);
}

int mml_m2m_convert(struct mml_dev *mml, struct mml_m2m **cache, struct device *client,
		    const struct mtk_mml_mm21_frame *f)
{
	struct mml_m2m *ctx = *cache;
	struct mml_task *task;
	unsigned int i;
	int ret;

	if (f->width < 32 || !f->height || f->width > 4096 || f->height > 4096 ||
	    f->pitch < f->width || f->pitch > 65535 || !IS_ALIGNED(f->width | f->pitch, 16) ||
	    !IS_ALIGNED(f->height, 32))
		return -EINVAL;
	for (i = 0; i < 2; i++)
		if (!m2m_plane_valid(f->src[i], f->width * f->height >> i) ||
		    !m2m_plane_valid(f->dst[i], f->pitch * f->height >> i))
			return -EINVAL;

	if (!ctx || ctx->cfg.info.src.width != f->width || ctx->cfg.info.src.height != f->height ||
	    ctx->cfg.info.dest[0].data.y_stride != f->pitch) {
		mml_m2m_destroy(ctx);
		*cache = NULL;
		ctx = m2m_create(mml, f);
		if (IS_ERR(ctx))
			return PTR_ERR(ctx);
		*cache = ctx;
	}
	task = ctx->task;
	task->job.jobid++;
	task->buf.mapped_dev = client;
	task->buf.flushed = false;
	for (i = 0; i < 2; i++) {
		task->buf.src.dma[i].iova = f->src[i];
		task->buf.src.size[i] = f->width * f->height >> i;
		task->buf.dest[0].dma[i].iova = f->dst[i];
		task->buf.dest[0].size[i] = f->pitch * f->height >> i;
	}
	/* A client without a deadline wants the result as soon as possible.
	 * Refresh it for every frame, including cached configurations.
	 */
	task->end_time = (struct timespec64){};
	if (f->fps) {
		ktime_get_real_ts64(&task->end_time);
		timespec64_add_ns(&task->end_time, NSEC_PER_SEC / f->fps);
	}
	/* The caller pins the mappings and holds ctx_mutex until frame_done. */
	reinit_completion(&ctx->done);
	mml_lock_wake_lock(mml, true);
	mml_core_config_task(&ctx->cfg, task);
	if (!wait_for_completion_timeout(&ctx->done,
					 msecs_to_jiffies(2 * CMDQ_TIMEOUT_DEFAULT))) {
		/* Give CMDQ's per-pipe watchdog the first chance to recover.
		 * Drain callbacks before CPU fallback may overwrite the frame.
		 */
		mml_core_cancel_task(task);
		wait_for_completion(&ctx->done);
		ret = -ETIMEDOUT;
	} else {
		ret = task->err;
	}
	mml_lock_wake_lock(mml, false);

	if (ret) {
		mml_m2m_destroy(ctx);
		*cache = NULL;
	} else {
		task->state = MML_TASK_REUSE;
	}
	return ret;
}
