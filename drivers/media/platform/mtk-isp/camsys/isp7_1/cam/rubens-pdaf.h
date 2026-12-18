/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef RUBENS_PDAF_H
#define RUBENS_PDAF_H

#include <linux/of.h>

static inline bool rubens_request_pd(unsigned int pipe_id, unsigned int node_id)
{
	return IS_ENABLED(CONFIG_XIAOMI_RUBENS) && is_raw_subdev(pipe_id) &&
		node_id == MTK_RAW_MAIN_STREAM_SV_1_OUT &&
		of_machine_is_compatible("xiaomi,rubens");
}

/*
 * The RAW sv-imgo-1 node shares the request and completion of the RAW
 * pipeline. CAMSV has one shadow address, not a FIFO of DMA pointers.
 * Stage the request's own address with its RAW command queue. Staging
 * every pending request at QBUF would overwrite the first destinations
 * before the first sensor frame, and again after any scheduling delay.
 */
static inline void rubens_apply_pd(struct mtk_cam_ctx *ctx,
				   struct mtk_cam_request_stream_data *s_data)
{
	struct mtk_camsv_device *sv;
	struct mtk_cam_buffer *buf;

	if (!IS_ENABLED(CONFIG_XIAOMI_RUBENS) || !ctx->used_sv_num ||
	    !ctx->used_raw_num || !s_data || !is_raw_subdev(s_data->pipe_id))
		return;

	buf = mtk_cam_s_data_get_vbuf(s_data, MTK_RAW_MAIN_STREAM_SV_1_OUT);
	if (!buf || !buf->daddr || !buf->vbb.vb2_buf.request ||
	    !rubens_request_pd(s_data->pipe_id, MTK_RAW_MAIN_STREAM_SV_1_OUT))
		return;

	sv = get_camsv_dev(ctx->cam, ctx->sv_pipe[0]);
	if (sv)
		mtk_cam_sv_enquehwbuf(sv, buf->daddr, s_data->frame_seq_no);
}
#endif
