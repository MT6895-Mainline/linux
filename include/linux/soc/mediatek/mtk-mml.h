/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_SOC_MEDIATEK_MTK_MML_H
#define _LINUX_SOC_MEDIATEK_MTK_MML_H

#include <linux/errno.h>
#include <linux/types.h>

struct device;
struct mtk_mml_client;

/* Already mapped Y and UV planes. The caller owns both mappings until return.
 * Width and height include MM21 padding, pitch is the linear stride in bytes.
 */
struct mtk_mml_mm21_frame {
	dma_addr_t src[2], dst[2];
	u32 width, height, pitch;
	u32 fps; /* Requested frame rate, or zero for immediate completion. */
};

#if IS_REACHABLE(CONFIG_MTK_MML)
struct mtk_mml_client *devm_mtk_mml_get(struct device *dev);
int mtk_mml_mm21_to_nv12(struct mtk_mml_client *client,
			 const struct mtk_mml_mm21_frame *frame);
#else
static inline struct mtk_mml_client *devm_mtk_mml_get(struct device *dev)
{
	return NULL;
}

static inline int mtk_mml_mm21_to_nv12(struct mtk_mml_client *client,
				       const struct mtk_mml_mm21_frame *frame)
{
	return -EOPNOTSUPP;
}
#endif
#endif
