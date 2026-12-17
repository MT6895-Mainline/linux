/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2019 MediaTek Inc.
 * Author: Kai Chieh Chuang <kaichieh.chuang@mediatek.com>
 */

#ifndef _MTK_SP_PLATFORM_DRIVER_H_
#define _MTK_SP_PLATFORM_DRIVER_H_

#include <sound/soc.h>

int mtk_sp_pcm_new(struct snd_soc_component *component,
		   struct snd_soc_pcm_runtime *rtd);
int mtk_sp_fe_hw_params(struct snd_pcm_substream *substream,
			struct snd_pcm_hw_params *params, struct snd_soc_dai *dai);
int mtk_sp_fe_hw_free(struct snd_pcm_substream *substream, struct snd_soc_dai *dai);
int mtk_sp_fe_prepare(struct snd_pcm_substream *substream, struct snd_soc_dai *dai);
int mtk_sp_clean_written_buffer_ack(struct snd_pcm_substream *substream);
#endif
