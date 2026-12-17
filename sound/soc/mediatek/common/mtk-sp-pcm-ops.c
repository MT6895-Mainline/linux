// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 * Author: Kai Chieh Chuang <kaichieh.chuang@mediatek.com>
 */

#include <linux/io.h>
#include <linux/module.h>
#include <sound/pcm_params.h>

#include "mtk-sp-pcm-ops.h"
#include "mtk-afe-platform-driver.h"
#include "mtk-base-afe.h"
#include "mtk-afe-fe-dai.h"
#include "mtk-afe-external.h"
#include "mtk-mmap-ion.h"
#if IS_ENABLED(CONFIG_SND_SOC_MTK_SRAM)
#include "mtk-sram-manager.h"
#endif
#if IS_ENABLED(CONFIG_SND_SOC_MTK_AUDIO_DSP)
#include "../audio_dsp/mtk-dsp-common_define.h"
#include "../audio_dsp/mtk-dsp-common.h"
#include "../audio_dsp/mtk-dsp-mem-control.h"
#endif

int mtk_sp_pcm_new(struct snd_soc_component *component,
		   struct snd_soc_pcm_runtime *rtd)
{
	size_t size;
	struct snd_pcm *pcm = rtd->pcm;
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(component);

	size = afe->mtk_afe_hardware->buffer_bytes_max;
	snd_pcm_lib_preallocate_pages_for_all(pcm, SNDRV_DMA_TYPE_DEV,
					      afe->dev, 0, size);

	rtd->ops.ack = mtk_afe_pcm_ack;
	snd_pcm_set_ops(pcm, SNDRV_PCM_STREAM_PLAYBACK, &rtd->ops);

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_sp_pcm_new);

/* Phone DAIs may use SRAM or a shared buffer instead of ALSA-managed DMA. */
static int mtk_sp_alloc_buffer(struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params,
			       struct snd_soc_dai *dai)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mtk_base_afe_memif *memif = &afe->memif[snd_soc_rtd_to_cpu(rtd, 0)->id];
	struct snd_pcm_runtime *runtime = substream->runtime;
	size_t bytes = params_buffer_bytes(params);
	int ret;

#if IS_ENABLED(CONFIG_SND_SOC_MTK_SRAM)
	/* A repeated hw_params may change the size or backing store. */
	if (memif->using_sram) {
		mtk_audio_sram_free(afe->sram, substream);
		memif->using_sram = 0;
	}
#endif

	if (memif->use_mmap_share_mem) {
		unsigned long addr;
		void *area;

		if (memif->use_mmap_share_mem == 1)
			mtk_get_mmap_dl_buffer(&addr, &area);
		else if (memif->use_mmap_share_mem == 2)
			mtk_get_mmap_ul_buffer(&addr, &area);
		else
			return -EINVAL;

		if (!area)
			return -ENOMEM;

		runtime->dma_area = area;
		runtime->dma_addr = addr;
		runtime->dma_bytes = min_t(size_t, bytes, MMAP_BUFFER_SIZE);
		return 0;
	}

	runtime->dma_bytes = bytes;
#if IS_ENABLED(CONFIG_SND_SOC_MTK_SRAM)
	if (afe->sram && !memif->use_dram_only &&
	    !mtk_audio_sram_allocate(afe->sram, &runtime->dma_addr, &runtime->dma_area,
				     bytes, substream, params_format(params), false)) {
		memif->using_sram = 1;
		return 0;
	}
#endif
#if IS_ENABLED(CONFIG_MTK_VOW_SUPPORT)
	if (memif->vow_barge_in_enable) {
		ret = notify_allocate_mem(NOTIFIER_VOW_ALLOCATE_MEM, substream);
		return ret == NOTIFY_STOP ? 0 : -EINVAL;
	}
#endif
#if IS_ENABLED(CONFIG_SND_SOC_MTK_AUDIO_DSP)
	if (memif->use_adsp_share_mem)
		return mtk_adsp_allocate_mem(substream, bytes);
#endif
#if IS_ENABLED(CONFIG_MTK_ULTRASND_PROXIMITY)
	if (memif->scp_ultra_enable) {
		ret = notify_allocate_mem(NOTIFIER_ULTRASOUND_ALLOCATE_MEM, substream);
		return ret == NOTIFY_STOP ? 0 : -EINVAL;
	}
#endif

	ret = snd_pcm_lib_malloc_pages(substream, bytes);
	return ret < 0 ? ret : 0;
}

int mtk_sp_fe_hw_params(struct snd_pcm_substream *substream,
			struct snd_pcm_hw_params *params, struct snd_soc_dai *dai)
{
	int ret;

	ret = mtk_sp_alloc_buffer(substream, params, dai);
	if (ret < 0)
		return ret;

	ret = mtk_afe_fe_hw_params(substream, params, dai);
	if (ret)
		return ret;

#if IS_ENABLED(CONFIG_SND_SOC_MTK_AUDIO_DSP)
	afe_pcm_ipi_to_dsp(AUDIO_DSP_TASK_PCM_HWPARAM, substream, params, dai,
			   snd_soc_dai_get_drvdata(dai));
#endif
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_sp_fe_hw_params);

int mtk_sp_fe_hw_free(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mtk_base_afe_memif *memif = &afe->memif[snd_soc_rtd_to_cpu(rtd, 0)->id];

#if IS_ENABLED(CONFIG_SND_SOC_MTK_AUDIO_DSP)
	afe_pcm_ipi_to_dsp(AUDIO_DSP_TASK_PCM_HWFREE, substream, NULL, dai, afe);
#endif
#if IS_ENABLED(CONFIG_SND_SOC_MTK_SRAM)
	if (memif->using_sram) {
		memif->using_sram = 0;
		return mtk_audio_sram_free(afe->sram, substream);
	}
#endif

	mtk_afe_fe_hw_free(substream, dai);
	if (memif->use_mmap_share_mem)
		return 0;

#if IS_ENABLED(CONFIG_SND_SOC_MTK_AUDIO_DSP)
	if (is_adsp_genpool_addr_valid(substream))
		return mtk_adsp_free_mem(substream);
#endif
#if IS_ENABLED(CONFIG_MTK_ULTRASND_PROXIMITY)
	if (memif->scp_ultra_enable)
		return 0;
#endif
#if IS_ENABLED(CONFIG_MTK_VOW_SUPPORT)
	if (memif->vow_barge_in_enable)
		return 0;
#endif
	return snd_pcm_lib_free_pages(substream);
}
EXPORT_SYMBOL_GPL(mtk_sp_fe_hw_free);

int mtk_sp_fe_prepare(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	int ret;

	ret = mtk_afe_fe_prepare(substream, dai);
	if (ret)
		return ret;

	/* Normalize 32-bit userspace stop thresholds on a 64-bit kernel. */
	if (substream->runtime->stop_threshold == U32_MAX)
		substream->runtime->stop_threshold = ULONG_MAX;
	if (substream->runtime->stop_threshold == S32_MAX)
		substream->runtime->stop_threshold = LONG_MAX;

#if IS_ENABLED(CONFIG_SND_SOC_MTK_AUDIO_DSP)
	afe_pcm_ipi_to_dsp(AUDIO_DSP_TASK_PCM_PREPARE, substream, NULL, dai,
			   snd_soc_dai_get_drvdata(dai));
#endif
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_sp_fe_prepare);

/* clean buffer that have already been play to HW, to minimize pop when xrun */
#define CLEAR_BUFFER_US 600
int mtk_sp_clean_written_buffer_ack(struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	unsigned int size_per_frame = runtime->frame_bits / 8;
	snd_pcm_uframes_t avail = snd_pcm_playback_avail(runtime);
	unsigned int copy_size = word_size_align(avail * size_per_frame);
	snd_pcm_uframes_t appl_ofs = runtime->control->appl_ptr %
				     runtime->buffer_size;
	unsigned int write_idx = appl_ofs * size_per_frame;
	unsigned int max_clear_buffer_size;

	max_clear_buffer_size = word_size_align(runtime->rate *
						CLEAR_BUFFER_US *
						size_per_frame / 1000000);

	if (copy_size == 0)
		return 0;

	if (copy_size > max_clear_buffer_size)
		copy_size = max_clear_buffer_size;

	if (write_idx + copy_size < runtime->dma_bytes) {
		memset_io(runtime->dma_area + write_idx, 0, copy_size);
	} else {
		unsigned int size_1 = 0, size_2 = 0;

		size_1 = word_size_align(runtime->dma_bytes - write_idx);
		size_2 = word_size_align(copy_size - size_1);

		memset_io(runtime->dma_area + write_idx, 0, size_1);
		memset_io(runtime->dma_area, 0, size_2);
	}

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_sp_clean_written_buffer_ack);

MODULE_DESCRIPTION("Mediatek Smart Phone PCM Operation");
MODULE_AUTHOR("Kai Chieh Chuang <kaichieh.chuang@mediatek.com>");
MODULE_LICENSE("GPL v2");
