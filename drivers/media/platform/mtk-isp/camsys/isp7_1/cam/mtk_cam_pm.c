// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2016 MediaTek Inc.
 * Author: Tiffany Lin <tiffany.lin@mediatek.com>
 *
 */

#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/remoteproc.h>
#include <soc/mediatek/smi.h>
#include <linux/slab.h>
#include <linux/module.h>
#include <linux/of_device.h>
#include <linux/of.h>
#include <linux/component.h>
#include "mtk_cam.h"

#include "mtk_cam_pm.h"

#define LARB_ID_13  13
#define LARB_ID_14  14
#define LARB_ID_25  25
#define LARB_ID_26  26

int mtk_cam_ccu_start(struct mtk_cam_ccu *ccu, const char *compatible,
		      struct regulator *supply)
{
	struct device_node *np;
	struct rproc *rproc;
	phandle id;
	int ret;

	if (ccu->rproc)
		return -EBUSY;

	/* A board can use the ISP or SENINF without a camera CCU. */
	np = of_find_compatible_node(NULL, NULL, compatible);
	if (!of_device_is_available(np)) {
		of_node_put(np);
		return 0;
	}

	ret = of_property_read_u32(np, "mediatek,ccu_rproc", &id);
	of_node_put(np);
	if (ret)
		return ret;

	rproc = rproc_get_by_phandle(id);
	if (!rproc)
		return -ENODEV;

	ret = rproc_boot(rproc);
	if (ret)
		goto put_rproc;

	if (!IS_ERR_OR_NULL(supply)) {
		ret = regulator_enable(supply);
		if (ret) {
			rproc_shutdown(rproc);
			goto put_rproc;
		}
		ccu->supply = supply;
	}
	ccu->rproc = rproc;
	return 0;

put_rproc:
	rproc_put(rproc);
	return ret;
}

void mtk_cam_ccu_stop(struct mtk_cam_ccu *ccu)
{
	if (!ccu->rproc)
		return;

	/* A shared rail can be enabled by another consumer. */
	if (ccu->supply) {
		regulator_disable(ccu->supply);
		ccu->supply = NULL;
	}
	rproc_shutdown(ccu->rproc);
	rproc_put(ccu->rproc);
	ccu->rproc = NULL;
}

struct mtk_cam_larb_device {
	unsigned int	larb_id;
	struct device	*dev;
	struct mtk_cam_device *cam;
};

static int mtk_cam_pm_component_bind(struct device *dev, struct device *master,
				  void *data)
{
	struct mtk_cam_larb_device *larb_dev = dev_get_drvdata(dev);
	struct mtk_cam_device *cam_dev = data;
	struct mtk_larb *larb = &cam_dev->larb;

	dev_info(dev, "%s: dev:0x%x, id=%d\n", __func__, dev, larb_dev->larb_id);

	larb_dev->cam = cam_dev;
	switch (larb_dev->larb_id) {
	case LARB_ID_13:
		larb->devs[CAMSYS_LARB_13] = dev;
		break;
	case LARB_ID_14:
		larb->devs[CAMSYS_LARB_14] = dev;
		break;
	case LARB_ID_25:
		larb->devs[CAMSYS_LARB_25] = dev;
		break;
	case LARB_ID_26:
		larb->devs[CAMSYS_LARB_26] = dev;
		break;
	}

	larb->cam_dev = cam_dev->dev;
	return 0;
}

static void mtk_cam_pm_component_unbind(struct device *dev, struct device *master,
				     void *data)
{
	struct mtk_cam_larb_device *larb_dev = dev_get_drvdata(dev);
	struct mtk_cam_device *cam_dev = data;
	struct mtk_larb *larb = &cam_dev->larb;

	dev_info(dev, "%s id=%d\n", __func__, larb_dev->larb_id);

	switch (larb_dev->larb_id) {
	case LARB_ID_13:
		larb->devs[CAMSYS_LARB_13] = NULL;
		break;
	case LARB_ID_14:
		larb->devs[CAMSYS_LARB_14] = NULL;
		break;
	case LARB_ID_25:
		larb->devs[CAMSYS_LARB_25] = NULL;
		break;
	case LARB_ID_26:
		larb->devs[CAMSYS_LARB_26] = NULL;
		break;
	}
}

static const struct component_ops mtk_cam_pm_component_ops = {
	.bind = mtk_cam_pm_component_bind,
	.unbind = mtk_cam_pm_component_unbind,
};

static int mtk_cam_larb_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_cam_larb_device   *larb_dev;
	int ret;

	dev_info(dev, "%s\n", __func__);
	larb_dev = devm_kzalloc(dev, sizeof(*dev), GFP_KERNEL);
	if (!larb_dev)
		return -ENOMEM;
	if (dma_set_mask_and_coherent(dev, DMA_BIT_MASK(34)))
		dev_info(dev, "%s: No suitable DMA available\n", __func__);

	if (!dev->dma_parms) {
		dev->dma_parms =
			devm_kzalloc(dev, sizeof(*dev->dma_parms), GFP_KERNEL);
		if (!dev->dma_parms)
			return -ENOMEM;
	}

	if (dev->dma_parms)
		dma_set_max_seg_size(dev, UINT_MAX);

	ret = of_property_read_u32(dev->of_node, "mediatek,larb-id",
				   &larb_dev->larb_id);
	if (ret != 0)
		return ret;

	larb_dev->dev = dev;
	dev_set_drvdata(dev, larb_dev);

	pm_runtime_enable(dev);

	return component_add(dev, &mtk_cam_pm_component_ops);
}

static void mtk_cam_larb_remove(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;

	pm_runtime_disable(dev);

	component_del(dev, &mtk_cam_pm_component_ops);
}

static const struct of_device_id mtk_cam_larb_match[] = {
	{.compatible = "mediatek,camisp-larb",},
	{},
};

//MODULE_DEVICE_TABLE(of, mtk_cam_larb_match);

struct platform_driver mtk_cam_larb_driver = {
	.probe  = mtk_cam_larb_probe,
	.remove = mtk_cam_larb_remove,
	.driver = {
		.name   = "mtk-cam-larb",
		.of_match_table = of_match_ptr(mtk_cam_larb_match),
	},
};
//module_platform_driver(mtk_cam_larb_driver);

//MODULE_LICENSE("GPL v2");
//MODULE_DESCRIPTION("Mediatek video camera isp larb driver");
