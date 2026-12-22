// SPDX-License-Identifier: GPL-2.0

#include <linux/bits.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#include <dt-bindings/clock/mediatek,mt6789-clk.h>

#define MFG_CG_CON			0x000
#define MFG_CG_SET			0x004
#define MFG_CG_CLR			0x008
#define MFG_BG3D			BIT(0)
#define MFG_ASYNC_CON			0x020
#define MFG_MEM_CG			GENMASK(25, 22)
#define MFG_ASYNC_CON_1			0x024
#define MFG_FAXI_CK_SOC_IN		BIT(0)
#define MFG_GLOBAL_CON			0x0b0
#define MFG_CLK_FREE_RUN		GENMASK(10, 9)
#define MFG_AXI_IN_FREE_RUN		BIT(8)
#define MFG_PWR_CG_FREE_RUN		BIT(19)
#define MFG_QCHANNEL_CON		0x0b4
#define MFG_QCHANNEL_ENABLE		BIT(4)
#define MFG_I2M_PROTECTOR_CFG		0xf60
#define MFG_GPM_ENABLE			BIT(0)

struct mt6789_bg3d {
	struct clk_hw hw;
	void __iomem *base;
};

static int mt6789_bg3d_enable(struct clk_hw *hw)
{
	void __iomem *base = container_of(hw, struct mt6789_bg3d, hw)->base;
	u32 val;

	writel(MFG_BG3D, base + MFG_CG_CLR);
	if (readl(base + MFG_CG_CON) & MFG_BG3D) {
		writel(MFG_BG3D, base + MFG_CG_SET);
		return -EIO;
	}

	/* MFG1 loses the external clock and AXI handshake state at idle. */
	val = readl(base + MFG_ASYNC_CON);
	writel(val | MFG_MEM_CG, base + MFG_ASYNC_CON);
	val = readl(base + MFG_GLOBAL_CON);
	writel(val & ~MFG_CLK_FREE_RUN, base + MFG_GLOBAL_CON);
	val = readl(base + MFG_QCHANNEL_CON);
	writel(val | MFG_QCHANNEL_ENABLE, base + MFG_QCHANNEL_CON);
	val = readl(base + MFG_GLOBAL_CON);
	val = (val | MFG_PWR_CG_FREE_RUN) & ~MFG_AXI_IN_FREE_RUN;
	writel(val, base + MFG_GLOBAL_CON);
	val = readl(base + MFG_ASYNC_CON_1);
	writel(val | MFG_FAXI_CK_SOC_IN, base + MFG_ASYNC_CON_1);
	val = readl(base + MFG_I2M_PROTECTOR_CFG);
	writel(val | MFG_GPM_ENABLE, base + MFG_I2M_PROTECTOR_CFG);

	return 0;
}

static void mt6789_bg3d_disable(struct clk_hw *hw)
{
	void __iomem *base = container_of(hw, struct mt6789_bg3d, hw)->base;

	writel(MFG_BG3D, base + MFG_CG_SET);
	readl(base + MFG_CG_CON);
}

/*
 * The register bank is inaccessible when the shader domains are off.
 * Omit is_enabled so clock queries use the framework's enable count.
 */
static const struct clk_ops mt6789_bg3d_ops = {
	.enable = mt6789_bg3d_enable,
	.disable = mt6789_bg3d_disable,
};

static int mt6789_mfgcfg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_hw_onecell_data *clks;
	struct mt6789_bg3d *bg3d;
	int ret;

	clks = devm_kzalloc(dev, struct_size(clks, hws, 1), GFP_KERNEL);
	if (!clks)
		return -ENOMEM;

	bg3d = devm_kzalloc(dev, sizeof(*bg3d), GFP_KERNEL);
	if (!bg3d)
		return -ENOMEM;

	bg3d->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(bg3d->base))
		return PTR_ERR(bg3d->base);

	bg3d->hw.init = CLK_HW_INIT("mfgcfg_bg3d", "mfg_pll_ck",
				    &mt6789_bg3d_ops, CLK_SET_RATE_PARENT);
	ret = devm_clk_hw_register(dev, &bg3d->hw);
	if (ret)
		return ret;

	clks->num = 1;
	clks->hws[CLK_MFGCFG_BG3D] = &bg3d->hw;

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, clks);
}

static const struct of_device_id of_match_clk_mt6789_mfgcfg[] = {
	{ .compatible = "mediatek,mt6789-mfgcfg" },
	{}
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6789_mfgcfg);

static struct platform_driver clk_mt6789_mfgcfg_drv = {
	.probe = mt6789_mfgcfg_probe,
	.driver = {
		.name = "clk-mt6789-mfgcfg",
		.of_match_table = of_match_clk_mt6789_mfgcfg,
	},
};
module_platform_driver(clk_mt6789_mfgcfg_drv);

MODULE_DESCRIPTION("MediaTek MT6789 GPU mfg clocks driver");
MODULE_LICENSE("GPL");
