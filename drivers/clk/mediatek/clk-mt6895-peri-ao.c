// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6895 pericfg_ao bus clock gates (minimal).
 *
 * The stock clk-mt6895-peri.c registers the full pericfg gate set against
 * topckgen parents. This provider covers the BTIF and PWM paths.
 *
 * The gates and muxes use a direct ioremap of the pericfg_ao block. The
 * regmap path depends on syscon provider ordering that made probe fail on
 * this kernel, and a dead BTIF clock hangs the whole AP bus when the BT
 * stack touches its FIFOs.
 *
 * Register layout from the stock driver: PERAO0 bits at 0x3c, PERAO1 bits
 * at 0x40, both direct RMW, on the pericfg_ao block (0x11036000).
 */

#include <dt-bindings/clock/mt6895-clk.h>
#include <linux/clk-provider.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>

#define PERAO_PWM_CLK_SEL 0x20
#define PERAO0_CG_OFS 0x3c
#define PERAO0_BTIF_BIT 14
#define PERAO1_DMA_BCLK_OFS 0x40
#define PERAO1_DMA_BCLK_BIT 5

static DEFINE_SPINLOCK(peri_ao_lock);

struct peri_ao_clk_data {
struct clk_hw_onecell_data *onedata; /* indexed by CLK_PERAOP_* ids */
void __iomem *base;
};

static struct clk_hw *peri_ao_of_clk_get_hw(struct of_phandle_args *clkspec,
    void *_data)
{
struct peri_ao_clk_data *d = _data;
unsigned int idx = clkspec->args[0];

if (idx >= d->onedata->num || !d->onedata->hws[idx])
return ERR_PTR(-ENOENT);
return d->onedata->hws[idx];
}

/* The vendor PWM HAL uses 26 MHz (selector 1) for IR transmission. */
static const struct clk_parent_data pwm_parents[] = {
	{ .name = "clk32k" }, { .name = "clk26m" }, { .name = "pwm_ck" },
};

/* Selector 2 is the vendor's unrecommended 78 MHz source. */
static const u32 pwm_parent_values[] = { 0, 1, 3 };

static const struct {
	unsigned int id;
	const char *name;
	u8 mux_shift;
	u8 gate_bit;
} pwm_clks[] = {
	{ CLK_PERAOP_0_PWM_BCLK,   "peraop_0_pwm_bclk",   12,  9 },
	{ CLK_PERAOP_0_PWM_FBCLK1, "peraop_0_pwm_fbclk1", 20, 10 },
	{ CLK_PERAOP_0_PWM_FBCLK2, "peraop_0_pwm_fbclk2", 18, 11 },
	{ CLK_PERAOP_0_PWM_FBCLK3, "peraop_0_pwm_fbclk3", 16, 12 },
	{ CLK_PERAOP_0_PWM_FBCLK4, "peraop_0_pwm_fbclk4", 14, 13 },
};

static int peri_ao_register_pwm_clks(struct device *dev, struct peri_ao_clk_data *d)
{
	struct clk_hw **hws = d->onedata->hws;
	struct clk_hw *hw;
	unsigned int i;

	hw = devm_clk_hw_register_gate(dev, "peraop_0_pwm_hclk", "peri_axi_ck", 0,
				       d->base + PERAO0_CG_OFS, 8,
				       CLK_GATE_SET_TO_DISABLE, &peri_ao_lock);
	if (IS_ERR(hw))
		return PTR_ERR(hw);
	hws[CLK_PERAOP_0_PWM_HCLK] = hw;

	for (i = 0; i < ARRAY_SIZE(pwm_clks); i++) {
		struct clk_mux *mux;
		struct clk_gate *gate;

		mux = devm_kzalloc(dev, sizeof(*mux), GFP_KERNEL);
		gate = devm_kzalloc(dev, sizeof(*gate), GFP_KERNEL);
		if (!mux || !gate)
			return -ENOMEM;

		mux->reg = d->base + PERAO_PWM_CLK_SEL;
		mux->mask = 0x3;
		mux->shift = pwm_clks[i].mux_shift;
		mux->table = pwm_parent_values;
		mux->lock = &peri_ao_lock;
		gate->reg = d->base + PERAO0_CG_OFS;
		gate->bit_idx = pwm_clks[i].gate_bit;
		gate->flags = CLK_GATE_SET_TO_DISABLE;
		gate->lock = &peri_ao_lock;

		hw = devm_clk_hw_register_composite_pdata(dev, pwm_clks[i].name,
				pwm_parents, ARRAY_SIZE(pwm_parents),
				&mux->hw, &clk_mux_ops, NULL, NULL,
				&gate->hw, &clk_gate_ops, 0);
		if (IS_ERR(hw))
			return PTR_ERR(hw);
		hws[pwm_clks[i].id] = hw;
	}

	return 0;
}

static int peri_ao_clk_probe(struct platform_device *pdev)
{
struct device *dev = &pdev->dev;
struct peri_ao_clk_data *d;
struct clk_hw_onecell_data *onedata;
int ret;

d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
if (!d)
return -ENOMEM;

d->base = devm_platform_ioremap_resource(pdev, 0);
if (IS_ERR(d->base))
return PTR_ERR(d->base);

onedata = devm_kzalloc(dev, struct_size(onedata, hws, CLK_PERAO_NR_CLK),
       GFP_KERNEL);
if (!onedata)
return -ENOMEM;
onedata->num = CLK_PERAO_NR_CLK;
d->onedata = onedata;

	onedata->hws[CLK_PERAOP_0_BTIF] =
		devm_clk_hw_register_gate(dev, "peraop_0_btif", "clk26m", 0,
					  d->base + PERAO0_CG_OFS,
					  PERAO0_BTIF_BIT, 0, &peri_ao_lock);
	if (IS_ERR(onedata->hws[CLK_PERAOP_0_BTIF]))
		return PTR_ERR(onedata->hws[CLK_PERAOP_0_BTIF]);

onedata->hws[CLK_PERAOP_1_DMA_BCLK] =
devm_clk_hw_register_gate(dev, "peraop_1_dma_bclk", "clk26m",
  0, d->base + PERAO1_DMA_BCLK_OFS,
  PERAO1_DMA_BCLK_BIT, 0,
  &peri_ao_lock);
if (IS_ERR(onedata->hws[CLK_PERAOP_1_DMA_BCLK]))
return PTR_ERR(onedata->hws[CLK_PERAOP_1_DMA_BCLK]);

	ret = peri_ao_register_pwm_clks(dev, d);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to register PWM clocks\n");

ret = devm_of_clk_add_hw_provider(dev, peri_ao_of_clk_get_hw, d);
if (ret)
return ret;

platform_set_drvdata(pdev, d);
dev_info(dev, "pericfg_ao BTIF and PWM clocks registered\n");
return 0;
}

static const struct of_device_id of_match_clk_mt6895_peri_ao[] = {
{ .compatible = "mediatek,mt6895-pericfg-ao" },
{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6895_peri_ao);

static struct platform_driver clk_mt6895_peri_ao_drv = {
.probe = peri_ao_clk_probe,
.driver = {
.name = "clk-mt6895-peri_ao",
.of_match_table = of_match_clk_mt6895_peri_ao,
},
};
module_platform_driver(clk_mt6895_peri_ao_drv);

MODULE_LICENSE("GPL");
