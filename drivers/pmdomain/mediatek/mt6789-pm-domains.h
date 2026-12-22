/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2022 MediaTek Inc.
 * Copyright (c) 2026 yunluo mainline port
 *
 * MT6789 (Helio G99 / MT8781) power domain support.
 *
 * Data translated from the vendor 5.10 scpsys driver
 * (drivers/soc/mediatek/mtk-scpsys-mt6789.c) into the mainline
 * pmdomain table format.  Vendor BUS_PROT_IGN(IFR_TYPE, set, clr, en,
 * sta, mask) maps to BUS_PROT_WR_IGN(INFRA, mask, set, clr, sta);
 * the vendor "en" offset is not used by the mainline INFRA block.
 */

#ifndef __PMDOMAIN_MEDIATEK_MT6789_PM_DOMAINS_H
#define __PMDOMAIN_MEDIATEK_MT6789_PM_DOMAINS_H

#include <linux/bits.h>

#include <dt-bindings/power/mediatek,mt6789-power.h>
#include "mtk-pm-domains.h"

/*
 * infracfg_ao bus-protection register offsets (vendor scpsys.h values).
 * The MD domain also touches the infra VDNR block.
 */
#define MT6789_TOP_AXI_PROT_EN_SET			0x2a0
#define MT6789_TOP_AXI_PROT_EN_CLR			0x2a4
#define MT6789_TOP_AXI_PROT_EN_STA1			0x228

#define MT6789_TOP_AXI_PROT_EN_1_SET			0x2a8
#define MT6789_TOP_AXI_PROT_EN_1_CLR			0x2ac
#define MT6789_TOP_AXI_PROT_EN_1_STA1			0x258

#define MT6789_TOP_AXI_PROT_EN_2_SET			0x714
#define MT6789_TOP_AXI_PROT_EN_2_CLR			0x718
#define MT6789_TOP_AXI_PROT_EN_2_STA1			0x724

#define MT6789_TOP_AXI_PROT_EN_MM_SET			0x2d4
#define MT6789_TOP_AXI_PROT_EN_MM_CLR			0x2d8
#define MT6789_TOP_AXI_PROT_EN_MM_STA1			0x2ec

#define MT6789_TOP_AXI_PROT_EN_MM_2_SET			0xdcc
#define MT6789_TOP_AXI_PROT_EN_MM_2_CLR			0xdd0
#define MT6789_TOP_AXI_PROT_EN_MM_2_EN			0xdc8
#define MT6789_TOP_AXI_PROT_EN_MM_2_STA1		0xdd8

/* masks, kept from the vendor driver */
#define MT6789_TOP_AXI_PROT_EN_MD			BIT(7)
#define MT6789_TOP_AXI_PROT_EN_INFRA_VDNR_MD		(BIT(0) | BIT(10) | BIT(15))
#define MT6789_TOP_AXI_PROT_EN_CONN			(BIT(13) | BIT(18))
#define MT6789_TOP_AXI_PROT_EN_CONN_2ND			BIT(14)
#define MT6789_TOP_AXI_PROT_EN_1_CONN			BIT(10)
#define MT6789_TOP_AXI_PROT_EN_1_MFG1			BIT(21)
#define MT6789_TOP_AXI_PROT_EN_MFG1			(BIT(21) | BIT(22))
#define MT6789_TOP_AXI_PROT_EN_2_MFG1			(BIT(5) | BIT(6))
#define MT6789_TOP_AXI_PROT_EN_2_MFG1_2ND		BIT(7)
#define MT6789_TOP_AXI_PROT_EN_MM_2_ISP			BIT(8)
#define MT6789_TOP_AXI_PROT_EN_MM_2_ISP_2ND		BIT(9)
#define MT6789_TOP_AXI_PROT_EN_MM_IPE			BIT(16)
#define MT6789_TOP_AXI_PROT_EN_MM_IPE_2ND		BIT(17)
#define MT6789_TOP_AXI_PROT_EN_MM_VDEC			BIT(24)
#define MT6789_TOP_AXI_PROT_EN_MM_VDEC_2ND		BIT(25)
#define MT6789_TOP_AXI_PROT_EN_MM_VENC			BIT(26)
#define MT6789_TOP_AXI_PROT_EN_MM_VENC_2ND		BIT(27)
#define MT6789_TOP_AXI_PROT_EN_MM_DISP			(BIT(10) | BIT(12))
#define MT6789_TOP_AXI_PROT_EN_DISP			(BIT(6) | BIT(23))
#define MT6789_TOP_AXI_PROT_EN_2_AUDIO			BIT(4)
#define MT6789_TOP_AXI_PROT_EN_MM_CAM			(BIT(0) | BIT(2))
#define MT6789_TOP_AXI_PROT_EN_MM_CAM_2ND		(BIT(1) | BIT(3))

static const struct scpsys_domain_data scpsys_domain_data_mt6789[] = {
	[MT6789_POWER_DOMAIN_MD] = {
		.name = "md",
		.sta_mask = BIT(0),
		.ctl_offs = 0x300,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = 0,
		.sram_pdn_ack_bits = 0,
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6789_TOP_AXI_PROT_EN_MD,
					MT6789_TOP_AXI_PROT_EN_SET,
					MT6789_TOP_AXI_PROT_EN_CLR,
					MT6789_TOP_AXI_PROT_EN_STA1),
			BUS_PROT_WR_IGN(INFRA,
					MT6789_TOP_AXI_PROT_EN_INFRA_VDNR_MD,
					MT6789_TOP_AXI_PROT_EN_SET,
					MT6789_TOP_AXI_PROT_EN_CLR,
					MT6789_TOP_AXI_PROT_EN_STA1),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6789_POWER_DOMAIN_CONN] = {
		.name = "conn",
		.sta_mask = BIT(1),
		.ctl_offs = 0x304,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = 0,
		.sram_pdn_ack_bits = 0,
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6789_TOP_AXI_PROT_EN_CONN,
					MT6789_TOP_AXI_PROT_EN_SET,
					MT6789_TOP_AXI_PROT_EN_CLR,
					MT6789_TOP_AXI_PROT_EN_STA1),
			BUS_PROT_WR_IGN(INFRA,
					MT6789_TOP_AXI_PROT_EN_CONN_2ND,
					MT6789_TOP_AXI_PROT_EN_SET,
					MT6789_TOP_AXI_PROT_EN_CLR,
					MT6789_TOP_AXI_PROT_EN_STA1),
			BUS_PROT_WR_IGN(INFRA,
					MT6789_TOP_AXI_PROT_EN_1_CONN,
					MT6789_TOP_AXI_PROT_EN_1_SET,
					MT6789_TOP_AXI_PROT_EN_1_CLR,
					MT6789_TOP_AXI_PROT_EN_1_STA1),
		},
		/* vendor: MTK_SCPD_BYPASS_INIT_ON.  NO KEEP_DEFAULT_OFF here!
	 * With KEEP_DEFAULT_OFF the late "genpd disable unused power domains"
	 * pass cuts the conn domain (breaking LK's pre-boot), and our
	 * re-power-on leaves the conn MCU unclocked (frozen CPUPCR). */
	.caps = 0,
	},
	[MT6789_POWER_DOMAIN_MFG0] = {
		.name = "mfg0",
		.sta_mask = BIT(2),
		.ctl_offs = 0x308,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6789_POWER_DOMAIN_MFG1] = {
		.name = "mfg1",
		.sta_mask = BIT(3),
		.ctl_offs = 0x30c,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6789_TOP_AXI_PROT_EN_1_MFG1,
					MT6789_TOP_AXI_PROT_EN_1_SET,
					MT6789_TOP_AXI_PROT_EN_1_CLR,
					MT6789_TOP_AXI_PROT_EN_1_STA1),
			BUS_PROT_WR_IGN(INFRA,
					MT6789_TOP_AXI_PROT_EN_2_MFG1,
					MT6789_TOP_AXI_PROT_EN_2_SET,
					MT6789_TOP_AXI_PROT_EN_2_CLR,
					MT6789_TOP_AXI_PROT_EN_2_STA1),
			BUS_PROT_WR_IGN(INFRA,
					MT6789_TOP_AXI_PROT_EN_MFG1,
					MT6789_TOP_AXI_PROT_EN_SET,
					MT6789_TOP_AXI_PROT_EN_CLR,
					MT6789_TOP_AXI_PROT_EN_STA1),
			BUS_PROT_WR_IGN(INFRA,
					MT6789_TOP_AXI_PROT_EN_2_MFG1_2ND,
					MT6789_TOP_AXI_PROT_EN_2_SET,
					MT6789_TOP_AXI_PROT_EN_2_CLR,
					MT6789_TOP_AXI_PROT_EN_2_STA1),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6789_POWER_DOMAIN_MFG2] = {
		.name = "mfg2",
		.sta_mask = BIT(4),
		.ctl_offs = 0x310,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6789_POWER_DOMAIN_MFG3] = {
		.name = "mfg3",
		.sta_mask = BIT(5),
		.ctl_offs = 0x314,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6789_POWER_DOMAIN_ISP] = {
		.name = "isp",
		.sta_mask = BIT(13),
		.ctl_offs = 0x334,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6789_TOP_AXI_PROT_EN_MM_2_ISP,
					MT6789_TOP_AXI_PROT_EN_MM_2_SET,
					MT6789_TOP_AXI_PROT_EN_MM_2_CLR,
					MT6789_TOP_AXI_PROT_EN_MM_2_STA1),
			BUS_PROT_WR_IGN(INFRA,
					MT6789_TOP_AXI_PROT_EN_MM_2_ISP_2ND,
					MT6789_TOP_AXI_PROT_EN_MM_2_SET,
					MT6789_TOP_AXI_PROT_EN_MM_2_CLR,
					MT6789_TOP_AXI_PROT_EN_MM_2_STA1),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6789_POWER_DOMAIN_IPE] = {
		.name = "ipe",
		.sta_mask = BIT(15),
		.ctl_offs = 0x33c,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6789_TOP_AXI_PROT_EN_MM_IPE,
					MT6789_TOP_AXI_PROT_EN_MM_SET,
					MT6789_TOP_AXI_PROT_EN_MM_CLR,
					MT6789_TOP_AXI_PROT_EN_MM_STA1),
			BUS_PROT_WR_IGN(INFRA,
					MT6789_TOP_AXI_PROT_EN_MM_IPE_2ND,
					MT6789_TOP_AXI_PROT_EN_MM_SET,
					MT6789_TOP_AXI_PROT_EN_MM_CLR,
					MT6789_TOP_AXI_PROT_EN_MM_STA1),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6789_POWER_DOMAIN_VDEC] = {
		.name = "vdec",
		.sta_mask = BIT(16),
		.ctl_offs = 0x340,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6789_TOP_AXI_PROT_EN_MM_VDEC,
					MT6789_TOP_AXI_PROT_EN_MM_SET,
					MT6789_TOP_AXI_PROT_EN_MM_CLR,
					MT6789_TOP_AXI_PROT_EN_MM_STA1),
			BUS_PROT_WR_IGN(INFRA,
					MT6789_TOP_AXI_PROT_EN_MM_VDEC_2ND,
					MT6789_TOP_AXI_PROT_EN_MM_SET,
					MT6789_TOP_AXI_PROT_EN_MM_CLR,
					MT6789_TOP_AXI_PROT_EN_MM_STA1),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6789_POWER_DOMAIN_VENC] = {
		.name = "venc",
		.sta_mask = BIT(18),
		.ctl_offs = 0x348,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6789_TOP_AXI_PROT_EN_MM_VENC,
					MT6789_TOP_AXI_PROT_EN_MM_SET,
					MT6789_TOP_AXI_PROT_EN_MM_CLR,
					MT6789_TOP_AXI_PROT_EN_MM_STA1),
			BUS_PROT_WR_IGN(INFRA,
					MT6789_TOP_AXI_PROT_EN_MM_VENC_2ND,
					MT6789_TOP_AXI_PROT_EN_MM_SET,
					MT6789_TOP_AXI_PROT_EN_MM_CLR,
					MT6789_TOP_AXI_PROT_EN_MM_STA1),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6789_POWER_DOMAIN_DISP] = {
		.name = "disp",
		.sta_mask = BIT(21),
		.ctl_offs = 0x354,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6789_TOP_AXI_PROT_EN_MM_DISP,
					MT6789_TOP_AXI_PROT_EN_MM_SET,
					MT6789_TOP_AXI_PROT_EN_MM_CLR,
					MT6789_TOP_AXI_PROT_EN_MM_STA1),
			BUS_PROT_WR_IGN(INFRA,
					MT6789_TOP_AXI_PROT_EN_DISP,
					MT6789_TOP_AXI_PROT_EN_SET,
					MT6789_TOP_AXI_PROT_EN_CLR,
					MT6789_TOP_AXI_PROT_EN_STA1),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6789_POWER_DOMAIN_AUDIO] = {
		.name = "audio",
		.sta_mask = BIT(22),
		.ctl_offs = 0x358,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6789_TOP_AXI_PROT_EN_2_AUDIO,
					MT6789_TOP_AXI_PROT_EN_2_SET,
					MT6789_TOP_AXI_PROT_EN_2_CLR,
					MT6789_TOP_AXI_PROT_EN_2_STA1),
		},
	},
	[MT6789_POWER_DOMAIN_CAM] = {
		.name = "cam",
		.sta_mask = BIT(23),
		.ctl_offs = 0x35c,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6789_TOP_AXI_PROT_EN_MM_CAM,
					MT6789_TOP_AXI_PROT_EN_MM_SET,
					MT6789_TOP_AXI_PROT_EN_MM_CLR,
					MT6789_TOP_AXI_PROT_EN_MM_STA1),
			BUS_PROT_WR_IGN(INFRA,
					MT6789_TOP_AXI_PROT_EN_MM_CAM_2ND,
					MT6789_TOP_AXI_PROT_EN_MM_SET,
					MT6789_TOP_AXI_PROT_EN_MM_CLR,
					MT6789_TOP_AXI_PROT_EN_MM_STA1),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6789_POWER_DOMAIN_CAM_RAWA] = {
		.name = "cam_rawa",
		.sta_mask = BIT(24),
		.ctl_offs = 0x360,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6789_POWER_DOMAIN_CAM_RAWB] = {
		.name = "cam_rawb",
		.sta_mask = BIT(25),
		.ctl_offs = 0x364,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
};

static const struct scpsys_soc_data mt6789_scpsys_data = {
	.domains_data = scpsys_domain_data_mt6789,
	.num_domains = ARRAY_SIZE(scpsys_domain_data_mt6789),
};

#endif /* __PMDOMAIN_MEDIATEK_MT6789_PM_DOMAINS_H */
