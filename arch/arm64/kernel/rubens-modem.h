/* SPDX-License-Identifier: GPL-2.0 */
#include <linux/unaligned.h>

/* The firmware FDT mapping expires before we can allocate the writable DTB. */
static struct {
	u8 info[64];
	int len;
	bool v2;
	char slot[2];
	__be32 rf, model;
	bool has_rf, has_model;
} rubens_md __initdata;

static void __init rubens_capture_modem(const void *fdt)
{
	int chosen = fdt_path_offset(fdt, "/chosen");
	const void *p;
	int len;

	if (chosen < 0)
		return;
	p = fdt_getprop(fdt, chosen, "xiaomi,boot-slot", &len);
	if (p && len == 2 && (!memcmp(p, "a", 2) || !memcmp(p, "b", 2)))
		memcpy(rubens_md.slot, p, 2);
	p = fdt_getprop(fdt, chosen, "mediatek,md_drdi_rf_set_idx", &len);
	if (p && len == 4) {
		memcpy(&rubens_md.rf, p, 4);
		rubens_md.has_rf = true;
	}
	p = fdt_getprop(fdt, chosen, "mediatek,md_product_name_model_id", &len);
	if (p && len == 4) {
		memcpy(&rubens_md.model, p, 4);
		rubens_md.has_model = true;
	}
	p = fdt_getprop(fdt, chosen, "ccci,modem_info_v2", &len);
	rubens_md.v2 = !!p;
	if (!p)
		p = fdt_getprop(fdt, chosen, "ccci,modem_info", &len);
	if (p && len >= (rubens_md.v2 ? 44 : 16) && len <= sizeof(rubens_md.info)) {
		memcpy(rubens_md.info, p, len);
		rubens_md.len = len;
	}
	pr_info("Rubens MD1: LK slot=%s info=%d rf=%d model=%d\n",
		rubens_md.slot, rubens_md.len, rubens_md.has_rf, rubens_md.has_model);
}

static void __init rubens_publish_modem(void)
{
	const u8 *p = rubens_md.info;
	const void *src = initial_boot_params;
	int size = fdt_totalsize(src) + 1024;
	int off, i;
	void *dt;
	const char * const devices[] = {
		"mediatek,ccci_md_scp", "mediatek,ccci_ccif",
		"mediatek,dpmaif", "mediatek,mddriver",
	};

	if (!rubens_md.len)
		return;
	/* CCCI maps the complete 64 KiB tag area. Only accept our no-map range. */
	off = fdt_node_offset_by_compatible(src, -1, "mediatek,ccci_tag_mem");
	if (off < 0)
		return;
	{
		int len;
		const void *reg = fdt_getprop(src, off, "reg", &len);

		if (!reg || len != 16 || !fdt_getprop(src, off, "no-map", NULL) ||
		    get_unaligned_be64(reg) != get_unaligned_le64(p) ||
		    get_unaligned_be64(reg + 8) != SZ_64K ||
		    !get_unaligned_le32(p + 8) || get_unaligned_le32(p + 8) > SZ_64K) {
			pr_warn("Rubens MD1: unusable LK tag addr=%#llx size=%u\n",
				get_unaligned_le64(p), get_unaligned_le32(p + 8));
			return;
		}
	}
	dt = memblock_alloc(size, 8);
	if (!dt || fdt_open_into(src, dt, size))
		return;
	off = fdt_path_offset(dt, "/chosen");
	if (*rubens_md.slot && fdt_setprop(dt, off, "xiaomi,boot-slot", rubens_md.slot, 2))
		return;
	off = fdt_node_offset_by_compatible(dt, -1, "mediatek,md_attr_node");
	if (rubens_md.has_rf && fdt_setprop(dt, off, "mediatek,md_drdi_rf_set_idx",
					     &rubens_md.rf, 4))
		return;
	if (rubens_md.has_model && fdt_setprop(dt, off, "mediatek,md_product_name_model_id",
						&rubens_md.model, 4))
		return;
	off = fdt_node_offset_by_compatible(dt, -1, "mediatek,mddriver");
	if (fdt_setprop(dt, off, rubens_md.v2 ? "ccci,modem_info_v2" : "ccci,modem_info",
			p, rubens_md.len))
		return;
	for (i = 0; i < ARRAY_SIZE(devices); i++) {
		off = fdt_node_offset_by_compatible(dt, -1, devices[i]);
		if (off < 0 || fdt_setprop_string(dt, off, "status", "okay"))
			return;
	}
	initial_boot_params = dt;
	initial_boot_params_pa = __pa(dt);
	pr_info("Rubens MD1: published LK modem information\n");
}
