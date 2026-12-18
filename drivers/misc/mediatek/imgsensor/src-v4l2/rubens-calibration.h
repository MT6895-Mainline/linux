/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef RUBENS_CALIBRATION_H
#define RUBENS_CALIBRATION_H

#include <linux/unaligned.h>

/*
 * Rubens stores big-endian calibration words in a separate I2C EEPROM.
 * Read only the optical fields while search_sensor() already has power.
 * Neither enumeration nor opening sysfs should wake a sensor.
 */
struct rubens_calibration {
	u16 focus[4]; /* near cm, near DAC, far cm, far DAC */
	u16 awb[8]; /* module R/Gr/Gb/B, then factory reference R/Gr/Gb/B */
};

static void rubens_read_calibration(struct adaptor_ctx *ctx)
{
	struct rubens_calibration *cal;
	struct device_node *eeprom;
	u32 addr;
	u8 af[12] = {}, wb[20] = {};
	int i;

	eeprom = of_parse_phandle(ctx->dev->of_node, "xiaomi,calibration-eeprom", 0);
	if (!eeprom)
		return;
	i = of_property_read_u32(eeprom, "reg", &addr);
	of_node_put(eeprom);
	if (i || addr < 0x50 || addr > 0x52)
		return;

	cal = devm_kzalloc(ctx->dev, sizeof(*cal), GFP_KERNEL);
	if (!cal)
		return;

	/* Only sensor0 has a lens actuator. A missing field is not fatal. */
	if (of_property_present(ctx->dev->of_node, "lens-focus") &&
	    adaptor_i2c_rd_p8(ctx->i2c_client, addr, 0x27, af, sizeof(af)) == 2 &&
	    af[0] == 1)
		for (i = 0; i < ARRAY_SIZE(cal->focus); i++)
			cal->focus[i] = get_unaligned_be16(af + 4 + 2 * i);

	if (adaptor_i2c_rd_p8(ctx->i2c_client, addr, 0x750, wb, sizeof(wb)) == 2 &&
	    wb[0] == 1)
		for (i = 0; i < ARRAY_SIZE(cal->awb); i++)
			cal->awb[i] = get_unaligned_be16(wb + 4 + 2 * i);

	ctx->rubens_cal = cal;
}

static ssize_t rubens_focus_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	const u16 *v = to_ctx(dev_get_drvdata(dev))->rubens_cal->focus;

	return sysfs_emit(buf, "%u %u %u %u\n", v[0], v[1], v[2], v[3]);
}
static DEVICE_ATTR_RO(rubens_focus);

static ssize_t rubens_awb_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	const u16 *v = to_ctx(dev_get_drvdata(dev))->rubens_cal->awb;

	return sysfs_emit(buf, "%u %u %u %u %u %u %u %u\n",
			  v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7]);
}
static DEVICE_ATTR_RO(rubens_awb);

static struct attribute *rubens_cal_attrs[] = {
	&dev_attr_rubens_focus.attr,
	&dev_attr_rubens_awb.attr,
	NULL
};

static umode_t rubens_cal_visible(struct kobject *kobj, struct attribute *attr, int index)
{
	struct adaptor_ctx *ctx = to_ctx(dev_get_drvdata(kobj_to_dev(kobj)));

	if (attr == &dev_attr_rubens_focus.attr && !ctx->rubens_cal->focus[0])
		return 0;
	if (attr == &dev_attr_rubens_awb.attr && !ctx->rubens_cal->awb[0])
		return 0;

	return attr->mode;
}

static const struct attribute_group rubens_cal_group = {
	.attrs = rubens_cal_attrs,
	.is_visible = rubens_cal_visible,
};
#endif
