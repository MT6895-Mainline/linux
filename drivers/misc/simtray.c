// SPDX-License-Identifier: GPL-2.0
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	int value = gpiod_get_value_cansleep(dev_get_drvdata(dev));

	if (value < 0)
		return value;

	return sysfs_emit(buf, "%d\n", value);
}
static DEVICE_ATTR_RO(status);

static struct attribute *simtray_attrs[] = {
	&dev_attr_status.attr,
	NULL
};
ATTRIBUTE_GROUPS(simtray);

static int simtray_probe(struct platform_device *pdev)
{
	struct gpio_desc *status;

	status = devm_gpiod_get(&pdev->dev, "status", GPIOD_IN);
	if (IS_ERR(status))
		return dev_err_probe(&pdev->dev, PTR_ERR(status),
				     "failed to acquire status GPIO\n");

	platform_set_drvdata(pdev, status);
	return 0;
}

static const struct of_device_id simtray_of_match[] = {
	{ .compatible = "xiaomi,simtray-status" },
	{}
};
MODULE_DEVICE_TABLE(of, simtray_of_match);

static struct platform_driver simtray_driver = {
	.probe = simtray_probe,
	.driver = {
		.name = "simtray-status",
		.of_match_table = simtray_of_match,
		.dev_groups = simtray_groups,
	},
};
module_platform_driver(simtray_driver);

MODULE_AUTHOR("Tao Jun <taojun@xiaomi.com>");
MODULE_DESCRIPTION("Xiaomi SIM tray status");
MODULE_LICENSE("GPL");
