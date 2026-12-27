// SPDX-License-Identifier: GPL-2.0
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>

#define SIMTRAY_DEBOUNCE_MS 100

struct simtray {
	struct device *dev;
	struct gpio_desc *status;
	struct delayed_work work;
	int last;
};

static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct simtray *tray = dev_get_drvdata(dev);
	int value = gpiod_get_value_cansleep(tray->status);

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

static void simtray_update(struct work_struct *work)
{
	struct simtray *tray = container_of(to_delayed_work(work),
					    struct simtray, work);
	int value = gpiod_get_value_cansleep(tray->status);

	if (value < 0 || value == tray->last)
		return;

	tray->last = value;
	sysfs_notify(&tray->dev->kobj, NULL, "status");
}

static irqreturn_t simtray_irq(int irq, void *data)
{
	struct simtray *tray = data;

	mod_delayed_work(system_power_efficient_wq, &tray->work,
			 msecs_to_jiffies(SIMTRAY_DEBOUNCE_MS));
	return IRQ_HANDLED;
}

static int simtray_resume(struct device *dev)
{
	struct simtray *tray = dev_get_drvdata(dev);

	mod_delayed_work(system_power_efficient_wq, &tray->work, 0);
	return 0;
}
static DEFINE_SIMPLE_DEV_PM_OPS(simtray_pm_ops, NULL, simtray_resume);

static int simtray_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct simtray *tray;
	int irq, ret;

	tray = devm_kzalloc_obj(dev, struct simtray);
	if (!tray)
		return -ENOMEM;

	tray->dev = dev;
	tray->status = devm_gpiod_get(dev, "status", GPIOD_IN);
	if (IS_ERR(tray->status))
		return dev_err_probe(dev, PTR_ERR(tray->status),
				     "failed to acquire status GPIO\n");

	irq = gpiod_to_irq(tray->status);
	if (irq < 0)
		return dev_err_probe(dev, irq, "failed to map tray IRQ\n");
	tray->last = gpiod_get_value_cansleep(tray->status);
	if (tray->last < 0)
		return tray->last;

	platform_set_drvdata(pdev, tray);
	ret = devm_delayed_work_autocancel(dev, &tray->work, simtray_update);
	if (ret)
		return ret;
	ret = devm_request_irq(dev, irq, simtray_irq,
			       IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING,
			       dev_name(dev), tray);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request tray IRQ\n");

	/* Catch a change between sampling the GPIO and enabling its IRQ. */
	mod_delayed_work(system_power_efficient_wq, &tray->work,
			 msecs_to_jiffies(SIMTRAY_DEBOUNCE_MS));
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
		.pm = pm_sleep_ptr(&simtray_pm_ops),
	},
};
module_platform_driver(simtray_driver);

MODULE_AUTHOR("Tao Jun <taojun@xiaomi.com>");
MODULE_DESCRIPTION("Xiaomi SIM tray status");
MODULE_LICENSE("GPL");
