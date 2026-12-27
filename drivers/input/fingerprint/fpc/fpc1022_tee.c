// SPDX-License-Identifier: GPL-2.0
/*
 * FPC1540/FPC15xx fingerprint sensor platform glue (xaga, MT6895).
 *
 * Mainline port of the vendor Android platform glue.
 *
 * All sensor protocol handling lives in the FPC trustlet (the TA loaded through
 * the Microtrust TEEI stack); userspace drives it through /dev/teei_fp.  This
 * driver therefore only owns the electrical side of the sensor and the contract
 * the vendor HAL expects:
 *
 *   - vdd rail (mt6368_vibr @ 1.8 V on xaga), reset GPIO and IRQ GPIO
 *   - one-off HWID read over SPI at probe, published through fpid_get
 *   - sysfs attributes hw_reset / clk_enable / wakeup_enable / do_wakeup /
 *     fingerdown_wait / irq / fpid_get, with the IRQ handler doing
 *     sysfs_notify() on "irq" so userspace can poll it
 *   - an input device named "fpc_irq@<dev>" used to report the wakeup event
 *   - screen state from the MediaTek display notifier, used to pre-wake the
 *     panel when a finger lands while the screen is off
 *
 * Unlike the vendor driver the two probe-time responsibilities are split in the
 * usual mainline way: the sensor's SPI child node only provides the transport
 * for the HWID read, and the platform node ("fingerprint") carries everything
 * else, which is the node the HAL looks up under /sys/bus/platform/devices.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#if IS_ENABLED(CONFIG_MI_DISP_NOTIFIER)
#include <mi_disp/mi_disp_notifier.h>
#endif

#define FPC1022_DRV_NAME	"fpc1022"

/* FPC102x register map (only what the probe needs). */
#define FPC102X_REG_HWID	0xfc
#define FPC102X_REG_IRQ_CLEAR	0x1c

#define FPC_CHIP_MASK		0xff00
#define FPC1540_CHIP		0x1800
#define FPC1542_CHIP		0x1c00
#define FPC1542_CHIP_L11	0x1e00
#define FPC1542SA_CHIP		0x1f00

#define FPC1022_POWER_LOW_US	10000
#define FPC1022_POWER_HIGH_US	10000
#define FPC1022_RESET_LOW_US	5000
#define FPC1022_RESET_HIGH1_US	100
#define FPC1022_RESET_HIGH2_US	5000

#define FPC_SPI_DELAY_US	5

#define FPC_VDD_MICROVOLT	1800000
#define FPC_VDD_LOAD_UA		200000

#define FPC_TTW_HOLD_TIME	2000
#define FP_UNLOCK_REJECTION_TIMEOUT	(FPC_TTW_HOLD_TIME - 500)

struct fpc1022_data {
	struct device		*dev;
	struct spi_device	*spi;

	struct regulator	*vdd;
	struct gpio_desc	*reset_gpio;
	struct gpio_desc	*irq_gpio;
	int			irq;

	u16			hwid;
	bool			present;
	bool			vdd_enabled;

	struct input_dev	*idev;
	char			idev_name[32];
	int			event_type;
	int			event_code;

	atomic_t		wakeup_enabled;
	struct mutex		lock;		/* serializes sysfs and IRQ paths */
	bool			wait_finger_down;
	bool			fb_black;
	struct wakeup_source	*ttw_wl;
	struct work_struct	work;

#if IS_ENABLED(CONFIG_MI_DISP_NOTIFIER)
	struct notifier_block	disp_notifier;
#endif
};

/* ------------------------------------------------------------------------- */
/* SPI HWID probe                                                            */
/* ------------------------------------------------------------------------- */

static int fpc1022_spi_read_hwid(struct spi_device *spi, u16 *hwid)
{
	u8 addr = FPC102X_REG_HWID;
	u8 tx[2] = { 0, 0 };
	u8 rx[2] = { 0, 0 };
	struct spi_transfer xfers[] = {
		{
			.tx_buf = &addr,
			.len = 1,
			.delay = { FPC_SPI_DELAY_US, SPI_DELAY_UNIT_USECS },
		},
		{
			.tx_buf = tx,
			.rx_buf = rx,
			.len = 2,
		},
	};
	struct spi_message msg;
	int ret;

	spi_message_init_with_transfers(&msg, xfers, ARRAY_SIZE(xfers));
	ret = spi_sync(spi, &msg);
	if (ret)
		return ret;

	*hwid = (rx[0] << 8) | rx[1];

	return 0;
}

/*
 * Reading IRQ_CLEAR returns the pending interrupt bits and deasserts the
 * sensor's IRQ line.  An FPC part holds the line asserted while any bit is
 * pending, so the REBOOT bit left by the reset pulse would otherwise keep it
 * high forever and hide every later finger-down edge.
 *
 * The sensor raises REBOOT a few ms after reset is released, so keep clearing
 * until the line actually drops instead of racing it once.
 */
static int fpc1022_spi_clear_irq(struct fpc1022_data *d, u8 *pending)
{
	u8 addr = FPC102X_REG_IRQ_CLEAR;
	struct spi_transfer xfers[] = {
		{
			.tx_buf = &addr,
			.len = 1,
			.delay = { FPC_SPI_DELAY_US, SPI_DELAY_UNIT_USECS },
		},
		{
			.rx_buf = pending,
			.len = 1,
		},
	};
	struct spi_message msg;

	*pending = 0;
	spi_message_init_with_transfers(&msg, xfers, ARRAY_SIZE(xfers));

	return spi_sync(d->spi, &msg);
}

static void fpc1022_clear_irq(struct fpc1022_data *d)
{
	u8 pending = 0, last = 0;
	int i, ret, stable = 0;

	/*
	 * The sensor can latch a second bit shortly after the first one is
	 * cleared, so require the line to stay low for a few samples instead of
	 * trusting the first read.
	 */
	for (i = 0; i < 20; i++) {
		ret = fpc1022_spi_clear_irq(d, &pending);
		if (ret) {
			dev_dbg(d->dev, "IRQ clear failed: %d\n", ret);
			return;
		}
		last = pending;

		usleep_range(4000, 5000);

		if (gpiod_get_value_cansleep(d->irq_gpio)) {
			stable = 0;
			continue;
		}

		if (++stable >= 3)
			break;
	}

	dev_info(d->dev, "IRQ line %d after %d clear(s), last pending 0x%02x\n",
		 gpiod_get_value_cansleep(d->irq_gpio), i + 1, last);
}

static int fpc1022_check_hwid(struct fpc1022_data *d)
{
	u16 hwid = 0;
	int i, ret = -ENODEV;

	/* The sensor needs two attempts after a cold reset, like the vendor. */
	for (i = 0; i < 2; i++) {
		ret = fpc1022_spi_read_hwid(d->spi, &hwid);
		if (ret) {
			dev_warn(d->dev, "HWID read failed: %d\n", ret);
			msleep(20);
			continue;
		}

		switch (hwid & FPC_CHIP_MASK) {
		case FPC1540_CHIP:
		case FPC1542_CHIP:
		case FPC1542_CHIP_L11:
		case FPC1542SA_CHIP:
			d->hwid = hwid;
			d->present = true;
			dev_info(d->dev, "FPC sensor detected, hwid 0x%04x\n",
				 hwid);
			return 0;
		default:
			dev_warn(d->dev, "unexpected HWID 0x%04x\n", hwid);
			break;
		}

		msleep(20);
	}

	return ret ? ret : -ENODEV;
}

static int fpc1022_spi_get(struct fpc1022_data *d)
{
	struct device_node *np;
	struct device *spi_dev;
	struct spi_device *spi;
	int ret;

	np = of_parse_phandle(d->dev->of_node, "fpc,spi-device", 0);
	if (!np)
		return dev_err_probe(d->dev, -EINVAL,
				     "no fpc,spi-device phandle\n");

	spi_dev = bus_find_device_by_fwnode(&spi_bus_type,
					    of_fwnode_handle(np));
	of_node_put(np);
	if (!spi_dev)
		return -EPROBE_DEFER;

	spi = to_spi_device(spi_dev);
	spi->bits_per_word = 8;
	spi->mode = SPI_MODE_0;

	ret = spi_setup(spi);
	if (ret) {
		put_device(spi_dev);
		return dev_err_probe(d->dev, ret, "spi_setup failed\n");
	}

	d->spi = spi;

	return 0;
}

/* ------------------------------------------------------------------------- */
/* Power and reset                                                           */
/* ------------------------------------------------------------------------- */

/*
 * The sensor rail can be shared with other consumers (on xaga it is the
 * PMIC's vibrator rail), so keep our own enable/disable balanced instead of
 * poking the regulator unconditionally.
 */
static void fpc1022_vdd_set(struct fpc1022_data *d, bool on)
{
	int ret;

	if (on == d->vdd_enabled)
		return;

	if (on) {
		ret = regulator_enable(d->vdd);
		if (ret) {
			dev_err(d->dev, "failed to enable vdd: %d\n", ret);
			return;
		}
	} else {
		ret = regulator_disable(d->vdd);
		if (ret) {
			dev_warn(d->dev, "failed to disable vdd: %d\n", ret);
			return;
		}
	}

	d->vdd_enabled = on;
}

/*
 * Electrical reset only.  Once the secure SPI driver trustlet is loaded it owns
 * the SPI controller, so the kernel must not issue transfers from here on; the
 * trustlet clears the interrupt the reset latches as its first act.
 */
static void fpc1022_hw_reset(struct fpc1022_data *d)
{
	int ret;

	/* Assert reset and cycle the supply where the board permits it. */
	gpiod_set_value_cansleep(d->reset_gpio, 0);
	usleep_range(FPC1022_RESET_LOW_US, FPC1022_RESET_LOW_US + 100);

	fpc1022_vdd_set(d, false);
	usleep_range(FPC1022_POWER_LOW_US, FPC1022_POWER_LOW_US + 100);

	/* Respect board constraints on fixed-voltage fingerprint supplies. */
	if (regulator_is_supported_voltage(d->vdd, FPC_VDD_MICROVOLT,
					   FPC_VDD_MICROVOLT) > 0) {
		ret = regulator_set_voltage(d->vdd, FPC_VDD_MICROVOLT,
					    FPC_VDD_MICROVOLT);
		if (ret)
			dev_warn(d->dev, "failed to set vdd to %d uV: %d\n",
				 FPC_VDD_MICROVOLT, ret);
	}

	ret = regulator_set_load(d->vdd, FPC_VDD_LOAD_UA);
	if (ret)
		dev_warn(d->dev, "failed to set vdd load: %d\n", ret);

	fpc1022_vdd_set(d, true);

	usleep_range(FPC1022_POWER_HIGH_US, FPC1022_POWER_HIGH_US + 100);

	gpiod_set_value_cansleep(d->reset_gpio, 1);
	usleep_range(FPC1022_RESET_HIGH1_US, FPC1022_RESET_HIGH1_US + 100);
	usleep_range(FPC1022_RESET_HIGH2_US, FPC1022_RESET_HIGH2_US + 100);

	dev_dbg(d->dev, "reset done, irq line %d\n",
		gpiod_get_value_cansleep(d->irq_gpio));
}

static ssize_t hw_reset_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct fpc1022_data *d = dev_get_drvdata(dev);

	if (strncmp(buf, "reset", strlen("reset")))
		return -EINVAL;

	mutex_lock(&d->lock);
	fpc1022_hw_reset(d);
	mutex_unlock(&d->lock);

	return count;
}
static DEVICE_ATTR_WO(hw_reset);

/* ------------------------------------------------------------------------- */
/* sysfs: wakeup / SPI clock / IRQ / presence                                */
/* ------------------------------------------------------------------------- */

static ssize_t wakeup_enable_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct fpc1022_data *d = dev_get_drvdata(dev);

	if (!strncmp(buf, "enable", strlen("enable")))
		atomic_set(&d->wakeup_enabled, 1);
	else if (!strncmp(buf, "disable", strlen("disable")))
		atomic_set(&d->wakeup_enabled, 0);
	else
		return -EINVAL;

	return count;
}
static DEVICE_ATTR_WO(wakeup_enable);

/*
 * The SPI master clock is owned by the SPI controller and the sensor traffic
 * itself happens in the trustlet, so there is nothing to gate here.  Keep the
 * attribute because the HAL writes it.
 */
static ssize_t clk_enable_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct fpc1022_data *d = dev_get_drvdata(dev);

	if (*buf != '0' && *buf != '1')
		return -EINVAL;

	dev_dbg(d->dev, "spi clock %s requested\n", *buf == '1' ? "on" : "off");

	return count;
}
static DEVICE_ATTR_WO(clk_enable);

static ssize_t do_wakeup_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct fpc1022_data *d = dev_get_drvdata(dev);

	if (!count)
		return -EINVAL;

	input_report_key(d->idev, KEY_WAKEUP, 1);
	input_report_key(d->idev, KEY_WAKEUP, 0);
	input_sync(d->idev);

	return count;
}
static DEVICE_ATTR_WO(do_wakeup);

static ssize_t irq_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct fpc1022_data *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", gpiod_get_value_cansleep(d->irq_gpio));
}

static ssize_t irq_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	return count;
}
static DEVICE_ATTR_RW(irq);

static ssize_t fpid_get_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct fpc1022_data *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", d->present ? 1 : 0);
}
static DEVICE_ATTR_RO(fpid_get);

static ssize_t hwid_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct fpc1022_data *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "0x%04x\n", d->hwid);
}
static DEVICE_ATTR_RO(hwid);

static ssize_t fingerdown_wait_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct fpc1022_data *d = dev_get_drvdata(dev);

	if (!strncmp(buf, "enable", strlen("enable")))
		d->wait_finger_down = true;
	else if (!strncmp(buf, "disable", strlen("disable")))
		d->wait_finger_down = false;
	else
		return -EINVAL;

	dev_info(d->dev, "fingerdown_wait -> %s\n",
		 d->wait_finger_down ? "enable" : "disable");

	return count;
}
static DEVICE_ATTR_WO(fingerdown_wait);

static struct attribute *fpc1022_attrs[] = {
	&dev_attr_hw_reset.attr,
	&dev_attr_wakeup_enable.attr,
	&dev_attr_clk_enable.attr,
	&dev_attr_do_wakeup.attr,
	&dev_attr_irq.attr,
	&dev_attr_fpid_get.attr,
	&dev_attr_hwid.attr,
	&dev_attr_fingerdown_wait.attr,
	NULL,
};
ATTRIBUTE_GROUPS(fpc1022);

/* ------------------------------------------------------------------------- */
/* IRQ and screen state                                                      */
/* ------------------------------------------------------------------------- */

static void fpc1022_wake_work(struct work_struct *work)
{
	struct fpc1022_data *d = container_of(work, struct fpc1022_data, work);

	dev_info(d->dev, "finger down while blanked, waking the panel\n");
	input_report_key(d->idev, KEY_WAKEUP, 1);
	input_report_key(d->idev, KEY_WAKEUP, 0);
	input_sync(d->idev);
}

static irqreturn_t fpc1022_irq_handler(int irq, void *handle)
{
	struct fpc1022_data *d = handle;

	/*
	 * Keep the wakeup source held for the length of a match so the system
	 * cannot suspend while the trustlet is working on the image.
	 */
	if (atomic_read(&d->wakeup_enabled) && d->ttw_wl)
		__pm_wakeup_event(d->ttw_wl,
				  msecs_to_jiffies(FPC_TTW_HOLD_TIME));

	sysfs_notify(&d->dev->kobj, NULL, dev_attr_irq.attr.name);

	if (d->wait_finger_down && d->fb_black) {
		d->wait_finger_down = false;
		schedule_work(&d->work);
	}

	return IRQ_HANDLED;
}

#if IS_ENABLED(CONFIG_MI_DISP_NOTIFIER)
static int fpc1022_disp_notifier_call(struct notifier_block *nb,
				      unsigned long event, void *data)
{
	struct fpc1022_data *d = container_of(nb, struct fpc1022_data,
					      disp_notifier);
	struct mi_disp_notifier *notify = data;
	int blank;

	if (event != MI_DISP_DPMS_EVENT || !notify || !notify->data)
		return NOTIFY_DONE;

	if (notify->disp_id != MI_DISPLAY_PRIMARY)
		return NOTIFY_DONE;

	blank = *(int *)notify->data;

	switch (blank) {
	case MI_DISP_DPMS_POWERDOWN:
		d->fb_black = true;
		break;
	case MI_DISP_DPMS_ON:
		d->fb_black = false;
		break;
	default:
		/* doze / LP modes keep the previous state, like the vendor */
		break;
	}

	dev_dbg(d->dev, "display blank %d, fb_black %d\n", blank, d->fb_black);

	return NOTIFY_OK;
}
#endif


/*
 * The sensor's SPI_SEL parent is no longer programmed here.
 *
 * The mux is shared by every SPI controller, so moving it at fingerprint probe
 * time (after the touch controller had already computed its divider from the
 * 26 MHz stub) left spi2 running 8x too fast and its probe failed with -22.
 * Instead arch/arm64/kernel/setup.c selects univpll_d6_d2 (208 MHz) before any
 * SPI driver probes, and mt6895.dtsi declares the same rate on the stubs, so
 * every controller's divider math agrees with the hardware.  The trustlet still
 * programs its own divider, so captures keep the stock ~74 ms.
 */

/* ------------------------------------------------------------------------- */
/* Probe / remove                                                            */
/* ------------------------------------------------------------------------- */

static void fpc1022_spi_put(void *data)
{
	struct fpc1022_data *d = data;

	if (d->spi) {
		put_device(&d->spi->dev);
		d->spi = NULL;
	}
}

static int fpc1022_probe(struct platform_device *pldev)
{
	struct device *dev = &pldev->dev;
	struct device_node *np = dev->of_node;
	struct fpc1022_data *d;
	const char *idev_name;
	u32 val;
	int ret, irqf;

	dev_info(dev, "probing FPC fingerprint sensor\n");

	if (!np)
		return dev_err_probe(dev, -EINVAL, "no device tree node\n");

	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;

	d->dev = dev;
	platform_set_drvdata(pldev, d);
	mutex_init(&d->lock);
	atomic_set(&d->wakeup_enabled, 1);
	INIT_WORK(&d->work, fpc1022_wake_work);

	d->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(d->vdd))
		return dev_err_probe(dev, PTR_ERR(d->vdd), "no vdd supply\n");

	d->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(d->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(d->reset_gpio),
				     "no reset GPIO\n");

	d->irq_gpio = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(d->irq_gpio))
		return dev_err_probe(dev, PTR_ERR(d->irq_gpio), "no IRQ GPIO\n");

	ret = fpc1022_spi_get(d);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, fpc1022_spi_put, d);
	if (ret)
		return ret;

	fpc1022_hw_reset(d);

	/*
	 * Last kernel SPI access: drop the interrupt the reset latched so the
	 * first finger-down produces a rising edge.  After the secure SPI driver
	 * trustlet is up the kernel can no longer reach the sensor.
	 */
	fpc1022_clear_irq(d);

	ret = fpc1022_check_hwid(d);
	if (ret)
		dev_warn(dev, "sensor not detected, fpid_get will report 0\n");

	/* Input device: IRQ wakeup source and the do_wakeup event. */
	d->idev = devm_input_allocate_device(dev);
	if (!d->idev)
		return -ENOMEM;

	ret = of_property_read_u32(np, "fpc,event-type", &val);
	d->event_type = ret < 0 ? EV_MSC : val;
	ret = of_property_read_u32(np, "fpc,event-code", &val);
	d->event_code = ret < 0 ? MSC_SCAN : val;

	input_set_capability(d->idev, d->event_type, d->event_code);

	if (!of_property_read_string(np, "input-device-name", &idev_name)) {
		d->idev->name = idev_name;
	} else {
		snprintf(d->idev_name, sizeof(d->idev_name), "fpc_irq@%s",
			 dev_name(dev));
		d->idev->name = d->idev_name;
	}

	__set_bit(EV_KEY, d->idev->evbit);
	__set_bit(EV_PWR, d->idev->evbit);
	__set_bit(KEY_WAKEUP, d->idev->keybit);
	__set_bit(KEY_POWER, d->idev->keybit);

	ret = input_register_device(d->idev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register input device\n");

	d->irq = gpiod_to_irq(d->irq_gpio);
	if (d->irq < 0)
		return dev_err_probe(dev, d->irq, "failed to map IRQ GPIO\n");

	irqf = IRQF_TRIGGER_RISING | IRQF_ONESHOT;
	if (of_property_read_bool(np, "fpc,enable-wakeup")) {
		irqf |= IRQF_NO_SUSPEND;
		device_init_wakeup(dev, true);
	}

	ret = devm_request_threaded_irq(dev, d->irq, NULL, fpc1022_irq_handler,
					irqf, FPC1022_DRV_NAME, d);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request IRQ %d\n",
				     d->irq);

	enable_irq_wake(d->irq);
	d->ttw_wl = wakeup_source_register(dev, "fpc_ttw_wl");

#if IS_ENABLED(CONFIG_MI_DISP_NOTIFIER)
	d->disp_notifier.notifier_call = fpc1022_disp_notifier_call;
	ret = mi_disp_register_client(&d->disp_notifier);
	if (ret)
		dev_warn(dev, "failed to register display client: %d\n", ret);
#endif

	dev_info(dev, "ready: hwid 0x%04x, irq %d, input %s\n", d->hwid, d->irq,
		 d->idev->name);

	return 0;
}

static void fpc1022_remove(struct platform_device *pldev)
{
	struct fpc1022_data *d = platform_get_drvdata(pldev);

#if IS_ENABLED(CONFIG_MI_DISP_NOTIFIER)
	mi_disp_unregister_client(&d->disp_notifier);
#endif

	disable_irq_wake(d->irq);
	device_init_wakeup(d->dev, false);
	cancel_work_sync(&d->work);
	wakeup_source_unregister(d->ttw_wl);

	fpc1022_vdd_set(d, false);

	dev_info(d->dev, "removed\n");
}

static const struct of_device_id fpc1022_of_match[] = {
	{ .compatible = "mediatek,fpc1022" },
	{ .compatible = "fingerprint" },
	{ }
};
MODULE_DEVICE_TABLE(of, fpc1022_of_match);

static struct platform_driver fpc1022_driver = {
	.probe = fpc1022_probe,
	.remove = fpc1022_remove,
	.driver = {
		.name = FPC1022_DRV_NAME,
		.of_match_table = fpc1022_of_match,
		.dev_groups = fpc1022_groups,
	},
};
module_platform_driver(fpc1022_driver);

MODULE_AUTHOR("Aleksej Makarov");
MODULE_AUTHOR("Henrik Tillman <henrik.tillman@fingerprints.com>");
MODULE_DESCRIPTION("FPC1022/FPC1540 fingerprint sensor platform glue (TEEI)");
MODULE_LICENSE("GPL v2");
