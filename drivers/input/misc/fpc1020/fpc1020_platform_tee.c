/*
 * FPC1020 Fingerprint sensor device driver
 *
 * This driver will control the platform resources that the FPC fingerprint
 * sensor needs to operate. The major things are probing the sensor to check
 * that it is actually connected and let the Kernel know this and with that also
 * enabling and disabling of regulators, controlling GPIOs such as sensor reset
 * line, sensor IRQ line.
 *
 * The driver will expose most of its available functionality in sysfs which
 * enables dynamic control of these features from eg. a user space process.
 *
 * The sensor's IRQ events will be pushed to Kernel's event handling system and
 * are exposed in the drivers event node.
 *
 * This driver will NOT send any commands to the sensor it only controls the
 * electrical parts.
 *
 *
 * Copyright (c) 2015 Fingerprint Cards AB <tech@fingerprints.com>
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License Version 2
 * as published by the Free Software Foundation.
 */

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>

#include <linux/cei_hw_id.h>

#define FPC_TTW_HOLD_TIME		1000
#define FPC_VDD_UV			3300000
#define FPC_VDD_LOAD_UA			6000

#define RESET_LOW_SLEEP_MIN_US		5000
#define RESET_LOW_SLEEP_MAX_US		5100
#define RESET_HIGH_SLEEP1_MIN_US	100
#define RESET_HIGH_SLEEP1_MAX_US	200
#define RESET_HIGH_SLEEP2_MIN_US	5000
#define RESET_HIGH_SLEEP2_MAX_US	5100
#define PWR_ON_SLEEP_MIN_US		100
#define PWR_ON_SLEEP_MAX_US		1000

static const char * const fpc_pinctrl_names[] = {
	"fpc1020_reset_reset",
	"fpc1020_reset_active",
	"fpc1020_irq_active",
};

struct fpc1020_data {
	struct device *dev;
	struct gpio_desc *irq_gpio;
	struct gpio_desc *reset_gpio;
	struct pinctrl *pinctrl;
	struct pinctrl_state *pinctrl_state[ARRAY_SIZE(fpc_pinctrl_names)];
	struct regulator *vdd_ana;
	struct mutex lock;
	int irq;
	atomic_t wakeup_enabled;
	bool prepared;
	bool regulator_enabled;
	bool irq_wake_enabled;
	bool sysfs_created;
};

static int fpc1020_check_hwid(void)
{
#if IS_ENABLED(CONFIG_CEI_HARDWARE_ID)
	const char *fpname = get_cei_fp_id();

	if (!fpname || !*fpname)
		return -EPROBE_DEFER;
	if (strncmp(fpname, "fpc", 3))
		return -ENODEV;
#endif
	return 0;
}

static int fpc1020_select_state_name(struct fpc1020_data *fpc,
				     const char *name)
{
	size_t i;

	if (!fpc->pinctrl)
		return -ENODEV;

	for (i = 0; i < ARRAY_SIZE(fpc_pinctrl_names); i++) {
		if (!sysfs_streq(name, fpc_pinctrl_names[i]))
			continue;
		if (!fpc->pinctrl_state[i])
			return -ENOENT;
		return pinctrl_select_state(fpc->pinctrl, fpc->pinctrl_state[i]);
	}

	return -EINVAL;
}

static int fpc1020_regulator_enable_locked(struct fpc1020_data *fpc,
					   bool enable)
{
	int ret;

	if (enable == fpc->regulator_enabled)
		return 0;

	ret = enable ? regulator_enable(fpc->vdd_ana) :
		regulator_disable(fpc->vdd_ana);
	if (!ret)
		fpc->regulator_enabled = enable;
	return ret;
}

static int fpc1020_hw_reset_locked(struct fpc1020_data *fpc)
{
	int irq_level;

	if (!fpc->regulator_enabled)
		return -EIO;

	gpiod_set_value_cansleep(fpc->reset_gpio, 1);
	usleep_range(RESET_HIGH_SLEEP1_MIN_US, RESET_HIGH_SLEEP1_MAX_US);
	gpiod_set_value_cansleep(fpc->reset_gpio, 0);
	usleep_range(RESET_LOW_SLEEP_MIN_US, RESET_LOW_SLEEP_MAX_US);
	gpiod_set_value_cansleep(fpc->reset_gpio, 1);
	usleep_range(RESET_HIGH_SLEEP2_MIN_US, RESET_HIGH_SLEEP2_MAX_US);

	irq_level = gpiod_get_value_cansleep(fpc->irq_gpio);
	if (irq_level < 0)
		return irq_level;

	dev_dbg(fpc->dev, "IRQ after reset: %d\n", irq_level);
	return 0;
}

static int fpc1020_device_prepare_locked(struct fpc1020_data *fpc, bool enable)
{
	int ret;

	if (enable && fpc->prepared && fpc->regulator_enabled)
		return 0;
	if (!enable && !fpc->prepared && !fpc->regulator_enabled)
		return 0;

	if (enable) {
		gpiod_set_value_cansleep(fpc->reset_gpio, 0);
		ret = fpc1020_regulator_enable_locked(fpc, true);
		if (ret)
			return ret;

		usleep_range(PWR_ON_SLEEP_MIN_US, PWR_ON_SLEEP_MAX_US);
		gpiod_set_value_cansleep(fpc->reset_gpio, 1);
		fpc->prepared = true;
		return 0;
	}

	gpiod_set_value_cansleep(fpc->reset_gpio, 0);
	usleep_range(PWR_ON_SLEEP_MIN_US, PWR_ON_SLEEP_MAX_US);
	ret = fpc1020_regulator_enable_locked(fpc, false);
	if (!ret)
		fpc->prepared = false;
	return ret;
}

static int fpc1020_device_prepare(struct fpc1020_data *fpc, bool enable)
{
	int ret;

	mutex_lock(&fpc->lock);
	ret = fpc1020_device_prepare_locked(fpc, enable);
	mutex_unlock(&fpc->lock);
	return ret;
}

static ssize_t clk_enable_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	/* Kept as a userspace ABI compatibility no-op. */
	return count;
}
static DEVICE_ATTR_WO(clk_enable);

static ssize_t pinctl_set_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct fpc1020_data *fpc = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&fpc->lock);
	ret = fpc1020_select_state_name(fpc, buf);
	mutex_unlock(&fpc->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(pinctl_set);

static ssize_t regulator_enable_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct fpc1020_data *fpc = dev_get_drvdata(dev);
	char name[16];
	char op;
	bool enable;
	int ret;

	if (sscanf(buf, "%15[^,],%c", name, &op) != 2)
		return -EINVAL;
	if (strcmp(name, "vdd_ana"))
		return -EINVAL;
	if (op == 'e')
		enable = true;
	else if (op == 'd')
		enable = false;
	else
		return -EINVAL;

	mutex_lock(&fpc->lock);
	ret = fpc1020_regulator_enable_locked(fpc, enable);
	if (!ret && !enable)
		fpc->prepared = false;
	mutex_unlock(&fpc->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(regulator_enable);

static ssize_t hw_reset_store(struct device *dev,
			      struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct fpc1020_data *fpc = dev_get_drvdata(dev);
	int ret;

	if (!sysfs_streq(buf, "reset"))
		return -EINVAL;

	mutex_lock(&fpc->lock);
	ret = fpc1020_hw_reset_locked(fpc);
	mutex_unlock(&fpc->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(hw_reset);

static ssize_t device_prepare_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct fpc1020_data *fpc = dev_get_drvdata(dev);
	int ret;

	if (sysfs_streq(buf, "enable"))
		ret = fpc1020_device_prepare(fpc, true);
	else if (sysfs_streq(buf, "disable"))
		ret = fpc1020_device_prepare(fpc, false);
	else
		return -EINVAL;
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(device_prepare);

static ssize_t wakeup_enable_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct fpc1020_data *fpc = dev_get_drvdata(dev);

	if (sysfs_streq(buf, "enable"))
		atomic_set(&fpc->wakeup_enabled, 1);
	else if (sysfs_streq(buf, "disable"))
		atomic_set(&fpc->wakeup_enabled, 0);
	else
		return -EINVAL;
	return count;
}
static DEVICE_ATTR_WO(wakeup_enable);

static ssize_t irq_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct fpc1020_data *fpc = dev_get_drvdata(dev);
	int value = gpiod_get_value_cansleep(fpc->irq_gpio);

	if (value < 0)
		return value;
	return scnprintf(buf, PAGE_SIZE, "%d\n", value);
}

static ssize_t irq_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	/* Legacy userspace acknowledgement write; hardware requires no action. */
	return count;
}
static DEVICE_ATTR(irq, 0600, irq_show, irq_store);

static struct attribute *fpc1020_attrs[] = {
	&dev_attr_pinctl_set.attr,
	&dev_attr_device_prepare.attr,
	&dev_attr_regulator_enable.attr,
	&dev_attr_hw_reset.attr,
	&dev_attr_wakeup_enable.attr,
	&dev_attr_clk_enable.attr,
	&dev_attr_irq.attr,
	NULL,
};

static const struct attribute_group fpc1020_attr_group = {
	.attrs = fpc1020_attrs,
};

static irqreturn_t fpc1020_irq_thread(int irq, void *data)
{
	struct fpc1020_data *fpc = data;

	if (atomic_read(&fpc->wakeup_enabled))
		pm_wakeup_event(fpc->dev, FPC_TTW_HOLD_TIME);

	sysfs_notify(&fpc->dev->kobj, NULL, dev_attr_irq.attr.name);
	return IRQ_HANDLED;
}

static int fpc1020_init_regulator(struct fpc1020_data *fpc)
{
	int ret;

	fpc->vdd_ana = devm_regulator_get(fpc->dev, "vdd_ana");
	if (IS_ERR(fpc->vdd_ana))
		return PTR_ERR(fpc->vdd_ana);

	if (regulator_count_voltages(fpc->vdd_ana) > 0) {
		ret = regulator_set_voltage(fpc->vdd_ana, FPC_VDD_UV, FPC_VDD_UV);
		if (ret)
			return ret;
	}

	ret = regulator_set_load(fpc->vdd_ana, FPC_VDD_LOAD_UA);
	if (ret < 0)
		dev_warn(fpc->dev, "unable to set vdd_ana load: %d\n", ret);
	return 0;
}

static int fpc1020_init_pinctrl(struct fpc1020_data *fpc)
{
	size_t i;

	fpc->pinctrl = devm_pinctrl_get(fpc->dev);
	if (IS_ERR(fpc->pinctrl)) {
		int ret = PTR_ERR(fpc->pinctrl);

		if (ret == -ENODEV) {
			fpc->pinctrl = NULL;
			return 0;
		}
		return ret;
	}

	for (i = 0; i < ARRAY_SIZE(fpc->pinctrl_state); i++) {
		struct pinctrl_state *state;

		state = pinctrl_lookup_state(fpc->pinctrl, fpc_pinctrl_names[i]);
		if (IS_ERR(state)) {
			if (PTR_ERR(state) == -EPROBE_DEFER)
				return -EPROBE_DEFER;
			fpc->pinctrl_state[i] = NULL;
			continue;
		}
		fpc->pinctrl_state[i] = state;
	}

	/* IRQ electrical configuration is useful when the legacy state exists. */
	if (fpc->pinctrl_state[2])
		return pinctrl_select_state(fpc->pinctrl, fpc->pinctrl_state[2]);
	return 0;
}

static int fpc1020_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct fpc1020_data *fpc;
	bool enable_on_boot;
	bool wakeup;
	int ret;

	ret = fpc1020_check_hwid();
	if (ret)
		return ret;

	fpc = devm_kzalloc(dev, sizeof(*fpc), GFP_KERNEL);
	if (!fpc)
		return -ENOMEM;

	fpc->dev = dev;
	mutex_init(&fpc->lock);
	atomic_set(&fpc->wakeup_enabled, 0);
	platform_set_drvdata(pdev, fpc);

	fpc->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(fpc->reset_gpio))
		return PTR_ERR(fpc->reset_gpio);

	fpc->irq_gpio = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(fpc->irq_gpio))
		return PTR_ERR(fpc->irq_gpio);

	fpc->irq = gpiod_to_irq(fpc->irq_gpio);
	if (fpc->irq < 0)
		return fpc->irq;

	ret = fpc1020_init_pinctrl(fpc);
	if (ret)
		return ret;
	ret = fpc1020_init_regulator(fpc);
	if (ret)
		return ret;

	wakeup = of_property_read_bool(dev->of_node, "wakeup-source") ||
		of_property_read_bool(dev->of_node, "fpc,enable-wakeup");
	ret = device_init_wakeup(dev, wakeup);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, fpc->irq, NULL, fpc1020_irq_thread,
					IRQF_TRIGGER_RISING | IRQF_ONESHOT,
					dev_name(dev), fpc);
	if (ret)
		goto err_wakeup;

	if (wakeup) {
		ret = enable_irq_wake(fpc->irq);
		if (ret)
			dev_warn(dev, "unable to enable IRQ wake: %d\n", ret);
		else
			fpc->irq_wake_enabled = true;
	}

	ret = sysfs_create_group(&dev->kobj, &fpc1020_attr_group);
	if (ret)
		goto err_irq_wake;
	fpc->sysfs_created = true;

	enable_on_boot = of_property_read_bool(dev->of_node, "fpc,enable-on-boot");
	if (enable_on_boot) {
		ret = fpc1020_device_prepare(fpc, true);
		if (ret)
			goto err_sysfs;

		mutex_lock(&fpc->lock);
		ret = fpc1020_hw_reset_locked(fpc);
		mutex_unlock(&fpc->lock);
		if (ret)
			goto err_power;
	}

	dev_info(dev, "FPC fingerprint ready, irq=%d\n", fpc->irq);
	return 0;

err_power:
	fpc1020_device_prepare(fpc, false);
err_sysfs:
	sysfs_remove_group(&dev->kobj, &fpc1020_attr_group);
	fpc->sysfs_created = false;
err_irq_wake:
	if (fpc->irq_wake_enabled) {
		disable_irq_wake(fpc->irq);
		fpc->irq_wake_enabled = false;
	}
err_wakeup:
	device_init_wakeup(dev, false);
	return ret;
}

static int fpc1020_remove(struct platform_device *pdev)
{
	struct fpc1020_data *fpc = platform_get_drvdata(pdev);

	if (!fpc)
		return 0;

	if (fpc->sysfs_created)
		sysfs_remove_group(&pdev->dev.kobj, &fpc1020_attr_group);

	fpc1020_device_prepare(fpc, false);
	if (fpc->irq_wake_enabled)
		disable_irq_wake(fpc->irq);
	device_init_wakeup(&pdev->dev, false);
	return 0;
}

static const struct of_device_id fpc1020_of_match[] = {
	{ .compatible = "fpc,fpc1020" },
	{ }
};
MODULE_DEVICE_TABLE(of, fpc1020_of_match);

static struct platform_driver fpc1020_driver = {
	.probe = fpc1020_probe,
	.remove = fpc1020_remove,
	.driver = {
		.name = "fpc1020",
		.of_match_table = fpc1020_of_match,
	},
};
module_platform_driver(fpc1020_driver);

MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("Aleksej Makarov");
MODULE_AUTHOR("Henrik Tillman <henrik.tillman@fingerprints.com>");
MODULE_DESCRIPTION("FPC1020 Fingerprint sensor device driver.");
