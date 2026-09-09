/*
 * Simple synchronous userspace interface to SPI devices
 *
 * Copyright (C) 2006 SWAPP
 *	Andrea Paterniani <a.paterniani@swapp-eng.it>
 * Copyright (C) 2007 David Brownell (simplification, cleanup)
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
 */

/*
*
*  et510.spi.c
*  Date: 2016/03/16
*  Version: 0.9.0.1
*  Revise Date:  2016/03/24
*  Copyright (C) 2007-2016 Egis Technology Inc.
*
*/

#include <linux/atomic.h>
#include <linux/cdev.h>
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/kref.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/regulator/consumer.h>
#include <linux/timer.h>
#include <linux/uaccess.h>

#include <linux/cei_hw_id.h>

#include "et510.h"

#define ET510_DRV_NAME			"et510"
#define ET510_CLASS_NAME		"et510"
#define ET510_DEV_NAME			"esfp0"
#define ET510_WAKE_HOLD_MS		1500
#define ET510_VOLTAGE_UV		3300000
#define ET510_LOAD_UA			6000

#define EDGE_TRIGGER_FALLING		0
#define EDGE_TRIGGER_RISING		1
#define LEVEL_TRIGGER_LOW		2
#define LEVEL_TRIGGER_HIGH		3

struct et510_ioctl_trigger {
	int int_mode;
	int detect_period;
	int detect_threshold;
};

struct et510_data {
	struct device *dev;
	struct kref ref;
	struct mutex lock;
	wait_queue_head_t waitq;
	struct timer_list detect_timer;
	struct regulator *vcc;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *irq_gpio;
	struct cdev cdev;
	struct device *char_dev;

	atomic_t edge_count;
	atomic_t finger_on;
	atomic_t abort_pending;

	dev_t devt;
	int irq;
	int irq_mode;
	int detect_period;
	int detect_threshold;

	bool powered;
	bool irq_enabled;
	bool irq_wake_enabled;
	bool chrdev_region;
	bool cdev_added;
	bool sysfs_created;
	bool removed;
};

static struct class *et510_class;

static void et510_data_release(struct kref *ref)
{
	struct et510_data *et510 = container_of(ref, struct et510_data, ref);

	kfree(et510);
}

static int et510_check_hwid(void)
{
#if IS_ENABLED(CONFIG_CEI_HARDWARE_ID)
	const char *fpname = get_cei_fp_id();

	if (!fpname || !*fpname)
		return -EPROBE_DEFER;
	if (!strncmp(fpname, "fpc", 3))
		return -ENODEV;
#endif
	return 0;
}

static int et510_regulator_init(struct et510_data *et510)
{
	int ret;

	et510->vcc = devm_regulator_get_optional(et510->dev, "vdd_ana");
	if (IS_ERR(et510->vcc)) {
		ret = PTR_ERR(et510->vcc);
		if (ret == -ENODEV) {
			et510->vcc = NULL;
			return 0;
		}
		return ret;
	}

	if (regulator_count_voltages(et510->vcc) > 0) {
		ret = regulator_set_voltage(et510->vcc, ET510_VOLTAGE_UV,
					    ET510_VOLTAGE_UV);
		if (ret)
			return ret;
	}

	ret = regulator_set_load(et510->vcc, ET510_LOAD_UA);
	if (ret < 0)
		dev_warn(et510->dev, "unable to set regulator load: %d\n", ret);

	return 0;
}

static int et510_set_power_locked(struct et510_data *et510, bool enable)
{
	int ret;

	if (enable == et510->powered)
		return 0;

	if (enable) {
		if (et510->vcc) {
			ret = regulator_enable(et510->vcc);
			if (ret)
				return ret;
		}

		et510->powered = true;
		gpiod_set_value_cansleep(et510->reset_gpio, 1);
		usleep_range(100, 1000);
		return 0;
	}

	gpiod_set_value_cansleep(et510->reset_gpio, 0);
	if (et510->vcc) {
		ret = regulator_disable(et510->vcc);
		if (ret) {
			gpiod_set_value_cansleep(et510->reset_gpio, 1);
			return ret;
		}
	}

	et510->powered = false;
	return 0;
}

static int et510_set_power(struct et510_data *et510, bool enable)
{
	int ret;

	mutex_lock(&et510->lock);
	ret = et510->removed ? -ENODEV :
		et510_set_power_locked(et510, enable);
	mutex_unlock(&et510->lock);
	return ret;
}

static int et510_hw_reset_locked(struct et510_data *et510)
{
	if (!et510->powered)
		return -EIO;

	gpiod_set_value_cansleep(et510->reset_gpio, 0);
	msleep(30);
	gpiod_set_value_cansleep(et510->reset_gpio, 1);
	msleep(20);
	return 0;
}

static int et510_hw_reset(struct et510_data *et510)
{
	int ret;

	mutex_lock(&et510->lock);
	ret = et510->removed ? -ENODEV : et510_hw_reset_locked(et510);
	mutex_unlock(&et510->lock);
	return ret;
}

static unsigned int et510_irq_type(int mode)
{
	switch (mode) {
	case EDGE_TRIGGER_FALLING:
		return IRQ_TYPE_EDGE_FALLING;
	case EDGE_TRIGGER_RISING:
		return IRQ_TYPE_EDGE_RISING;
	case LEVEL_TRIGGER_LOW:
		return IRQ_TYPE_LEVEL_LOW;
	case LEVEL_TRIGGER_HIGH:
		return IRQ_TYPE_LEVEL_HIGH;
	default:
		return IRQ_TYPE_NONE;
	}
}

static bool et510_edge_mode(int mode)
{
	return mode == EDGE_TRIGGER_FALLING || mode == EDGE_TRIGGER_RISING;
}

static void et510_timer_fn(struct timer_list *timer)
{
	struct et510_data *et510 = from_timer(et510, timer, detect_timer);
	int count = atomic_xchg(&et510->edge_count, 0);

	if (count >= READ_ONCE(et510->detect_threshold))
		atomic_set(&et510->finger_on, 1);

	wake_up_interruptible(&et510->waitq);
}

static irqreturn_t et510_irq_handler(int irq, void *data)
{
	struct et510_data *et510 = data;
	int mode = READ_ONCE(et510->irq_mode);

	if (et510_edge_mode(mode)) {
		if (atomic_inc_return(&et510->edge_count) == 1)
			mod_timer(&et510->detect_timer,
				  jiffies + msecs_to_jiffies(
					  READ_ONCE(et510->detect_period)));
	} else {
		atomic_set(&et510->finger_on, 1);
		wake_up_interruptible(&et510->waitq);
	}

	pm_wakeup_event(et510->dev, ET510_WAKE_HOLD_MS);
	return IRQ_HANDLED;
}

static void et510_irq_disable_locked(struct et510_data *et510)
{
	if (et510->irq_enabled) {
		disable_irq(et510->irq);
		et510->irq_enabled = false;
	}

	if (et510->irq_wake_enabled) {
		disable_irq_wake(et510->irq);
		et510->irq_wake_enabled = false;
	}

	del_timer_sync(&et510->detect_timer);
	atomic_set(&et510->edge_count, 0);
	atomic_set(&et510->finger_on, 0);
}

static int et510_irq_configure(struct et510_data *et510,
			       const struct et510_ioctl_trigger *cfg)
{
	unsigned int type = et510_irq_type(cfg->int_mode);
	int ret;

	if (type == IRQ_TYPE_NONE)
		return -EINVAL;
	if (et510_edge_mode(cfg->int_mode) &&
	    (cfg->detect_period <= 0 || cfg->detect_threshold <= 0))
		return -EINVAL;

	mutex_lock(&et510->lock);
	if (et510->removed) {
		ret = -ENODEV;
		goto out;
	}

	et510_irq_disable_locked(et510);
	ret = irq_set_irq_type(et510->irq, type);
	if (ret)
		goto out;

	WRITE_ONCE(et510->irq_mode, cfg->int_mode);
	WRITE_ONCE(et510->detect_period, cfg->detect_period);
	WRITE_ONCE(et510->detect_threshold, cfg->detect_threshold);
	atomic_set(&et510->abort_pending, 0);

	if (device_may_wakeup(et510->dev)) {
		ret = enable_irq_wake(et510->irq);
		if (!ret)
			et510->irq_wake_enabled = true;
		else
			dev_warn(et510->dev, "unable to enable IRQ wake: %d\n", ret);
	}

	enable_irq(et510->irq);
	et510->irq_enabled = true;
	ret = 0;
out:
	mutex_unlock(&et510->lock);
	return ret;
}

static int et510_irq_close(struct et510_data *et510)
{
	mutex_lock(&et510->lock);
	if (!et510->removed)
		et510_irq_disable_locked(et510);
	mutex_unlock(&et510->lock);
	return 0;
}

static void et510_irq_abort(struct et510_data *et510)
{
	atomic_set(&et510->finger_on, 0);
	atomic_set(&et510->edge_count, 0);
	atomic_set(&et510->abort_pending, 1);
	wake_up_interruptible(&et510->waitq);
}

static unsigned int et510_poll(struct file *file, poll_table *wait)
{
	struct et510_data *et510 = file->private_data;
	unsigned int mask = 0;

	poll_wait(file, &et510->waitq, wait);
	if (READ_ONCE(et510->removed))
		return POLLERR | POLLHUP;
	if (atomic_read(&et510->finger_on))
		mask |= POLLIN | POLLRDNORM;
	if (atomic_read(&et510->abort_pending))
		mask |= POLLERR;
	return mask;
}

/* Secure-side implementation: preserve the legacy zero-length read/write ABI. */
static ssize_t et510_read(struct file *file, char __user *buf, size_t count,
			  loff_t *ppos)
{
	return 0;
}

static ssize_t et510_write(struct file *file, const char __user *buf,
			   size_t count, loff_t *ppos)
{
	return 0;
}

static long et510_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct et510_data *et510 = file->private_data;
	struct et510_ioctl_trigger cfg;

	if (!et510 || READ_ONCE(et510->removed))
		return -ENODEV;

	switch (cmd) {
	case INT_TRIGGER_INIT:
		if (copy_from_user(&cfg, (void __user *)arg, sizeof(cfg)))
			return -EFAULT;
		return et510_irq_configure(et510, &cfg);
	case FP_SENSOR_RESET:
		return et510_hw_reset(et510);
	case INT_TRIGGER_CLOSE:
		return et510_irq_close(et510);
	case INT_TRIGGER_ABORT:
		et510_irq_abort(et510);
		return 0;
	default:
		return -ENOTTY;
	}
}

#ifdef CONFIG_COMPAT
static long et510_compat_ioctl(struct file *file, unsigned int cmd,
			       unsigned long arg)
{
	return et510_ioctl(file, cmd, (unsigned long)compat_ptr(arg));
}
#else
#define et510_compat_ioctl NULL
#endif

static int et510_open(struct inode *inode, struct file *file)
{
	struct et510_data *et510 = container_of(inode->i_cdev,
						struct et510_data, cdev);
	int ret;

	if (!kref_get_unless_zero(&et510->ref))
		return -ENODEV;

	mutex_lock(&et510->lock);
	if (et510->removed) {
		mutex_unlock(&et510->lock);
		kref_put(&et510->ref, et510_data_release);
		return -ENODEV;
	}
	file->private_data = et510;
	mutex_unlock(&et510->lock);

	ret = nonseekable_open(inode, file);
	if (ret) {
		file->private_data = NULL;
		kref_put(&et510->ref, et510_data_release);
	}
	return ret;
}

static int et510_release(struct inode *inode, struct file *file)
{
	struct et510_data *et510 = file->private_data;

	file->private_data = NULL;
	if (et510)
		kref_put(&et510->ref, et510_data_release);
	return 0;
}

static const struct file_operations et510_fops = {
	.owner = THIS_MODULE,
	.read = et510_read,
	.write = et510_write,
	.unlocked_ioctl = et510_ioctl,
	.compat_ioctl = et510_compat_ioctl,
	.open = et510_open,
	.release = et510_release,
	.poll = et510_poll,
	.llseek = no_llseek,
};

static ssize_t device_prepare_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct et510_data *et510 = dev_get_drvdata(dev);
	int ret;

	if (sysfs_streq(buf, "enable"))
		ret = et510_set_power(et510, true);
	else if (sysfs_streq(buf, "disable"))
		ret = et510_set_power(et510, false);
	else
		return -EINVAL;

	return ret ? ret : count;
}
static DEVICE_ATTR_WO(device_prepare);

static int et510_init_resources(struct et510_data *et510)
{
	int ret;

	et510->reset_gpio = devm_gpiod_get(et510->dev, "reset",
					    GPIOD_OUT_HIGH);
	if (IS_ERR(et510->reset_gpio))
		return PTR_ERR(et510->reset_gpio);

	et510->irq_gpio = devm_gpiod_get(et510->dev, "irq", GPIOD_IN);
	if (IS_ERR(et510->irq_gpio))
		return PTR_ERR(et510->irq_gpio);

	et510->irq = gpiod_to_irq(et510->irq_gpio);
	if (et510->irq < 0)
		return et510->irq;

	ret = et510_regulator_init(et510);
	if (ret)
		return ret;

	return 0;
}

static void et510_chrdev_cleanup(struct et510_data *et510)
{
	if (et510->char_dev) {
		device_destroy(et510_class, et510->devt);
		et510->char_dev = NULL;
	}
	if (et510->cdev_added) {
		cdev_del(&et510->cdev);
		et510->cdev_added = false;
	}
	if (et510->chrdev_region) {
		unregister_chrdev_region(et510->devt, 1);
		et510->chrdev_region = false;
	}
}

static int et510_chrdev_init(struct et510_data *et510)
{
	int ret;

	et510->devt = MKDEV(ET510_MAJOR, 0);
	ret = register_chrdev_region(et510->devt, 1, ET510_DRV_NAME);
	if (ret)
		return ret;
	et510->chrdev_region = true;

	cdev_init(&et510->cdev, &et510_fops);
	et510->cdev.owner = THIS_MODULE;
	ret = cdev_add(&et510->cdev, et510->devt, 1);
	if (ret)
		goto err;
	et510->cdev_added = true;

	et510->char_dev = device_create(et510_class, et510->dev, et510->devt,
					et510, ET510_DEV_NAME);
	if (IS_ERR(et510->char_dev)) {
		ret = PTR_ERR(et510->char_dev);
		et510->char_dev = NULL;
		goto err;
	}
	return 0;
err:
	et510_chrdev_cleanup(et510);
	return ret;
}

static int et510_probe(struct platform_device *pdev)
{
	struct et510_data *et510;
	bool wakeup;
	int ret;

	ret = et510_check_hwid();
	if (ret)
		return ret;

	et510 = kzalloc(sizeof(*et510), GFP_KERNEL);
	if (!et510)
		return -ENOMEM;

	kref_init(&et510->ref);
	mutex_init(&et510->lock);
	init_waitqueue_head(&et510->waitq);
	timer_setup(&et510->detect_timer, et510_timer_fn, 0);
	atomic_set(&et510->edge_count, 0);
	atomic_set(&et510->finger_on, 0);
	atomic_set(&et510->abort_pending, 0);
	et510->dev = &pdev->dev;
	et510->irq_mode = EDGE_TRIGGER_RISING;
	platform_set_drvdata(pdev, et510);

	ret = et510_init_resources(et510);
	if (ret)
		goto err_put;

	ret = et510_set_power(et510, true);
	if (ret)
		goto err_put;

	ret = irq_set_irq_type(et510->irq, IRQ_TYPE_EDGE_RISING);
	if (ret)
		goto err_power;

	ret = devm_request_irq(&pdev->dev, et510->irq, et510_irq_handler,
			       0, ET510_DRV_NAME, et510);
	if (ret)
		goto err_power;
	disable_irq(et510->irq);

	wakeup = of_property_read_bool(pdev->dev.of_node, "wakeup-source");
	ret = device_init_wakeup(&pdev->dev, wakeup);
	if (ret)
		goto err_power;

	ret = et510_hw_reset(et510);
	if (ret)
		goto err_wakeup;

	ret = device_create_file(&pdev->dev, &dev_attr_device_prepare);
	if (ret)
		goto err_wakeup;
	et510->sysfs_created = true;

	ret = et510_chrdev_init(et510);
	if (ret)
		goto err_sysfs;

	dev_info(&pdev->dev, "ET fingerprint ready: /dev/%s irq=%d\n",
		 ET510_DEV_NAME, et510->irq);
	return 0;

err_sysfs:
	device_remove_file(&pdev->dev, &dev_attr_device_prepare);
	et510->sysfs_created = false;
err_wakeup:
	device_init_wakeup(&pdev->dev, false);
err_power:
	et510_set_power(et510, false);
err_put:
	platform_set_drvdata(pdev, NULL);
	kref_put(&et510->ref, et510_data_release);
	return ret;
}

static int et510_remove(struct platform_device *pdev)
{
	struct et510_data *et510 = platform_get_drvdata(pdev);

	if (!et510)
		return 0;

	/* Stop new opens first, then make existing descriptors observe removal. */
	et510_chrdev_cleanup(et510);

	mutex_lock(&et510->lock);
	WRITE_ONCE(et510->removed, true);
	et510_irq_disable_locked(et510);
	et510_set_power_locked(et510, false);
	mutex_unlock(&et510->lock);
	wake_up_interruptible(&et510->waitq);

	if (et510->sysfs_created)
		device_remove_file(&pdev->dev, &dev_attr_device_prepare);
	device_init_wakeup(&pdev->dev, false);
	platform_set_drvdata(pdev, NULL);
	kref_put(&et510->ref, et510_data_release);
	return 0;
}

static const struct of_device_id et510_of_match[] = {
	{ .compatible = "etspi,et510" },
	{ }
};
MODULE_DEVICE_TABLE(of, et510_of_match);

static struct platform_driver et510_driver = {
	.probe = et510_probe,
	.remove = et510_remove,
	.driver = {
		.name = ET510_DRV_NAME,
		.of_match_table = et510_of_match,
	},
};

static int __init et510_init(void)
{
	int ret;

	et510_class = class_create(THIS_MODULE, ET510_CLASS_NAME);
	if (IS_ERR(et510_class))
		return PTR_ERR(et510_class);

	ret = platform_driver_register(&et510_driver);
	if (ret) {
		class_destroy(et510_class);
		et510_class = NULL;
	}
	return ret;
}

static void __exit et510_exit(void)
{
	platform_driver_unregister(&et510_driver);
	if (et510_class)
		class_destroy(et510_class);
}

module_init(et510_init);
module_exit(et510_exit);

MODULE_AUTHOR("Wang YuWei, <robert.wang@egistec.com>");
MODULE_DESCRIPTION("SPI Interface for ET510");
MODULE_LICENSE("GPL");
