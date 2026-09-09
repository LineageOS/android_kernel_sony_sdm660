/*
 *
 * Author: Grace Chang <grace_chang@compal.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2, as
 * published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 */

#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/proc_fs.h>
#include <linux/regulator/consumer.h>
#include <linux/seq_file.h>

#define S5712_DRV_NAME          "s5712_sensor"
#define S5712_INPUT_PHYS        "/dev/input/s5712_dev"
#define S5712_PROC_STATUS       "s5712_out_status"

struct s5712_data {
	struct device *dev;
	struct gpio_desc *irq_gpio;
	struct input_dev *input;
	struct regulator *vddio;
	struct proc_dir_entry *proc_status;

	int irq;
	u32 min_uv;
	u32 max_uv;
	bool wakeup;
	bool powered;
	bool irq_wake_enabled;
};

static int s5712_read_lid(struct s5712_data *data)
{
	int active;

	/*
	 * Descriptor GPIO reads are logical: GPIO_ACTIVE_LOW from DT is
	 * applied by gpiolib.  The active hall state maps to SW_LID=1,
	 * matching the original driver's near/closed behavior.
	 */
	active = gpiod_get_value_cansleep(data->irq_gpio);
	if (active < 0)
		return active;

	return !!active;
}

static void s5712_report_state(struct s5712_data *data)
{
	int closed;

	closed = s5712_read_lid(data);
	if (closed < 0) {
		dev_err_ratelimited(data->dev,
				    "failed to read hall GPIO: %d\n", closed);
		return;
	}

	input_report_switch(data->input, SW_LID, closed);
	input_sync(data->input);
}

static irqreturn_t s5712_irq_thread(int irq, void *dev_id)
{
	struct s5712_data *data = dev_id;

	s5712_report_state(data);
	return IRQ_HANDLED;
}

static int s5712_status_show(struct seq_file *s, void *unused)
{
	struct s5712_data *data = s->private;
	int raw;

	/* Preserve the old proc ABI: report the raw electrical GPIO level. */
	raw = gpiod_get_raw_value_cansleep(data->irq_gpio);
	if (raw < 0)
		return raw;

	seq_printf(s, "%d\n", !!raw);
	return 0;
}

static int s5712_status_open(struct inode *inode, struct file *file)
{
	return single_open(file, s5712_status_show, PDE_DATA(inode));
}

static const struct file_operations s5712_status_fops = {
	.owner = THIS_MODULE,
	.open = s5712_status_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static int s5712_read_voltage_property(struct device_node *np,
					const char *modern,
					const char *legacy,
					u32 *value)
{
	int ret;

	ret = of_property_read_u32(np, modern, value);
	if (!ret)
		return 0;

	return of_property_read_u32(np, legacy, value);
}

static int s5712_get_resources(struct platform_device *pdev,
				struct s5712_data *data)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	int ret;

	/* Preferred binding: interrupt-gpios. */
	data->irq_gpio = devm_gpiod_get_optional(dev, "interrupt", GPIOD_IN);
	if (IS_ERR(data->irq_gpio))
		return PTR_ERR(data->irq_gpio);

	/* Legacy Sony/Compal binding retained for an incremental DTS migration. */
	if (!data->irq_gpio && np) {
		data->irq_gpio = devm_gpiod_get_from_of_node(dev, np,
				"linux,gpio-int", 0, GPIOD_IN, S5712_DRV_NAME);
		if (IS_ERR(data->irq_gpio))
			return PTR_ERR(data->irq_gpio);
	}

	if (!data->irq_gpio)
		return -ENOENT;

	data->irq = gpiod_to_irq(data->irq_gpio);
	if (data->irq < 0)
		return data->irq;

	data->wakeup = np &&
		(of_property_read_bool(np, "wakeup-source") ||
		 of_property_read_bool(np, "linux,wakeup"));

	data->vddio = devm_regulator_get(dev, "vddio");
	if (IS_ERR(data->vddio))
		return PTR_ERR(data->vddio);

	if (np && regulator_count_voltages(data->vddio) > 0) {
		ret = s5712_read_voltage_property(np, "vddio-min-microvolt",
						 "linux,min-uv", &data->min_uv);
		if (ret)
			return ret;

		ret = s5712_read_voltage_property(np, "vddio-max-microvolt",
						 "linux,max-uv", &data->max_uv);
		if (ret)
			return ret;

		if (!data->min_uv || !data->max_uv || data->min_uv > data->max_uv)
			return -EINVAL;

		ret = regulator_set_voltage(data->vddio,
					    data->min_uv, data->max_uv);
		if (ret)
			return ret;
	}

	return 0;
}

static void s5712_power_off(void *arg)
{
	struct s5712_data *data = arg;

	if (!data->powered)
		return;

	regulator_disable(data->vddio);
	data->powered = false;
}

static void s5712_wakeup_cleanup(void *arg)
{
	struct s5712_data *data = arg;

	device_init_wakeup(data->dev, false);
}

static int s5712_input_init(struct s5712_data *data)
{
	struct input_dev *input;
	int ret;

	input = devm_input_allocate_device(data->dev);
	if (!input)
		return -ENOMEM;

	input->name = S5712_DRV_NAME;
	input->phys = S5712_INPUT_PHYS;
	input->id.bustype = BUS_HOST;
	input_set_capability(input, EV_SW, SW_LID);

	ret = input_register_device(input);
	if (ret)
		return ret;

	data->input = input;
	return 0;
}

static int s5712_probe(struct platform_device *pdev)
{
	struct s5712_data *data;
	int ret;

	if (!pdev->dev.of_node)
		return -ENODEV;

	data = devm_kzalloc(&pdev->dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->dev = &pdev->dev;
	platform_set_drvdata(pdev, data);

	ret = s5712_get_resources(pdev, data);
	if (ret) {
		dev_err(&pdev->dev, "failed to acquire resources: %d\n", ret);
		return ret;
	}

	ret = regulator_enable(data->vddio);
	if (ret) {
		dev_err(&pdev->dev, "failed to enable vddio: %d\n", ret);
		return ret;
	}
	data->powered = true;

	/*
	 * Register power cleanup before later managed resources.  Devres runs
	 * in reverse order, so IRQ/input teardown completes before power is cut.
	 */
	ret = devm_add_action_or_reset(&pdev->dev, s5712_power_off, data);
	if (ret)
		return ret;

	ret = device_init_wakeup(&pdev->dev, data->wakeup);
	if (ret) {
		dev_err(&pdev->dev, "failed to configure wakeup: %d\n", ret);
		return ret;
	}

	ret = devm_add_action_or_reset(&pdev->dev, s5712_wakeup_cleanup, data);
	if (ret)
		return ret;

	ret = s5712_input_init(data);
	if (ret) {
		dev_err(&pdev->dev, "failed to register input device: %d\n", ret);
		return ret;
	}

	ret = devm_request_threaded_irq(&pdev->dev, data->irq, NULL,
					s5712_irq_thread,
					IRQF_TRIGGER_RISING |
					IRQF_TRIGGER_FALLING |
					IRQF_ONESHOT,
					dev_name(&pdev->dev), data);
	if (ret) {
		dev_err(&pdev->dev, "failed to request IRQ %d: %d\n",
			data->irq, ret);
		return ret;
	}

	data->proc_status = proc_create_data(S5712_PROC_STATUS, 0444, NULL,
					    &s5712_status_fops, data);
	if (!data->proc_status)
		dev_warn(&pdev->dev, "failed to create /proc/%s\n",
			 S5712_PROC_STATUS);

	/* Publish the electrical state immediately, not only after the first edge. */
	s5712_report_state(data);

	dev_dbg(&pdev->dev, "ready on IRQ %d\n", data->irq);
	return 0;
}

static int s5712_remove(struct platform_device *pdev)
{
	struct s5712_data *data = platform_get_drvdata(pdev);

	if (data->proc_status) {
		proc_remove(data->proc_status);
		data->proc_status = NULL;
	}

	if (data->irq_wake_enabled) {
		disable_irq_wake(data->irq);
		data->irq_wake_enabled = false;
	}

	return 0;
}

#ifdef CONFIG_PM_SLEEP
static int s5712_suspend(struct device *dev)
{
	struct s5712_data *data = dev_get_drvdata(dev);
	int ret;

	if (!device_may_wakeup(dev) || data->irq_wake_enabled)
		return 0;

	ret = enable_irq_wake(data->irq);
	if (!ret)
		data->irq_wake_enabled = true;

	return ret;
}

static int s5712_resume(struct device *dev)
{
	struct s5712_data *data = dev_get_drvdata(dev);
	int ret = 0;

	if (data->irq_wake_enabled) {
		ret = disable_irq_wake(data->irq);
		if (!ret)
			data->irq_wake_enabled = false;
	}

	/* Resample in case the switch changed while the system was suspended. */
	s5712_report_state(data);
	return ret;
}

static SIMPLE_DEV_PM_OPS(s5712_pm_ops, s5712_suspend, s5712_resume);
#define S5712_PM_OPS (&s5712_pm_ops)
#else
#define S5712_PM_OPS NULL
#endif

static const struct platform_device_id s5712_id[] = {
	{ S5712_DRV_NAME, 0 },
	{ }
};
MODULE_DEVICE_TABLE(platform, s5712_id);

static const struct of_device_id s5712_of_match[] = {
	{ .compatible = "s5712-switch" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5712_of_match);

static struct platform_driver s5712_driver = {
	.probe = s5712_probe,
	.remove = s5712_remove,
	.id_table = s5712_id,
	.driver = {
		.name = S5712_DRV_NAME,
		.of_match_table = of_match_ptr(s5712_of_match),
		.pm = S5712_PM_OPS,
	},
};
module_platform_driver(s5712_driver);

MODULE_DESCRIPTION("S5712 driver");
MODULE_LICENSE("GPL v2");
