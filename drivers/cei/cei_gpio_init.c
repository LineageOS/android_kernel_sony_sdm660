/*
 * Driver for keys on GPIO lines capable of generating interrupts.
 *
 * Copyright 2005 Phil Blundell
 * Copyright 2010, 2011 David Jander <david@protonic.nl>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <linux/err.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>

#include <linux/cei_hw_id.h>

static int cei_select_optional_state(struct pinctrl *pinctrl,
				     const char *name)
{
	struct pinctrl_state *state;
	int ret;

	state = pinctrl_lookup_state(pinctrl, name);
	if (IS_ERR(state)) {
		ret = PTR_ERR(state);
		if (ret == -ENODEV || ret == -EINVAL)
			return 0;
		return ret;
	}

	return pinctrl_select_state(pinctrl, state);
}

static int cei_gpio_probe(struct platform_device *pdev)
{
	struct pinctrl *pinctrl;
	int ret;

	pinctrl = devm_pinctrl_get(&pdev->dev);
	if (IS_ERR(pinctrl)) {
		ret = PTR_ERR(pinctrl);
		if (ret == -ENODEV || ret == -EINVAL)
			goto read_bootmode;
		return ret;
	}

	ret = cei_select_optional_state(pinctrl, "gpio_unused_active");
	if (ret)
		return ret;

	ret = cei_select_optional_state(pinctrl, "gpio_init_active");
	if (ret)
		return ret;

read_bootmode:
	ceibootmode_read();
	return 0;
}

static const struct of_device_id cei_gpio_of_match[] = {
	{ .compatible = "cei-gpio" },
	{ }
};
MODULE_DEVICE_TABLE(of, cei_gpio_of_match);

static struct platform_driver cei_gpio_driver = {
	.probe = cei_gpio_probe,
	.driver = {
		.name = "cei-gpio",
		.of_match_table = of_match_ptr(cei_gpio_of_match),
	},
};

static int __init cei_gpio_init(void)
{
	return platform_driver_register(&cei_gpio_driver);
}

static void __exit cei_gpio_exit(void)
{
	platform_driver_unregister(&cei_gpio_driver);
}

subsys_initcall(cei_gpio_init);
module_exit(cei_gpio_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("CEI driver for UNUSED GPIOs");
MODULE_ALIAS("platform:gpio-unused");
