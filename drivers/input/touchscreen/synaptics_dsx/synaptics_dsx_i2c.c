/*
 * Synaptics DSX touchscreen driver
 *
 * Copyright (C) 2012-2016 Synaptics Incorporated. All rights reserved.
 *
 * Copyright (c) 2018-2019 The Linux Foundation. All rights reserved.
 * Copyright (C) 2012 Alexandra Chin <alexandra.chin@tw.synaptics.com>
 * Copyright (C) 2012 Scott Lin <scott.lin@tw.synaptics.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * INFORMATION CONTAINED IN THIS DOCUMENT IS PROVIDED "AS-IS," AND SYNAPTICS
 * EXPRESSLY DISCLAIMS ALL EXPRESS AND IMPLIED WARRANTIES, INCLUDING ANY
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE,
 * AND ANY WARRANTIES OF NON-INFRINGEMENT OF ANY INTELLECTUAL PROPERTY RIGHTS.
 * IN NO EVENT SHALL SYNAPTICS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, PUNITIVE, OR CONSEQUENTIAL DAMAGES ARISING OUT OF OR IN CONNECTION
 * WITH THE USE OF THE INFORMATION CONTAINED IN THIS DOCUMENT, HOWEVER CAUSED
 * AND BASED ON ANY THEORY OF LIABILITY, WHETHER IN AN ACTION OF CONTRACT,
 * NEGLIGENCE OR OTHER TORTIOUS ACTION, AND EVEN IF SYNAPTICS WAS ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE. IF A TRIBUNAL OF COMPETENT JURISDICTION DOES
 * NOT PERMIT THE DISCLAIMER OF DIRECT DAMAGES OR ANY OTHER DAMAGES, SYNAPTICS'
 * TOTAL CUMULATIVE LIABILITY TO ANY PARTY SHALL NOT EXCEED ONE HUNDRED U.S.
 * DOLLARS.
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/i2c.h>
#include <linux/delay.h>
#include <linux/input.h>
#include <linux/types.h>
#include <linux/of_gpio.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/platform_device.h>
#include <linux/input/synaptics_dsx.h>
#include "synaptics_dsx_core.h"

#define SYN_I2C_RETRY_TIMES 10

struct synaptics_dsx_i2c_ctx {
	struct platform_device *pdev;
	struct synaptics_dsx_hw_interface hw_if;
	struct synaptics_dsx_board_data *board_data;
	u8 *wr_buf;
	size_t wr_buf_size;
	/*
	 * Register address and page select bytes. The bus driver maps every
	 * buffer of a transfer once the transfer no longer fits the QUP FIFO,
	 * so these must never be placed on the stack.
	 */
	u8 *cmd_buf;
};

static struct synaptics_dsx_i2c_ctx *
synaptics_rmi4_i2c_ctx(struct synaptics_rmi4_data *rmi4_data)
{
	struct i2c_client *client =
		to_i2c_client(rmi4_data->pdev->dev.parent);

	return i2c_get_clientdata(client);
}

#ifdef CONFIG_OF
static int parse_dt(struct device *dev, struct synaptics_dsx_board_data *bdata,
		struct synaptics_dsx_hw_interface *hw_if)
{
	int retval;
	u32 value;
	const char *name;
	struct property *prop;
	struct device_node *np = dev->of_node;

	hw_if->irq_gpiod = devm_gpiod_get_optional(dev, "irq", GPIOD_IN);
	if (IS_ERR(hw_if->irq_gpiod))
		return PTR_ERR(hw_if->irq_gpiod);

	if (hw_if->irq_gpiod) {
		bdata->irq_gpio = -1;
		bdata->irq_flags = 0;
	} else {
		bdata->irq_gpio = of_get_named_gpio_flags(np,
				"synaptics,irq-gpio", 0,
				(enum of_gpio_flags *)&bdata->irq_flags);
		if (bdata->irq_gpio == -EPROBE_DEFER)
			return -EPROBE_DEFER;
	}

	retval = of_property_read_u32(np, "synaptics,irq-on-state",
			&value);
	if (retval < 0)
		bdata->irq_on_state = 0;
	else
		bdata->irq_on_state = value;

	retval = of_property_read_string(np, "synaptics,pwr-reg-name", &name);
	if (retval < 0)
		bdata->pwr_reg_name = NULL;
	else
		bdata->pwr_reg_name = name;

	retval = of_property_read_string(np, "synaptics,bus-reg-name", &name);
	if (retval < 0)
		bdata->bus_reg_name = NULL;
	else
		bdata->bus_reg_name = name;

	hw_if->power_gpiod = devm_gpiod_get_optional(dev, "power",
			GPIOD_OUT_LOW);
	if (IS_ERR(hw_if->power_gpiod))
		return PTR_ERR(hw_if->power_gpiod);

	prop = of_find_property(np, "synaptics,power-gpio", NULL);
	if (!hw_if->power_gpiod && prop && prop->length) {
		bdata->power_gpio = of_get_named_gpio_flags(np,
				"synaptics,power-gpio", 0, NULL);
		if (bdata->power_gpio == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		retval = of_property_read_u32(np, "synaptics,power-on-state",
				&value);
		if (retval < 0)
			return retval;
		bdata->power_on_state = value;
	} else {
		bdata->power_gpio = -1;
	}

	prop = of_find_property(np, "synaptics,power-delay-ms", NULL);
	if (prop && prop->length) {
		retval = of_property_read_u32(np, "synaptics,power-delay-ms",
				&value);
		if (retval < 0) {
			dev_err(dev, "%s: Unable to read synaptics,power-delay-ms property\n",
					__func__);
			return retval;
		}
		bdata->power_delay_ms = value;
	} else {
		bdata->power_delay_ms = 0;
	}

	hw_if->reset_gpiod = devm_gpiod_get_optional(dev, "reset",
			GPIOD_OUT_LOW);
	if (IS_ERR(hw_if->reset_gpiod))
		return PTR_ERR(hw_if->reset_gpiod);

	prop = of_find_property(np, "synaptics,reset-gpio", NULL);
	if (!hw_if->reset_gpiod && prop && prop->length) {
		bdata->reset_gpio = of_get_named_gpio_flags(np,
				"synaptics,reset-gpio", 0, NULL);
		if (bdata->reset_gpio == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		retval = of_property_read_u32(np, "synaptics,reset-on-state",
				&value);
		if (retval < 0)
			return retval;
		bdata->reset_on_state = value;
	} else {
		bdata->reset_gpio = -1;
	}

	retval = of_property_read_u32(np, "synaptics,reset-active-ms", &value);
	if (retval < 0)
		bdata->reset_active_ms = 20;
	else
		bdata->reset_active_ms = value;

	prop = of_find_property(np, "synaptics,reset-delay-ms", NULL);
	if (prop && prop->length) {
		retval = of_property_read_u32(np, "synaptics,reset-delay-ms",
				&value);
		if (retval < 0) {
			dev_err(dev, "%s: Unable to read synaptics,reset-delay-ms property\n",
					__func__);
			return retval;
		}
		bdata->reset_delay_ms = value;
	} else {
		bdata->reset_delay_ms = 0;
	}

	prop = of_find_property(np, "synaptics,max-y-for-2d", NULL);
	if (prop && prop->length) {
		retval = of_property_read_u32(np, "synaptics,max-y-for-2d",
				&value);
		if (retval < 0) {
			dev_err(dev, "%s: Unable to read synaptics,max-y-for-2d property\n",
					__func__);
			return retval;
		}
		bdata->max_y_for_2d = value;
	} else {
		bdata->max_y_for_2d = -1;
	}

	bdata->swap_axes = of_property_read_bool(np, "synaptics,swap-axes");
	bdata->x_flip = of_property_read_bool(np, "synaptics,x-flip");
	bdata->y_flip = of_property_read_bool(np, "synaptics,y-flip");

	prop = of_find_property(np, "synaptics,ub-i2c-addr", NULL);
	if (prop && prop->length) {
		retval = of_property_read_u32(np, "synaptics,ub-i2c-addr",
				&value);
		if (retval < 0) {
			dev_err(dev, "%s: Unable to read synaptics,ub-i2c-addr property\n",
					__func__);
			return retval;
		}
		bdata->ub_i2c_addr = (unsigned short)value;
	} else {
		bdata->ub_i2c_addr = -1;
	}

	prop = of_find_property(np, "synaptics,cap-button-codes", NULL);
	if (prop && prop->length) {
		bdata->cap_button_map->map = devm_kzalloc(dev,
				prop->length,
				GFP_KERNEL);
		if (!bdata->cap_button_map->map)
			return -ENOMEM;
		bdata->cap_button_map->nbuttons = prop->length / sizeof(u32);
		retval = of_property_read_u32_array(np,
				"synaptics,cap-button-codes",
				bdata->cap_button_map->map,
				bdata->cap_button_map->nbuttons);
		if (retval < 0) {
			bdata->cap_button_map->nbuttons = 0;
			bdata->cap_button_map->map = NULL;
		}
	} else {
		bdata->cap_button_map->nbuttons = 0;
		bdata->cap_button_map->map = NULL;
	}

	prop = of_find_property(np, "synaptics,vir-button-codes", NULL);
	if (prop && prop->length) {
		bdata->vir_button_map->map = devm_kzalloc(dev,
				prop->length,
				GFP_KERNEL);
		if (!bdata->vir_button_map->map)
			return -ENOMEM;
		bdata->vir_button_map->nbuttons = prop->length / sizeof(u32);
		bdata->vir_button_map->nbuttons /= 5;
		retval = of_property_read_u32_array(np,
				"synaptics,vir-button-codes",
				bdata->vir_button_map->map,
				bdata->vir_button_map->nbuttons * 5);
		if (retval < 0) {
			bdata->vir_button_map->nbuttons = 0;
			bdata->vir_button_map->map = NULL;
		}
	} else {
		bdata->vir_button_map->nbuttons = 0;
		bdata->vir_button_map->map = NULL;
	}

	return 0;
}
#endif

static int synaptics_rmi4_i2c_alloc_buf(struct synaptics_rmi4_data *rmi4_data,
		unsigned int count)
{
	struct synaptics_dsx_i2c_ctx *ctx = synaptics_rmi4_i2c_ctx(rmi4_data);
	u8 *new_buf;

	if (!ctx)
		return -ENODEV;
	if (count <= ctx->wr_buf_size)
		return 0;

	new_buf = krealloc(ctx->wr_buf, count, GFP_KERNEL);
	if (!new_buf)
		return -ENOMEM;

	ctx->wr_buf = new_buf;
	ctx->wr_buf_size = count;
	return 0;
}

static void synaptics_rmi4_i2c_check_addr(struct synaptics_rmi4_data *rmi4_data,
		struct i2c_client *i2c)
{
	struct synaptics_dsx_board_data *bdata = rmi4_data->hw_if->board_data;

	if (bdata->ub_i2c_addr == -1)
		return;

	if (bdata->i2c_addr == i2c->addr)
		bdata->i2c_addr = bdata->ub_i2c_addr;
	else
		bdata->i2c_addr = i2c->addr;
}

static int synaptics_rmi4_i2c_set_page(struct synaptics_rmi4_data *rmi4_data,
		unsigned short addr)
{
	int retval = -EIO;
	unsigned int retry;
	u8 page = (addr >> 8) & MASK_8BIT;
	struct synaptics_dsx_i2c_ctx *ctx = synaptics_rmi4_i2c_ctx(rmi4_data);
	struct i2c_client *i2c = to_i2c_client(rmi4_data->pdev->dev.parent);
	struct i2c_msg msg;

	if (page == rmi4_data->current_page)
		return 0;
	if (!ctx)
		return -ENODEV;

	ctx->cmd_buf[0] = MASK_8BIT;
	ctx->cmd_buf[1] = page;

	msg.addr = rmi4_data->hw_if->board_data->i2c_addr;
	msg.flags = 0;
	msg.len = PAGE_SELECT_LEN;
	msg.buf = ctx->cmd_buf;

	for (retry = 0; retry < SYN_I2C_RETRY_TIMES; retry++) {
		retval = i2c_transfer(i2c->adapter, &msg, 1);
		if (retval == 1) {
			rmi4_data->current_page = page;
			return 0;
		}

		dev_dbg(rmi4_data->pdev->dev.parent,
				"%s: page-select retry %u\n", __func__, retry + 1);
		usleep_range(20000, 21000);

		if (retry == SYN_I2C_RETRY_TIMES / 2) {
			synaptics_rmi4_i2c_check_addr(rmi4_data, i2c);
			msg.addr = rmi4_data->hw_if->board_data->i2c_addr;
		}
	}

	dev_err_ratelimited(rmi4_data->pdev->dev.parent,
			"%s: page-select retries exhausted\n", __func__);
	return retval < 0 ? retval : -EIO;
}

static int synaptics_rmi4_i2c_read(struct synaptics_rmi4_data *rmi4_data,
		unsigned short addr, unsigned char *data, unsigned int length)
{
	int retval = -EIO;
	unsigned int retry;
	struct synaptics_dsx_i2c_ctx *ctx = synaptics_rmi4_i2c_ctx(rmi4_data);
	struct i2c_client *i2c = to_i2c_client(rmi4_data->pdev->dev.parent);
	struct i2c_msg msg[2];

	if (!length)
		return 0;
	if (length > U16_MAX)
		return -EINVAL;
	if (!ctx)
		return -ENODEV;

	mutex_lock(&rmi4_data->rmi4_io_ctrl_mutex);

	retval = synaptics_rmi4_i2c_set_page(rmi4_data, addr);
	if (retval < 0)
		goto out_unlock;

	ctx->cmd_buf[0] = addr & MASK_8BIT;

	msg[0].addr = rmi4_data->hw_if->board_data->i2c_addr;
	msg[0].flags = 0;
	msg[0].len = 1;
	msg[0].buf = ctx->cmd_buf;
	msg[1].addr = msg[0].addr;
	msg[1].flags = I2C_M_RD;
	msg[1].len = length;
	msg[1].buf = data;

	for (retry = 0; retry < SYN_I2C_RETRY_TIMES; retry++) {
		retval = i2c_transfer(i2c->adapter, msg, ARRAY_SIZE(msg));
		if (retval == 2) {
			retval = length;
			goto out_unlock;
		}

		dev_dbg(rmi4_data->pdev->dev.parent,
				"%s: read retry %u\n", __func__, retry + 1);
		usleep_range(20000, 21000);

		if (retry == SYN_I2C_RETRY_TIMES / 2) {
			synaptics_rmi4_i2c_check_addr(rmi4_data, i2c);
			msg[0].addr = rmi4_data->hw_if->board_data->i2c_addr;
			msg[1].addr = msg[0].addr;
		}
	}

	dev_err_ratelimited(rmi4_data->pdev->dev.parent,
			"%s: read retries exhausted\n", __func__);
	if (retval >= 0)
		retval = -EIO;

out_unlock:
	mutex_unlock(&rmi4_data->rmi4_io_ctrl_mutex);
	return retval;
}

static int synaptics_rmi4_i2c_write(struct synaptics_rmi4_data *rmi4_data,
		unsigned short addr, unsigned char *data, unsigned int length)
{
	int retval = -EIO;
	unsigned int retry;
	struct synaptics_dsx_i2c_ctx *ctx = synaptics_rmi4_i2c_ctx(rmi4_data);
	struct i2c_client *i2c = to_i2c_client(rmi4_data->pdev->dev.parent);
	struct i2c_msg msg;

	if (!length)
		return 0;
	if (length >= U16_MAX)
		return -EINVAL;
	if (!ctx)
		return -ENODEV;

	mutex_lock(&rmi4_data->rmi4_io_ctrl_mutex);

	retval = synaptics_rmi4_i2c_alloc_buf(rmi4_data, length + 1);
	if (retval < 0)
		goto out_unlock;

	retval = synaptics_rmi4_i2c_set_page(rmi4_data, addr);
	if (retval < 0)
		goto out_unlock;

	ctx->wr_buf[0] = addr & MASK_8BIT;
	memcpy(&ctx->wr_buf[1], data, length);

	msg.addr = rmi4_data->hw_if->board_data->i2c_addr;
	msg.flags = 0;
	msg.len = length + 1;
	msg.buf = ctx->wr_buf;

	for (retry = 0; retry < SYN_I2C_RETRY_TIMES; retry++) {
		retval = i2c_transfer(i2c->adapter, &msg, 1);
		if (retval == 1) {
			retval = length;
			goto out_unlock;
		}

		dev_dbg(rmi4_data->pdev->dev.parent,
				"%s: write retry %u\n", __func__, retry + 1);
		usleep_range(20000, 21000);

		if (retry == SYN_I2C_RETRY_TIMES / 2) {
			synaptics_rmi4_i2c_check_addr(rmi4_data, i2c);
			msg.addr = rmi4_data->hw_if->board_data->i2c_addr;
		}
	}

	dev_err_ratelimited(rmi4_data->pdev->dev.parent,
			"%s: write retries exhausted\n", __func__);
	if (retval >= 0)
		retval = -EIO;

out_unlock:
	mutex_unlock(&rmi4_data->rmi4_io_ctrl_mutex);
	return retval;
}

static int check_dt(struct device_node *np)
{
	int i;
	int count;
	struct device_node *node;
	struct drm_panel *panel;

	if (!np)
		return 0;

	count = of_count_phandle_with_args(np, "panel", NULL);
	if (count <= 0)
		return 0;

	for (i = 0; i < count; i++) {
		node = of_parse_phandle(np, "panel", i);
		panel = of_drm_find_panel(node);
		of_node_put(node);
		if (!IS_ERR(panel)) {
			active_panel = panel;
			return 0;
		}
	}

	return -ENODEV;
}

static int check_default_tp(struct device_node *dt, const char *prop)
{
	const char *active_tp;
	const char *compatible;
	char *start;
	int ret;

	ret = of_property_read_string(dt->parent, prop, &active_tp);
	if (ret) {
		pr_err(" %s:fail to read %s %d\n", __func__, prop, ret);
		return -ENODEV;
	}

	ret = of_property_read_string(dt, "compatible", &compatible);
	if (ret < 0) {
		pr_err(" %s:fail to read %s %d\n", __func__, "compatible", ret);
		return -ENODEV;
	}

	start = strnstr(active_tp, compatible, strlen(active_tp));
	if (start == NULL) {
		pr_err(" %s:no match compatible, %s, %s\n",
			__func__, compatible, active_tp);
		ret = -ENODEV;
	}

	return ret;
}

#if defined(CONFIG_SECURE_TOUCH_SYNAPTICS_DSX)
static int synaptics_rmi4_clk_prepare_enable(
		struct synaptics_rmi4_data *rmi4_data)
{
	int ret;

	ret = clk_prepare_enable(rmi4_data->iface_clk);
	if (ret) {
		dev_err(rmi4_data->pdev->dev.parent,
				"error on clk_prepare_enable(iface_clk):%d\n",
				ret);
		return ret;
	}
	ret = clk_prepare_enable(rmi4_data->core_clk);
	if (ret) {
		clk_disable_unprepare(rmi4_data->iface_clk);
		dev_err(rmi4_data->pdev->dev.parent,
				"error clk_prepare_enable(core_clk):%d\n", ret);
	}
	return ret;
}

static void synaptics_rmi4_clk_disable_unprepare(
		struct synaptics_rmi4_data *rmi4_data)
{
	clk_disable_unprepare(rmi4_data->core_clk);
	clk_disable_unprepare(rmi4_data->iface_clk);
}

static int synaptics_rmi4_i2c_get(struct synaptics_rmi4_data *rmi4_data)
{
	int retval;
	struct i2c_client *i2c = to_i2c_client(rmi4_data->pdev->dev.parent);

	mutex_lock(&rmi4_data->rmi4_io_ctrl_mutex);
	retval = pm_runtime_get_sync(i2c->adapter->dev.parent);
	if (retval >= 0 && rmi4_data->core_clk != NULL &&
			rmi4_data->iface_clk != NULL) {
		retval = synaptics_rmi4_clk_prepare_enable(rmi4_data);
		if (retval)
			pm_runtime_put_sync(i2c->adapter->dev.parent);
	}
	mutex_unlock(&rmi4_data->rmi4_io_ctrl_mutex);

	return retval;
}

static void synaptics_rmi4_i2c_put(struct synaptics_rmi4_data *rmi4_data)
{
	struct i2c_client *i2c = to_i2c_client(rmi4_data->pdev->dev.parent);

	mutex_lock(&rmi4_data->rmi4_io_ctrl_mutex);
	if (rmi4_data->core_clk != NULL && rmi4_data->iface_clk != NULL)
		synaptics_rmi4_clk_disable_unprepare(rmi4_data);
	pm_runtime_put_sync(i2c->adapter->dev.parent);
	mutex_unlock(&rmi4_data->rmi4_io_ctrl_mutex);
}
#endif

static struct synaptics_dsx_bus_access bus_access = {
	.type = BUS_I2C,
	.read = synaptics_rmi4_i2c_read,
	.write = synaptics_rmi4_i2c_write,
#if defined(CONFIG_SECURE_TOUCH_SYNAPTICS_DSX)
	.get = synaptics_rmi4_i2c_get,
	.put = synaptics_rmi4_i2c_put,
#endif
};

static int synaptics_rmi4_i2c_probe(struct i2c_client *client,
		const struct i2c_device_id *dev_id)
{
	int retval;
	struct device_node *dp = client->dev.of_node;
	struct synaptics_dsx_i2c_ctx *ctx;

	if (check_dt(dp)) {
		if (!check_default_tp(dp, "qcom,i2c-touch-active"))
			return -EPROBE_DEFER;
		return -ENODEV;
	}

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
		dev_err(&client->dev, "adapter does not support plain I2C transfers\n");
		return -EOPNOTSUPP;
	}

	ctx = devm_kzalloc(&client->dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->cmd_buf = devm_kzalloc(&client->dev, PAGE_SELECT_LEN, GFP_KERNEL);
	if (!ctx->cmd_buf)
		return -ENOMEM;

	ctx->board_data = devm_kzalloc(&client->dev,
			sizeof(*ctx->board_data), GFP_KERNEL);
	if (!ctx->board_data)
		return -ENOMEM;

	ctx->board_data->cap_button_map = devm_kzalloc(&client->dev,
			sizeof(*ctx->board_data->cap_button_map), GFP_KERNEL);
	ctx->board_data->vir_button_map = devm_kzalloc(&client->dev,
			sizeof(*ctx->board_data->vir_button_map), GFP_KERNEL);
	if (!ctx->board_data->cap_button_map || !ctx->board_data->vir_button_map)
		return -ENOMEM;

#ifdef CONFIG_OF
	if (client->dev.of_node) {
		retval = parse_dt(&client->dev, ctx->board_data, &ctx->hw_if);
		if (retval)
			return retval;
	}
#else
	if (!client->dev.platform_data)
		return -EINVAL;
	memcpy(ctx->board_data, client->dev.platform_data,
			sizeof(*ctx->board_data));
#endif

	ctx->hw_if.board_data = ctx->board_data;
	ctx->hw_if.bus_access = &bus_access;
	ctx->board_data->i2c_addr = client->addr;

	if (client->irq > 0) {
		ctx->hw_if.irq = client->irq;
		ctx->hw_if.irq_flags = 0;
	} else if (ctx->hw_if.irq_gpiod) {
		ctx->hw_if.irq = gpiod_to_irq(ctx->hw_if.irq_gpiod);
		if (ctx->hw_if.irq < 0)
			return ctx->hw_if.irq;
		ctx->hw_if.irq_flags = ctx->board_data->irq_on_state ?
				IRQF_TRIGGER_RISING : IRQF_TRIGGER_FALLING;
	} else if (gpio_is_valid(ctx->board_data->irq_gpio)) {
		ctx->hw_if.irq = gpio_to_irq(ctx->board_data->irq_gpio);
		if (ctx->hw_if.irq < 0)
			return ctx->hw_if.irq;
		ctx->hw_if.irq_flags = ctx->board_data->irq_on_state ?
				IRQF_TRIGGER_RISING : IRQF_TRIGGER_FALLING;
	} else {
		return -EINVAL;
	}

	ctx->pdev = platform_device_alloc(PLATFORM_DRIVER_NAME, PLATFORM_DEVID_AUTO);
	if (!ctx->pdev)
		return -ENOMEM;

	ctx->pdev->dev.parent = &client->dev;
	ctx->pdev->dev.platform_data = &ctx->hw_if;
	i2c_set_clientdata(client, ctx);

	retval = platform_device_add(ctx->pdev);
	if (retval) {
		platform_device_put(ctx->pdev);
		ctx->pdev = NULL;
		i2c_set_clientdata(client, NULL);
		return retval;
	}

	return 0;
}

static int synaptics_rmi4_i2c_remove(struct i2c_client *client)
{
	struct synaptics_dsx_i2c_ctx *ctx = i2c_get_clientdata(client);

	if (!ctx)
		return 0;

	if (ctx->pdev)
		platform_device_unregister(ctx->pdev);
	kfree(ctx->wr_buf);
	ctx->wr_buf = NULL;
	ctx->wr_buf_size = 0;
	i2c_set_clientdata(client, NULL);
	return 0;
}

static const struct i2c_device_id synaptics_rmi4_id_table[] = {
	{I2C_DRIVER_NAME, 0},
	{},
};
MODULE_DEVICE_TABLE(i2c, synaptics_rmi4_id_table);

#ifdef CONFIG_OF
static const struct of_device_id synaptics_rmi4_of_match_table[] = {
	{
		.compatible = "synaptics,dsx-i2c",
	},
	{},
};
MODULE_DEVICE_TABLE(of, synaptics_rmi4_of_match_table);
#else
#define synaptics_rmi4_of_match_table NULL
#endif

static struct i2c_driver synaptics_rmi4_i2c_driver = {
	.driver = {
		.name = I2C_DRIVER_NAME,
		.owner = THIS_MODULE,
		.of_match_table = synaptics_rmi4_of_match_table,
	},
	.probe = synaptics_rmi4_i2c_probe,
	.remove = synaptics_rmi4_i2c_remove,
	.id_table = synaptics_rmi4_id_table,
};

int synaptics_rmi4_bus_init(void)
{
	return i2c_add_driver(&synaptics_rmi4_i2c_driver);
}
EXPORT_SYMBOL(synaptics_rmi4_bus_init);

void synaptics_rmi4_bus_exit(void)
{
	i2c_del_driver(&synaptics_rmi4_i2c_driver);
}
EXPORT_SYMBOL(synaptics_rmi4_bus_exit);

MODULE_AUTHOR("Synaptics, Inc.");
MODULE_DESCRIPTION("Synaptics DSX I2C Bus Support Module");
MODULE_LICENSE("GPL v2");
