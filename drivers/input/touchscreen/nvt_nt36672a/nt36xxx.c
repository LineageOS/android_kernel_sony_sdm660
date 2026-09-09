// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (C) 2010 - 2017 Novatek, Inc.
 *
 * $Revision: 23175 $
 * $Date: 2018-02-12 16:26:21 +0800 (Mon, 12 Feb 2018) $
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
 * more details.
 *
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/gpio/consumer.h>
#include <linux/proc_fs.h>
#include <linux/input/mt.h>
#include <linux/pm_wakeup.h>
#include <linux/of_irq.h>
#include <linux/uaccess.h>

#if defined(CONFIG_FB)
#include <linux/notifier.h>
#include <linux/fb.h>
#elif defined(CONFIG_HAS_EARLYSUSPEND)
#include <linux/earlysuspend.h>
#endif

#define NVT_DEFINE_MEMORY_MAPS
#include "nt36xxx.h"
#undef NVT_DEFINE_MEMORY_MAPS
#if NVT_TOUCH_ESD_PROTECT
#include <linux/jiffies.h>
#endif /* #if NVT_TOUCH_ESD_PROTECT */

#if TP_CHECK_HWID
#include <linux/cei_hw_id.h>
#endif /* #if TP_CHECK_HWID */

#if NVT_TOUCH_ESD_PROTECT
static struct delayed_work nvt_esd_check_work;
static struct workqueue_struct *nvt_esd_check_wq;
static unsigned long irq_timer = 0;
uint8_t esd_check = false;
uint8_t esd_retry = 0;
uint8_t esd_retry_max = 5;
#endif /* #if NVT_TOUCH_ESD_PROTECT */

#if NVT_TOUCH_EXT_PROC
extern int32_t nvt_extra_proc_init(void);
#endif

#if NVT_TOUCH_MP
extern int32_t nvt_mp_proc_init(void);
#endif

static struct nvt_ts_data *ts;

struct nvt_ts_data *nvt_get_primary(void)
{
	return READ_ONCE(ts);
}


#if defined(CONFIG_FB)
static int fb_notifier_callback(struct notifier_block *self, unsigned long event, void *data);
#elif defined(CONFIG_HAS_EARLYSUSPEND)
static void nvt_ts_early_suspend(struct early_suspend *h);
static void nvt_ts_late_resume(struct early_suspend *h);
#endif

#if TOUCH_KEY_NUM > 0
const uint16_t touch_key_array[TOUCH_KEY_NUM] = {
	KEY_BACK,
	KEY_HOME,
	KEY_MENU
};
#endif

#if WAKEUP_GESTURE
const uint16_t gesture_key_array[] = {
	KEY_POWER,  //GESTURE_WORD_C
	KEY_POWER,  //GESTURE_WORD_W
	KEY_POWER,  //GESTURE_WORD_V
	KEY_POWER,  //GESTURE_DOUBLE_CLICK
	KEY_POWER,  //GESTURE_WORD_Z
	KEY_POWER,  //GESTURE_WORD_M
	KEY_POWER,  //GESTURE_WORD_O
	KEY_POWER,  //GESTURE_WORD_e
	KEY_POWER,  //GESTURE_WORD_S
	KEY_POWER,  //GESTURE_SLIDE_UP
	KEY_POWER,  //GESTURE_SLIDE_DOWN
	KEY_POWER,  //GESTURE_SLIDE_LEFT
	KEY_POWER,  //GESTURE_SLIDE_RIGHT
};
#endif


/*---For SMx3 use start---*/
/*******************************************************
 *Description:
 *	SMx3 touchscreen translate tp->source code to text
 *	function.
 *
 *return:
 *	Executive outcomes: tp source code.
 *******************************************************/
static char *smx3_tp_source_to_text(void)
{
	TP_LOGD("+++");

	if (ts->tp_source == TP_SOURCE_TR_M08)
		return "TR M 0.8mm";
	else if (ts->tp_source == TP_SOURCE_TR_M10)
		return "TR M 1.0mm";
	else if (ts->tp_source == TP_SOURCE_TR_S08)
		return "TR S 0.8mm";
	else if (ts->tp_source == TP_SOURCE_TM)
		return "TM M 0.8mm";

	TP_LOGD("---");

	return "Unknown   ";
}

#if NVT_PROJECT_INFO_READ
/*******************************************************
 *Description:
 *	SMx3 touchscreen check tp source function.
 *
 *return:
 *	Executive outcomes: tp source code.
 *******************************************************/
static uint8_t smx3_check_project_info(void)
{
	uint8_t ret = 0xFF;

	TP_LOGD("+++");

	if (ts->project_info[0] == TP_MODULE_PID_SM13) {
		if (ts->project_info[1] == TP_MODULE_VE_TR) {
			if (ts->project_info[2] == TP_MODULE_CG_KM) {
				if (ts->project_info[3] == TP_MODULE_CG_08)
					ret = TP_SOURCE_TR_M08;
				else if (ts->project_info[3] == TP_MODULE_CG_10)
					ret = TP_SOURCE_TR_M10;
			} else if (ts->project_info[2] == TP_MODULE_CG_TR) {
				if (ts->project_info[3] == TP_MODULE_CG_08)
					ret = TP_SOURCE_TR_S08;
			}
		}
	} else if (ts->project_info[0] == TP_MODULE_PID_SM23) {
		if (ts->project_info[1] == TP_MODULE_VE_TM) {
			if (ts->project_info[2] == TP_MODULE_CG_TM) {
				if (ts->project_info[3] == TP_MODULE_CG_08)
					ret = TP_SOURCE_TM;
			}
		}
	}

	TP_LOGD("---");

	return ret;
}

/*******************************************************
 *Description:
 *	Novatek touchscreen project info read function.
 *
 *return:
 *	Executive outcomes. 0---succeed. negative---failed.
 *******************************************************/
int32_t nvt_read_project_info(void)
{
	uint8_t buf[3 + PROJECT_INFO_LEN] = { 0 };
	int32_t ret;
	unsigned char i;

	nvt_stop_crc_reboot();

	ret = Init_BootLoader();
	if (ret)
		goto out_reset;
	ret = Resume_PD();
	if (ret)
		goto out_reset;

	buf[0] = 0x00;
	buf[1] = 0x35;
	ret = CTP_I2C_WRITE(ts->client, I2C_HW_Address, buf, 2);
	if (ret < 0)
		goto out_reset;
	msleep(20);

	buf[0] = 0x00;
	buf[1] = 0x03;
	buf[2] = (PROJECT_INFO_ADDR >> 16) & 0xFF;
	buf[3] = (PROJECT_INFO_ADDR >> 8) & 0xFF;
	buf[4] = PROJECT_INFO_ADDR & 0xFF;
	buf[5] = (PROJECT_INFO_LEN >> 8) & 0xFF;
	buf[6] = PROJECT_INFO_LEN & 0xFF;
	ret = CTP_I2C_WRITE(ts->client, I2C_HW_Address, buf, 7);
	if (ret < 0)
		goto out_reset;
	msleep(20);

	buf[0] = 0x00;
	buf[1] = 0x00;
	ret = CTP_I2C_READ(ts->client, I2C_HW_Address, buf, 2);
	if (ret < 0)
		goto out_reset;
	if (buf[1] != 0xAA) {
		ret = -EIO;
		goto out_reset;
	}
	msleep(20);

	buf[0] = 0xFF;
	buf[1] = (ts->mmap->READ_FLASH_CHECKSUM_ADDR >> 16) & 0xFF;
	buf[2] = (ts->mmap->READ_FLASH_CHECKSUM_ADDR >> 8) & 0xFF;
	ret = CTP_I2C_WRITE(ts->client, I2C_BLDR_Address, buf, 3);
	if (ret < 0)
		goto out_reset;
	msleep(20);

	buf[0] = ts->mmap->READ_FLASH_CHECKSUM_ADDR & 0xFF;
	ret = CTP_I2C_READ(ts->client, I2C_BLDR_Address, buf,
			   3 + PROJECT_INFO_LEN);
	if (ret < 0)
		goto out_reset;

	for (i = 0; i < PROJECT_INFO_LEN_VALID; i++)
		ts->project_info[i] = buf[i + 3];
	ret = 0;

out_reset:
	nvt_bootloader_reset();
	if (!ret)
		ret = nvt_check_fw_reset_state(RESET_STATE_INIT);
	return ret;
}
#endif /* #if NVT_PROJECT_INFO_READ */

#if NVT_IRQ_CONTROL
static int smx3_enable_irq(bool enable, bool no_sync);
#endif

static int smx3_get_irq_depth(void)
{
	if (!ts || !ts->irq_requested)
		return 1;
	return READ_ONCE(ts->irq_enabled) ? 0 : 1;
}

#if NVT_STAMINA_MODE
static int32_t nvt_change_scan_rate(bool tp_rate)
{
	uint8_t buf[3] = { 0 };
	int ret;
	int i;

	mutex_lock(&ts->lock);
	buf[0] = 0xFF;
	buf[1] = (ts->mmap->EVENT_BUF_ADDR >> 16) & 0xFF;
	buf[2] = (ts->mmap->EVENT_BUF_ADDR >> 8) & 0xFF;
	ret = CTP_I2C_WRITE(ts->client, I2C_FW_Address, buf, 3);
	if (ret < 0)
		goto out;

	ret = -ETIMEDOUT;
	for (i = 0; i < 5; i++) {
		buf[0] = EVENT_MAP_HOST_CMD;
		buf[1] = HOST_CMD_CHANGE_SCAN_RATE;
		buf[2] = tp_rate ? 0x11 : 0x10;
		if (CTP_I2C_WRITE(ts->client, I2C_FW_Address, buf, 3) < 0) {
			ret = -EIO;
			break;
		}
		msleep(20);

		buf[0] = EVENT_MAP_HOST_CMD;
		buf[1] = 0xFF;
		if (CTP_I2C_READ(ts->client, I2C_FW_Address, buf, 2) < 0) {
			ret = -EIO;
			break;
		}
		if (buf[1] == 0x00) {
			ret = 0;
			break;
		}
	}
out:
	mutex_unlock(&ts->lock);
	return ret;
}
#endif

#if NVT_DOZE_MODE_FINC
static int32_t nvt_enter_doze_mode(void)
{
	uint8_t buf[2] = { EVENT_MAP_HOST_CMD, 0x11 };
	int ret;

	ret = smx3_enable_irq(false, false);
	if (ret)
		return ret;

	mutex_lock(&ts->lock);
	ret = CTP_I2C_WRITE(ts->client, I2C_FW_Address, buf, sizeof(buf));
	mutex_unlock(&ts->lock);

	if (ret < 0)
		(void)smx3_enable_irq(true, false);
	return ret < 0 ? ret : 0;
}

static int32_t nvt_enter_normal_mode(void)
{
	TP_LOGI("+++");

	mutex_lock(&ts->lock);
#if NVT_TOUCH_SUPPORT_HW_RST
	if (ts->reset_gpio)
		gpiod_set_value_cansleep(ts->reset_gpio, 1);
#endif
	nvt_bootloader_reset();
	mutex_unlock(&ts->lock);

	TP_LOGI("---");
	return smx3_enable_irq(true, false);
}
#endif

#if NVT_IRQ_CONTROL
#define ENABLE_IRQ_DELAY_MS 20
static int smx3_enable_irq(bool enable, bool no_sync)
{
	bool changed = false;

	if (!ts || !ts->irq_requested || ts->client->irq <= 0)
		return -ENODEV;

	mutex_lock(&ts->irq_lock);
	if (enable) {
		if (!ts->irq_enabled) {
			enable_irq(ts->client->irq);
			WRITE_ONCE(ts->irq_enabled, true);
			changed = true;
		}
	} else if (ts->irq_enabled) {
		WRITE_ONCE(ts->irq_enabled, false);
		if (no_sync)
			disable_irq_nosync(ts->client->irq);
		else
			disable_irq(ts->client->irq);
		changed = true;
	}
	mutex_unlock(&ts->irq_lock);

	if (enable && changed)
		msleep(ENABLE_IRQ_DELAY_MS);
	return 0;
}
#endif

/* sysfs device node start */
char tp_probe_log[1024];
int tp_probe_log_index = -1;

void nvt_probe_log_append(const char *func, int line, const char *fmt, ...)
{
	char msg[256];
	va_list args;
	size_t used;

	if (READ_ONCE(tp_probe_log_index) < 0)
		return;

	va_start(args, fmt);
	vscnprintf(msg, sizeof(msg), fmt, args);
	va_end(args);

	used = min_t(size_t, READ_ONCE(tp_probe_log_index),
		     sizeof(tp_probe_log) - 1);
	if (used >= sizeof(tp_probe_log) - 1)
		return;

	used += scnprintf(tp_probe_log + used, sizeof(tp_probe_log) - used,
			 "%s %d: %s\n", func, line, msg);
	WRITE_ONCE(tp_probe_log_index,
		   min_t(size_t, used, sizeof(tp_probe_log) - 1));
}

#ifdef TP_DYNAMIC_LOG
int tp_smx3_dynamic_log_level = TP_LOG_LEVEL_WARRING;

static ssize_t smx3_tp_dynamic_log_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	return snprintf(buf, PAGE_SIZE, "%d\n", tp_smx3_dynamic_log_level);
}

static ssize_t smx3_tp_dynamic_log_store(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	u8 i;
	ssize_t ret;

	if (kstrtou8(buf, 0, &i) == 0 && i <= TP_LOG_LEVEL_MAX) {
		TP_LOGI("dynamic log level (%u) changed to (%u)",
				tp_smx3_dynamic_log_level, i);
		tp_smx3_dynamic_log_level = i;

		ret = count;
	} else {
		TP_LOGE("input the error dynamic log level");
		ret = -EINVAL;
	}

	return ret;
}
#endif /* #ifdef TP_DYNAMIC_LOG */

static ssize_t smx3_tp_probe_log_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{

	return scnprintf(buf, PAGE_SIZE,
		"******start******\n%s*******end*******\n", tp_probe_log);
}

#if NVT_PROJECT_INFO_READ
static ssize_t smx3_tp_project_info_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	mutex_lock(&ts->lock);

	TP_LOGD("+++");

#if NVT_TOUCH_ESD_PROTECT
	nvt_esd_check_enable(false);
#endif /* #if NVT_TOUCH_ESD_PROTECT */

	/* Get external flash id (project info) */
	nvt_read_project_info();
	mutex_unlock(&ts->lock);

	TP_LOGD("---");

	return snprintf(buf, 15, "0x%02X%02X%02X%02X%02X\n",
		ts->project_info[0], ts->project_info[1], ts->project_info[2],
		ts->project_info[3], ts->project_info[4]);
}
#endif /* #ifdef NVT_PROJECT_INFO_READ */

static ssize_t smx3_tp_source_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	return snprintf(buf, 25, "%s (0x%02x)\n", smx3_tp_source_to_text(),
		ts->tp_source);
}

#if NVT_STAMINA_MODE
static ssize_t smx3_stamina_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	return snprintf(buf, 64, "NVT Stamina mode\n");
}

static ssize_t smx3_stamina_store(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	u8 value;
	int ret;

	ret = kstrtou8(buf, 0, &value);
	if (ret)
		return ret;
	if (value == 0)
		ret = nvt_change_scan_rate(false);
	else if (value == 1)
		ret = nvt_change_scan_rate(true);
	else
		return -EINVAL;

	return ret < 0 ? ret : count;
}
#endif

#if NVT_DOZE_MODE_FINC
static ssize_t smx3_Doze_mode_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	return snprintf(buf, 64, "NVT Doze mode\n");
}

static ssize_t smx3_Doze_mode_store(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	u8 value;
	int ret;

	ret = kstrtou8(buf, 0, &value);
	if (ret)
		return ret;
	if (value == 0)
		ret = nvt_enter_doze_mode();
	else if (value == 1)
		ret = nvt_enter_normal_mode();
	else
		return -EINVAL;

	return ret < 0 ? ret : count;
}
#endif

#if NVT_IRQ_CONTROL
static ssize_t smx3_irq_depth_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	return snprintf(buf, 30, "depth = %d\n", smx3_get_irq_depth());
}

static ssize_t smx3_enable_irq_store(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	u8 value;
	int ret;

	ret = kstrtou8(buf, 0, &value);
	if (ret)
		return ret;
	if (value == 0)
		ret = smx3_enable_irq(false, false);
	else if (value == 1)
		ret = smx3_enable_irq(true, false);
	else
		return -EINVAL;

	return ret < 0 ? ret : count;
}
#endif

#if NVT_LIBSYSINFO
static ssize_t smx3_fw_version_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int ret;

	ret = mutex_lock_interruptible(&ts->lock);
	if (ret)
		return ret;
	ret = nvt_get_fw_info();
	if (!ret)
		ret = scnprintf(buf, PAGE_SIZE, "0x%02x", ts->fw_ver);
	mutex_unlock(&ts->lock);

	return ret;
}

static ssize_t smx3_source_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	return snprintf(buf, 32, "%s (0x%02x)", smx3_tp_source_to_text(),
		ts->tp_source);
}

static ssize_t smx3_module_pid_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	int buf_offset = 0;
	int ret = 0;

	TP_LOGD("+++");

	ret = snprintf(buf + buf_offset, 16, "0x%04x",
		ts->nvt_pid);
	if (ret < 0)
		goto exit;

	buf_offset += ret;
	ret = buf_offset;

exit:
	TP_LOGD("---");

	return ret;
}
#endif

static inline ssize_t smx3_tpnode_store_error(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	dev_warn(dev, "%s Attempted to write to read-only attribute %s\n",
			__func__, attr->attr.name);
	return -EPERM;
}

static struct device_attribute attrs[] = {
#ifdef TP_DYNAMIC_LOG
	__ATTR(smx3_dynamic_log, (S_IRUGO | S_IWUSR | S_IWGRP),
			smx3_tp_dynamic_log_show,
			smx3_tp_dynamic_log_store),
#endif /* #ifdef TP_DYNAMIC_LOG */
	__ATTR(smx3_probe_log, S_IRUGO,
			smx3_tp_probe_log_show,
			smx3_tpnode_store_error),
#if NVT_PROJECT_INFO_READ
	__ATTR(smx3_project_info, S_IRUGO,
			smx3_tp_project_info_show,
			smx3_tpnode_store_error),
#endif /* #ifdef NVT_PROJECT_INFO_READ */
	__ATTR(smx3_source, S_IRUGO,
			smx3_tp_source_show,
			smx3_tpnode_store_error),
#if NVT_STAMINA_MODE
	__ATTR(stamina_mode, (S_IRUGO | S_IWUSR | S_IWGRP),
			smx3_stamina_show,
			smx3_stamina_store),
#endif
#if NVT_DOZE_MODE_FINC
	__ATTR(Doze_mode, (S_IRUGO | S_IWUSR | S_IWGRP),
			smx3_Doze_mode_show,
			smx3_Doze_mode_store),
#endif
#if NVT_IRQ_CONTROL
	__ATTR(smx3_enable_irq, (S_IRUGO | S_IWUSR | S_IWGRP),
			smx3_irq_depth_show,
			smx3_enable_irq_store),
#endif
#if NVT_LIBSYSINFO
	__ATTR(fw_version, S_IRUGO,
			smx3_fw_version_show,
			smx3_tpnode_store_error),
	__ATTR(tp_source, S_IRUGO,
			smx3_source_show,
			smx3_tpnode_store_error),
	__ATTR(module_pid, S_IRUGO,
			smx3_module_pid_show,
			smx3_tpnode_store_error),
#endif
};
/* sysfs device node end */
/*---For SMx3 use end---*/

/*******************************************************
Description:
	Novatek touchscreen i2c read function.

return:
	Executive outcomes. 2---succeed. -5---I/O error
*******************************************************/
int32_t CTP_I2C_READ(struct i2c_client *client, uint16_t address, uint8_t *buf, uint16_t len)
{
	struct nvt_ts_data *data = i2c_get_clientdata(client);
	struct i2c_msg msgs[2];
	int32_t ret;
	int32_t retries;

	if (!data || !data->xbuf || !buf || len < 2 || len > NVT_XBUF_LEN)
		return -EINVAL;

	mutex_lock(&data->xfer_lock);
	data->xbuf[0] = buf[0];

	msgs[0].flags = 0;
	msgs[0].addr = address;
	msgs[0].len = 1;
	msgs[0].buf = data->xbuf;

	msgs[1].flags = I2C_M_RD;
	msgs[1].addr = address;
	msgs[1].len = len - 1;
	msgs[1].buf = data->xbuf + 1;

	for (retries = 0; retries < 5; retries++) {
		ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
		if (ret == ARRAY_SIZE(msgs)) {
			memcpy(buf + 1, data->xbuf + 1, len - 1);
			mutex_unlock(&data->xfer_lock);
			return ret;
		}
		if (ret < 0 && ret != -EAGAIN)
			break;
		usleep_range(1000, 1500);
	}

	mutex_unlock(&data->xfer_lock);
	TP_LOGE("I2C read failed addr=0x%02x len=%u ret=%d", address, len, ret);
	return ret < 0 ? ret : -EIO;
}

/*******************************************************
Description:
	Novatek touchscreen i2c write function.

return:
	Executive outcomes. 1---succeed. -5---I/O error
*******************************************************/
int32_t CTP_I2C_WRITE(struct i2c_client *client, uint16_t address, uint8_t *buf, uint16_t len)
{
	struct nvt_ts_data *data = i2c_get_clientdata(client);
	struct i2c_msg msg;
	int32_t ret;
	int32_t retries;

	if (!data || !data->xbuf || !buf || !len || len > NVT_XBUF_LEN)
		return -EINVAL;

	mutex_lock(&data->xfer_lock);
	memcpy(data->xbuf, buf, len);

	msg.flags = 0;
	msg.addr = address;
	msg.len = len;
	msg.buf = data->xbuf;

	for (retries = 0; retries < 5; retries++) {
		ret = i2c_transfer(client->adapter, &msg, 1);
		if (ret == 1) {
			mutex_unlock(&data->xfer_lock);
			return ret;
		}
		if (ret < 0 && ret != -EAGAIN)
			break;
		usleep_range(1000, 1500);
	}

	mutex_unlock(&data->xfer_lock);
	TP_LOGE("I2C write failed addr=0x%02x len=%u ret=%d", address, len, ret);
	return ret < 0 ? ret : -EIO;
}


/*******************************************************
Description:
	Novatek touchscreen reset MCU then into idle mode
    function.

return:
	n.a.
*******************************************************/
void nvt_sw_reset_idle(void)
{
	uint8_t buf[4]={0};

	TP_LOGD("+++");
	//---write i2c cmds to reset idle---
	buf[0]=0x00;
	buf[1]=0xA5;
	CTP_I2C_WRITE(ts->client, I2C_HW_Address, buf, 2);

	msleep(15);
	TP_LOGD("---");
}

/*******************************************************
Description:
	Novatek touchscreen reset MCU (boot) function.

return:
	n.a.
*******************************************************/
void nvt_bootloader_reset(void)
{
	uint8_t buf[8] = {0};

	TP_LOGD("+++");
	//---write i2c cmds to reset---
	buf[0] = 0x00;
	buf[1] = 0x69;
	CTP_I2C_WRITE(ts->client, I2C_HW_Address, buf, 2);

	// need 35ms delay after bootloader reset
	msleep(35);
	TP_LOGD("---");
}

/*******************************************************
Description:
	Novatek touchscreen clear FW status function.

return:
	Executive outcomes. 0---succeed. -1---fail.
*******************************************************/
int32_t nvt_clear_fw_status(void)
{
	uint8_t buf[3] = { 0 };
	int ret;
	int i;

	for (i = 0; i < 20; i++) {
		buf[0] = 0xFF;
		buf[1] = (ts->mmap->EVENT_BUF_ADDR >> 16) & 0xFF;
		buf[2] = (ts->mmap->EVENT_BUF_ADDR >> 8) & 0xFF;
		ret = CTP_I2C_WRITE(ts->client, I2C_FW_Address, buf, 3);
		if (ret < 0)
			return ret;

		buf[0] = EVENT_MAP_HANDSHAKING_or_SUB_CMD_BYTE;
		buf[1] = 0x00;
		ret = CTP_I2C_WRITE(ts->client, I2C_FW_Address, buf, 2);
		if (ret < 0)
			return ret;

		buf[0] = EVENT_MAP_HANDSHAKING_or_SUB_CMD_BYTE;
		buf[1] = 0xFF;
		ret = CTP_I2C_READ(ts->client, I2C_FW_Address, buf, 2);
		if (ret < 0)
			return ret;
		if (buf[1] == 0x00)
			return 0;
		msleep(10);
	}

	return -ETIMEDOUT;
}

/*******************************************************
Description:
	Novatek touchscreen check FW status function.

return:
	Executive outcomes. 0---succeed. -1---failed.
*******************************************************/
int32_t nvt_check_fw_status(void)
{
	uint8_t buf[3] = { 0 };
	int ret;
	int i;

	for (i = 0; i < 50; i++) {
		buf[0] = 0xFF;
		buf[1] = (ts->mmap->EVENT_BUF_ADDR >> 16) & 0xFF;
		buf[2] = (ts->mmap->EVENT_BUF_ADDR >> 8) & 0xFF;
		ret = CTP_I2C_WRITE(ts->client, I2C_FW_Address, buf, 3);
		if (ret < 0)
			return ret;

		buf[0] = EVENT_MAP_HANDSHAKING_or_SUB_CMD_BYTE;
		buf[1] = 0;
		ret = CTP_I2C_READ(ts->client, I2C_FW_Address, buf, 2);
		if (ret < 0)
			return ret;
		if ((buf[1] & 0xF0) == 0xA0)
			return 0;
		msleep(10);
	}

	return -ETIMEDOUT;
}

/*******************************************************
Description:
	Novatek touchscreen check FW reset state function.

return:
	Executive outcomes. 0---succeed. -1---failed.
*******************************************************/
int32_t nvt_check_fw_reset_state(RST_COMPLETE_STATE check_reset_state)
{
	uint8_t buf[6] = { 0 };
	int ret;
	int retry;

	for (retry = 0; retry <= 100; retry++) {
		msleep(10);
		buf[0] = EVENT_MAP_RESET_COMPLETE;
		ret = CTP_I2C_READ(ts->client, I2C_FW_Address, buf, sizeof(buf));
		if (ret < 0)
			return ret;
		if (buf[1] >= check_reset_state && buf[1] <= RESET_STATE_MAX)
			return 0;
	}

	TP_LOGE("reset state timeout: %02x %02x %02x %02x %02x",
		buf[1], buf[2], buf[3], buf[4], buf[5]);
	return -ETIMEDOUT;
}

/*******************************************************
Description:
	Novatek touchscreen get novatek project id information
	function.

return:
	Executive outcomes. 0---success. -1---fail.
*******************************************************/
static int32_t nvt_read_pid(void)
{
	uint8_t buf[3] = { 0 };
	int ret;

	buf[0] = 0xFF;
	buf[1] = (ts->mmap->EVENT_BUF_ADDR >> 16) & 0xFF;
	buf[2] = (ts->mmap->EVENT_BUF_ADDR >> 8) & 0xFF;
	ret = CTP_I2C_WRITE(ts->client, I2C_FW_Address, buf, 3);
	if (ret < 0)
		return ret;

	buf[0] = EVENT_MAP_PROJECTID;
	buf[1] = 0;
	buf[2] = 0;
	ret = CTP_I2C_READ(ts->client, I2C_FW_Address, buf, 3);
	if (ret < 0)
		return ret;

	ts->nvt_pid = (buf[2] << 8) | buf[1];
	return 0;
}

/*******************************************************
Description:
	Novatek touchscreen get firmware related information
	function.

return:
	Executive outcomes. 0---success. -1---fail.
*******************************************************/
int32_t nvt_get_fw_info(void)
{
	uint8_t buf[17] = { 0 };
	int ret = -EIO;
	int retry;

	for (retry = 0; retry < 3; retry++) {
		buf[0] = 0xFF;
		buf[1] = (ts->mmap->EVENT_BUF_ADDR >> 16) & 0xFF;
		buf[2] = (ts->mmap->EVENT_BUF_ADDR >> 8) & 0xFF;
		ret = CTP_I2C_WRITE(ts->client, I2C_FW_Address, buf, 3);
		if (ret < 0)
			continue;

		memset(buf, 0, sizeof(buf));
		buf[0] = EVENT_MAP_FWINFO;
		ret = CTP_I2C_READ(ts->client, I2C_FW_Address, buf, sizeof(buf));
		if (ret < 0)
			continue;
		if ((uint8_t)(buf[1] + buf[2]) == 0xFF) {
			ts->fw_ver = buf[1];
			ts->x_num = buf[3];
			ts->y_num = buf[4];
			ts->abs_x_max = (buf[5] << 8) | buf[6];
			ts->abs_y_max = (buf[7] << 8) | buf[8];
			ts->max_button_num = buf[11];
			ret = 0;
			break;
		}
		ret = -EIO;
		msleep(10);
	}

	if (ret) {
		ts->fw_ver = 0;
		ts->x_num = 16;
		ts->y_num = 36;
		ts->abs_x_max = TOUCH_DEFAULT_MAX_WIDTH;
		ts->abs_y_max = TOUCH_DEFAULT_MAX_HEIGHT;
		ts->max_button_num = TOUCH_KEY_NUM;
		TP_LOGE("invalid firmware info; using geometry defaults");
	}

	if (nvt_read_pid() < 0)
		ts->nvt_pid = 0;
	return ret;
}

/*******************************************************
  Create Device Node (Proc Entry)
*******************************************************/
#if NVT_TOUCH_PROC
static struct proc_dir_entry *NVT_proc_entry;
#define DEVICE_NAME	"NVTflash"

/*******************************************************
Description:
	Novatek touchscreen /proc/NVTflash read function.

return:
	Executive outcomes. 2---succeed. -5,-14---failed.
*******************************************************/
static ssize_t nvt_flash_read(struct file *file, char __user *buff,
			      size_t count, loff_t *offp)
{
	uint8_t str[68] = { 0 };
	uint8_t xfer_len;
	uint8_t addr;
	bool is_read;
	int ret;

	if (!ts || count < 3 || count > sizeof(str))
		return -EINVAL;
	if (copy_from_user(str, buff, count))
		return -EFAULT;

	is_read = !!(str[0] & 0x80);
	addr = str[0] & 0x7f;
	xfer_len = str[1];
	if (xfer_len < 2 || xfer_len > sizeof(str) - 2)
		return -EINVAL;
	if (count < (size_t)xfer_len + 2)
		return -EINVAL;

	/* NVTflash is a controller diagnostic ABI, not a generic I2C proxy. */
	if (addr != I2C_FW_Address && addr != I2C_HW_Address)
		return -EPERM;

#if NVT_TOUCH_ESD_PROTECT
	cancel_delayed_work_sync(&nvt_esd_check_work);
	nvt_esd_check_enable(false);
#endif

	if (mutex_lock_interruptible(&ts->lock))
		return -ERESTARTSYS;
	if (is_read)
		ret = CTP_I2C_READ(ts->client, addr, &str[2], xfer_len);
	else
		ret = CTP_I2C_WRITE(ts->client, addr, &str[2], xfer_len);
	mutex_unlock(&ts->lock);

	if (ret != (is_read ? 2 : 1))
		return ret < 0 ? ret : -EIO;

	if (is_read && copy_to_user(buff, str, count))
		return -EFAULT;
	return ret;
}

static const struct file_operations nvt_flash_fops = {
	.owner = THIS_MODULE,
	.read = nvt_flash_read,
};

/*******************************************************
Description:
	Novatek touchscreen /proc/NVTflash initial function.

return:
	Executive outcomes. 0---succeed. -12---failed.
*******************************************************/
static int32_t nvt_flash_proc_init(void)
{
	NVT_proc_entry = proc_create(DEVICE_NAME, 0444, NULL,&nvt_flash_fops);
	if (NVT_proc_entry == NULL) {
		TP_LOGE("Failed!");
		return -ENOMEM;
	} else {
		TP_LOGI("Succeeded Create /proc/NVTflash");
	}

	return 0;
}

void nvt_flash_proc_remove(void)
{
	if (NVT_proc_entry) {
		proc_remove(NVT_proc_entry);
		NVT_proc_entry = NULL;
	}
}
#endif

#if WAKEUP_GESTURE
#define GESTURE_WORD_C          12
#define GESTURE_WORD_W          13
#define GESTURE_WORD_V          14
#define GESTURE_DOUBLE_CLICK    15
#define GESTURE_WORD_Z          16
#define GESTURE_WORD_M          17
#define GESTURE_WORD_O          18
#define GESTURE_WORD_e          19
#define GESTURE_WORD_S          20
#define GESTURE_SLIDE_UP        21
#define GESTURE_SLIDE_DOWN      22
#define GESTURE_SLIDE_LEFT      23
#define GESTURE_SLIDE_RIGHT     24
/* customized gesture id */
#define DATA_PROTOCOL           30

/* function page definition */
#define FUNCPAGE_GESTURE         1

/*******************************************************
Description:
	Novatek touchscreen wake up gesture key report function.

return:
	n.a.
*******************************************************/
static void nvt_ts_wakeup_gesture_report(uint8_t gesture_id, uint8_t *data)
{
	uint32_t keycode = 0;
	uint8_t func_type = data[2];
	uint8_t func_id = data[3];

	/* support fw specifal data protocol */
	if ((gesture_id == DATA_PROTOCOL) && (func_type == FUNCPAGE_GESTURE)) {
		gesture_id = func_id;
	} else if (gesture_id > DATA_PROTOCOL) {
		TP_LOGE("gesture_id %d is invalid, func_type=%d, func_id=%d",
			gesture_id, func_type, func_id);
		return;
	}

	TP_LOGD("gesture_id = %d", gesture_id);

	switch (gesture_id) {
		case GESTURE_WORD_C:
			TP_LOGD("Gesture : Word-C.");
			keycode = gesture_key_array[0];
			break;
		case GESTURE_WORD_W:
			TP_LOGD("Gesture : Word-W.");
			keycode = gesture_key_array[1];
			break;
		case GESTURE_WORD_V:
			TP_LOGD("Gesture : Word-V.");
			keycode = gesture_key_array[2];
			break;
		case GESTURE_DOUBLE_CLICK:
			TP_LOGD("Gesture : Double Click.");
			keycode = gesture_key_array[3];
			break;
		case GESTURE_WORD_Z:
			TP_LOGD("Gesture : Word-Z.");
			keycode = gesture_key_array[4];
			break;
		case GESTURE_WORD_M:
			TP_LOGD("Gesture : Word-M.");
			keycode = gesture_key_array[5];
			break;
		case GESTURE_WORD_O:
			TP_LOGD("Gesture : Word-O.");
			keycode = gesture_key_array[6];
			break;
		case GESTURE_WORD_e:
			TP_LOGD("Gesture : Word-e.");
			keycode = gesture_key_array[7];
			break;
		case GESTURE_WORD_S:
			TP_LOGD("Gesture : Word-S.");
			keycode = gesture_key_array[8];
			break;
		case GESTURE_SLIDE_UP:
			TP_LOGD("Gesture : Slide UP.");
			keycode = gesture_key_array[9];
			break;
		case GESTURE_SLIDE_DOWN:
			TP_LOGD("Gesture : Slide DOWN.");
			keycode = gesture_key_array[10];
			break;
		case GESTURE_SLIDE_LEFT:
			TP_LOGD("Gesture : Slide LEFT.");
			keycode = gesture_key_array[11];
			break;
		case GESTURE_SLIDE_RIGHT:
			TP_LOGD("Gesture : Slide RIGHT.");
			keycode = gesture_key_array[12];
			break;
		default:
			break;
	}

	if (keycode > 0) {
		input_report_key(ts->input_dev, keycode, 1);
		input_sync(ts->input_dev);
		input_report_key(ts->input_dev, keycode, 0);
		input_sync(ts->input_dev);
	}
}
#endif

/* Acquire GPIOs through the descriptor API.  DTS migration is intentional:
 * irq-gpios, optional reset-gpios, and optional lcd-id-gpios.
 */
static int nvt_gpio_init(struct nvt_ts_data *data)
{
	struct device *dev = &data->client->dev;

	data->irq_gpio = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(data->irq_gpio))
		return PTR_ERR(data->irq_gpio);

#if NVT_TOUCH_SUPPORT_HW_RST
	data->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(data->reset_gpio))
		return PTR_ERR(data->reset_gpio);
#else
	data->reset_gpio = NULL;
#endif

	data->lcd_id_gpio = devm_gpiod_get_optional(dev, "lcd-id", GPIOD_IN);
	if (IS_ERR(data->lcd_id_gpio))
		return PTR_ERR(data->lcd_id_gpio);

	return 0;
}

#if NVT_TOUCH_ESD_PROTECT
void nvt_esd_check_enable(uint8_t enable)
{
	/* enable/disable esd check flag */
	esd_check = enable;
	/* update interrupt timer */
	irq_timer = jiffies;
	/* clear esd_retry counter, if protect function is enabled */
	esd_retry = enable ? 0 : esd_retry;
}

static uint8_t nvt_fw_recovery(uint8_t *point_data)
{
	uint8_t i = 0;
	uint8_t detected = true;

	/* check pattern */
	for (i=1 ; i<7 ; i++) {
		if (point_data[i] != 0x77) {
			detected = false;
			break;
		}
	}

	return detected;
}

static void nvt_esd_check_func(struct work_struct *work)
{
	unsigned int timer = jiffies_to_msecs(jiffies - irq_timer);

	/* TP_LOGE("esd_check = %d (retry %d/%d)", esd_check, esd_retry,
	 *	esd_retry_max);
	 */

	if (esd_retry >= esd_retry_max)
		nvt_esd_check_enable(false);

	if ((timer > NVT_TOUCH_ESD_CHECK_PERIOD) && esd_check) {
		TP_LOGE("do ESD recovery, timer = %d, retry = %d",
			timer, esd_retry);
		/* do esd recovery, bootloader reset */
		nvt_bootloader_reset();
		/* update interrupt timer */
		irq_timer = jiffies;
		/* update esd_retry counter */
		esd_retry++;
	}

	queue_delayed_work(nvt_esd_check_wq, &nvt_esd_check_work,
			msecs_to_jiffies(NVT_TOUCH_ESD_CHECK_PERIOD));
}
#endif /* #if NVT_TOUCH_ESD_PROTECT */

#define POINT_DATA_LEN 65
/*******************************************************
Description:
	Novatek touchscreen work function.

return:
	n.a.
*******************************************************/
static irqreturn_t nvt_ts_irq_thread(int32_t irq, void *dev_id)
{
	struct nvt_ts_data *ts = dev_id;
	int32_t ret = -1;
	uint8_t point_data[POINT_DATA_LEN + 1] = {0};
	uint32_t position = 0;
	uint32_t input_x = 0;
	uint32_t input_y = 0;
	uint32_t input_w = 0;
	uint32_t input_p = 0;
	uint8_t input_id = 0;
#if MT_PROTOCOL_B
	uint8_t press_id[TOUCH_MAX_FINGER_NUM] = {0};
#endif /* MT_PROTOCOL_B */
	int32_t i = 0;
	int32_t finger_cnt = 0;

#if WAKEUP_GESTURE
	if (!READ_ONCE(ts->awake) && device_may_wakeup(&ts->client->dev))
		pm_wakeup_event(&ts->client->dev, 5000);
#endif

	mutex_lock(&ts->lock);

	ret = CTP_I2C_READ(ts->client, I2C_FW_Address, point_data, POINT_DATA_LEN + 1);
	if (ret < 0) {
		TP_LOGE("CTP_I2C_READ failed.(%d)", ret);
		goto XFER_ERROR;
	}


#if NVT_TOUCH_ESD_PROTECT
	if (nvt_fw_recovery(point_data)) {
		nvt_esd_check_enable(true);
		goto XFER_ERROR;
	}
#endif /* #if NVT_TOUCH_ESD_PROTECT */

#if WAKEUP_GESTURE
	if (ts->awake == 0) {
		input_id = (uint8_t)(point_data[1] >> 3);
		nvt_ts_wakeup_gesture_report(input_id, point_data);
		mutex_unlock(&ts->lock);
		return IRQ_HANDLED;
	}
#endif

	finger_cnt = 0;

	for (i = 0; i < ts->max_touch_num; i++) {
		position = 1 + 6 * i;
		input_id = (uint8_t)(point_data[position + 0] >> 3);
		if ((input_id == 0) || (input_id > ts->max_touch_num))
			continue;

		if (((point_data[position] & 0x07) == 0x01) || ((point_data[position] & 0x07) == 0x02)) {	//finger down (enter & moving)
#if NVT_TOUCH_ESD_PROTECT
			/* update interrupt timer */
			irq_timer = jiffies;
#endif /* #if NVT_TOUCH_ESD_PROTECT */
			input_x = (uint32_t)(point_data[position + 1] << 4) + (uint32_t) (point_data[position + 3] >> 4);
			input_y = (uint32_t)(point_data[position + 2] << 4) + (uint32_t) (point_data[position + 3] & 0x0F);
			if ((input_x > ts->abs_x_max) || (input_y > ts->abs_y_max))
				continue;
			input_w = (uint32_t)(point_data[position + 4]);
			if (input_w == 0)
				input_w = 1;
			if (i < 2) {
				input_p = (uint32_t)(point_data[position + 5]) + (uint32_t)(point_data[i + 63] << 8);
				if (input_p > TOUCH_FORCE_NUM)
					input_p = TOUCH_FORCE_NUM;
			} else {
				input_p = (uint32_t)(point_data[position + 5]);
			}
			if (input_p == 0)
				input_p = 1;

#if MT_PROTOCOL_B
			press_id[input_id - 1] = 1;
			input_mt_slot(ts->input_dev, input_id - 1);
			input_mt_report_slot_state(ts->input_dev, MT_TOOL_FINGER, true);
#else /* MT_PROTOCOL_B */
			input_report_abs(ts->input_dev, ABS_MT_TRACKING_ID, input_id - 1);
#if !TP_DISABLE_BTN
			input_report_key(ts->input_dev, BTN_TOUCH, 1);
#endif
#endif /* MT_PROTOCOL_B */

			input_report_abs(ts->input_dev, ABS_MT_POSITION_X, input_x);
			input_report_abs(ts->input_dev, ABS_MT_POSITION_Y, input_y);
			input_report_abs(ts->input_dev, ABS_MT_TOUCH_MAJOR, input_w);
			input_report_abs(ts->input_dev, ABS_MT_PRESSURE, input_p);

#if MT_PROTOCOL_B
#else /* MT_PROTOCOL_B */
			input_mt_sync(ts->input_dev);
#endif /* MT_PROTOCOL_B */

			finger_cnt++;
		}
	}

#if MT_PROTOCOL_B
	for (i = 0; i < ts->max_touch_num; i++) {
		if (press_id[i] != 1) {
			input_mt_slot(ts->input_dev, i);
			input_report_abs(ts->input_dev, ABS_MT_TOUCH_MAJOR, 0);
			input_report_abs(ts->input_dev, ABS_MT_PRESSURE, 0);
			input_mt_report_slot_state(ts->input_dev, MT_TOOL_FINGER, false);
		}
	}

#if !TP_DISABLE_BTN
	input_report_key(ts->input_dev, BTN_TOUCH, (finger_cnt > 0));
#endif

#else /* MT_PROTOCOL_B */
	if (finger_cnt == 0) {
#if !TP_DISABLE_BTN
		input_report_key(ts->input_dev, BTN_TOUCH, 0);
#endif
		input_mt_sync(ts->input_dev);
	}
#endif /* MT_PROTOCOL_B */

#if TOUCH_KEY_NUM > 0
	if (point_data[61] == 0xF8) {
#if NVT_TOUCH_ESD_PROTECT
		/* update interrupt timer */
		irq_timer = jiffies;
#endif /* #if NVT_TOUCH_ESD_PROTECT */
		for (i = 0; i < ts->max_button_num; i++) {
			input_report_key(ts->input_dev, touch_key_array[i], ((point_data[62] >> i) & 0x01));
		}
	} else {
		for (i = 0; i < ts->max_button_num; i++) {
			input_report_key(ts->input_dev, touch_key_array[i], 0);
		}
	}
#endif

	input_sync(ts->input_dev);

XFER_ERROR:
	mutex_unlock(&ts->lock);
	return IRQ_HANDLED;
}

/*******************************************************
Description:
	Novatek touchscreen check and stop crc reboot loop.

return:
	n.a.
*******************************************************/
void nvt_stop_crc_reboot(void)
{
	uint8_t buf[8] = {0};
	int32_t retry = 0;

	TP_LOGD("+++");
	//read dummy buffer to check CRC fail reboot is happening or not

	//---change I2C index to prevent geting 0xFF, but not 0xFC---
	buf[0] = 0xFF;
	buf[1] = 0x01;
	buf[2] = 0xF6;
	CTP_I2C_WRITE(ts->client, I2C_BLDR_Address, buf, 3);

	//---read to check if buf is 0xFC which means IC is in CRC reboot ---
	buf[0] = 0x4E;
	CTP_I2C_READ(ts->client, I2C_BLDR_Address, buf, 4);

	if ((buf[1] == 0xFC) ||
		((buf[1] == 0xFF) && (buf[2] == 0xFF) && (buf[3] == 0xFF))) {

		//IC is in CRC fail reboot loop, needs to be stopped!
		for (retry = 5; retry > 0; retry--) {

			//---write i2c cmds to reset idle : 1st---
			buf[0]=0x00;
			buf[1]=0xA5;
			CTP_I2C_WRITE(ts->client, I2C_HW_Address, buf, 2);

			//---write i2c cmds to reset idle : 2rd---
			buf[0]=0x00;
			buf[1]=0xA5;
			CTP_I2C_WRITE(ts->client, I2C_HW_Address, buf, 2);
			msleep(1);

			//---clear CRC_ERR_FLAG---
			buf[0] = 0xFF;
			buf[1] = 0x03;
			buf[2] = 0xF1;
			CTP_I2C_WRITE(ts->client, I2C_BLDR_Address, buf, 3);

			buf[0] = 0x35;
			buf[1] = 0xA5;
			CTP_I2C_WRITE(ts->client, I2C_BLDR_Address, buf, 2);

			//---check CRC_ERR_FLAG---
			buf[0] = 0xFF;
			buf[1] = 0x03;
			buf[2] = 0xF1;
			CTP_I2C_WRITE(ts->client, I2C_BLDR_Address, buf, 3);

			buf[0] = 0x35;
			buf[1] = 0x00;
			CTP_I2C_READ(ts->client, I2C_BLDR_Address, buf, 2);

			if (buf[1] == 0xA5)
				break;
		}
		if (retry == 0)
			TP_LOGE("CRC auto reboot can't stopped! buf[1]=0x%02X",
				buf[1]);
	}

	TP_LOGD("---");

	return;
}

/*******************************************************
Description:
	Novatek touchscreen check chip version trim function.

return:
	Executive outcomes. 0---NVT IC. -1---not NVT IC.
*******************************************************/
static int8_t nvt_ts_check_chip_ver_trim(void)
{
	uint8_t buf[8] = {0};
	int32_t retry = 0;
	int32_t list = 0;
	int32_t i = 0;
	int32_t found_nvt_chip = 0;
	int32_t ret = -1;

	nvt_bootloader_reset(); // NOT in retry loop

	//---Check for 5 times---
	for (retry = 5; retry > 0; retry--) {
		nvt_sw_reset_idle();

		buf[0] = 0x00;
		buf[1] = 0x35;
		CTP_I2C_WRITE(ts->client, I2C_HW_Address, buf, 2);
		msleep(10);

		buf[0] = 0xFF;
		buf[1] = 0x01;
		buf[2] = 0xF6;
		CTP_I2C_WRITE(ts->client, I2C_BLDR_Address, buf, 3);

		buf[0] = 0x4E;
		buf[1] = 0x00;
		buf[2] = 0x00;
		buf[3] = 0x00;
		buf[4] = 0x00;
		buf[5] = 0x00;
		buf[6] = 0x00;
		CTP_I2C_READ(ts->client, I2C_BLDR_Address, buf, 7);
		TP_LOGD("buf = (0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X",
			buf[1], buf[2], buf[3], buf[4], buf[5], buf[6]);

		/* ---Stop CRC check to prevent IC auto reboot--- */
		if ((buf[1] == 0xFC) || ((buf[1] == 0xFF) && (buf[2] == 0xFF)
			&& (buf[3] == 0xFF))) {
			nvt_stop_crc_reboot();
			continue;
		}

		// compare read chip id on supported list
		for (list = 0; list < (sizeof(trim_id_table) / sizeof(struct nvt_ts_trim_id_table)); list++) {
			found_nvt_chip = 0;

			// compare each byte
			for (i = 0; i < NVT_ID_BYTE_MAX; i++) {
				if (trim_id_table[list].mask[i]) {
					if (buf[i + 1] != trim_id_table[list].id[i])
						break;
				}
			}

			if (i == NVT_ID_BYTE_MAX) {
				found_nvt_chip = 1;
			}

			if (found_nvt_chip) {
				TP_LOGD("This is NVT touch IC");
				ts->mmap = trim_id_table[list].mmap;
				ts->carrier_system = trim_id_table[list].carrier_system;
				ret = 0;
				goto out;
			} else {
				ts->mmap = NULL;
				ret = -1;
			}
		}

		msleep(10);
	}

out:
	return ret;
}


/*******************************************************
Description:
	Novatek touchscreen driver probe function.
*******************************************************/
static int32_t nvt_ts_probe(struct i2c_client *client,
			    const struct i2c_device_id *id)
{
	struct nvt_ts_data *data;
	const char *smx3_hw_id = "Unknown";
	unsigned int attr_count = 0;
	bool flash_proc_ready __maybe_unused = false;
	bool extra_proc_ready __maybe_unused = false;
	bool mp_proc_ready __maybe_unused = false;
	bool fb_registered = false;
	bool wakeup;
	int ret;
#if ((TOUCH_KEY_NUM > 0) || WAKEUP_GESTURE)
	int retry;
#endif

	smx3_probe_log_proc_remove();
	memset(tp_probe_log, 0, sizeof(tp_probe_log));
	WRITE_ONCE(tp_probe_log_index, 0);
	TP_LOGP("probe start");

	data = devm_kzalloc(&client->dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->xbuf = devm_kmalloc(&client->dev, NVT_XBUF_LEN, GFP_KERNEL);
	if (!data->xbuf)
		return -ENOMEM;

	data->client = client;
	mutex_init(&data->lock);
	mutex_init(&data->xfer_lock);
#if NVT_IRQ_CONTROL
	mutex_init(&data->irq_lock);
#endif
	i2c_set_clientdata(client, data);
	ts = data;

	ret = nvt_gpio_init(data);
	if (ret) {
		TP_LOGP("GPIO acquisition failed: %d", ret);
		goto err_clear_client;
	}

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
		ret = -EOPNOTSUPP;
		TP_LOGP("adapter lacks I2C_FUNC_I2C");
		goto err_clear_client;
	}

	/* Give the controller time to finish POR before bootloader traffic. */
	msleep(10);
	ret = nvt_ts_check_chip_ver_trim();
	if (ret) {
		ret = -ENODEV;
		TP_LOGP("chip identification failed");
		goto err_clear_client;
	}

	mutex_lock(&data->lock);
	nvt_bootloader_reset();
	(void)nvt_check_fw_reset_state(RESET_STATE_INIT);
	(void)nvt_get_fw_info();
	mutex_unlock(&data->lock);

	TP_LOGP("nvt_pid=0x%04X", data->nvt_pid);
#if TP_CHECK_HWID
	smx3_hw_id = get_cei_project_id();
	if (!smx3_hw_id || !*smx3_hw_id)
		smx3_hw_id = "Unknown";
#endif

	if (data->lcd_id_gpio) {
		ret = gpiod_get_value_cansleep(data->lcd_id_gpio);
		data->lcd_id = ret < 0 ? -1 : ret;
	} else {
		data->lcd_id = -1;
	}
	data->tp_source = TP_SOURCE_UNKNOWN;

#if NVT_PROJECT_INFO_READ
	mutex_lock(&data->lock);
#if NVT_TOUCH_ESD_PROTECT
	nvt_esd_check_enable(false);
#endif
	(void)nvt_read_project_info();
	mutex_unlock(&data->lock);
	data->tp_source = smx3_check_project_info();
#endif

	if (!strncmp(smx3_hw_id, "BY3", 3))
		data->mb_hw_id = 0x01;
	else if (!strncmp(smx3_hw_id, "AY3", 3))
		data->mb_hw_id = 0x02;
	else
		data->mb_hw_id = 0xFF;

	TP_LOGP("mb_hw_id=0x%02X (%s), lcd_id=%d, source=%s (0x%02X)",
		data->mb_hw_id, smx3_hw_id, data->lcd_id,
		smx3_tp_source_to_text(), data->tp_source);

	data->input_dev = input_allocate_device();
	if (!data->input_dev) {
		ret = -ENOMEM;
		goto err_clear_client;
	}

	data->max_touch_num = TOUCH_MAX_FINGER_NUM;
#if TOUCH_KEY_NUM > 0
	data->max_button_num = TOUCH_KEY_NUM;
#endif
	data->int_trigger_type = INT_TRIGGER_TYPE;

	__set_bit(EV_SYN, data->input_dev->evbit);
	__set_bit(EV_KEY, data->input_dev->evbit);
	__set_bit(EV_ABS, data->input_dev->evbit);
	__set_bit(INPUT_PROP_DIRECT, data->input_dev->propbit);
#if !TP_DISABLE_BTN
	__set_bit(BTN_TOUCH, data->input_dev->keybit);
#endif

#if MT_PROTOCOL_B
	ret = input_mt_init_slots(data->input_dev, data->max_touch_num,
				  INPUT_MT_DIRECT);
	if (ret)
		goto err_input_free;
#endif
	input_set_abs_params(data->input_dev, ABS_MT_PRESSURE,
			     0, TOUCH_FORCE_NUM, 0, 0);
#if TOUCH_MAX_FINGER_NUM > 1
	input_set_abs_params(data->input_dev, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(data->input_dev, ABS_MT_POSITION_X,
			     0, data->abs_x_max, 0, 0);
	input_set_abs_params(data->input_dev, ABS_MT_POSITION_Y,
			     0, data->abs_y_max, 0, 0);
#if !MT_PROTOCOL_B
	input_set_abs_params(data->input_dev, ABS_MT_TRACKING_ID,
			     0, data->max_touch_num, 0, 0);
#endif
#endif
#if TOUCH_KEY_NUM > 0
	for (retry = 0; retry < data->max_button_num; retry++)
		input_set_capability(data->input_dev, EV_KEY, touch_key_array[retry]);
#endif
#if WAKEUP_GESTURE
	for (retry = 0; retry < ARRAY_SIZE(gesture_key_array); retry++)
		input_set_capability(data->input_dev, EV_KEY, gesture_key_array[retry]);
#endif

	strscpy(data->phys, "input/ts", sizeof(data->phys));
	data->input_dev->name = NVT_TS_NAME;
	data->input_dev->phys = data->phys;
	data->input_dev->id.bustype = BUS_I2C;
	data->input_dev->dev.parent = &client->dev;
	input_set_drvdata(data->input_dev, data);

	ret = input_register_device(data->input_dev);
	if (ret)
		goto err_input_free;
	data->input_registered = true;

	client->irq = gpiod_to_irq(data->irq_gpio);
	if (client->irq < 0) {
		ret = client->irq;
		goto err_input_unregister;
	}

	ret = devm_request_threaded_irq(&client->dev, client->irq, NULL,
					 nvt_ts_irq_thread,
					 data->int_trigger_type | IRQF_ONESHOT,
					 client->name, data);
	if (ret)
		goto err_input_unregister;
	data->irq_requested = true;
	data->irq_enabled = true;
	(void)smx3_enable_irq(false, false);

	wakeup = of_property_read_bool(client->dev.of_node, "wakeup-source");
	ret = device_init_wakeup(&client->dev, wakeup);
	if (ret)
		goto err_irq_disable;

#if BOOT_UPDATE_FIRMWARE
	data->sw_fw_ver = 0xFF;
	INIT_WORK(&data->nvt_fwu_work, Boot_Update_Firmware);
	data->fwu_wq = alloc_ordered_workqueue("nvt_fwu_wq", WQ_MEM_RECLAIM);
	if (!data->fwu_wq) {
		ret = -ENOMEM;
		goto err_runtime;
	}
	queue_work(data->fwu_wq, &data->nvt_fwu_work);
#endif

#if NVT_TOUCH_ESD_PROTECT
	INIT_DELAYED_WORK(&nvt_esd_check_work, nvt_esd_check_func);
	nvt_esd_check_wq = alloc_ordered_workqueue("nvt_esd_check_wq",
						   WQ_MEM_RECLAIM);
	if (!nvt_esd_check_wq) {
		ret = -ENOMEM;
		goto err_runtime;
	}
	queue_delayed_work(nvt_esd_check_wq, &nvt_esd_check_work,
			   msecs_to_jiffies(NVT_TOUCH_ESD_CHECK_PERIOD));
#endif

#if NVT_TOUCH_PROC
	ret = nvt_flash_proc_init();
	if (ret)
		goto err_runtime;
	flash_proc_ready = true;
#endif
#if NVT_TOUCH_EXT_PROC
	ret = nvt_extra_proc_init();
	if (ret)
		goto err_runtime;
	extra_proc_ready = true;
#endif
#if NVT_TOUCH_MP
	ret = nvt_mp_proc_init();
	if (ret)
		goto err_runtime;
	mp_proc_ready = true;
#endif

#if defined(CONFIG_FB)
	data->fb_notif.notifier_call = fb_notifier_callback;
	ret = fb_register_client(&data->fb_notif);
	if (ret)
		goto err_runtime;
	fb_registered = true;
#elif defined(CONFIG_HAS_EARLYSUSPEND)
	data->early_suspend.level = EARLY_SUSPEND_LEVEL_BLANK_SCREEN + 1;
	data->early_suspend.suspend = nvt_ts_early_suspend;
	data->early_suspend.resume = nvt_ts_late_resume;
	register_early_suspend(&data->early_suspend);
#endif

	for (attr_count = 0; attr_count < ARRAY_SIZE(attrs); attr_count++) {
		ret = sysfs_create_file(&data->input_dev->dev.kobj,
					&attrs[attr_count].attr);
		if (ret)
			goto err_sysfs;
	}
	data->sysfs_created = true;

	data->touchscreen_link = kobject_create_and_add("touchscreen", NULL);
	if (data->touchscreen_link) {
		ret = sysfs_create_link(data->touchscreen_link,
					&data->input_dev->dev.kobj,
					"link_input_dev");
		if (ret) {
			kobject_put(data->touchscreen_link);
			data->touchscreen_link = NULL;
		}
	}

	WRITE_ONCE(data->awake, true);
	(void)smx3_enable_irq(true, false);
	TP_LOGP("probe success");
	dev_info(&client->dev,
		 "Novatek touchscreen ready, irq=%d fw=0x%02x pid=0x%04x\n",
		 client->irq, data->fw_ver, data->nvt_pid);
	return 0;

err_sysfs:
	while (attr_count--)
		sysfs_remove_file(&data->input_dev->dev.kobj,
				  &attrs[attr_count].attr);
#if defined(CONFIG_FB)
	if (fb_registered)
		fb_unregister_client(&data->fb_notif);
#elif defined(CONFIG_HAS_EARLYSUSPEND)
	unregister_early_suspend(&data->early_suspend);
#endif
err_runtime:
#if NVT_TOUCH_MP
	if (mp_proc_ready)
		nvt_mp_proc_remove();
#endif
#if NVT_TOUCH_EXT_PROC
	if (extra_proc_ready)
		nvt_extra_proc_remove();
#endif
#if NVT_TOUCH_PROC
	if (flash_proc_ready)
		nvt_flash_proc_remove();
#endif
#if NVT_TOUCH_ESD_PROTECT
	if (nvt_esd_check_wq) {
		cancel_delayed_work_sync(&nvt_esd_check_work);
		destroy_workqueue(nvt_esd_check_wq);
		nvt_esd_check_wq = NULL;
	}
#endif
#if BOOT_UPDATE_FIRMWARE
	if (data->fwu_wq) {
		cancel_work_sync(&data->nvt_fwu_work);
		destroy_workqueue(data->fwu_wq);
		data->fwu_wq = NULL;
	}
#endif
	device_init_wakeup(&client->dev, false);
err_irq_disable:
	if (data->irq_requested)
		(void)smx3_enable_irq(false, false);
err_input_unregister:
	if (data->input_registered) {
		input_unregister_device(data->input_dev);
		data->input_dev = NULL;
		data->input_registered = false;
	}
err_input_free:
	if (data->input_dev)
		input_free_device(data->input_dev);
err_clear_client:
	i2c_set_clientdata(client, NULL);
	if (ts == data)
		ts = NULL;
	TP_LOGP("probe failed: %d", ret);
	(void)smx3_probe_log_proc_init();
	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen driver release function.
*******************************************************/
static int32_t nvt_ts_remove(struct i2c_client *client)
{
	struct nvt_ts_data *data = i2c_get_clientdata(client);
	unsigned int i;

	if (!data)
		return 0;

#if defined(CONFIG_FB)
	fb_unregister_client(&data->fb_notif);
#elif defined(CONFIG_HAS_EARLYSUSPEND)
	unregister_early_suspend(&data->early_suspend);
#endif

	WRITE_ONCE(data->awake, false);
	if (data->irq_requested)
		(void)smx3_enable_irq(false, false);

#if BOOT_UPDATE_FIRMWARE
	if (data->fwu_wq) {
		cancel_work_sync(&data->nvt_fwu_work);
		destroy_workqueue(data->fwu_wq);
		data->fwu_wq = NULL;
	}
#endif
#if NVT_TOUCH_ESD_PROTECT
	if (nvt_esd_check_wq) {
		cancel_delayed_work_sync(&nvt_esd_check_work);
		destroy_workqueue(nvt_esd_check_wq);
		nvt_esd_check_wq = NULL;
	}
#endif

	if (data->touchscreen_link) {
		sysfs_remove_link(data->touchscreen_link, "link_input_dev");
		kobject_put(data->touchscreen_link);
		data->touchscreen_link = NULL;
	}
	if (data->sysfs_created) {
		for (i = 0; i < ARRAY_SIZE(attrs); i++)
			sysfs_remove_file(&data->input_dev->dev.kobj,
					  &attrs[i].attr);
		data->sysfs_created = false;
	}

#if NVT_TOUCH_MP
	nvt_mp_proc_remove();
#endif
#if NVT_TOUCH_EXT_PROC
	nvt_extra_proc_remove();
#endif
#if NVT_TOUCH_PROC
	nvt_flash_proc_remove();
#endif
	smx3_probe_log_proc_remove();

	device_init_wakeup(&client->dev, false);

	if (data->input_registered) {
		input_unregister_device(data->input_dev);
		data->input_dev = NULL;
		data->input_registered = false;
	}

	i2c_set_clientdata(client, NULL);
	if (ts == data)
		ts = NULL;
	return 0;
}

/*******************************************************
Description:
	Novatek touchscreen driver suspend function.

return:
	Executive outcomes. 0---succeed.
*******************************************************/
static int32_t nvt_ts_suspend(struct device *dev)
{
	struct nvt_ts_data *data = dev_get_drvdata(dev);
	u8 buf[2] = { EVENT_MAP_HOST_CMD, 0 };
	int ret;
#if MT_PROTOCOL_B
	u32 i;
#endif

	if (!data)
		return -ENODEV;
	if (!READ_ONCE(data->awake))
		return 0;

#if !WAKEUP_GESTURE
	/* Synchronize the threaded IRQ before taking data->lock. */
	ret = smx3_enable_irq(false, false);
	if (ret)
		return ret;
#endif

#if NVT_TOUCH_ESD_PROTECT
	cancel_delayed_work_sync(&nvt_esd_check_work);
	nvt_esd_check_enable(false);
#endif

	mutex_lock(&data->lock);
#if WAKEUP_GESTURE
	buf[1] = 0x13;
#else
	buf[1] = 0x11;
#endif
	ret = CTP_I2C_WRITE(data->client, I2C_FW_Address, buf, sizeof(buf));
	if (ret < 0)
		goto out_unlock_restore;

	WRITE_ONCE(data->awake, false);

#if WAKEUP_GESTURE
	if (device_may_wakeup(dev) && !data->irq_wake_enabled) {
		ret = enable_irq_wake(data->client->irq);
		if (ret) {
			dev_warn(dev, "failed to enable IRQ wake: %d\n", ret);
			WRITE_ONCE(data->awake, true);
			goto out_unlock_restore;
		}
		data->irq_wake_enabled = true;
	}
#endif

#if MT_PROTOCOL_B
	for (i = 0; i < data->max_touch_num; i++) {
		input_mt_slot(data->input_dev, i);
		input_report_abs(data->input_dev, ABS_MT_TOUCH_MAJOR, 0);
		input_report_abs(data->input_dev, ABS_MT_PRESSURE, 0);
		input_mt_report_slot_state(data->input_dev, MT_TOOL_FINGER, false);
	}
#endif
#if !TP_DISABLE_BTN
	input_report_key(data->input_dev, BTN_TOUCH, 0);
#endif
#if !MT_PROTOCOL_B
	input_mt_sync(data->input_dev);
#endif
	input_sync(data->input_dev);
	mutex_unlock(&data->lock);
	return 0;

out_unlock_restore:
	mutex_unlock(&data->lock);
#if !WAKEUP_GESTURE
	(void)smx3_enable_irq(true, false);
#endif
#if NVT_TOUCH_ESD_PROTECT
	if (nvt_esd_check_wq)
		queue_delayed_work(nvt_esd_check_wq, &nvt_esd_check_work,
				   msecs_to_jiffies(NVT_TOUCH_ESD_CHECK_PERIOD));
#endif
	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen driver resume function.

return:
	Executive outcomes. 0---succeed.
*******************************************************/
static int32_t nvt_ts_resume(struct device *dev)
{
	struct nvt_ts_data *data = dev_get_drvdata(dev);
	int ret;

	if (!data)
		return -ENODEV;
	if (READ_ONCE(data->awake))
		return 0;

	mutex_lock(&data->lock);
#if NVT_TOUCH_SUPPORT_HW_RST
	if (data->reset_gpio)
		gpiod_set_value_cansleep(data->reset_gpio, 1);
#endif
	nvt_bootloader_reset();
	ret = nvt_check_fw_reset_state(RESET_STATE_REK);
	if (!ret)
		WRITE_ONCE(data->awake, true);

#if WAKEUP_GESTURE
	if (!ret && data->irq_wake_enabled) {
		int wake_ret = disable_irq_wake(data->client->irq);

		if (wake_ret)
			dev_warn(dev, "failed to disable IRQ wake: %d\n", wake_ret);
		else
			data->irq_wake_enabled = false;
	}
#endif
	mutex_unlock(&data->lock);

	if (ret)
		return ret;

#if !WAKEUP_GESTURE
	ret = smx3_enable_irq(true, false);
	if (ret) {
		WRITE_ONCE(data->awake, false);
		return ret;
	}
#endif
#if NVT_TOUCH_ESD_PROTECT
	if (nvt_esd_check_wq)
		queue_delayed_work(nvt_esd_check_wq, &nvt_esd_check_work,
				   msecs_to_jiffies(NVT_TOUCH_ESD_CHECK_PERIOD));
#endif

	return 0;
}

#if defined(CONFIG_FB)
static int fb_notifier_callback(struct notifier_block *self, unsigned long event, void *data)
{
	struct fb_event *evdata = data;
	int *blank;
	struct nvt_ts_data *ts =
		container_of(self, struct nvt_ts_data, fb_notif);

	if (evdata && evdata->data && event == FB_EARLY_EVENT_BLANK) {
		blank = evdata->data;
		if (*blank == FB_BLANK_POWERDOWN) {
			nvt_ts_suspend(&ts->client->dev);
		}
	} else if (evdata && evdata->data && event == FB_EVENT_BLANK) {
		blank = evdata->data;
		if (*blank == FB_BLANK_UNBLANK) {
			nvt_ts_resume(&ts->client->dev);
		}
	}

	return 0;
}
#elif defined(CONFIG_HAS_EARLYSUSPEND)
/*******************************************************
Description:
	Novatek touchscreen driver early suspend function.

return:
	n.a.
*******************************************************/
static void nvt_ts_early_suspend(struct early_suspend *h)
{
	nvt_ts_suspend(&ts->client->dev);
}

/*******************************************************
Description:
	Novatek touchscreen driver late resume function.

return:
	n.a.
*******************************************************/
static void nvt_ts_late_resume(struct early_suspend *h)
{
	nvt_ts_resume(&ts->client->dev);
}
#endif

static const struct dev_pm_ops nvt_ts_dev_pm_ops = {
	.suspend = nvt_ts_suspend,
	.resume = nvt_ts_resume,
};

static const struct i2c_device_id nvt_ts_id[] = {
	{ NVT_I2C_NAME, 0 },
	{ }
};

#ifdef CONFIG_OF
static struct of_device_id nvt_match_table[] = {
	{ .compatible = "novatek,NVT-ts",},
	{ },
};
#endif
/*
static struct i2c_board_info __initdata nvt_i2c_boardinfo[] = {
	{
		I2C_BOARD_INFO(NVT_I2C_NAME, I2C_FW_Address),
	},
};
*/

static struct i2c_driver nvt_i2c_driver = {
	.probe		= nvt_ts_probe,
	.remove		= nvt_ts_remove,
//	.suspend	= nvt_ts_suspend,
//	.resume		= nvt_ts_resume,
	.id_table	= nvt_ts_id,
	.driver = {
		.name	= NVT_I2C_NAME,
		.owner	= THIS_MODULE,
#ifdef CONFIG_PM_SLEEP
		.pm = &nvt_ts_dev_pm_ops,
#endif
#ifdef CONFIG_OF
		.of_match_table = nvt_match_table,
#endif
	},
};

/*******************************************************
Description:
	Driver Install function.

return:
	Executive Outcomes. 0---succeed. not 0---failed.
********************************************************/
static int32_t __init nvt_driver_init(void)
{
	int32_t ret = 0;

	TP_LOGI("+++");
	//---add i2c driver---
	ret = i2c_add_driver(&nvt_i2c_driver);
	if (ret) {
		TP_LOGE("failed to add i2c driver");
		goto err_driver;
	}

	TP_LOGI("---");

err_driver:
	return ret;
}

/*******************************************************
Description:
	Driver uninstall function.

return:
	n.a.
********************************************************/
static void __exit nvt_driver_exit(void)
{
	i2c_del_driver(&nvt_i2c_driver);
	smx3_probe_log_proc_remove();
}

//late_initcall(nvt_driver_init);
module_init(nvt_driver_init);
module_exit(nvt_driver_exit);

MODULE_DESCRIPTION("Novatek Touchscreen Driver");
MODULE_LICENSE("GPL");
