// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (C) 2010 - 2017 Novatek, Inc.
 *
 * $Revision: 22429 $
 * $Date: 2018-01-30 19:42:59 +0800 (Tue, 30 Jan 2018) $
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
#ifndef _LINUX_NVT_TOUCH_H
#define _LINUX_NVT_TOUCH_H

#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/workqueue.h>
#include "smx3_touch_log.h"

#ifdef CONFIG_HAS_EARLYSUSPEND
#include <linux/earlysuspend.h>
#endif

#include "nt36xxx_mem_map.h"

#define NVT_DEBUG 0
#define NVT_XBUF_LEN 1025

/*---For SMx3 use start---*/
extern int32_t smx3_probe_log_proc_init(void);
extern void smx3_probe_log_proc_remove(void);
extern int32_t Init_BootLoader(void);
extern int32_t Resume_PD(void);
extern int32_t nvt_read_project_info(void);
/*---Flash ID (Project info) read--- */
#define NVT_PROJECT_INFO_READ 1
#define PROJECT_INFO_LEN 8
#define PROJECT_INFO_LEN_VALID 5
#define PROJECT_INFO_ADDR 0x1E000

/*---Label to check different module source */
#define TP_MODULE_PID_SM13	0x01
#define TP_MODULE_PID_SM23	0x02
#define TP_MODULE_VE_TR		0x01
#define TP_MODULE_VE_TM		0x02
#define TP_MODULE_CG_KM		0x01
#define TP_MODULE_CG_TR		0x02
#define TP_MODULE_CG_TM		0x03
#define TP_MODULE_CG_08		0x01
#define TP_MODULE_CG_10		0x02
#define TP_MODULE_CG_BLACK	0x01
#define TP_MODULE_DEFAULT	0xFF

#define TP_SOURCE_TR_M08	0x01 /* SM13 Final module start */
#define TP_SOURCE_TR_M10	0x02
#define TP_SOURCE_TR_S08	0x03 /* SM13 Final module end */
#define TP_SOURCE_TM		0x11 /* SM23 Final module */
#define TP_SOURCE_UNKNOWN	0xFF

#define TP_CHECK_HWID 1
#define TP_DRIVER_VER 0x0001
#define TP_DISABLE_BTN 1

/* for Feature Integration */
#define NVT_STAMINA_MODE 1
#define NVT_DOZE_MODE_FINC 1
#define NVT_IRQ_CONTROL 1

#if NVT_STAMINA_MODE
#define HOST_CMD_CHANGE_SCAN_RATE  (0x1F)
#endif

#define NVT_LIBSYSINFO 1

/*---For SMx3 use end---*/

//---INT trigger mode---
//#define IRQ_TYPE_EDGE_RISING 1
//#define IRQ_TYPE_EDGE_FALLING 2
#define INT_TRIGGER_TYPE IRQ_TYPE_EDGE_FALLING


//---I2C driver info.---
#define NVT_I2C_NAME "NVT-ts"
#define I2C_BLDR_Address 0x01
#define I2C_FW_Address 0x01
#define I2C_HW_Address 0x62

//---Input device info.---
#define NVT_TS_NAME "NVTCapacitiveTouchScreen"


//---Touch info.---
#define TOUCH_DEFAULT_MAX_WIDTH 1080
#define TOUCH_DEFAULT_MAX_HEIGHT 2520
#define TOUCH_MAX_FINGER_NUM 10
#define TOUCH_KEY_NUM 0
#if TOUCH_KEY_NUM > 0
extern const uint16_t touch_key_array[TOUCH_KEY_NUM];
#endif
#define TOUCH_FORCE_NUM 1000

/* Enable only when module have tp reset pin and connected to host */
#ifdef CONFIG_TOUCHSCREEN_NT36672_HW_RESET
#define NVT_TOUCH_SUPPORT_HW_RST 1
#else
#define NVT_TOUCH_SUPPORT_HW_RST 0
#endif

//---Customerized func.---
#ifdef CONFIG_TOUCHSCREEN_NT36672_RAW_PROC
#define NVT_TOUCH_PROC 1
#else
#define NVT_TOUCH_PROC 0
#endif
#ifdef CONFIG_TOUCHSCREEN_NT36672_EXT_PROC
#define NVT_TOUCH_EXT_PROC 1
#else
#define NVT_TOUCH_EXT_PROC 0
#endif
#ifdef CONFIG_TOUCHSCREEN_NT36672_MP_TEST
#define NVT_TOUCH_MP 1
#else
#define NVT_TOUCH_MP 0
#endif
#define MT_PROTOCOL_B 1
#ifdef CONFIG_TOUCHSCREEN_NT36672_WAKE_GESTURE
#define WAKEUP_GESTURE 1
#else
#define WAKEUP_GESTURE 0
#endif
#if WAKEUP_GESTURE
extern const uint16_t gesture_key_array[];
#endif
#ifdef CONFIG_TOUCHSCREEN_NT36672_BOOT_UPDATE
#define BOOT_UPDATE_FIRMWARE 1
#else
#define BOOT_UPDATE_FIRMWARE 0
#endif
#define BOOT_UPDATE_FIRMWARE_NAME "novatek_ts_fw.bin"

/* for DP */
#define BOOT_UPDATE_FIRMWARE_NAME_TR_M08 "SM13_KM_08_PID5403.bin"
#define BOOT_UPDATE_FIRMWARE_NAME_TR_M10 "SM13_KM_08_PID5403.bin"
#define BOOT_UPDATE_FIRMWARE_NAME_TR_S08 "SM13_KM_08_PID5403.bin"
#define BOOT_UPDATE_FIRMWARE_NAME_TM "SM23_TM_08_PID5404.bin"

//---ESD Protect.---
#ifdef CONFIG_TOUCHSCREEN_NT36672_ESD_PROTECT
#define NVT_TOUCH_ESD_PROTECT 1
#else
#define NVT_TOUCH_ESD_PROTECT 0
#endif
#define NVT_TOUCH_ESD_CHECK_PERIOD 1500	/* ms */

struct firmware;

struct nvt_ts_data {
	struct i2c_client *client;
	struct input_dev *input_dev;
	struct work_struct nvt_fwu_work;
	struct workqueue_struct *fwu_wq;
	uint16_t addr;
	char phys[32];
#if defined(CONFIG_FB)
	struct notifier_block fb_notif;
#elif defined(CONFIG_HAS_EARLYSUSPEND)
	struct early_suspend early_suspend;
#endif
	uint8_t fw_ver;
	uint8_t x_num;
	uint8_t y_num;
	uint16_t abs_x_max;
	uint16_t abs_y_max;
	uint8_t max_touch_num;
	uint8_t max_button_num;
	uint32_t int_trigger_type;
	struct gpio_desc *irq_gpio;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *lcd_id_gpio;
	struct mutex lock;
	struct mutex xfer_lock;
#if NVT_IRQ_CONTROL
	struct mutex irq_lock;
#endif
	const struct nvt_ts_mem_map *mmap;
	uint8_t carrier_system;
	uint16_t nvt_pid;
	uint8_t *xbuf;
	bool awake;
	bool irq_requested;
	bool irq_enabled;
	bool irq_wake_enabled;
	bool input_registered;
	bool sysfs_created;
/*---For SMx3 use start---*/
	struct kobject *touchscreen_link;
	uint8_t mb_hw_id;
	uint8_t tp_source;
	int lcd_id;
#if NVT_PROJECT_INFO_READ
	uint8_t project_info[PROJECT_INFO_LEN];
#endif
#if BOOT_UPDATE_FIRMWARE
	uint8_t sw_fw_ver;
	const struct firmware *fw_entry;
#endif
/*---For SMx3 use end---*/
};


typedef enum {
	RESET_STATE_INIT = 0xA0,// IC reset
	RESET_STATE_REK,		// ReK baseline
	RESET_STATE_REK_FINISH,	// baseline is ready
	RESET_STATE_NORMAL_RUN,	// normal run
	RESET_STATE_MAX  = 0xAF
} RST_COMPLETE_STATE;

typedef enum {
	EVENT_MAP_HOST_CMD                      = 0x50,
	EVENT_MAP_HANDSHAKING_or_SUB_CMD_BYTE   = 0x51,
	EVENT_MAP_RESET_COMPLETE                = 0x60,
	EVENT_MAP_FWINFO                        = 0x78,
	EVENT_MAP_PROJECTID                     = 0x9A,
} I2C_EVENT_MAP;

//---shared driver context accessor---
extern struct nvt_ts_data *nvt_get_primary(void);

//---extern functions---
extern int32_t CTP_I2C_READ(struct i2c_client *client, uint16_t address, uint8_t *buf, uint16_t len);
extern int32_t CTP_I2C_WRITE(struct i2c_client *client, uint16_t address, uint8_t *buf, uint16_t len);
extern void nvt_bootloader_reset(void);
extern void nvt_sw_reset_idle(void);
extern int32_t nvt_check_fw_reset_state(RST_COMPLETE_STATE check_reset_state);
extern int32_t nvt_get_fw_info(void);
extern int32_t nvt_clear_fw_status(void);
extern int32_t nvt_check_fw_status(void);
#if NVT_TOUCH_ESD_PROTECT
extern void nvt_esd_check_enable(uint8_t enable);
#endif /* #if NVT_TOUCH_ESD_PROTECT */
extern void nvt_stop_crc_reboot(void);

#if BOOT_UPDATE_FIRMWARE
extern void Boot_Update_Firmware(struct work_struct *work);
#endif
#if NVT_TOUCH_EXT_PROC
extern void nvt_change_mode(uint8_t mode);
extern uint8_t nvt_get_fw_pipe(void);
extern void nvt_read_mdata(uint32_t xdata_addr, uint32_t xdata_btn_addr);
extern void nvt_get_mdata(int32_t *buf, uint8_t *m_x_num, uint8_t *m_y_num);
#endif
#if NVT_TOUCH_PROC
extern void nvt_flash_proc_remove(void);
#endif
#if NVT_TOUCH_EXT_PROC
extern int32_t nvt_extra_proc_init(void);
extern void nvt_extra_proc_remove(void);
#endif
#if NVT_TOUCH_MP
extern int32_t nvt_mp_proc_init(void);
extern void nvt_mp_proc_remove(void);
#endif
#endif /* _LINUX_NVT_TOUCH_H */
