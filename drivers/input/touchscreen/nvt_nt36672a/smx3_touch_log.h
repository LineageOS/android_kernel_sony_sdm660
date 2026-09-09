#ifndef __SMX3_TOUCH_LOG__
#define __SMX3_TOUCH_LOG__

#include <linux/kernel.h>
#include <linux/printk.h>

#define TP_LOG_TAG "NVT-ts"

/* Keep the Sony dynamic-log ABI, but default to warnings/errors only. */
#define TP_DYNAMIC_LOG

#define TP_LOG_LEVEL_ERROR       1
#define TP_LOG_LEVEL_WARRING     2
#define TP_LOG_LEVEL_INFO        4
#define TP_LOG_LEVEL_DEBUG       8
#define TP_LOG_LEVEL_TOUCH       16
#define TP_LOG_LEVEL_MAX         TP_LOG_LEVEL_TOUCH

extern char tp_probe_log[1024];
extern int tp_probe_log_index;
extern int tp_smx3_dynamic_log_level;

void nvt_probe_log_append(const char *func, int line, const char *fmt, ...)
	__printf(3, 4);

#define TP_LOGE(fmt, arg...)                                                \
	do {                                                                   \
		if (TP_LOG_LEVEL_ERROR <= READ_ONCE(tp_smx3_dynamic_log_level)) \
			pr_err_ratelimited("[%s][error] %s %d: " fmt "\n",             \
			       TP_LOG_TAG, __func__, __LINE__, ##arg);             \
	} while (0)

#define TP_LOGW(fmt, arg...)                                                \
	do {                                                                   \
		if (TP_LOG_LEVEL_WARRING <= READ_ONCE(tp_smx3_dynamic_log_level)) \
			pr_warn_ratelimited("[%s][warning] %s %d: " fmt "\n",          \
				TP_LOG_TAG, __func__, __LINE__, ##arg);            \
	} while (0)

#define TP_LOGI(fmt, arg...)                                                \
	do {                                                                   \
		if (TP_LOG_LEVEL_INFO <= READ_ONCE(tp_smx3_dynamic_log_level))  \
			pr_info("[%s][info] %s %d: " fmt "\n",             \
				TP_LOG_TAG, __func__, __LINE__, ##arg);            \
	} while (0)

#define TP_LOGD(fmt, arg...)                                                \
	do {                                                                   \
		if (TP_LOG_LEVEL_DEBUG <= READ_ONCE(tp_smx3_dynamic_log_level)) \
			printk(KERN_DEBUG "[%s][debug] %s %d: " fmt "\n",           \
				 TP_LOG_TAG, __func__, __LINE__, ##arg);           \
	} while (0)

#define TP_LOGT(fmt, arg...)                                                \
	do {                                                                   \
		if (TP_LOG_LEVEL_TOUCH <= READ_ONCE(tp_smx3_dynamic_log_level)) \
			printk(KERN_DEBUG "[%s][touch] %s %d: " fmt "\n",           \
				 TP_LOG_TAG, __func__, __LINE__, ##arg);           \
	} while (0)

/* Probe log is intentionally kept in memory for the existing sysfs/proc ABI. */
#define TP_LOGP(fmt, arg...) \
	nvt_probe_log_append(__func__, __LINE__, fmt, ##arg)

/* Factory self-test output is user-triggered, so retain its visible prints. */
#define TP_TEST_LOG_TAG "fts-test"
#define TP_TEST_LOGE(fmt, arg...) \
	pr_err("[%s][error] %s: " fmt, TP_TEST_LOG_TAG, __func__, ##arg)
#define TP_TEST_LOGW(fmt, arg...) \
	pr_warn("[%s][warning] %s: " fmt, TP_TEST_LOG_TAG, __func__, ##arg)
#define TP_TEST_LOGI(fmt, arg...) \
	pr_info("[%s][info] %s: " fmt, TP_TEST_LOG_TAG, __func__, ##arg)
#define TP_TEST_LOGD(fmt, arg...) \
	pr_debug("[%s][debug] %s: " fmt, TP_TEST_LOG_TAG, __func__, ##arg)

#endif /* __SMX3_TOUCH_LOG__ */
