// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm PM660 haptics driver
 *
 * PM660-focused haptics implementation using the Linux input force-feedback
 * ABI.  The hardware programming is based on the proven PM660 QPNP haptics
 * sequencing, while playback ownership and lifetime follow the input/FF
 * model used by newer Qualcomm drivers.
 */

#include <linux/delay.h>
#include <linux/hrtimer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/log2.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#define PM660_HAP_STATUS1		0x0a
#define PM660_HAP_AUTO_RES_LO		0x0b
#define PM660_HAP_AUTO_RES_HI		0x0c
#define PM660_HAP_INT_RT_STS		0x10
#define PM660_HAP_EN_CTL1		0x46
#define PM660_HAP_EN_CTL2		0x48
#define PM660_HAP_EN_CTL3		0x4a
#define PM660_HAP_AUTO_RES_CTRL		0x4b
#define PM660_HAP_CFG1			0x4c
#define PM660_HAP_CFG2			0x4d
#define PM660_HAP_SEL			0x4e
#define PM660_HAP_AUTO_RES_CFG		0x4f
#define PM660_HAP_VMAX_CFG		0x51
#define PM660_HAP_ILIM_CFG		0x52
#define PM660_HAP_SC_DEB_CFG		0x53
#define PM660_HAP_RATE_CFG1		0x54
#define PM660_HAP_RATE_CFG2		0x55
#define PM660_HAP_SC_CLR		0x59
#define PM660_HAP_BRAKE		0x5c
#define PM660_HAP_WF_REPEAT		0x5e
#define PM660_HAP_WF_S1		0x60
#define PM660_HAP_PLAY			0x70
#define PM660_HAP_SEC_ACCESS		0xd0

#define PM660_HAP_BUSY_BIT		BIT(1)
#define PM660_HAP_SC_BIT		BIT(3)
#define PM660_HAP_AUTO_RES_ERR_BIT	BIT(4)

#define PM660_HAP_EN_BIT		BIT(7)
#define PM660_HAP_BRAKE_EN_BIT		BIT(0)
#define PM660_HAP_HBRIDGE_EN_BIT	BIT(7)
#define PM660_HAP_PWM_SIGNAL_EN_BIT	BIT(6)
#define PM660_HAP_ILIM_EN_BIT		BIT(5)
#define PM660_HAP_ILIM_CC_EN_BIT	BIT(4)
#define PM660_HAP_AUTO_RES_RBIAS_EN_BIT BIT(3)
#define PM660_HAP_DAC_EN_BIT		BIT(2)
#define PM660_HAP_ZX_HYST_EN_BIT	BIT(1)
#define PM660_HAP_PWM_CTL_EN_BIT	BIT(0)
#define PM660_HAP_AUTO_RES_EN_BIT	BIT(7)
#define PM660_HAP_AUTO_RES_ERR_RECOVERY	BIT(3)

#define PM660_HAP_ACT_TYPE_MASK		BIT(0)
#define PM660_HAP_RES_TYPE_MASK		BIT(0)

#define PM660_HAP_WF_SOURCE_MASK	GENMASK(5, 4)
#define PM660_HAP_WF_SOURCE_SHIFT	4

#define PM660_HAP_AUTO_RES_MODE_BIT	BIT(7)
#define PM660_HAP_AUTO_RES_MODE_SHIFT	7
#define PM660_HAP_CAL_DURATION_MASK	GENMASK(6, 5)
#define PM660_HAP_CAL_DURATION_SHIFT	5
#define PM660_HAP_QWD_DRIVE_DURATION_BIT BIT(4)
#define PM660_HAP_QWD_DRIVE_DURATION_SHIFT 4
#define PM660_HAP_CAL_EOP_BIT		BIT(3)
#define PM660_HAP_CAL_EOP_SHIFT		3
#define PM660_HAP_RES_CAL_MASK		GENMASK(2, 0)

#define PM660_HAP_VMAX_OVD_BIT		BIT(6)
#define PM660_HAP_VMAX_MASK		GENMASK(5, 1)
#define PM660_HAP_VMAX_SHIFT		1
#define PM660_HAP_VMAX_STEP_MV		116
#define PM660_HAP_VMAX_MAX_MV		3596

#define PM660_HAP_ILIM_SEL_MASK		BIT(0)
#define PM660_HAP_SC_DEB_MASK		GENMASK(2, 0)

#define PM660_HAP_RATE_CFG2_MASK	GENMASK(3, 0)
#define PM660_HAP_RATE_CFG2_SHIFT	8
#define PM660_HAP_RATE_STEP_US		5

#define PM660_HAP_SC_CLR_BIT		BIT(0)

#define PM660_HAP_BRAKE_PATTERN_MASK	GENMASK(1, 0)
#define PM660_HAP_BRAKE_PATTERN_LEN	4
#define PM660_HAP_WF_BUFFER_LEN		8
#define PM660_HAP_WF_SIGN_BIT		BIT(7)
#define PM660_HAP_WF_AMP_MASK		GENMASK(5, 1)
#define PM660_HAP_WF_AMP_SHIFT		1

#define PM660_HAP_WF_REPEAT_MASK	GENMASK(6, 4)
#define PM660_HAP_WF_REPEAT_SHIFT	4
#define PM660_HAP_WF_S_REPEAT_MASK	GENMASK(1, 0)

#define PM660_HAP_PLAY_BIT		BIT(7)

#define PM660_HAP_MAX_EFFECTS		32
#define PM660_HAP_MAX_PATTERN_LEN	32
#define PM660_HAP_MAX_PLAY_MS		15000
#define PM660_HAP_SHORT_EFFECT_US	20000
#define PM660_HAP_AUTO_RES_DELAY_MS	20
#define PM660_HAP_SC_MAX_COUNT		5
#define PM660_HAP_SC_WINDOW_US		1000000
#define PM660_HAP_LIGHT_MAGNITUDE	0x3fff
#define PM660_HAP_MEDIUM_MAGNITUDE	0x5fff
#define PM660_HAP_STRONG_MAGNITUDE	0x7fff
#define PM660_HAP_MAX_ERM_PHASES	8
#define PM660_HAP_STRENGTH_LEVELS	3
#define PM660_HAP_DEFAULT_IDLE_GUARD	4
#define PM660_HAP_DEFAULT_EN_CTL3	0xfd

#define PM660_HAP_CUSTOM_EFFECT_ID	0
#define PM660_HAP_CUSTOM_TIMEOUT_SEC	1
#define PM660_HAP_CUSTOM_TIMEOUT_MSEC	2
#define PM660_HAP_CUSTOM_DATA_LEN	3

static const unsigned int pm660_hap_wf_repeat[] = {
	1, 2, 4, 8, 16, 32, 64, 128,
};

static const unsigned int pm660_hap_wf_s_repeat[] = {
	1, 2, 4, 8,
};

enum pm660_hap_actuator {
	PM660_HAP_LRA = 0,
	PM660_HAP_ERM = 1,
};

enum pm660_hap_wave_shape {
	PM660_HAP_SINE = 0,
	PM660_HAP_SQUARE = 1,
};

enum pm660_hap_source {
	PM660_HAP_SOURCE_VMAX = 0,
	PM660_HAP_SOURCE_BUFFER = 1,
};

enum pm660_hap_auto_res_mode {
	PM660_HAP_AUTO_RES_ZXD = 0,
	PM660_HAP_AUTO_RES_QWD = 1,
};

enum pm660_hap_constant_mode {
	PM660_HAP_CONST_AUTO = 0,
	PM660_HAP_CONST_DIRECT,
	PM660_HAP_CONST_BUFFER,
};

struct pm660_hap_effect {
	int id;
	u8 *pattern;
	unsigned int pattern_len;
	u16 play_rate_us;
	u16 vmax_mv;
	u16 erm_direct_ms;
	u16 erm_pattern_ms[PM660_HAP_MAX_ERM_PHASES];
	u8 erm_pattern_len;
	u8 wf_repeat;
	u8 wf_s_repeat;
	u8 brake[PM660_HAP_BRAKE_PATTERN_LEN];
	u8 brake_len;
	bool brake_en;
	bool auto_res_disable;
};

struct pm660_hap_slot {
	bool valid;
	u16 type;
	u16 replay_ms;
	s16 constant_level;
	u16 periodic_magnitude;
	int predefined;
	int length_us;
};

struct pm660_hap_config {
	enum pm660_hap_actuator actuator;
	enum pm660_hap_wave_shape wave_shape;
	enum pm660_hap_auto_res_mode auto_res_mode;
	enum pm660_hap_constant_mode lra_constant_mode;
	u16 vmax_mv;
	u16 max_effect_vmax_mv;
	u16 play_rate_us;
	u16 ilim_ma;
	u16 erm_strength_percent[PM660_HAP_STRENGTH_LEVELS];
	u8 sc_deb_cycles;
	u8 lra_high_z;
	u8 lra_drive_period_max_var_pct;
	u8 lra_drive_period_min_var_pct;
	u8 direct_idle_guard_periods;
	u8 en_ctl3;
	u16 lra_res_cal_period;
	int lra_qwd_drive_duration;
	int lra_calibrate_at_eop;
	bool auto_res_err_recovery_hw;
	bool lra_allow_variable_play_rate;
	bool brake_en;
	bool erm_direct_mode;
	bool erm_fixed_vmax;
	bool erm_duration_strength;
	bool disable_ff_gain;
	u8 brake[PM660_HAP_BRAKE_PATTERN_LEN];
};

struct pm660_haptics {
	struct device *dev;
	struct regmap *regmap;
	struct input_dev *input;
	struct regulator *vdd;
	struct mutex lock;
	spinlock_t event_lock;
	struct hrtimer stop_timer;
	struct work_struct event_work;
	struct work_struct stop_work;
	struct delayed_work auto_res_work;
	struct pm660_hap_config config;
	struct pm660_hap_effect *effects;
	struct pm660_hap_slot slots[PM660_HAP_MAX_EFFECTS];
	struct pm660_hap_effect constant;
	struct pm660_hap_effect *active_effect;
	u16 base;
	u16 gain;
	u16 pending_gain;
	int pending_effect;
	int pending_play_val;
	int play_irq;
	int sc_irq;
	int effects_count;
	int active_slot;
	unsigned int playing_pos;
	unsigned int erm_sequence_magnitude;
	u8 erm_phase;
	ktime_t last_sc_time;
	u8 sc_count;
	bool module_enabled;
	bool play_irq_enabled;
	bool playing;
	bool auto_res_enabled;
	bool vdd_enabled;
	bool permanently_disabled;
	bool pending_playback;
	bool pending_gain_update;
	bool erm_sequence_active;
	bool removing;
};

static inline unsigned int pm660_hap_reg(struct pm660_haptics *hap, u8 reg)
{
	return hap->base + reg;
}

static bool pm660_hap_is_secure(u8 reg)
{
	return reg > PM660_HAP_SEC_ACCESS;
}

static int pm660_hap_read(struct pm660_haptics *hap, u8 reg, u8 *val,
			  unsigned int len)
{
	return regmap_bulk_read(hap->regmap, pm660_hap_reg(hap, reg), val, len);
}

/* Temporary bring-up diagnostics, called only from sleepable context. */
static void pm660_hap_dump_state(struct pm660_haptics *hap, const char *tag)
{
	u8 status = 0, int_rt = 0, play = 0;
	u8 ctl[PM660_HAP_RATE_CFG2 - PM660_HAP_EN_CTL1 + 1] = { 0 };
	int rc;

	rc = pm660_hap_read(hap, PM660_HAP_STATUS1, &status, 1);
	if (rc)
		goto read_fail;
	rc = pm660_hap_read(hap, PM660_HAP_INT_RT_STS, &int_rt, 1);
	if (rc)
		goto read_fail;
	rc = pm660_hap_read(hap, PM660_HAP_EN_CTL1, ctl, sizeof(ctl));
	if (rc)
		goto read_fail;
	rc = pm660_hap_read(hap, PM660_HAP_PLAY, &play, 1);
	if (rc)
		goto read_fail;

	dev_info(hap->dev,
		 "diag %s: STATUS1=%02x[busy=%u sc=%u] INT_RT=%02x "
		 "EN1=%02x EN2=%02x EN3=%02x ARES=%02x CFG1=%02x CFG2=%02x "
		 "SEL=%02x VMAX=%02x ILIM=%02x SCDBC=%02x RATE=%02x/%02x PLAY=%02x\n",
		 tag, status, !!(status & PM660_HAP_BUSY_BIT),
		 !!(status & PM660_HAP_SC_BIT), int_rt,
		 ctl[PM660_HAP_EN_CTL1 - PM660_HAP_EN_CTL1],
		 ctl[PM660_HAP_EN_CTL2 - PM660_HAP_EN_CTL1],
		 ctl[PM660_HAP_EN_CTL3 - PM660_HAP_EN_CTL1],
		 ctl[PM660_HAP_AUTO_RES_CTRL - PM660_HAP_EN_CTL1],
		 ctl[PM660_HAP_CFG1 - PM660_HAP_EN_CTL1],
		 ctl[PM660_HAP_CFG2 - PM660_HAP_EN_CTL1],
		 ctl[PM660_HAP_SEL - PM660_HAP_EN_CTL1],
		 ctl[PM660_HAP_VMAX_CFG - PM660_HAP_EN_CTL1],
		 ctl[PM660_HAP_ILIM_CFG - PM660_HAP_EN_CTL1],
		 ctl[PM660_HAP_SC_DEB_CFG - PM660_HAP_EN_CTL1],
		 ctl[PM660_HAP_RATE_CFG1 - PM660_HAP_EN_CTL1],
		 ctl[PM660_HAP_RATE_CFG2 - PM660_HAP_EN_CTL1], play);
	return;

read_fail:
	dev_err(hap->dev, "diag %s: register read failed: %d\n", tag, rc);
}

static int pm660_hap_write(struct pm660_haptics *hap, u8 reg,
			   const u8 *val, unsigned int len)
{
	int rc = 0;
	unsigned int i;

	if (!pm660_hap_is_secure(reg)) {
		if (len == 1)
			return regmap_write(hap->regmap, pm660_hap_reg(hap, reg),
					    *val);

		return regmap_bulk_write(hap->regmap, pm660_hap_reg(hap, reg),
					 val, len);
	}

	for (i = 0; i < len; i++) {
		rc = regmap_write(hap->regmap,
				  pm660_hap_reg(hap, PM660_HAP_SEC_ACCESS), 0xa5);
		if (rc)
			return rc;

		rc = regmap_write(hap->regmap, pm660_hap_reg(hap, reg + i),
				  val[i]);
		if (rc)
			return rc;
	}

	return 0;
}

static int pm660_hap_update_bits(struct pm660_haptics *hap, u8 reg,
				 unsigned int mask, unsigned int val)
{
	int rc;

	if (pm660_hap_is_secure(reg)) {
		rc = regmap_write(hap->regmap,
				  pm660_hap_reg(hap, PM660_HAP_SEC_ACCESS), 0xa5);
		if (rc)
			return rc;
	}

	return regmap_update_bits(hap->regmap, pm660_hap_reg(hap, reg),
				  mask, val);
}

static int pm660_hap_set_module(struct pm660_haptics *hap, bool enable)
{
	u8 val = enable ? PM660_HAP_EN_BIT : 0;
	int rc;

	if (hap->module_enabled == enable)
		return 0;

	rc = pm660_hap_write(hap, PM660_HAP_EN_CTL1, &val, 1);
	if (!rc)
		hap->module_enabled = enable;

	return rc;
}

static int pm660_hap_set_play(struct pm660_haptics *hap, bool enable)
{
	u8 val = enable ? PM660_HAP_PLAY_BIT : 0;

	return pm660_hap_write(hap, PM660_HAP_PLAY, &val, 1);
}

static int pm660_hap_set_source(struct pm660_haptics *hap,
				enum pm660_hap_source source)
{
	return pm660_hap_update_bits(hap, PM660_HAP_SEL,
				     PM660_HAP_WF_SOURCE_MASK,
				     source << PM660_HAP_WF_SOURCE_SHIFT);
}

static int pm660_hap_set_vmax(struct pm660_haptics *hap, unsigned int vmax_mv,
			      bool overdrive)
{
	unsigned int val;

	vmax_mv = clamp_t(unsigned int, vmax_mv, PM660_HAP_VMAX_STEP_MV,
			  PM660_HAP_VMAX_MAX_MV);
	val = DIV_ROUND_CLOSEST(vmax_mv, PM660_HAP_VMAX_STEP_MV);
	val <<= PM660_HAP_VMAX_SHIFT;
	if (overdrive)
		val |= PM660_HAP_VMAX_OVD_BIT;

	return pm660_hap_update_bits(hap, PM660_HAP_VMAX_CFG,
				     PM660_HAP_VMAX_MASK |
				     PM660_HAP_VMAX_OVD_BIT, val);
}

static int pm660_hap_set_rate(struct pm660_haptics *hap,
			      unsigned int play_rate_us)
{
	u16 rate;
	u8 val[2];

	play_rate_us = clamp_t(unsigned int, play_rate_us,
			       PM660_HAP_RATE_STEP_US,
			       PM660_HAP_RATE_STEP_US * 0xfff);
	rate = DIV_ROUND_CLOSEST(play_rate_us, PM660_HAP_RATE_STEP_US);
	val[0] = rate & 0xff;
	val[1] = (rate >> PM660_HAP_RATE_CFG2_SHIFT) &
		 PM660_HAP_RATE_CFG2_MASK;

	return pm660_hap_write(hap, PM660_HAP_RATE_CFG1, val, sizeof(val));
}

static int pm660_hap_set_brake(struct pm660_haptics *hap, bool enable,
			       const u8 *pattern)
{
	u8 val = 0;
	int rc, i;

	rc = pm660_hap_update_bits(hap, PM660_HAP_EN_CTL2,
				     PM660_HAP_BRAKE_EN_BIT,
				     enable ? PM660_HAP_BRAKE_EN_BIT : 0);
	if (rc || !enable)
		return rc;

	for (i = 0; i < PM660_HAP_BRAKE_PATTERN_LEN; i++)
		val |= (pattern[i] & PM660_HAP_BRAKE_PATTERN_MASK) << (i * 2);

	return pm660_hap_write(hap, PM660_HAP_BRAKE, &val, 1);
}

static int pm660_hap_set_repeats(struct pm660_haptics *hap,
				 u8 wf_repeat, u8 wf_s_repeat)
{
	u8 val;

	val = (wf_repeat << PM660_HAP_WF_REPEAT_SHIFT) |
	      (wf_s_repeat & PM660_HAP_WF_S_REPEAT_MASK);

	return pm660_hap_update_bits(hap, PM660_HAP_WF_REPEAT,
				     PM660_HAP_WF_REPEAT_MASK |
				     PM660_HAP_WF_S_REPEAT_MASK, val);
}

static int pm660_hap_set_auto_res(struct pm660_haptics *hap, bool enable)
{
	int rc;

	/* ERM must never inherit AUTO_RES_EN from bootloader state. */
	if (hap->config.actuator != PM660_HAP_LRA && enable)
		return 0;

	rc = pm660_hap_update_bits(hap, PM660_HAP_AUTO_RES_CTRL,
				     PM660_HAP_AUTO_RES_EN_BIT,
				     enable ? PM660_HAP_AUTO_RES_EN_BIT : 0);
	if (!rc)
		hap->auto_res_enabled = enable;

	return rc;
}

static int pm660_hap_config_auto_res(struct pm660_haptics *hap)
{
	struct pm660_hap_config *cfg = &hap->config;
	unsigned int period, val = 0, mask;

	if (cfg->actuator != PM660_HAP_LRA) {
		u8 zero = 0;

		return pm660_hap_write(hap, PM660_HAP_AUTO_RES_CFG, &zero, 1);
	}

	period = clamp_t(unsigned int, cfg->lra_res_cal_period, 4, 256);
	if (cfg->auto_res_mode == PM660_HAP_AUTO_RES_QWD)
		period = 0;

	if (period)
		val = ilog2(period / 4) + 1;

	val |= cfg->auto_res_mode << PM660_HAP_AUTO_RES_MODE_SHIFT;
	val |= cfg->lra_high_z << PM660_HAP_CAL_DURATION_SHIFT;
	mask = PM660_HAP_AUTO_RES_MODE_BIT | PM660_HAP_CAL_DURATION_MASK |
	       PM660_HAP_RES_CAL_MASK;

	if (cfg->lra_qwd_drive_duration >= 0) {
		val |= cfg->lra_qwd_drive_duration <<
		       PM660_HAP_QWD_DRIVE_DURATION_SHIFT;
		mask |= PM660_HAP_QWD_DRIVE_DURATION_BIT;
	}

	if (cfg->lra_calibrate_at_eop >= 0) {
		val |= cfg->lra_calibrate_at_eop << PM660_HAP_CAL_EOP_SHIFT;
		mask |= PM660_HAP_CAL_EOP_BIT;
	}

	if (cfg->auto_res_err_recovery_hw) {
		int rc;

		rc = pm660_hap_update_bits(hap, PM660_HAP_AUTO_RES_CTRL,
					     PM660_HAP_AUTO_RES_ERR_RECOVERY,
					     PM660_HAP_AUTO_RES_ERR_RECOVERY);
		if (rc)
			return rc;
	}

	return pm660_hap_update_bits(hap, PM660_HAP_AUTO_RES_CFG, mask, val);
}

static int pm660_hap_update_lra_rate(struct pm660_haptics *hap)
{
	u8 auto_res[2], status;
	unsigned int play_rate_us, nominal, min_rate, max_rate;
	u16 rate;
	int rc;

	if (hap->config.actuator != PM660_HAP_LRA || !hap->auto_res_enabled)
		return 0;

	rc = pm660_hap_read(hap, PM660_HAP_AUTO_RES_LO, auto_res,
			    sizeof(auto_res));
	if (rc)
		return rc;

	rc = pm660_hap_read(hap, PM660_HAP_STATUS1, &status, 1);
	if (rc)
		return rc;

	if (status & PM660_HAP_AUTO_RES_ERR_BIT)
		return -EIO;

	rate = ((auto_res[1] & 0xf0) << 4) | auto_res[0];
	if (!rate || rate > 0xfff)
		return -ERANGE;

	play_rate_us = hap->active_effect && hap->active_effect->play_rate_us ?
		hap->active_effect->play_rate_us : hap->config.play_rate_us;
	nominal = DIV_ROUND_CLOSEST(play_rate_us, PM660_HAP_RATE_STEP_US);
	max_rate = (nominal *
		    (100 + hap->config.lra_drive_period_max_var_pct)) / 100;
	min_rate = (nominal *
		    (100 - hap->config.lra_drive_period_min_var_pct)) / 100;
	if (rate <= min_rate || rate >= max_rate)
		return -ERANGE;

	return pm660_hap_write(hap, PM660_HAP_RATE_CFG1,
			       (u8[]){ rate & 0xff, (rate >> 8) & 0x0f }, 2);
}

static int pm660_hap_enable_supply(struct pm660_haptics *hap)
{
	int rc;

	if (!hap->vdd || hap->vdd_enabled)
		return 0;

	rc = regulator_enable(hap->vdd);
	if (!rc)
		hap->vdd_enabled = true;

	return rc;
}

static void pm660_hap_disable_supply(struct pm660_haptics *hap)
{
	int rc;

	if (!hap->vdd || !hap->vdd_enabled)
		return;

	rc = regulator_disable(hap->vdd);
	if (rc)
		dev_warn(hap->dev, "failed to disable VDD: %d\n", rc);
	else
		hap->vdd_enabled = false;
}

static void pm660_hap_set_play_irq(struct pm660_haptics *hap, bool enable)
{
	if (hap->play_irq < 0 || hap->play_irq_enabled == enable)
		return;

	if (enable)
		enable_irq(hap->play_irq);
	else
		disable_irq_nosync(hap->play_irq);

	hap->play_irq_enabled = enable;
}

static unsigned int pm660_hap_scale_vmax(unsigned int vmax_mv,
					 unsigned int magnitude)
{
	u64 scaled;

	magnitude = min_t(unsigned int, magnitude, 0x7fff);
	scaled = (u64)vmax_mv * magnitude;
	scaled = div_u64(scaled, 0x7fff);

	return clamp_t(unsigned int, scaled, 0, PM660_HAP_VMAX_MAX_MV);
}

static unsigned int pm660_hap_constant_magnitude(s16 level)
{
	int magnitude = level;

	if (magnitude < 0)
		magnitude = -magnitude;
	if (magnitude > 0x7fff)
		magnitude = 0x7fff;

	return magnitude;
}

static int pm660_hap_write_pattern(struct pm660_haptics *hap,
				   const u8 *pattern, unsigned int len)
{
	u8 buf[PM660_HAP_WF_BUFFER_LEN] = { 0 };
	unsigned int i;

	len = min_t(unsigned int, len, PM660_HAP_WF_BUFFER_LEN);
	for (i = 0; i < len; i++)
		/* PM660 does not support the per-sample overdrive bit. */
		buf[i] = pattern[i] &
			 (PM660_HAP_WF_SIGN_BIT | PM660_HAP_WF_AMP_MASK);

	return pm660_hap_write(hap, PM660_HAP_WF_S1, buf, sizeof(buf));
}

static unsigned int pm660_hap_effect_length_us(const struct pm660_hap_effect *effect)
{
	u64 samples;

	samples = effect->pattern_len;
	samples *= pm660_hap_wf_s_repeat[effect->wf_s_repeat];
	samples *= pm660_hap_wf_repeat[effect->wf_repeat];
	samples *= effect->play_rate_us;

	if (effect->brake_en)
		samples += (u64)effect->brake_len * effect->play_rate_us;

	return min_t(u64, samples, INT_MAX);
}

static unsigned int
pm660_hap_erm_phase_length_us(const struct pm660_haptics *hap,
			      const struct pm660_hap_effect *effect,
			      unsigned int phase, unsigned int magnitude)
{
	u64 duration_us;
	unsigned int percent;

	if (effect->erm_pattern_len) {
		if (phase >= effect->erm_pattern_len)
			return 0;
		duration_us = (u64)effect->erm_pattern_ms[phase] * USEC_PER_MSEC;
	} else {
		if (phase || !effect->erm_direct_ms)
			return 0;
		duration_us = (u64)effect->erm_direct_ms * USEC_PER_MSEC;
	}

	/* Quiet gaps describe the shape and are never strength-scaled. */
	if ((phase & 1) || !hap->config.erm_duration_strength)
		return min_t(u64, duration_us, UINT_MAX);

	if (magnitude <= PM660_HAP_LIGHT_MAGNITUDE)
		percent = hap->config.erm_strength_percent[0];
	else if (magnitude >= PM660_HAP_STRONG_MAGNITUDE)
		percent = hap->config.erm_strength_percent[2];
	else
		percent = hap->config.erm_strength_percent[1];

	duration_us = div_u64(duration_us * percent, 100);
	return min_t(u64, duration_us, UINT_MAX);
}

static unsigned int
pm660_hap_erm_effect_length_us(const struct pm660_haptics *hap,
			       const struct pm660_hap_effect *effect,
			       unsigned int magnitude)
{
	u64 duration_us = 0;
	unsigned int i, phases;

	if (!effect->erm_pattern_len) {
		if (!effect->erm_direct_ms)
			return pm660_hap_effect_length_us(effect);
		return min_t(unsigned int,
			pm660_hap_erm_phase_length_us(hap, effect, 0, magnitude),
			PM660_HAP_MAX_PLAY_MS * USEC_PER_MSEC);
	}

	phases = effect->erm_pattern_len;
	for (i = 0; i < phases; i++)
		duration_us += pm660_hap_erm_phase_length_us(hap, effect, i,
						      magnitude);

	/*
	 * ON->OFF transitions may need a board-specific settling delay before
	 * EN_CTL1 is dropped.  Include it in the timeout returned to userspace
	 * so a later phase is not cancelled early.
	 */
	for (i = 1; i < phases; i += 2)
		duration_us += (u64)effect->play_rate_us *
			       hap->config.direct_idle_guard_periods;

	return min_t(u64, duration_us, PM660_HAP_MAX_PLAY_MS * USEC_PER_MSEC);
}

static int pm660_hap_find_effect(struct pm660_haptics *hap, int id)
{
	int i;

	for (i = 0; i < hap->effects_count; i++)
		if (hap->effects[i].id == id)
			return i;

	return -ENOENT;
}

static u8 pm660_hap_repeat_index(unsigned int count,
				 const unsigned int *table, unsigned int size)
{
	unsigned int i;

	if (!count)
		return 0;

	for (i = 0; i < size; i++)
		if (count <= table[i])
			return i;

	return size - 1;
}

static bool pm660_hap_constant_uses_buffer(const struct pm660_haptics *hap,
					    const struct pm660_hap_slot *slot)
{
	if (hap->config.actuator == PM660_HAP_ERM &&
	    hap->config.erm_direct_mode)
		return false;

	if (hap->config.actuator == PM660_HAP_LRA) {
		switch (hap->config.lra_constant_mode) {
		case PM660_HAP_CONST_DIRECT:
			return false;
		case PM660_HAP_CONST_BUFFER:
			return true;
		case PM660_HAP_CONST_AUTO:
		default:
			break;
		}
	}

	return slot->length_us < PM660_HAP_SHORT_EFFECT_US;
}

static void pm660_hap_build_constant_buffer(struct pm660_haptics *hap,
					    struct pm660_hap_effect *effect,
					    unsigned int length_us,
					    unsigned int magnitude)
{
	unsigned int target_samples, best_delta = UINT_MAX;
	unsigned int samples, delta, i, j, k;
	u8 amp;

	target_samples = max_t(unsigned int,
			DIV_ROUND_CLOSEST(length_us, effect->play_rate_us), 1);

	if (target_samples <= PM660_HAP_WF_BUFFER_LEN) {
		effect->pattern_len = target_samples;
		effect->wf_repeat = 0;
		effect->wf_s_repeat = 0;
	} else {
		for (i = 0; i < ARRAY_SIZE(pm660_hap_wf_repeat); i++) {
			for (j = 0; j < ARRAY_SIZE(pm660_hap_wf_s_repeat); j++) {
				for (k = 1; k <= PM660_HAP_WF_BUFFER_LEN; k++) {
					samples = k * pm660_hap_wf_repeat[i] *
						  pm660_hap_wf_s_repeat[j];
					delta = samples > target_samples ?
						samples - target_samples :
						target_samples - samples;
					if (delta < best_delta) {
						best_delta = delta;
						effect->pattern_len = k;
						effect->wf_repeat = i;
						effect->wf_s_repeat = j;
					}
					if (!delta)
						goto found;
				}
			}
		}
	}

found:
	magnitude = min_t(unsigned int, magnitude, 0x7fff);
	amp = DIV_ROUND_CLOSEST(magnitude * 0x1f, 0x7fff);
	amp = min_t(u8, amp, 0x1f) << PM660_HAP_WF_AMP_SHIFT;
	for (i = 0; i < effect->pattern_len; i++)
		effect->pattern[i] = amp;
	for (; i < PM660_HAP_WF_BUFFER_LEN; i++)
		effect->pattern[i] = 0;

	dev_dbg(hap->dev,
		"constant buffer: requested=%u us samples=%u pattern=%u srep=%u rep=%u\n",
		length_us, target_samples, effect->pattern_len,
		pm660_hap_wf_s_repeat[effect->wf_s_repeat],
		pm660_hap_wf_repeat[effect->wf_repeat]);
}

static int pm660_hap_prepare_constant_locked(struct pm660_haptics *hap,
					     struct pm660_hap_slot *slot)
{
	struct pm660_hap_effect *effect = &hap->constant;
	unsigned int magnitude, vmax_mv;
	bool use_buffer;
	int rc;

	magnitude = pm660_hap_constant_magnitude(slot->constant_level);

	if (hap->config.actuator == PM660_HAP_ERM &&
	    hap->config.erm_direct_mode && hap->config.erm_fixed_vmax)
		vmax_mv = hap->config.vmax_mv;
	else
		vmax_mv = pm660_hap_scale_vmax(hap->config.vmax_mv, magnitude);

	if (!vmax_mv)
		return -ENODATA;

	effect->vmax_mv = vmax_mv;
	effect->play_rate_us = hap->config.play_rate_us;
	effect->auto_res_disable = hap->config.actuator == PM660_HAP_ERM;
	effect->brake_en = hap->config.brake_en;
	effect->brake_len = hap->config.brake_en ? PM660_HAP_BRAKE_PATTERN_LEN : 0;
	memcpy(effect->brake, hap->config.brake, sizeof(effect->brake));

	rc = pm660_hap_set_rate(hap, effect->play_rate_us);
	if (rc)
		return rc;

	use_buffer = pm660_hap_constant_uses_buffer(hap, slot);
	if (!use_buffer) {
		effect->pattern_len = 0;
		effect->wf_repeat = 0;
		effect->wf_s_repeat = 0;
		rc = pm660_hap_set_vmax(hap, vmax_mv, false);
		if (rc)
			return rc;

		rc = pm660_hap_set_brake(hap, effect->brake_en, effect->brake);
		if (rc)
			return rc;

		return pm660_hap_set_source(hap, PM660_HAP_SOURCE_VMAX);
	}

	/*
	 * Buffer mode is also useful as an explicit board policy for LRA.
	 * Unlike the short-effect auto policy, an explicitly forced LRA buffer
	 * keeps auto resonance available, matching the old PM660 QPNP driver.
	 */
	if (hap->config.actuator == PM660_HAP_LRA &&
	    hap->config.lra_constant_mode == PM660_HAP_CONST_AUTO)
		effect->auto_res_disable = true;

	pm660_hap_build_constant_buffer(hap, effect, slot->length_us, magnitude);

	rc = pm660_hap_set_vmax(hap, hap->config.vmax_mv, false);
	if (rc)
		return rc;
	rc = pm660_hap_set_repeats(hap, effect->wf_repeat,
				   effect->wf_s_repeat);
	if (rc)
		return rc;
	rc = pm660_hap_write_pattern(hap, effect->pattern, effect->pattern_len);
	if (rc)
		return rc;
	hap->playing_pos = effect->pattern_len;
	rc = pm660_hap_set_brake(hap, effect->brake_en, effect->brake);
	if (rc)
		return rc;

	return pm660_hap_set_source(hap, PM660_HAP_SOURCE_BUFFER);
}

static int pm660_hap_prepare_predefined_locked(struct pm660_haptics *hap,
					       struct pm660_hap_slot *slot)
{
	struct pm660_hap_effect *effect = &hap->effects[slot->predefined];
	unsigned int magnitude, vmax_mv;
	int rc;

	magnitude = min_t(unsigned int, slot->periodic_magnitude, 0x7fff);

	if (hap->config.actuator == PM660_HAP_ERM &&
	    hap->config.erm_direct_mode) {
		vmax_mv = effect->vmax_mv ? effect->vmax_mv : hap->config.vmax_mv;
		if (!hap->config.erm_fixed_vmax)
			vmax_mv = pm660_hap_scale_vmax(vmax_mv, magnitude);
		if (!vmax_mv)
			return -ENODATA;

		rc = pm660_hap_set_vmax(hap, vmax_mv, false);
		if (rc)
			return rc;
		rc = pm660_hap_set_rate(hap, effect->play_rate_us);
		if (rc)
			return rc;
		rc = pm660_hap_set_repeats(hap, 0, 0);
		if (rc)
			return rc;
		rc = pm660_hap_set_brake(hap, hap->config.brake_en,
					 hap->config.brake);
		if (rc)
			return rc;

		hap->playing_pos = 0;
		return pm660_hap_set_source(hap, PM660_HAP_SOURCE_VMAX);
	}

	vmax_mv = pm660_hap_scale_vmax(effect->vmax_mv, magnitude);
	if (!vmax_mv)
		return -ENODATA;

	rc = pm660_hap_set_vmax(hap, vmax_mv, false);
	if (rc)
		return rc;
	rc = pm660_hap_set_rate(hap, effect->play_rate_us);
	if (rc)
		return rc;
	rc = pm660_hap_set_repeats(hap, effect->wf_repeat,
				   effect->wf_s_repeat);
	if (rc)
		return rc;
	rc = pm660_hap_set_brake(hap, effect->brake_en, effect->brake);
	if (rc)
		return rc;

	hap->playing_pos = min_t(unsigned int, effect->pattern_len,
				 PM660_HAP_WF_BUFFER_LEN);
	rc = pm660_hap_write_pattern(hap, effect->pattern,
				     hap->playing_pos);
	if (rc)
		return rc;

	return pm660_hap_set_source(hap, PM660_HAP_SOURCE_BUFFER);
}

static void pm660_hap_wait_idle_locked(struct pm660_haptics *hap)
{
	u8 status;
	unsigned int wait_us;
	int rc, i;

	rc = pm660_hap_read(hap, PM660_HAP_STATUS1, &status, 1);
	if (rc || !(status & PM660_HAP_BUSY_BIT))
		return;

	if ((hap->config.actuator == PM660_HAP_ERM &&
	     hap->config.erm_direct_mode) ||
	    (hap->active_effect && !hap->active_effect->pattern_len)) {
		wait_us = hap->active_effect && hap->active_effect->play_rate_us ?
			hap->active_effect->play_rate_us : hap->config.play_rate_us;
		wait_us *= hap->config.direct_idle_guard_periods;
		if (wait_us)
			usleep_range(wait_us, wait_us + 100);
		return;
	}

	/* Give buffer-mode playback a few samples to drain before polling. */
	wait_us = max_t(unsigned int, hap->config.play_rate_us, 1) *
		  PM660_HAP_DEFAULT_IDLE_GUARD;
	usleep_range(wait_us, wait_us + 100);

	for (i = 1; i < 5; i++) {
		rc = pm660_hap_read(hap, PM660_HAP_STATUS1, &status, 1);
		if (rc || !(status & PM660_HAP_BUSY_BIT))
			break;
		usleep_range(wait_us, wait_us + 100);
	}
}

static void pm660_hap_stop_locked(struct pm660_haptics *hap)
{
	int rc;

	if (hap->playing) {
		rc = pm660_hap_set_play(hap, false);
		if (rc)
			dev_warn(hap->dev, "failed to stop playback: %d\n", rc);

		cancel_delayed_work(&hap->auto_res_work);
		if (hap->auto_res_enabled) {
			rc = pm660_hap_update_lra_rate(hap);
			if (rc && rc != -EIO && rc != -ERANGE)
				dev_dbg(hap->dev, "failed to update LRA rate: %d\n", rc);
			pm660_hap_set_auto_res(hap, false);
		}

		pm660_hap_set_play_irq(hap, false);
		pm660_hap_wait_idle_locked(hap);
	}

	/* Never leave the PM660 enabled while programming the next effect. */
	rc = pm660_hap_set_module(hap, false);
	if (rc)
		dev_warn(hap->dev, "failed to disable module: %d\n", rc);

	pm660_hap_disable_supply(hap);
	hap->playing = false;
	hap->active_effect = NULL;
	hap->active_slot = -1;
	hap->playing_pos = 0;
	hap->erm_sequence_active = false;
	hap->erm_phase = 0;
	hap->erm_sequence_magnitude = 0;
}

static void pm660_hap_start_timer_us(struct pm660_haptics *hap,
				     unsigned int duration_us)
{
	ktime_t duration;

	if (!duration_us)
		return;

	duration = ktime_set(duration_us / USEC_PER_SEC,
			     (duration_us % USEC_PER_SEC) * NSEC_PER_USEC);
	hrtimer_start(&hap->stop_timer, duration, HRTIMER_MODE_REL);
}

static int pm660_hap_start_locked(struct pm660_haptics *hap, int effect_id)
{
	struct pm660_hap_slot *slot;
	struct pm660_hap_effect *effect;
	unsigned int phase_us;
	int rc;

	if (effect_id < 0 || effect_id >= PM660_HAP_MAX_EFFECTS)
		return -EINVAL;

	slot = &hap->slots[effect_id];
	if (!slot->valid)
		return -EINVAL;
	if (hap->permanently_disabled)
		return -EIO;

	pm660_hap_stop_locked(hap);

	rc = pm660_hap_enable_supply(hap);
	if (rc)
		return rc;

	/* Program VMAX/source/rate/pattern only while the module is off. */
	switch (slot->type) {
	case FF_CONSTANT:
		rc = pm660_hap_prepare_constant_locked(hap, slot);
		effect = &hap->constant;
		break;
	case FF_PERIODIC:
		rc = pm660_hap_prepare_predefined_locked(hap, slot);
		effect = &hap->effects[slot->predefined];
		break;
	default:
		rc = -EINVAL;
		goto err_disable;
	}

	if (rc == -ENODATA) {
		rc = 0;
		goto err_disable;
	}
	if (rc)
		goto err_disable;

	rc = pm660_hap_set_auto_res(hap, false);
	if (rc)
		goto err_disable;

	rc = pm660_hap_set_module(hap, true);
	if (rc)
		goto err_supply;

	rc = pm660_hap_set_play(hap, true);
	if (rc)
		goto err_disable;

	hap->active_effect = effect;
	hap->active_slot = effect_id;
	hap->playing = true;

	/*
	 * Buffer-mode effects use the play IRQ as their exact completion
	 * signal (and to refill patterns longer than one hardware buffer).
	 * The hrtimer remains armed as a safety bound.
	 */
	if (!(hap->config.actuator == PM660_HAP_ERM &&
	      hap->config.erm_direct_mode) && effect->pattern_len)
		pm660_hap_set_play_irq(hap, true);

	if (hap->config.actuator == PM660_HAP_LRA &&
	    !effect->auto_res_disable) {
		if (hap->config.auto_res_mode == PM660_HAP_AUTO_RES_QWD)
			schedule_delayed_work(&hap->auto_res_work,
					      msecs_to_jiffies(PM660_HAP_AUTO_RES_DELAY_MS));
		else
			pm660_hap_set_auto_res(hap, true);
	}

	if (hap->config.actuator == PM660_HAP_ERM &&
	    hap->config.erm_direct_mode && slot->type == FF_PERIODIC &&
	    effect->erm_pattern_len > 1) {
		hap->erm_sequence_active = true;
		hap->erm_phase = 0;
		hap->erm_sequence_magnitude = slot->periodic_magnitude;
		phase_us = pm660_hap_erm_phase_length_us(hap, effect, 0,
						      slot->periodic_magnitude);
		dev_info(hap->dev,
			 "ERM phase 1/%u: ON %u us\n",
			 effect->erm_pattern_len, phase_us);
		pm660_hap_start_timer_us(hap, phase_us);
	} else if (slot->length_us > 0) {
		pm660_hap_start_timer_us(hap, slot->length_us);
	}

	return 0;

err_disable:
	pm660_hap_set_play(hap, false);
	pm660_hap_set_auto_res(hap, false);
	pm660_hap_set_play_irq(hap, false);
	pm660_hap_set_module(hap, false);
err_supply:
	pm660_hap_disable_supply(hap);
	return rc;
}

static int pm660_hap_erm_advance_sequence_locked(struct pm660_haptics *hap)
{
	struct pm660_hap_effect *effect = hap->active_effect;
	unsigned int phase_us;
	bool drive_on;
	int rc;

	if (!hap->erm_sequence_active || !effect ||
	    hap->erm_phase + 1 >= effect->erm_pattern_len)
		return 0;

	hap->erm_phase++;
	drive_on = !(hap->erm_phase & 1);

	if (!drive_on) {
		rc = pm660_hap_set_play(hap, false);
		if (rc)
			return rc;
		pm660_hap_set_play_irq(hap, false);
		pm660_hap_wait_idle_locked(hap);
		rc = pm660_hap_set_module(hap, false);
		if (rc)
			return rc;
	} else {
		rc = pm660_hap_set_module(hap, true);
		if (rc)
			return rc;
		rc = pm660_hap_set_play(hap, true);
		if (rc) {
			pm660_hap_set_module(hap, false);
			return rc;
		}
	}

	phase_us = pm660_hap_erm_phase_length_us(hap, effect, hap->erm_phase,
						  hap->erm_sequence_magnitude);
	dev_info(hap->dev, "ERM phase %u/%u: %s %u us\n",
		 hap->erm_phase + 1, effect->erm_pattern_len,
		 drive_on ? "ON" : "OFF", phase_us);
	pm660_hap_start_timer_us(hap, phase_us);

	return 1;
}

static void pm660_hap_stop_work(struct work_struct *work)
{
	struct pm660_haptics *hap = container_of(work, struct pm660_haptics,
						 stop_work);
	int rc;

	mutex_lock(&hap->lock);
	if (!hap->removing && hap->erm_sequence_active) {
		rc = pm660_hap_erm_advance_sequence_locked(hap);
		if (rc > 0)
			goto out;
		if (rc < 0)
			dev_warn(hap->dev, "ERM sequence transition failed: %d\n", rc);
	}
	if (!hap->removing)
		pm660_hap_stop_locked(hap);
out:
	mutex_unlock(&hap->lock);
}

static enum hrtimer_restart pm660_hap_stop_timer(struct hrtimer *timer)
{
	struct pm660_haptics *hap = container_of(timer, struct pm660_haptics,
						 stop_timer);

	schedule_work(&hap->stop_work);
	return HRTIMER_NORESTART;
}

static void pm660_hap_auto_res_work(struct work_struct *work)
{
	struct pm660_haptics *hap = container_of(to_delayed_work(work),
						 struct pm660_haptics,
						 auto_res_work);

	mutex_lock(&hap->lock);
	if (!hap->removing && hap->playing && hap->active_effect &&
	    !hap->active_effect->auto_res_disable)
		pm660_hap_set_auto_res(hap, true);
	mutex_unlock(&hap->lock);
}

static irqreturn_t pm660_hap_play_irq_thread(int irq, void *data)
{
	struct pm660_haptics *hap = data;
	struct pm660_hap_effect *effect;
	unsigned int remaining, len;
	int rc;

	mutex_lock(&hap->lock);
	if (!hap->playing || !hap->active_effect)
		goto out;

	effect = hap->active_effect;
	if (!effect->pattern || hap->playing_pos >= effect->pattern_len) {
		pm660_hap_stop_locked(hap);
		goto out;
	}

	remaining = effect->pattern_len - hap->playing_pos;
	len = min_t(unsigned int, remaining, PM660_HAP_WF_BUFFER_LEN);
	rc = pm660_hap_set_repeats(hap, effect->wf_repeat,
				   effect->wf_s_repeat);
	if (rc) {
		dev_err(hap->dev, "failed to restore waveform repeats: %d\n", rc);
		pm660_hap_stop_locked(hap);
		goto out;
	}

	rc = pm660_hap_write_pattern(hap, effect->pattern + hap->playing_pos,
				     len);
	if (rc) {
		dev_err(hap->dev, "failed to refill waveform: %d\n", rc);
		pm660_hap_stop_locked(hap);
		goto out;
	}

	hap->playing_pos += len;

out:
	mutex_unlock(&hap->lock);
	return IRQ_HANDLED;
}

static irqreturn_t pm660_hap_sc_irq_thread(int irq, void *data)
{
	struct pm660_haptics *hap = data;
	ktime_t now;
	s64 delta_us;
	u8 status, clear = PM660_HAP_SC_CLR_BIT;
	int rc;

	mutex_lock(&hap->lock);

	rc = pm660_hap_read(hap, PM660_HAP_STATUS1, &status, 1);
	if (rc)
		goto out;

	if (!(status & PM660_HAP_SC_BIT)) {
		hap->sc_count = 0;
		goto out;
	}

	now = ktime_get();
	delta_us = ktime_us_delta(now, hap->last_sc_time);
	hap->last_sc_time = now;
	if (delta_us > PM660_HAP_SC_WINDOW_US)
		hap->sc_count = 1;
	else
		hap->sc_count++;

	rc = pm660_hap_write(hap, PM660_HAP_SC_CLR, &clear, 1);
	if (rc)
		dev_warn(hap->dev, "failed to clear short circuit: %d\n", rc);

	if (hap->sc_count > PM660_HAP_SC_MAX_COUNT) {
		dev_err(hap->dev, "persistent short circuit, disabling haptics\n");
		hap->permanently_disabled = true;
		pm660_hap_stop_locked(hap);
		pm660_hap_set_module(hap, false);
		pm660_hap_disable_supply(hap);
	}

out:
	mutex_unlock(&hap->lock);
	return IRQ_HANDLED;
}

static int pm660_hap_upload_effect(struct input_dev *input,
				   struct ff_effect *effect,
				   struct ff_effect *old)
{
	struct pm660_haptics *hap = input_get_drvdata(input);
	struct pm660_hap_slot slot = { };
	s16 custom[PM660_HAP_CUSTOM_DATA_LEN];
	unsigned int timeout_ms;
	int predefined;

	(void)old;

	if (effect->id < 0 || effect->id >= PM660_HAP_MAX_EFFECTS)
		return -EINVAL;

	switch (effect->type) {
	case FF_CONSTANT:
		slot.type = FF_CONSTANT;
		slot.replay_ms = min_t(unsigned int, effect->replay.length,
				       PM660_HAP_MAX_PLAY_MS);
		slot.length_us = slot.replay_ms * USEC_PER_MSEC;
		slot.constant_level = effect->u.constant.level;
		break;

	case FF_PERIODIC:
		if (!hap->effects_count || effect->u.periodic.waveform != FF_CUSTOM)
			return -EINVAL;
		if (!effect->u.periodic.custom_data ||
		    effect->u.periodic.custom_len < PM660_HAP_CUSTOM_DATA_LEN)
			return -EINVAL;
		if (copy_from_user(custom, effect->u.periodic.custom_data,
				   sizeof(custom)))
			return -EFAULT;

		predefined = pm660_hap_find_effect(hap,
						 custom[PM660_HAP_CUSTOM_EFFECT_ID]);
		if (predefined < 0)
			return -EINVAL;

		slot.type = FF_PERIODIC;
		slot.periodic_magnitude = min_t(unsigned int,
						 abs((int)effect->u.periodic.magnitude),
						 0x7fff);
		slot.predefined = predefined;
		if (hap->config.actuator == PM660_HAP_ERM &&
		    hap->config.erm_direct_mode)
			slot.length_us = pm660_hap_erm_effect_length_us(
					hap, &hap->effects[predefined],
					slot.periodic_magnitude);
		else
			slot.length_us = pm660_hap_effect_length_us(
					&hap->effects[predefined]);

		if (hap->config.actuator == PM660_HAP_ERM &&
		    hap->config.erm_direct_mode)
			dev_info(hap->dev,
				 "ERM effect id=%d magnitude=%u duration=%d us phases=%u\n",
				 hap->effects[predefined].id, slot.periodic_magnitude,
				 slot.length_us,
				 hap->effects[predefined].erm_pattern_len ?
				 hap->effects[predefined].erm_pattern_len : 1);

		timeout_ms = DIV_ROUND_UP(slot.length_us, USEC_PER_MSEC);
		custom[PM660_HAP_CUSTOM_TIMEOUT_SEC] = timeout_ms / MSEC_PER_SEC;
		custom[PM660_HAP_CUSTOM_TIMEOUT_MSEC] = timeout_ms % MSEC_PER_SEC;
		if (copy_to_user(effect->u.periodic.custom_data, custom,
				 sizeof(custom)))
			return -EFAULT;
		break;

	default:
		return -EINVAL;
	}

	slot.valid = true;

	mutex_lock(&hap->lock);
	hap->slots[effect->id] = slot;
	mutex_unlock(&hap->lock);

	return 0;
}

static void pm660_hap_update_active_gain_locked(struct pm660_haptics *hap);

/*
 * input FF calls playback() and set_gain() with input_dev->event_lock held
 * and IRQs disabled.  Queue all sleepable PMIC work to process context.
 */
static int pm660_hap_playback(struct input_dev *input, int effect_id, int val)
{
	struct pm660_haptics *hap = input_get_drvdata(input);
	unsigned long flags;

	spin_lock_irqsave(&hap->event_lock, flags);
	hap->pending_effect = effect_id;
	hap->pending_play_val = val;
	hap->pending_playback = true;
	spin_unlock_irqrestore(&hap->event_lock, flags);

	schedule_work(&hap->event_work);
	return 0;
}

static void pm660_hap_event_work(struct work_struct *work)
{
	struct pm660_haptics *hap = container_of(work, struct pm660_haptics,
						 event_work);
	unsigned long flags;
	bool do_playback, do_gain;
	u16 gain;
	int effect_id, play_val, rc;

	for (;;) {
		spin_lock_irqsave(&hap->event_lock, flags);
		do_playback = hap->pending_playback;
		effect_id = hap->pending_effect;
		play_val = hap->pending_play_val;
		hap->pending_playback = false;

		do_gain = hap->pending_gain_update;
		gain = hap->pending_gain;
		hap->pending_gain_update = false;
		spin_unlock_irqrestore(&hap->event_lock, flags);

		if (!do_playback && !do_gain)
			break;

		/* Apply gain first so a queued start uses the requested amplitude. */
		if (do_gain) {
			mutex_lock(&hap->lock);
			if (!hap->removing) {
				hap->gain = min_t(u16, gain, 0x7fff);
				pm660_hap_update_active_gain_locked(hap);
			}
			mutex_unlock(&hap->lock);
		}

		if (!do_playback)
			continue;

		/*
		 * Starting a new effect always supersedes the old one.  A stop
		 * event, however, only belongs to the slot that is currently
		 * active; do not let a stale FF stop cancel a newer effect.
		 */
		mutex_lock(&hap->lock);
		if (hap->removing) {
			mutex_unlock(&hap->lock);
			continue;
		}
		if (!play_val && hap->active_slot != effect_id) {
			mutex_unlock(&hap->lock);
			continue;
		}
		mutex_unlock(&hap->lock);

		hrtimer_cancel(&hap->stop_timer);
		cancel_work_sync(&hap->stop_work);
		/* stop_work may rearm the phase timer while it is being drained. */
		hrtimer_cancel(&hap->stop_timer);
		cancel_delayed_work_sync(&hap->auto_res_work);

		mutex_lock(&hap->lock);
		if (hap->removing) {
			mutex_unlock(&hap->lock);
			continue;
		}

		dev_info(hap->dev, "diag playback: slot=%d val=%d gain=%u\n",
			 effect_id, play_val, hap->gain);
		if (play_val)
			rc = pm660_hap_start_locked(hap, effect_id);
		else if (hap->active_slot == effect_id) {
			pm660_hap_stop_locked(hap);
			rc = 0;
		} else {
			rc = 0;
		}
		mutex_unlock(&hap->lock);

		if (rc) {
			dev_err(hap->dev, "diag playback failed: %d\n", rc);
			continue;
		}

		if (play_val) {
			pm660_hap_dump_state(hap, "play");
			usleep_range(1000, 1500);
			pm660_hap_dump_state(hap, "play+1ms");
		}
	}
}

static int pm660_hap_erase(struct input_dev *input, int effect_id)
{
	struct pm660_haptics *hap = input_get_drvdata(input);
	bool active;

	if (effect_id < 0 || effect_id >= PM660_HAP_MAX_EFFECTS)
		return -EINVAL;

	flush_work(&hap->event_work);

	mutex_lock(&hap->lock);
	active = hap->active_slot == effect_id;
	mutex_unlock(&hap->lock);

	if (active) {
		hrtimer_cancel(&hap->stop_timer);
		cancel_work_sync(&hap->stop_work);
		hrtimer_cancel(&hap->stop_timer);
		cancel_delayed_work_sync(&hap->auto_res_work);
	}

	mutex_lock(&hap->lock);
	if (hap->active_slot == effect_id)
		pm660_hap_stop_locked(hap);
	memset(&hap->slots[effect_id], 0, sizeof(hap->slots[effect_id]));
	mutex_unlock(&hap->lock);

	return 0;
}

static void pm660_hap_update_active_gain_locked(struct pm660_haptics *hap)
{
	struct pm660_hap_slot *slot;
	struct pm660_hap_effect *effect;
	unsigned int vmax_mv, i;
	u8 amp;
	int rc;

	if (!hap->playing || hap->active_slot < 0 ||
	    hap->active_slot >= PM660_HAP_MAX_EFFECTS)
		return;

	if (!hap->gain) {
		pm660_hap_stop_locked(hap);
		return;
	}

	slot = &hap->slots[hap->active_slot];
	switch (slot->type) {
	case FF_CONSTANT:
		if (hap->active_effect == &hap->constant &&
		    hap->constant.pattern_len) {
			/* Buffer mode carries amplitude in the sample itself. */
			amp = DIV_ROUND_CLOSEST((unsigned int)hap->gain * 0x1f,
					       0x7fff);
			amp = min_t(u8, amp, 0x1f) << PM660_HAP_WF_AMP_SHIFT;
			for (i = 0; i < hap->constant.pattern_len; i++)
				hap->constant.pattern[i] = amp;
			rc = pm660_hap_set_vmax(hap, hap->config.vmax_mv, false);
			if (!rc)
				rc = pm660_hap_write_pattern(hap,
						     hap->constant.pattern,
						     hap->constant.pattern_len);
		} else {
			vmax_mv = pm660_hap_scale_vmax(hap->config.vmax_mv,
						      hap->gain);
			rc = pm660_hap_set_vmax(hap, vmax_mv, false);
		}
		break;

	case FF_PERIODIC:
		if (slot->predefined < 0 ||
		    slot->predefined >= hap->effects_count)
			return;
		effect = &hap->effects[slot->predefined];
		vmax_mv = pm660_hap_scale_vmax(effect->vmax_mv, hap->gain);
		rc = pm660_hap_set_vmax(hap, vmax_mv, false);
		break;

	default:
		return;
	}

	if (rc)
		dev_dbg(hap->dev, "failed to update active gain: %d\n", rc);
}

static void pm660_hap_set_gain(struct input_dev *input, u16 gain)
{
	struct pm660_haptics *hap = input_get_drvdata(input);
	unsigned long flags;

	spin_lock_irqsave(&hap->event_lock, flags);
	hap->pending_gain = min_t(u16, gain, 0x7fff);
	hap->pending_gain_update = true;
	spin_unlock_irqrestore(&hap->event_lock, flags);

	schedule_work(&hap->event_work);
}

static int pm660_hap_parse_actuator(struct pm660_haptics *hap)
{
	struct device_node *np = hap->dev->of_node;
	const char *str;
	u32 val;
	int rc;

	hap->config.actuator = PM660_HAP_LRA;
	rc = of_property_read_string(np, "qcom,actuator-type", &str);
	if (!rc) {
		if (!strcmp(str, "lra"))
			hap->config.actuator = PM660_HAP_LRA;
		else if (!strcmp(str, "erm"))
			hap->config.actuator = PM660_HAP_ERM;
		else
			return -EINVAL;
		return 0;
	}

	/* Compatibility with the older leds-qpnp-haptics binding. */
	rc = of_property_read_u32(np, "qcom,actuator-type", &val);
	if (!rc) {
		if (val > PM660_HAP_ERM)
			return -EINVAL;
		hap->config.actuator = val;
	}

	return rc == -EINVAL ? 0 : rc;
}

static int pm660_hap_parse_lra(struct pm660_haptics *hap)
{
	struct device_node *np = hap->dev->of_node;
	const char *str;
	u32 val;
	int rc;

	if (hap->config.actuator != PM660_HAP_LRA)
		return 0;

	hap->config.wave_shape = PM660_HAP_SINE;
	rc = of_property_read_string(np, "qcom,lra-resonance-sig-shape", &str);
	if (rc == -EINVAL)
		rc = of_property_read_string(np, "qcom,wave-shape", &str);
	if (!rc) {
		if (!strcmp(str, "sine"))
			hap->config.wave_shape = PM660_HAP_SINE;
		else if (!strcmp(str, "square"))
			hap->config.wave_shape = PM660_HAP_SQUARE;
		else
			return -EINVAL;
	} else if (rc != -EINVAL) {
		return rc;
	}

	hap->config.lra_allow_variable_play_rate =
		of_property_read_bool(np, "qcom,lra-allow-variable-play-rate");

	hap->config.lra_drive_period_max_var_pct = 25;
	if (!of_property_read_u32(np,
				  "qcom,drive-period-code-max-variation-pct", &val) &&
	    val > 0 && val < 100)
		hap->config.lra_drive_period_max_var_pct = val;
	hap->config.lra_drive_period_min_var_pct = 25;
	if (!of_property_read_u32(np,
				  "qcom,drive-period-code-min-variation-pct", &val) &&
	    val > 0 && val < 100)
		hap->config.lra_drive_period_min_var_pct = val;

	hap->config.auto_res_mode = PM660_HAP_AUTO_RES_ZXD;
	rc = of_property_read_string(np, "qcom,lra-auto-resonance-mode", &str);
	if (rc == -EINVAL)
		rc = of_property_read_string(np, "qcom,lra-auto-res-mode", &str);
	if (!rc) {
		if (!strcmp(str, "zxd"))
			hap->config.auto_res_mode = PM660_HAP_AUTO_RES_ZXD;
		else if (!strcmp(str, "qwd"))
			hap->config.auto_res_mode = PM660_HAP_AUTO_RES_QWD;
		else
			return -EINVAL;
	} else if (rc != -EINVAL) {
		return rc;
	}

	/* Match the old PM660 QPNP driver's LRA default. */
	hap->config.lra_high_z = 3;
	rc = of_property_read_string(np, "qcom,lra-high-z", &str);
	if (!rc) {
		if (!strcmp(str, "opt0") || !strcmp(str, "none"))
			hap->config.lra_high_z = 0;
		else if (!strcmp(str, "opt1"))
			hap->config.lra_high_z = 1;
		else if (!strcmp(str, "opt2"))
			hap->config.lra_high_z = 2;
		else if (!strcmp(str, "opt3"))
			hap->config.lra_high_z = 3;
		else
			return -EINVAL;
	} else if (rc != -EINVAL) {
		return rc;
	}

	/* The legacy driver defaulted to 32 periods when DT omitted it. */
	hap->config.lra_res_cal_period = 32;
	if (!of_property_read_u32(np, "qcom,lra-res-cal-period", &val))
		hap->config.lra_res_cal_period = clamp_t(u32, val, 4, 256);

	hap->config.lra_qwd_drive_duration = -1;
	if (!of_property_read_u32(np, "qcom,lra-qwd-drive-duration", &val)) {
		if (val > 1)
			return -EINVAL;
		hap->config.lra_qwd_drive_duration = val;
	}

	hap->config.lra_calibrate_at_eop = -1;
	if (!of_property_read_u32(np, "qcom,lra-calibrate-at-eop", &val)) {
		if (val > 1)
			return -EINVAL;
		hap->config.lra_calibrate_at_eop = val;
	}

	hap->config.auto_res_err_recovery_hw =
		of_property_read_bool(np, "qcom,auto-res-err-recovery-hw");

	hap->config.lra_constant_mode = PM660_HAP_CONST_AUTO;
	rc = of_property_read_string(np, "qcom,lra-constant-play-mode", &str);
	if (rc == -EINVAL)
		rc = of_property_read_string(np, "qcom,play-mode", &str);
	if (!rc) {
		if (!strcmp(str, "auto"))
			hap->config.lra_constant_mode = PM660_HAP_CONST_AUTO;
		else if (!strcmp(str, "direct"))
			hap->config.lra_constant_mode = PM660_HAP_CONST_DIRECT;
		else if (!strcmp(str, "buffer"))
			hap->config.lra_constant_mode = PM660_HAP_CONST_BUFFER;
		else
			return -EINVAL;
	} else if (rc != -EINVAL) {
		return rc;
	}

	return 0;
}

static int pm660_hap_parse_erm(struct pm660_haptics *hap)
{
	struct device_node *np = hap->dev->of_node;
	const char *str;
	u32 strength[PM660_HAP_STRENGTH_LEVELS];
	u32 val;
	int i, len, rc;

	hap->config.direct_idle_guard_periods = PM660_HAP_DEFAULT_IDLE_GUARD;
	if (!of_property_read_u32(np, "qcom,direct-idle-guard-periods", &val)) {
		if (val > 0xff)
			return -ERANGE;
		hap->config.direct_idle_guard_periods = val;
	}

	hap->config.disable_ff_gain =
		of_property_read_bool(np, "qcom,disable-ff-gain");

	if (hap->config.actuator != PM660_HAP_ERM)
		return 0;

	/* Direct/fixed is the conservative PM660 ERM default. */
	hap->config.erm_direct_mode = true;
	rc = of_property_read_string(np, "qcom,erm-play-mode", &str);
	if (!rc) {
		if (!strcmp(str, "direct"))
			hap->config.erm_direct_mode = true;
		else if (!strcmp(str, "buffer"))
			hap->config.erm_direct_mode = false;
		else
			return -EINVAL;
	} else if (rc != -EINVAL) {
		return rc;
	}

	hap->config.erm_fixed_vmax = true;
	rc = of_property_read_string(np, "qcom,erm-vmax-mode", &str);
	if (!rc) {
		if (!strcmp(str, "fixed"))
			hap->config.erm_fixed_vmax = true;
		else if (!strcmp(str, "scale"))
			hap->config.erm_fixed_vmax = false;
		else
			return -EINVAL;
	} else if (rc != -EINVAL) {
		return rc;
	}

	for (i = 0; i < PM660_HAP_STRENGTH_LEVELS; i++)
		hap->config.erm_strength_percent[i] = 100;

	len = of_property_count_elems_of_size(np,
					      "qcom,erm-strength-duration-percent",
					      sizeof(u32));
	if (len >= 0) {
		if (len != PM660_HAP_STRENGTH_LEVELS)
			return -EINVAL;

		rc = of_property_read_u32_array(np,
					    "qcom,erm-strength-duration-percent",
					    strength, ARRAY_SIZE(strength));
		if (rc)
			return rc;

		for (i = 0; i < ARRAY_SIZE(strength); i++) {
			if (!strength[i] || strength[i] > 400)
				return -ERANGE;
			hap->config.erm_strength_percent[i] = strength[i];
		}
		hap->config.erm_duration_strength = true;
	} else if (len != -EINVAL) {
		return len;
	}

	/* Fixed-drive ERM cannot honestly expose amplitude control. */
	if (hap->config.erm_direct_mode && hap->config.erm_fixed_vmax)
		hap->config.disable_ff_gain = true;

	return 0;
}

static int pm660_hap_parse_effects(struct pm660_haptics *hap)
{
	struct device_node *np = hap->dev->of_node;
	struct device_node *child;
	struct pm660_hap_effect *effect;
	int count, i = 0, j, rc, len;
	u32 val;

	count = of_get_available_child_count(np);
	if (!count)
		return 0;
	if (count > PM660_HAP_MAX_EFFECTS)
		return -E2BIG;

	hap->effects = devm_kcalloc(hap->dev, count, sizeof(*hap->effects),
				    GFP_KERNEL);
	if (!hap->effects)
		return -ENOMEM;

	for_each_available_child_of_node(np, child) {
		effect = &hap->effects[i++];

		rc = of_property_read_u32(child, "qcom,effect-id", &val);
		if (rc)
			goto err_put_node;
		if (val > SHRT_MAX) {
			rc = -ERANGE;
			goto err_put_node;
		}
		effect->id = val;
		for (j = 0; j < i - 1; j++) {
			if (hap->effects[j].id == effect->id) {
				rc = -EINVAL;
				goto err_put_node;
			}
		}

		effect->vmax_mv = hap->config.vmax_mv;
		if (!of_property_read_u32(child, "qcom,wf-vmax-mv", &val))
			effect->vmax_mv = clamp_t(u32, val,
						 PM660_HAP_VMAX_STEP_MV,
						 PM660_HAP_VMAX_MAX_MV);
		effect->vmax_mv = min_t(u16, effect->vmax_mv,
					    hap->config.max_effect_vmax_mv);

		effect->play_rate_us = hap->config.play_rate_us;
		if (!of_property_read_u32(child, "qcom,wf-play-rate-us", &val))
			effect->play_rate_us = clamp_t(u32, val,
						     PM660_HAP_RATE_STEP_US,
						     PM660_HAP_RATE_STEP_US * 0xfff);
		if (hap->config.actuator == PM660_HAP_LRA &&
		    !hap->config.lra_allow_variable_play_rate)
			effect->play_rate_us = hap->config.play_rate_us;

		effect->brake_en = hap->config.brake_en;
		effect->brake_len = hap->config.brake_en ?
			PM660_HAP_BRAKE_PATTERN_LEN : 0;
		memcpy(effect->brake, hap->config.brake, sizeof(effect->brake));
		while (effect->brake_len &&
		       !effect->brake[effect->brake_len - 1])
			effect->brake_len--;

		if (!of_property_read_u32(child, "qcom,erm-direct-duration-ms", &val))
			effect->erm_direct_ms = clamp_t(u32, val, 1,
						      PM660_HAP_MAX_PLAY_MS);

		len = of_property_count_elems_of_size(child,
						      "qcom,erm-direct-pattern-ms",
						      sizeof(u32));
		if (len > PM660_HAP_MAX_ERM_PHASES) {
			rc = -E2BIG;
			goto err_put_node;
		}
		if (len > 0 && !(len & 1)) {
			rc = -EINVAL;
			goto err_put_node;
		}
		if (len > 0) {
			u32 phases[PM660_HAP_MAX_ERM_PHASES];

			rc = of_property_read_u32_array(child,
						    "qcom,erm-direct-pattern-ms",
						    phases, len);
			if (rc)
				goto err_put_node;
			for (j = 0; j < len; j++)
				effect->erm_pattern_ms[j] = clamp_t(u32, phases[j], 1,
							       PM660_HAP_MAX_PLAY_MS);
			effect->erm_pattern_len = len;
		}

		effect->auto_res_disable = of_property_read_bool(child,
							 "qcom,lra-auto-resonance-disable");

		if (!of_find_property(child, "qcom,wf-pattern", NULL)) {
			/*
			 * A direct ERM effect only needs timing data.  Keep the
			 * waveform property mandatory for every buffer-mode effect.
			 */
			if (!(hap->config.actuator == PM660_HAP_ERM &&
			      hap->config.erm_direct_mode &&
			      (effect->erm_direct_ms || effect->erm_pattern_len))) {
				rc = -EINVAL;
				goto err_put_node;
			}
		} else {
			len = of_property_count_elems_of_size(child,
						      "qcom,wf-pattern",
						      sizeof(u8));
			if (len <= 0 || len > PM660_HAP_MAX_PATTERN_LEN) {
				rc = len > PM660_HAP_MAX_PATTERN_LEN ? -E2BIG :
					(len < 0 ? len : -EINVAL);
				goto err_put_node;
			}
			effect->pattern_len = len;
			effect->pattern = devm_kmalloc_array(hap->dev, len,
							     sizeof(u8), GFP_KERNEL);
			if (!effect->pattern) {
				rc = -ENOMEM;
				goto err_put_node;
			}
			rc = of_property_read_u8_array(child, "qcom,wf-pattern",
						      effect->pattern, len);
			if (rc)
				goto err_put_node;
		}

		if (!of_property_read_u32(child, "qcom,wf-repeat-count", &val))
			effect->wf_repeat = pm660_hap_repeat_index(val,
						 pm660_hap_wf_repeat,
						 ARRAY_SIZE(pm660_hap_wf_repeat));
		if (!of_property_read_u32(child, "qcom,wf-s-repeat-count", &val))
			effect->wf_s_repeat = pm660_hap_repeat_index(val,
						   pm660_hap_wf_s_repeat,
						   ARRAY_SIZE(pm660_hap_wf_s_repeat));

		len = of_property_count_elems_of_size(child,
						      "qcom,wf-brake-pattern",
						      sizeof(u8));
		if (len > 0) {
			if (len > PM660_HAP_BRAKE_PATTERN_LEN) {
				rc = -EINVAL;
				goto err_put_node;
			}
			rc = of_property_read_u8_array(child,
						      "qcom,wf-brake-pattern",
						      effect->brake, len);
			if (rc)
				goto err_put_node;
			effect->brake_len = len;
			while (effect->brake_len &&
			       !effect->brake[effect->brake_len - 1])
				effect->brake_len--;
			effect->brake_en = effect->brake_len != 0;
		}
	}

	hap->effects_count = count;
	return 0;

err_put_node:
	of_node_put(child);
	return rc;
}

static int pm660_hap_get_irq(struct platform_device *pdev,
			     const char *name, const char *legacy_name)
{
	int irq;

	irq = platform_get_irq_byname(pdev, name);
	if (irq < 0 && legacy_name)
		irq = platform_get_irq_byname(pdev, legacy_name);

	return irq;
}

static int pm660_hap_parse_dt(struct pm660_haptics *hap,
			      struct platform_device *pdev)
{
	struct device_node *np = hap->dev->of_node;
	u32 val;
	int rc, i;

	rc = of_property_read_u32(np, "reg", &val);
	if (rc)
		return rc;
	if (!val || val > U16_MAX)
		return -EINVAL;
	hap->base = val;

	rc = pm660_hap_parse_actuator(hap);
	if (rc)
		return rc;

	hap->config.en_ctl3 = PM660_HAP_DEFAULT_EN_CTL3;
	if (!of_property_read_u32(np, "qcom,en-ctl3", &val)) {
		if (val > 0xff)
			return -ERANGE;
		hap->config.en_ctl3 = val;
	}

	hap->config.vmax_mv = 3000;
	if (!of_property_read_u32(np, "qcom,vmax-mv", &val))
		hap->config.vmax_mv = clamp_t(u32, val, PM660_HAP_VMAX_STEP_MV,
						 PM660_HAP_VMAX_MAX_MV);

	hap->config.max_effect_vmax_mv = PM660_HAP_VMAX_MAX_MV;
	if (!of_property_read_u32(np, "qcom,max-effect-vmax-mv", &val))
		hap->config.max_effect_vmax_mv = clamp_t(u32, val,
						    PM660_HAP_VMAX_STEP_MV,
						    PM660_HAP_VMAX_MAX_MV);

	hap->config.play_rate_us = 6667;
	if (of_property_read_u32(np, "qcom,play-rate-us", &val) &&
	    of_property_read_u32(np, "qcom,wave-play-rate-us", &val))
		val = hap->config.play_rate_us;
	hap->config.play_rate_us = clamp_t(u32, val, PM660_HAP_RATE_STEP_US,
					   PM660_HAP_RATE_STEP_US * 0xfff);

	hap->config.ilim_ma = 800;
	if (!of_property_read_u32(np, "qcom,ilim-ma", &val))
		hap->config.ilim_ma = val >= 800 ? 800 : 400;

	hap->config.sc_deb_cycles = 8;
	if (of_property_read_u32(np, "qcom,sc-dbc-cycles", &val) &&
	    of_property_read_u32(np, "qcom,sc-deb-cycles", &val))
		val = hap->config.sc_deb_cycles;
	if (val > 32)
		return -ERANGE;
	hap->config.sc_deb_cycles = val;

	hap->config.wave_shape = PM660_HAP_SQUARE;
	hap->config.brake_en = of_property_read_bool(np, "qcom,en-brake");
	if (of_property_count_elems_of_size(np, "qcom,brake-pattern",
					    sizeof(u8)) == PM660_HAP_BRAKE_PATTERN_LEN) {
		rc = of_property_read_u8_array(np, "qcom,brake-pattern",
					      hap->config.brake,
					      PM660_HAP_BRAKE_PATTERN_LEN);
		if (rc)
			return rc;
	} else if (of_property_count_elems_of_size(np, "qcom,brake-pattern",
						   sizeof(u32)) ==
		   PM660_HAP_BRAKE_PATTERN_LEN) {
		u32 brake32[PM660_HAP_BRAKE_PATTERN_LEN];

		rc = of_property_read_u32_array(np, "qcom,brake-pattern", brake32,
					       ARRAY_SIZE(brake32));
		if (rc)
			return rc;
		for (i = 0; i < ARRAY_SIZE(brake32); i++)
			hap->config.brake[i] = brake32[i] &
						       PM660_HAP_BRAKE_PATTERN_MASK;
	}

	rc = pm660_hap_parse_lra(hap);
	if (rc)
		return rc;
	rc = pm660_hap_parse_erm(hap);
	if (rc)
		return rc;

	hap->play_irq = pm660_hap_get_irq(pdev, "hap-play-irq", "play-irq");
	if (hap->play_irq < 0)
		return hap->play_irq;
	hap->sc_irq = pm660_hap_get_irq(pdev, "hap-sc-irq", "sc-irq");
	if (hap->sc_irq < 0)
		return hap->sc_irq;

	if (of_find_property(np, "vdd-supply", NULL))
		hap->vdd = devm_regulator_get(hap->dev, "vdd");
	else if (of_find_property(np, "vcc_pon-supply", NULL))
		hap->vdd = devm_regulator_get(hap->dev, "vcc_pon");
	if (IS_ERR(hap->vdd))
		return PTR_ERR(hap->vdd);

	return pm660_hap_parse_effects(hap);
}

static int pm660_hap_hw_init(struct pm660_haptics *hap)
{
	u8 zero = 0;
	unsigned int val;
	int rc;

	rc = pm660_hap_set_play(hap, false);
	if (rc)
		return rc;
	rc = pm660_hap_write(hap, PM660_HAP_EN_CTL1, &zero, 1);
	if (rc)
		return rc;
	hap->module_enabled = false;

	rc = pm660_hap_update_bits(hap, PM660_HAP_CFG1,
				     PM660_HAP_ACT_TYPE_MASK,
				     hap->config.actuator);
	if (rc)
		return rc;

	/* HAP_EN_CTL3 is board-tunable because PM660 designs differ here. */
	rc = pm660_hap_write(hap, PM660_HAP_EN_CTL3,
			     &hap->config.en_ctl3, 1);
	if (rc)
		return rc;

	rc = pm660_hap_config_auto_res(hap);
	if (rc)
		return rc;

	rc = pm660_hap_set_source(hap, PM660_HAP_SOURCE_VMAX);
	if (rc)
		return rc;

	rc = pm660_hap_set_vmax(hap, hap->config.vmax_mv, false);
	if (rc)
		return rc;

	val = hap->config.ilim_ma >= 800 ? PM660_HAP_ILIM_SEL_MASK : 0;
	rc = pm660_hap_update_bits(hap, PM660_HAP_ILIM_CFG,
				     PM660_HAP_ILIM_SEL_MASK, val);
	if (rc)
		return rc;

	if (hap->config.sc_deb_cycles < 8)
		val = 0;
	else if (hap->config.sc_deb_cycles < 16)
		val = 1;
	else if (hap->config.sc_deb_cycles < 32)
		val = 2;
	else
		val = 3;
	rc = pm660_hap_update_bits(hap, PM660_HAP_SC_DEB_CFG,
				     PM660_HAP_SC_DEB_MASK, val);
	if (rc)
		return rc;

	rc = pm660_hap_update_bits(hap, PM660_HAP_CFG2,
				     PM660_HAP_RES_TYPE_MASK,
				     hap->config.wave_shape);
	if (rc)
		return rc;

	rc = pm660_hap_set_rate(hap, hap->config.play_rate_us);
	if (rc)
		return rc;

	return pm660_hap_set_brake(hap, hap->config.brake_en,
				   hap->config.brake);
}

static int pm660_hap_input_init(struct pm660_haptics *hap)
{
	struct input_dev *input;
	struct ff_device *ff;
	int rc;

	input = devm_input_allocate_device(hap->dev);
	if (!input)
		return -ENOMEM;

	input->name = "qti-haptics";
	input->id.bustype = BUS_HOST;
	input_set_drvdata(input, hap);
	hap->input = input;

	input_set_capability(input, EV_FF, FF_CONSTANT);
	/* Fixed-drive ERM and boards that opt out must not advertise FF_GAIN. */
	if (!hap->config.disable_ff_gain)
		input_set_capability(input, EV_FF, FF_GAIN);
	if (hap->effects_count) {
		input_set_capability(input, EV_FF, FF_PERIODIC);
		input_set_capability(input, EV_FF, FF_CUSTOM);
	}

	rc = input_ff_create(input, PM660_HAP_MAX_EFFECTS);
	if (rc)
		return rc;

	ff = input->ff;
	ff->upload = pm660_hap_upload_effect;
	ff->playback = pm660_hap_playback;
	ff->erase = pm660_hap_erase;
	if (!hap->config.disable_ff_gain)
		ff->set_gain = pm660_hap_set_gain;

	rc = input_register_device(input);
	if (rc) {
		input_ff_destroy(input);
		return rc;
	}

	return 0;
}

static void pm660_hap_quiesce(struct pm660_haptics *hap)
{
	cancel_work_sync(&hap->event_work);
	hrtimer_cancel(&hap->stop_timer);
	cancel_work_sync(&hap->stop_work);
	hrtimer_cancel(&hap->stop_timer);
	cancel_delayed_work_sync(&hap->auto_res_work);

	mutex_lock(&hap->lock);
	pm660_hap_stop_locked(hap);
	pm660_hap_set_module(hap, false);
	pm660_hap_disable_supply(hap);
	mutex_unlock(&hap->lock);
}

static int pm660_hap_probe(struct platform_device *pdev)
{
	struct pm660_haptics *hap;
	int rc;

	hap = devm_kzalloc(&pdev->dev, sizeof(*hap), GFP_KERNEL);
	if (!hap)
		return -ENOMEM;

	hap->dev = &pdev->dev;
	hap->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!hap->regmap)
		return -ENODEV;

	hap->gain = 0x7fff;
	hap->pending_gain = 0x7fff;
	hap->active_slot = -1;
	hap->pending_effect = -1;
	mutex_init(&hap->lock);
	spin_lock_init(&hap->event_lock);
	INIT_WORK(&hap->event_work, pm660_hap_event_work);
	INIT_WORK(&hap->stop_work, pm660_hap_stop_work);
	INIT_DELAYED_WORK(&hap->auto_res_work, pm660_hap_auto_res_work);
	hrtimer_init(&hap->stop_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	hap->stop_timer.function = pm660_hap_stop_timer;
	platform_set_drvdata(pdev, hap);

	rc = pm660_hap_parse_dt(hap, pdev);
	if (rc) {
		dev_err(&pdev->dev, "failed to parse DT: %d\n", rc);
		return rc;
	}

	/* The constant short-effect buffer is fixed-size and owned by the chip. */
	hap->constant.pattern = devm_kcalloc(&pdev->dev, PM660_HAP_WF_BUFFER_LEN,
					     sizeof(u8), GFP_KERNEL);
	if (!hap->constant.pattern)
		return -ENOMEM;

	rc = pm660_hap_hw_init(hap);
	if (rc) {
		dev_err(&pdev->dev, "hardware initialization failed: %d\n", rc);
		return rc;
	}
	pm660_hap_dump_state(hap, "probe");

	rc = devm_request_threaded_irq(&pdev->dev, hap->play_irq, NULL,
				       pm660_hap_play_irq_thread, IRQF_ONESHOT,
				       "pm660-haptics-play", hap);
	if (rc)
		return rc;
	disable_irq(hap->play_irq);
	hap->play_irq_enabled = false;

	rc = devm_request_threaded_irq(&pdev->dev, hap->sc_irq, NULL,
				       pm660_hap_sc_irq_thread, IRQF_ONESHOT,
				       "pm660-haptics-sc", hap);
	if (rc)
		return rc;

	rc = pm660_hap_input_init(hap);
	if (rc)
		return rc;

	dev_info(&pdev->dev, "PM660 haptics ready (%s, %u mV, %u mA)\n",
		 hap->config.actuator == PM660_HAP_LRA ? "LRA" : "ERM",
		 hap->config.vmax_mv, hap->config.ilim_ma);
	if (hap->config.actuator == PM660_HAP_LRA) {
		static const char * const mode_name[] = {
			"auto", "direct", "buffer",
		};

		dev_info(&pdev->dev,
			 "LRA policy: constants=%s rate=%u us high-z=%u cal=%u variable-rate=%u effect-vmax-cap=%u mV\n",
			 mode_name[hap->config.lra_constant_mode],
			 hap->config.play_rate_us, hap->config.lra_high_z,
			 hap->config.lra_res_cal_period,
			 hap->config.lra_allow_variable_play_rate,
			 hap->config.max_effect_vmax_mv);
	}

	return 0;
}

static int pm660_hap_remove(struct platform_device *pdev)
{
	struct pm660_haptics *hap = platform_get_drvdata(pdev);

	mutex_lock(&hap->lock);
	hap->removing = true;
	mutex_unlock(&hap->lock);

	pm660_hap_quiesce(hap);
	input_ff_destroy(hap->input);

	return 0;
}

static void pm660_hap_shutdown(struct platform_device *pdev)
{
	struct pm660_haptics *hap = platform_get_drvdata(pdev);

	pm660_hap_quiesce(hap);
}

#ifdef CONFIG_PM_SLEEP
static int pm660_hap_suspend(struct device *dev)
{
	struct pm660_haptics *hap = dev_get_drvdata(dev);

	pm660_hap_quiesce(hap);
	return 0;
}

static const struct dev_pm_ops pm660_hap_pm_ops = {
	.suspend = pm660_hap_suspend,
};
#define PM660_HAP_PM_OPS (&pm660_hap_pm_ops)
#else
#define PM660_HAP_PM_OPS NULL
#endif

static const struct of_device_id pm660_hap_of_match[] = {
	{ .compatible = "qcom,pm660-haptics" },
	{ .compatible = "qcom,qpnp-haptics" },
	{ .compatible = "qcom,qpnp-haptic" },
	{ }
};
MODULE_DEVICE_TABLE(of, pm660_hap_of_match);

static struct platform_driver pm660_hap_driver = {
	.probe = pm660_hap_probe,
	.remove = pm660_hap_remove,
	.shutdown = pm660_hap_shutdown,
	.driver = {
		.name = "pm660-haptics",
		.of_match_table = pm660_hap_of_match,
		.pm = PM660_HAP_PM_OPS,
	},
};
module_platform_driver(pm660_hap_driver);

MODULE_DESCRIPTION("Qualcomm PM660 input force-feedback haptics driver");
MODULE_LICENSE("GPL v2");
