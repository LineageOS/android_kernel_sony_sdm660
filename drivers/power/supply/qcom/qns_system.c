// SPDX-License-Identifier: GPL-2.0
/*
 * Qnovo QNS userspace wrapper
 *
 * Modernized for the Sony Nile/Ganges SDM660 Linux 4.19 baseline.
 * Existing /sys/class/qns/ attribute names and units are preserved.
 */

#define pr_fmt(fmt) "qns: " fmt

#include <linux/alarmtimer.h>
#include <linux/device.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>

#define QNS_BATTERY_PSY                 "battery"
#define QNS_BMS_PSY                     "bms"
#define QNS_READ_CURRENT_SIGN           (-1)
#define QNS_CHARGE_CURRENT_PROP         POWER_SUPPLY_PROP_MAX_CHARGE_CURRENT

/* Legacy userspace command values for the alarm attribute. */
enum qns_alarm_command {
	QNS_CHARGE_WAKELOCK = -4,
	QNS_CHARGE_WAKELOCK_RELEASE = -3,
	QNS_HANDLED = -2,
	QNS_CANCEL = -1,
	QNS_IMMEDIATE = 0,
};

struct qns_state {
	struct alarm alarm;
	struct wakeup_source *alarm_ws;
	struct wakeup_source *charge_ws;
	struct mutex lock;
	atomic_t alarm_value;
	atomic_t options;
};

static struct qns_state qns;

static struct power_supply *qns_get_supply(const char *name)
{
	return power_supply_get_by_name(name);
}

static int qns_get_int_property(const char *supply_name,
				enum power_supply_property property,
				int *value)
{
	struct power_supply *psy;
	union power_supply_propval prop = { 0 };
	int ret;

	psy = qns_get_supply(supply_name);
	if (!psy)
		return -ENODEV;

	ret = power_supply_get_property(psy, property, &prop);
	power_supply_put(psy);
	if (ret)
		return ret;

	*value = prop.intval;
	return 0;
}

static int qns_set_charge_current_ma(int current_ma)
{
	struct power_supply *psy;
	union power_supply_propval prop;
	int ret;

	if (current_ma <= 0)
		return -EINVAL;
	if (current_ma > INT_MAX / 1000)
		return -ERANGE;

	psy = qns_get_supply(QNS_BATTERY_PSY);
	if (!psy)
		return -ENODEV;

	prop.intval = current_ma * 1000;
	ret = power_supply_set_property(psy, QNS_CHARGE_CURRENT_PROP, &prop);
	power_supply_put(psy);

	return ret;
}

static bool qns_is_charging(void)
{
	int status;

	if (qns_get_int_property(QNS_BATTERY_PSY,
				 POWER_SUPPLY_PROP_STATUS, &status))
		return false;

	return status == POWER_SUPPLY_STATUS_CHARGING;
}

static ssize_t qns_charging_state_show(struct class *class,
				       struct class_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", qns_is_charging() ? 1 : 0);
}

static ssize_t qns_current_now_show(struct class *class,
				    struct class_attribute *attr, char *buf)
{
	int current_ua;

	if (qns_get_int_property(QNS_BATTERY_PSY,
				 POWER_SUPPLY_PROP_CURRENT_NOW, &current_ua))
		current_ua = 0;

	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 QNS_READ_CURRENT_SIGN * (current_ua / 1000));
}

static ssize_t qns_voltage_show(struct class *class,
				struct class_attribute *attr, char *buf)
{
	int voltage_uv;

	/* The old wrapper used 4000 mV as its no-battery fallback. */
	if (qns_get_int_property(QNS_BATTERY_PSY,
				 POWER_SUPPLY_PROP_VOLTAGE_NOW, &voltage_uv))
		return scnprintf(buf, PAGE_SIZE, "4000\n");

	return scnprintf(buf, PAGE_SIZE, "%d\n", voltage_uv / 1000);
}

static ssize_t qns_temp_show(struct class *class,
			     struct class_attribute *attr, char *buf)
{
	int temp;

	/* POWER_SUPPLY_PROP_TEMP is already expressed in tenths of a degree C. */
	if (qns_get_int_property(QNS_BATTERY_PSY,
				 POWER_SUPPLY_PROP_TEMP, &temp))
		temp = 250;

	return scnprintf(buf, PAGE_SIZE, "%d\n", temp);
}

static ssize_t qns_fcc_show(struct class *class,
			    struct class_attribute *attr, char *buf)
{
	int full_uah;

	if (qns_get_int_property(QNS_BATTERY_PSY,
				 POWER_SUPPLY_PROP_CHARGE_FULL, &full_uah))
		full_uah = 0;

	return scnprintf(buf, PAGE_SIZE, "%d\n", full_uah / 1000);
}

static ssize_t qns_design_show(struct class *class,
			       struct class_attribute *attr, char *buf)
{
	int design_uah;

	if (qns_get_int_property(QNS_BATTERY_PSY,
				 POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN, &design_uah))
		design_uah = 0;

	return scnprintf(buf, PAGE_SIZE, "%d\n", design_uah / 1000);
}

static ssize_t qns_soc_show(struct class *class,
			    struct class_attribute *attr, char *buf)
{
	int soc;

	if (qns_get_int_property(QNS_BATTERY_PSY,
				 POWER_SUPPLY_PROP_CAPACITY, &soc))
		soc = 50;

	return scnprintf(buf, PAGE_SIZE, "%d\n", soc);
}

static ssize_t qns_battery_type_show(struct class *class,
				     struct class_attribute *attr, char *buf)
{
	struct power_supply *psy;
	union power_supply_propval prop = { 0 };
	ssize_t len;
	int ret;

	psy = qns_get_supply(QNS_BMS_PSY);
	if (!psy)
		return scnprintf(buf, PAGE_SIZE, "Unknown\n");

	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_BATTERY_TYPE,
					&prop);
	if (ret || !prop.strval)
		len = scnprintf(buf, PAGE_SIZE, "Unknown\n");
	else
		len = scnprintf(buf, PAGE_SIZE, "%s\n", prop.strval);

	power_supply_put(psy);
	return len;
}

static ssize_t qns_charge_current_store(struct class *class,
					struct class_attribute *attr,
					const char *buf, size_t count)
{
	int current_ma;
	int ret;

	ret = kstrtoint(buf, 10, &current_ma);
	if (ret)
		return ret;

	ret = qns_set_charge_current_ma(current_ma);
	if (ret)
		return ret;

	return count;
}

static ssize_t qns_charge_voltage_store(struct class *class,
					struct class_attribute *attr,
					const char *buf, size_t count)
{
	int voltage_mv;
	int ret;

	ret = kstrtoint(buf, 10, &voltage_mv);
	if (ret)
		return ret;
	if (voltage_mv <= 0)
		return -EINVAL;

	/*
	 * Preserve the behavior of the shipped driver: charge_voltage exists
	 * in the ABI but the actual property write was compiled out (#if 0).
	 * Enabling it here would silently change charging policy.
	 */
	return count;
}

static enum alarmtimer_restart qns_alarm_handler(struct alarm *alarm, ktime_t now)
{
	if (qns.alarm_ws)
		__pm_stay_awake(qns.alarm_ws);

	atomic_set(&qns.alarm_value, 1);
	return ALARMTIMER_NORESTART;
}

static ssize_t qns_alarm_show(struct class *class,
			      struct class_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 atomic_read(&qns.alarm_value));
}

static ssize_t qns_alarm_store(struct class *class,
			       struct class_attribute *attr,
			       const char *buf, size_t count)
{
	ktime_t delay;
	int command;
	int ret;

	ret = kstrtoint(buf, 10, &command);
	if (ret)
		return ret;

	mutex_lock(&qns.lock);

	switch (command) {
	case QNS_CHARGE_WAKELOCK:
		if (qns.charge_ws)
			__pm_stay_awake(qns.charge_ws);
		break;

	case QNS_CHARGE_WAKELOCK_RELEASE:
		if (qns.charge_ws)
			__pm_relax(qns.charge_ws);
		break;

	case QNS_HANDLED:
		if (qns.alarm_ws)
			__pm_relax(qns.alarm_ws);
		atomic_set(&qns.alarm_value, 0);
		break;

	case QNS_CANCEL:
		alarm_cancel(&qns.alarm);
		if (qns.alarm_ws)
			__pm_relax(qns.alarm_ws);
		atomic_set(&qns.alarm_value, 0);
		break;

	case QNS_IMMEDIATE:
		if (qns.alarm_ws)
			__pm_stay_awake(qns.alarm_ws);
		break;

	default:
		if (command < 0) {
			ret = -EINVAL;
			goto out;
		}

		/* Positive values are relative alarm delays in seconds. */
		alarm_cancel(&qns.alarm);
		delay = ktime_set(command, 0);
		alarm_start_relative(&qns.alarm, delay);
		if (qns.alarm_ws)
			__pm_relax(qns.alarm_ws);
		atomic_set(&qns.alarm_value, 0);
		break;
	}

	ret = count;
out:
	mutex_unlock(&qns.lock);
	return ret;
}

static ssize_t qns_options_show(struct class *class,
				struct class_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", atomic_read(&qns.options));
}

static ssize_t qns_options_store(struct class *class,
				 struct class_attribute *attr,
				 const char *buf, size_t count)
{
	int options;
	int ret;

	ret = kstrtoint(buf, 10, &options);
	if (ret)
		return ret;
	if (options < 0)
		return -EINVAL;

	atomic_set(&qns.options, options);
	return count;
}

static struct class_attribute qns_attrs[] = {
	__ATTR(charging_state, 0444, qns_charging_state_show, NULL),
	__ATTR(current_now, 0444, qns_current_now_show, NULL),
	__ATTR(voltage, 0444, qns_voltage_show, NULL),
	__ATTR(temp, 0444, qns_temp_show, NULL),
	__ATTR(fcc, 0444, qns_fcc_show, NULL),
	__ATTR(design, 0444, qns_design_show, NULL),
	__ATTR(soc, 0444, qns_soc_show, NULL),
	__ATTR(battery_type, 0444, qns_battery_type_show, NULL),
	__ATTR(charge_current, 0200, NULL, qns_charge_current_store),
	__ATTR(charge_voltage, 0200, NULL, qns_charge_voltage_store),
	__ATTR(alarm, 0644, qns_alarm_show, qns_alarm_store),
	__ATTR(options, 0644, qns_options_show, qns_options_store),
	__ATTR_NULL,
};

static struct attribute *qns_class_attrs[] = {
	&qns_attrs[0].attr,
	&qns_attrs[1].attr,
	&qns_attrs[2].attr,
	&qns_attrs[3].attr,
	&qns_attrs[4].attr,
	&qns_attrs[5].attr,
	&qns_attrs[6].attr,
	&qns_attrs[7].attr,
	&qns_attrs[8].attr,
	&qns_attrs[9].attr,
	&qns_attrs[10].attr,
	&qns_attrs[11].attr,
	NULL,
};

static const struct attribute_group qns_class_group = {
	.attrs = qns_class_attrs,
};

static const struct attribute_group *qns_class_groups[] = {
	&qns_class_group,
	NULL,
};

static struct class qns_class = {
	.name = "qns",
	.owner = THIS_MODULE,
	.class_groups = qns_class_groups,
};

static int __init qnovo_qns_init(void)
{
	int ret;

	mutex_init(&qns.lock);
	atomic_set(&qns.alarm_value, 0);
	atomic_set(&qns.options, -1);
	alarm_init(&qns.alarm, ALARM_REALTIME, qns_alarm_handler);

	qns.alarm_ws = wakeup_source_register(NULL, "QnovoQNS-alarm");
	qns.charge_ws = wakeup_source_register(NULL, "QnovoQNS-charge");

	if (IS_ENABLED(CONFIG_PM_SLEEP) && (!qns.alarm_ws || !qns.charge_ws)) {
		ret = -ENOMEM;
		goto err_wakeup;
	}

	ret = class_register(&qns_class);
	if (ret)
		goto err_wakeup;

	return 0;

err_wakeup:
	if (qns.charge_ws) {
		wakeup_source_unregister(qns.charge_ws);
		qns.charge_ws = NULL;
	}
	if (qns.alarm_ws) {
		wakeup_source_unregister(qns.alarm_ws);
		qns.alarm_ws = NULL;
	}
	mutex_destroy(&qns.lock);
	return ret;
}

static void __exit qnovo_qns_exit(void)
{
	class_unregister(&qns_class);

	mutex_lock(&qns.lock);
	alarm_cancel(&qns.alarm);
	if (qns.alarm_ws)
		__pm_relax(qns.alarm_ws);
	if (qns.charge_ws)
		__pm_relax(qns.charge_ws);
	mutex_unlock(&qns.lock);

	if (qns.charge_ws)
		wakeup_source_unregister(qns.charge_ws);
	if (qns.alarm_ws)
		wakeup_source_unregister(qns.alarm_ws);

	mutex_destroy(&qns.lock);
}

module_init(qnovo_qns_init);
module_exit(qnovo_qns_exit);

MODULE_AUTHOR("Miro Zmrzli <miro@qnovocorp.com>");
MODULE_DESCRIPTION("Qnovo QNS system wrapper");
MODULE_LICENSE("GPL v2");
MODULE_ALIAS("QNS");
