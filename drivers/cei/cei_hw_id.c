#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/proc_fs.h>
#include <linux/regulator/consumer.h>
#include <linux/seq_file.h>
#include <linux/string.h>

#include <linux/cei_hw_id.h>

#define CEI_FP_POWER_UV		3300000
#define CEI_FP_LOAD_UA		6000
#define CEI_FP_SETTLE_US_MIN	100000
#define CEI_FP_SETTLE_US_MAX	110000

static char ceiprojectname[HARDWARE_INFO_COMMANDLINE_LENGTH];
static char ceiphasename[HARDWARE_INFO_COMMANDLINE_LENGTH];
static char ceiskuname[HARDWARE_INFO_COMMANDLINE_LENGTH];
static char ceisimslotname[HARDWARE_INFO_COMMANDLINE_LENGTH];
static char ceimbname[HARDWARE_INFO_COMMANDLINE_LENGTH];
static char ceifpname[HARDWARE_INFO_COMMANDLINE_LENGTH];
static char ceiandroidbootmode[HARDWARE_INFO_COMMANDLINE_LENGTH];

static const char * const cei_phase_name[] = {
	"PDP",
	"DP",
	"SP",
	"AP1",
	"AP2",
	"TP",
	"PQ",
	"MP",
	"PHASE_NAME_INVALID",
};

static const char * const cei_simslot_name[] = {
	"ss",
	"dsds",
};

enum cei_info_id {
	CEI_INFO_PHASE,
	CEI_INFO_PROJECT,
	CEI_INFO_SKU,
	CEI_INFO_SIMSLOT,
	CEI_INFO_MAINBOARD,
	CEI_INFO_FP,
};

struct cei_proc_desc {
	const char *name;
	umode_t mode;
	enum cei_info_id id;
	struct proc_dir_entry *entry;
};

struct cei_hw_data {
	struct device *dev;
	struct gpio_desc *fp_detect;
	struct regulator *vdd;
};

static const char *cei_info_value(enum cei_info_id id)
{
	switch (id) {
	case CEI_INFO_PHASE:
		return ceiphasename;
	case CEI_INFO_PROJECT:
		return ceiprojectname;
	case CEI_INFO_SKU:
		return ceiskuname;
	case CEI_INFO_SIMSLOT:
		return ceisimslotname;
	case CEI_INFO_MAINBOARD:
		return ceimbname;
	case CEI_INFO_FP:
#if defined(CONFIG_MACH_SONY_KIRIN) || \
    defined(CONFIG_MACH_SONY_KIRIN_DSDS) || \
    defined(CONFIG_MACH_SONY_MERMAID) || \
    defined(CONFIG_MACH_SONY_MERMAID_DSDS)
		return "et516";
#else
		return ceifpname;
#endif
	default:
		return "";
	}
}

static int cei_info_show(struct seq_file *m, void *unused)
{
	const struct cei_proc_desc *desc = m->private;
	const char *value;

	value = cei_info_value(desc->id);
	seq_printf(m, "%s\n", value && *value ? value : "NULL");
	return 0;
}

static int cei_info_open(struct inode *inode, struct file *file)
{
	return single_open(file, cei_info_show, PDE_DATA(inode));
}

static const struct file_operations cei_info_fops = {
	.owner = THIS_MODULE,
	.open = cei_info_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static struct cei_proc_desc cei_proc_nodes[] = {
	{ "cei_phase_id",     0444, CEI_INFO_PHASE,     NULL },
	{ "cei_project_id",   0440, CEI_INFO_PROJECT,   NULL },
	{ "cei_sku_id",       0440, CEI_INFO_SKU,       NULL },
	{ "cei_simslot_id",   0440, CEI_INFO_SIMSLOT,   NULL },
	{ "cei_mainboard_id", 0444, CEI_INFO_MAINBOARD, NULL },
	{ "cei_fp_id",        0440, CEI_INFO_FP,        NULL },
};

static int cei_proc_init(void)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(cei_proc_nodes); i++) {
		struct cei_proc_desc *desc = &cei_proc_nodes[i];

		desc->entry = proc_create_data(desc->name, desc->mode, NULL,
					       &cei_info_fops, desc);
		if (!desc->entry)
			goto err_remove;
	}

	return 0;

err_remove:
	while (--i >= 0) {
		remove_proc_entry(cei_proc_nodes[i].name, NULL);
		cei_proc_nodes[i].entry = NULL;
	}
	return -ENOMEM;
}

static void cei_proc_exit(void)
{
	int i;

	for (i = ARRAY_SIZE(cei_proc_nodes) - 1; i >= 0; i--) {
		if (!cei_proc_nodes[i].entry)
			continue;
		remove_proc_entry(cei_proc_nodes[i].name, NULL);
		cei_proc_nodes[i].entry = NULL;
	}
}

static int __init cei_copy_cmdline(char *dst, size_t dst_size, const char *src)
{
	if (!src)
		return 0;

	strscpy(dst, src, dst_size);
	return 1;
}

static int __init __maybe_unused cei_phase_id_from_cmdline(char *str)
{
	return cei_copy_cmdline(ceiphasename, sizeof(ceiphasename), str);
}
__setup("cei_phase_id=", cei_phase_id_from_cmdline);

static int __init __maybe_unused cei_project_id_from_cmdline(char *str)
{
	return cei_copy_cmdline(ceiprojectname, sizeof(ceiprojectname), str);
}
__setup("cei_project_id=", cei_project_id_from_cmdline);

static int __init __maybe_unused cei_sku_id_from_cmdline(char *str)
{
	return cei_copy_cmdline(ceiskuname, sizeof(ceiskuname), str);
}
__setup("cei_sku_id=", cei_sku_id_from_cmdline);

static int __init __maybe_unused cei_simslot_id_from_cmdline(char *str)
{
	return cei_copy_cmdline(ceisimslotname, sizeof(ceisimslotname), str);
}
__setup("cei_simslot_id=", cei_simslot_id_from_cmdline);

static int __init __maybe_unused cei_mb_id_from_cmdline(char *str)
{
	return cei_copy_cmdline(ceimbname, sizeof(ceimbname), str);
}
__setup("cei_mainboard_id=", cei_mb_id_from_cmdline);

static int __init __maybe_unused cei_android_boot_mode_from_cmdline(char *str)
{
	return cei_copy_cmdline(ceiandroidbootmode,
				sizeof(ceiandroidbootmode), str);
}
__setup("androidboot.mode=", cei_android_boot_mode_from_cmdline);

char *get_cei_phase_id(void)
{
	return ceiphasename;
}
EXPORT_SYMBOL(get_cei_phase_id);

char *get_cei_project_id(void)
{
	return ceiprojectname;
}
EXPORT_SYMBOL(get_cei_project_id);

char *get_cei_sku_id(void)
{
	return ceiskuname;
}
EXPORT_SYMBOL(get_cei_sku_id);

char *get_cei_simslot_id(void)
{
	return ceisimslotname;
}
EXPORT_SYMBOL(get_cei_simslot_id);

char *get_cei_mb_id(void)
{
	return ceimbname;
}
EXPORT_SYMBOL(get_cei_mb_id);

char *get_cei_fp_id(void)
{
	return (char *)cei_info_value(CEI_INFO_FP);
}
EXPORT_SYMBOL(get_cei_fp_id);

char *get_cei_android_boot_mode(void)
{
	return ceiandroidbootmode;
}
EXPORT_SYMBOL(get_cei_android_boot_mode);

static int cei_name_index(const char *name, const char * const *table,
			  size_t count)
{
	int i;

	if (!name || !*name)
		return -EINVAL;

	for (i = 0; i < count; i++) {
		if (!strcmp(name, table[i]))
			return i;
	}

	return -EINVAL;
}

int get_phase_name_index(char *name)
{
	return cei_name_index(name, cei_phase_name, ARRAY_SIZE(cei_phase_name));
}
EXPORT_SYMBOL(get_phase_name_index);

int get_simslot_name_index(char *name)
{
	return cei_name_index(name, cei_simslot_name,
			      ARRAY_SIZE(cei_simslot_name));
}
EXPORT_SYMBOL(get_simslot_name_index);

static int cei_regulator_enable(struct cei_hw_data *data)
{
	int ret;

	if (!data->vdd)
		return 0;

	if (regulator_count_voltages(data->vdd) > 0) {
		ret = regulator_set_voltage(data->vdd,
					    CEI_FP_POWER_UV,
					    CEI_FP_POWER_UV);
		if (ret)
			return ret;
	}

	ret = regulator_set_load(data->vdd, CEI_FP_LOAD_UA);
	if (ret < 0)
		dev_dbg(data->dev, "unable to set fingerprint detect load: %d\n", ret);

	ret = regulator_enable(data->vdd);
	if (ret)
		regulator_set_load(data->vdd, 0);
	return ret;
}

static int cei_detect_fp_module(struct cei_hw_data *data)
{
	int value;
	int ret;

	ret = cei_regulator_enable(data);
	if (ret)
		return ret;

	usleep_range(CEI_FP_SETTLE_US_MIN, CEI_FP_SETTLE_US_MAX);
	value = gpiod_get_value_cansleep(data->fp_detect);

	if (data->vdd) {
		int disable_ret = regulator_disable(data->vdd);

		if (disable_ret && !ret)
			ret = disable_ret;
		regulator_set_load(data->vdd, 0);
	}

	if (value < 0)
		return value;
	if (ret)
		return ret;

	strscpy(ceifpname, value ? "fpc1035" : "et516",
		sizeof(ceifpname));
	dev_info(data->dev, "fingerprint module: %s\n", ceifpname);
	return 0;
}

static int ceihwid_probe(struct platform_device *pdev)
{
	struct cei_hw_data *data;
	int ret;

	data = devm_kzalloc(&pdev->dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->dev = &pdev->dev;
	data->fp_detect = devm_gpiod_get(&pdev->dev, "fp-detect", GPIOD_IN);
	if (IS_ERR(data->fp_detect))
		return PTR_ERR(data->fp_detect);

	data->vdd = devm_regulator_get_optional(&pdev->dev, "vdd");
	if (IS_ERR(data->vdd)) {
		ret = PTR_ERR(data->vdd);
		if (ret == -ENODEV)
			data->vdd = NULL;
		else
			return ret;
	}

	return cei_detect_fp_module(data);
}

static const struct of_device_id ceihwid_match_table[] = {
	{ .compatible = "ceihwid" },
	{ }
};
MODULE_DEVICE_TABLE(of, ceihwid_match_table);

static struct platform_driver ceihwid_driver = {
	.probe = ceihwid_probe,
	.driver = {
		.name = "ceihwid",
		.of_match_table = ceihwid_match_table,
	},
};

static int __init cei_hw_id_init(void)
{
	int ret;

	ret = platform_driver_register(&ceihwid_driver);
	if (ret)
		return ret;

	ret = cei_proc_init();
	if (ret) {
		platform_driver_unregister(&ceihwid_driver);
		return ret;
	}

	return 0;
}

static void __exit cei_hw_id_exit(void)
{
	cei_proc_exit();
	platform_driver_unregister(&ceihwid_driver);
}

subsys_initcall(cei_hw_id_init);
module_exit(cei_hw_id_exit);
