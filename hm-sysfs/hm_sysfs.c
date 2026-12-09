/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2026 ranxuefeng2022
 *
 * hm_sysfs.c - hm 框架的用户态接口层(产线工程口 / 调试口)
 *
 * 定位: 唯一对外开 sysfs 节点的模块。经 psy / votable 伸手到各
 * 功能模块(hm-charger/hm-battery/engine/cms/fchg), 不引任何功能
 * 模块符号——与框架"跨模块零符号引用"的哲学一致。功能模块不为
 * "被产测/调试读"单独开属性口, 接口代码集中在此。
 *
 * 节点挂 "/sys/class/power_supply/hm_factory/":
 *   force_ichg      (rw: mA, -1 释放)
 *   force_icl       (rw: mA, -1 释放)
 *   force_fv        (rw: mV, -1 释放)
 *   force_charge    (rw: 0 关充, 1/-1 开充)
 *   force_protocol  (rw: 0=5V, 1=HVDCP, 2=PPS)
 *   dump            (ro: 全量状态)
 *
 * 后续新接口节点(引擎状态/算法状态/CMS 表命中行等)统一加在此,
 * 不动功能模块。
 */
#define HM_LOG_TAG "HMCHG_SYSFS:"

#include "hm_log.h"
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>

#include "hm_psy.h"
#include "voter.h"
#include "hm_netlink.h"

/* ---- 跨模块句柄(惰性获取) ---- */
struct hm_sysfs_chip {
	struct device		*dev;
	struct power_supply	*psy;		/* 本模块注册的 hm_factory */

	/* 功能模块 psy(经名字注册表查找) */
	struct power_supply	*usb_psy;	/* hm-charger */
	struct power_supply	*bat_psy;	/* hm-battery */

	/* votable 不自持指针: 集中缓存在 voter.c, 经 hm_vot()/
	 * hm_vot_vote()/hm_vot_effective() 按 index 访问 */
};

/* ---- 工具: 惰性取 psy(公共封装 hm_psy_get_by_name: 首次成功后
 * 永期持有, 不 put——与框架其余模块同语义。此前本模块自养过一份
 * "remove 时 put"的变体, 同一模式两套生命周期规则, 收编统一)。
 * votable 不取指针, 直接走 hm_vot() ---- */
static struct power_supply *sf_usb_psy(struct hm_sysfs_chip *chip)
{
	if (hm_psy_get_by_name(&chip->usb_psy, HM_PSY_USB))
		return NULL;
	return chip->usb_psy;
}

static struct power_supply *sf_bat_psy(struct hm_sysfs_chip *chip)
{
	if (hm_psy_get_by_name(&chip->bat_psy, HM_PSY_BATTERY))
		return NULL;
	return chip->bat_psy;
}

/* psy 便捷读统一走 hm_psy.h 的 hm_psy_read_int/mv/ma(含单位换算
 * 与"失败保持旧值"语义), 本模块不再自养封装 */

/* ---- psy 占位(与 cms_psy 同款: 6.6 要求属性表非空) ---- */
static int sf_get_prop(struct power_supply *psy,
		enum power_supply_property psp,
		union power_supply_propval *val)
{
	return 0;		/* TYPE 占位由核心特例处理, 不到此 */
}

static const enum power_supply_property sf_psy_props[] = {
	POWER_SUPPLY_PROP_TYPE,
};

static const struct power_supply_desc sf_psy_desc = {
	.name		= "hm_factory",
	.type		= POWER_SUPPLY_TYPE_UNKNOWN,
	.properties	= sf_psy_props,
	.num_properties	= ARRAY_SIZE(sf_psy_props),
	.get_property	= sf_get_prop,
};

/* ---- FACTORY 票的对外读值: 未创建/从未投票统一 -1 ----
 * get_client_vote() 对从未投票的 client 回 -EINVAL(-22), 直接 %d
 * 打印会把 -22 漏给产线脚本——对外口径 -1 = 未强制(文档契约) */
static int sf_factory_vote_val(enum hm_vot_id id)
{
	struct votable *v = hm_vot(id);
	int val;

	if (!v)
		return -1;

	val = get_client_vote(v, HM_VOTER_FACTORY);
	return val == -EINVAL ? -1 : val;
}

/* ---- FACTORY 票的写入(与读值同款收编): val<0 = 释放, >=0 = 强制 ---- */
static ssize_t sf_factory_vote_store(enum hm_vot_id id,
		const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 0, &val))
		return -EINVAL;
	if (!hm_vot(id))
		return -ENODEV;

	if (val < 0)
		hm_vot_vote(id, HM_VOTER_FACTORY, false, 0);
	else
		hm_vot_vote(id, HM_VOTER_FACTORY, true, val);

	return count;
}

/* ================================================================ */
/* force_ichg: 强制充电电流(mA), -1 释放                             */
/* ================================================================ */
static ssize_t force_ichg_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	return sprintf(buf, "%d\n", sf_factory_vote_val(HM_VOT_ICHG));
}

static ssize_t force_ichg_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	return sf_factory_vote_store(HM_VOT_ICHG, buf, count);
}
static DEVICE_ATTR_RW(force_ichg);

/* ================================================================ */
/* force_icl: 强制输入限流(mA), -1 释放                              */
/* ================================================================ */
static ssize_t force_icl_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	return sprintf(buf, "%d\n", sf_factory_vote_val(HM_VOT_ICL));
}

static ssize_t force_icl_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	return sf_factory_vote_store(HM_VOT_ICL, buf, count);
}
static DEVICE_ATTR_RW(force_icl);

/* ================================================================ */
/* force_fv: 强制浮充电压(mV), -1 释放                               */
/* ================================================================ */
static ssize_t force_fv_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	return sprintf(buf, "%d\n", sf_factory_vote_val(HM_VOT_FV));
}

static ssize_t force_fv_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	return sf_factory_vote_store(HM_VOT_FV, buf, count);
}
static DEVICE_ATTR_RW(force_fv);

/* ================================================================ */
/* force_charge: 0=关充, 1/-1=开充(释放)                             */
/* ================================================================ */
static ssize_t force_charge_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct votable *chg_dis = hm_vot(HM_VOT_CHG_DISABLE);

	if (!chg_dis)
		return sprintf(buf, "-1\n");

	return sprintf(buf, "%d\n", is_client_vote_enabled(
				chg_dis, HM_VOTER_FACTORY) ? 0 : -1);
}

static ssize_t force_charge_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	int val;

	if (kstrtoint(buf, 0, &val))
		return -EINVAL;
	if (!hm_vot(HM_VOT_CHG_DISABLE))
		return -ENODEV;

	/* 0=关充(投票), 1/-1=开充(撤票) */
	hm_vot_vote(HM_VOT_CHG_DISABLE, HM_VOTER_FACTORY, val == 0, 0);

	return count;
}
static DEVICE_ATTR_RW(force_charge);

/* ================================================================ */
/* force_protocol: 0=5V, 1=HVDCP, 2=PPS(经 usb psy 转发)            */
/* ================================================================ */
static ssize_t force_protocol_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct hm_sysfs_chip *chip = dev_get_drvdata(dev);
	struct power_supply *usb = sf_usb_psy(chip);
	int type = -1;

	if (usb && !hm_psy_read_int(usb, HM_POWER_SUPPLY_PROP_CHG_TYPE,
				&type))
		return sprintf(buf, "%d\n", type);

	return sprintf(buf, "-1\n");
}

static ssize_t force_protocol_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct hm_sysfs_chip *chip = dev_get_drvdata(dev);
	struct power_supply *usb = sf_usb_psy(chip);
	int proto;

	if (kstrtoint(buf, 0, &proto))
		return -EINVAL;
	if (!usb)
		return -ENODEV;
	if (proto < 0 || proto > HM_CHG_PROTO_PPS)
		return -EINVAL;

	if (hm_psy_write_int(usb,
			HM_POWER_SUPPLY_PROP_PROTOCOL_SELECT, proto))
		hm_warn("factory: protocol %d select fail\n", proto);

	return count;
}
static DEVICE_ATTR_RW(force_protocol);

/* ================================================================ */
/* dump: 一键全量状态(只读)                                          */
/* ================================================================ */
static ssize_t dump_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct hm_sysfs_chip *chip = dev_get_drvdata(dev);
	struct power_supply *usb = sf_usb_psy(chip);
	struct power_supply *bat = sf_bat_psy(chip);
	int len = 0;
	int online = 0, type = 0, vbus = 0, ibus = 0;
	int status = 0, vbat = 0, ibat = 0, tbat = 0, soc = 0;

	/* usb psy 测量 */
	if (usb) {
		hm_psy_read_int(usb, POWER_SUPPLY_PROP_ONLINE, &online);
		hm_psy_read_int(usb, HM_POWER_SUPPLY_PROP_CHG_TYPE, &type);
		hm_psy_read_mv(usb, POWER_SUPPLY_PROP_VOLTAGE_NOW, &vbus);
		hm_psy_read_ma(usb, POWER_SUPPLY_PROP_CURRENT_NOW, &ibus);
	}

	/* battery psy 测量 */
	if (bat) {
		hm_psy_read_int(bat, POWER_SUPPLY_PROP_STATUS, &status);
		hm_psy_read_mv(bat, POWER_SUPPLY_PROP_VOLTAGE_NOW, &vbat);
		hm_psy_read_ma(bat, POWER_SUPPLY_PROP_CURRENT_NOW, &ibat);
		hm_psy_read_int(bat, POWER_SUPPLY_PROP_TEMP, &tbat);
		hm_psy_read_int(bat, POWER_SUPPLY_PROP_CAPACITY, &soc);
	}

	len += sprintf(buf + len, "online=%d type=%d status=%d\n",
			online, type, status);
	len += sprintf(buf + len, "vbus=%dmV ibus=%dmA vbat=%dmV ibat=%dmA tbat=%d soc=%d%%\n",
			vbus, ibus, vbat, ibat, tbat, soc);

	/* votable 仲裁结果 */
	{
		struct votable *ichg = hm_vot(HM_VOT_ICHG);
		struct votable *icl = hm_vot(HM_VOT_ICL);
		struct votable *fv = hm_vot(HM_VOT_FV);
		struct votable *chg_dis = hm_vot(HM_VOT_CHG_DISABLE);
		struct votable *chg_sus = hm_vot(HM_VOT_CHG_SUSPEND);

		if (ichg)
			len += sprintf(buf + len, "ichg=%dmA ",
					get_effective_result(ichg));
		else
			len += sprintf(buf + len, "ichg=N/A ");
		if (icl)
			len += sprintf(buf + len, "icl=%dmA ",
					get_effective_result(icl));
		else
			len += sprintf(buf + len, "icl=N/A ");
		if (fv)
			len += sprintf(buf + len, "fv=%dmV\n",
					get_effective_result(fv));
		else
			len += sprintf(buf + len, "fv=N/A\n");

		if (chg_dis)
			len += sprintf(buf + len, "chg_disable=%d ",
					get_effective_result(chg_dis));
		else
			len += sprintf(buf + len, "chg_disable=N/A ");
		if (chg_sus)
			len += sprintf(buf + len, "chg_suspend=%d\n",
					get_effective_result(chg_sus));
		else
			len += sprintf(buf + len, "chg_suspend=N/A\n");
	}

	return len;
}
static DEVICE_ATTR_RO(dump);

static struct attribute *sf_attrs[] = {
	&dev_attr_force_ichg.attr,
	&dev_attr_force_icl.attr,
	&dev_attr_force_fv.attr,
	&dev_attr_force_charge.attr,
	&dev_attr_force_protocol.attr,
	&dev_attr_dump.attr,
	NULL,
};
ATTRIBUTE_GROUPS(sf);

/* ================================================================ */
/* /proc 接口(标准 Android vendor 路径, HAL/ATP 工具按路径访问)      */
/* ================================================================ */

/* ---- 充电协议名映射(CHG_TYPE 数值 → 字符串): 中央映射表
 * hm_type_rows(hm_psy.h)的 name 列, 本模块不再自抄一份 switch ---- */

/* ---- /proc/Charge/Ibat_Limit: rw, 电池充电电流限制(mA) ---- */
static int proc_ibat_limit_show(struct seq_file *s, void *v)
{
	struct votable *ichg = hm_vot(HM_VOT_ICHG);

	if (!ichg)
		seq_printf(s, "0\n");
	else
		seq_printf(s, "%d\n", get_effective_result(ichg));
	return 0;
}

static int proc_ibat_limit_open(struct inode *inode, struct file *file)
{
	return single_open(file, proc_ibat_limit_show, pde_data(inode));
}

static ssize_t proc_ibat_limit_write(struct file *file,
		const char __user *buf, size_t count, loff_t *ppos)
{
	int val;

	if (kstrtoint_from_user(buf, count, 0, &val))
		return -EINVAL;
	if (!hm_vot(HM_VOT_ICHG))
		return -ENODEV;

	if (val < 0)
		hm_vot_vote(HM_VOT_ICHG, HM_VOTER_FACTORY, false, 0);
	else
		hm_vot_vote(HM_VOT_ICHG, HM_VOTER_FACTORY, true, val);

	return count;
}

static const struct proc_ops proc_ibat_limit_ops = {
	.proc_open	= proc_ibat_limit_open,
	.proc_read	= seq_read,
	.proc_write	= proc_ibat_limit_write,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

/* ---- /proc/Charge/Vbus: ro, 当前充电电压(mV) ---- */
static int proc_vbus_show(struct seq_file *s, void *v)
{
	struct hm_sysfs_chip *chip = s->private;
	struct power_supply *usb = sf_usb_psy(chip);
	int val = 0;

	if (usb)
		hm_psy_read_int(usb, POWER_SUPPLY_PROP_VOLTAGE_NOW, &val);
	seq_printf(s, "%d\n", val / 1000);
	return 0;
}

static int proc_vbus_open(struct inode *inode, struct file *file)
{
	return single_open(file, proc_vbus_show, pde_data(inode));
}

static const struct proc_ops proc_vbus_ops = {
	.proc_open	= proc_vbus_open,
	.proc_read	= seq_read,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

/* ---- /proc/Battery/Ibat: ro, 当前充电电流(mA) ---- */
static int proc_ibat_show(struct seq_file *s, void *v)
{
	struct hm_sysfs_chip *chip = s->private;
	struct power_supply *bat = sf_bat_psy(chip);
	int val = 0;

	if (bat)
		hm_psy_read_int(bat, POWER_SUPPLY_PROP_CURRENT_NOW, &val);
	seq_printf(s, "%d\n", val / 1000);
	return 0;
}

static int proc_ibat_open(struct inode *inode, struct file *file)
{
	return single_open(file, proc_ibat_show, pde_data(inode));
}

static const struct proc_ops proc_ibat_ops = {
	.proc_open	= proc_ibat_open,
	.proc_read	= seq_read,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

/* ---- /proc/Charge/charge_type: ro, 充电协议名 ---- */
static int proc_chg_type_show(struct seq_file *s, void *v)
{
	struct hm_sysfs_chip *chip = s->private;
	struct power_supply *usb = sf_usb_psy(chip);
	int val = 0;

	if (usb)
		hm_psy_read_int(usb, HM_POWER_SUPPLY_PROP_CHG_TYPE, &val);
	seq_printf(s, "%s\n", hm_type_row_lookup(val)->name);
	return 0;
}

static int proc_chg_type_open(struct inode *inode, struct file *file)
{
	return single_open(file, proc_chg_type_show, pde_data(inode));
}

static const struct proc_ops proc_chg_type_ops = {
	.proc_open	= proc_chg_type_open,
	.proc_read	= seq_read,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

/* ---- /proc/Battery/Ibat_Max: ro, 当前场景电池最大充电电流(mA) ---- */
static int proc_ibat_max_show(struct seq_file *s, void *v)
{
	struct votable *ichg = hm_vot(HM_VOT_ICHG);

	if (!ichg)
		seq_printf(s, "0\n");
	else
		seq_printf(s, "%d\n", get_effective_result(ichg));
	return 0;
}

static int proc_ibat_max_open(struct inode *inode, struct file *file)
{
	return single_open(file, proc_ibat_max_show, pde_data(inode));
}

static const struct proc_ops proc_ibat_max_ops = {
	.proc_open	= proc_ibat_max_open,
	.proc_read	= seq_read,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

/* ---- /proc/Battery/Vbat_Max: ro, 当前场景电池最大充电电压(mV) ---- */
static int proc_vbat_max_show(struct seq_file *s, void *v)
{
	struct hm_sysfs_chip *chip = s->private;
	struct power_supply *usb = sf_usb_psy(chip);
	int val = 0;

	if (usb)
		hm_psy_read_int(usb,
			POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE, &val);
	seq_printf(s, "%d\n", val / 1000);
	return 0;
}

static int proc_vbat_max_open(struct inode *inode, struct file *file)
{
	return single_open(file, proc_vbat_max_show, pde_data(inode));
}

static const struct proc_ops proc_vbat_max_ops = {
	.proc_open	= proc_vbat_max_open,
	.proc_read	= seq_read,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

/* ---- /proc/Charge/Stop_CHG: rw, 1 停充 / 0 恢复 ---- */
static int proc_stop_chg_show(struct seq_file *s, void *v)
{
	struct votable *chg_dis = hm_vot(HM_VOT_CHG_DISABLE);

	if (!chg_dis)
		seq_printf(s, "0\n");
	else
		seq_printf(s, "%d\n",
				get_effective_result(chg_dis) > 0 ? 1 : 0);
	return 0;
}

static int proc_stop_chg_open(struct inode *inode, struct file *file)
{
	return single_open(file, proc_stop_chg_show, pde_data(inode));
}

static ssize_t proc_stop_chg_write(struct file *file,
		const char __user *buf, size_t count, loff_t *ppos)
{
	int val;

	if (kstrtoint_from_user(buf, count, 0, &val))
		return -EINVAL;
	if (!hm_vot(HM_VOT_CHG_DISABLE))
		return -ENODEV;

	/* 1=停充(投票), 0=恢复(撤票) */
	hm_vot_vote(HM_VOT_CHG_DISABLE, HM_VOTER_FACTORY, val == 1, 0);

	return count;
}

static const struct proc_ops proc_stop_chg_ops = {
	.proc_open	= proc_stop_chg_open,
	.proc_read	= seq_read,
	.proc_write	= proc_stop_chg_write,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

/* ---- /proc/TypeC/CC_Role: ro, CC1/CC2/None ----
 * TODO(tcpc): 需要 hm_tcpc psy 提供 CC 极性属性;
 * 数据源在 typec/tcpc 协议栈(外置模块), 经 psy 读不到,
 * 待 hm_mtk_tcpc 加属性口后在此对接 */
static int proc_cc_role_show(struct seq_file *s, void *v)
{
	seq_printf(s, "TODO\n");
	return 0;
}

static int proc_cc_role_open(struct inode *inode, struct file *file)
{
	return single_open(file, proc_cc_role_show, NULL);
}

static const struct proc_ops proc_cc_role_ops = {
	.proc_open	= proc_cc_role_open,
	.proc_read	= seq_read,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

/* ---- proc 目录/文件创建与销毁 ---- */
static struct proc_dir_entry *proc_charge_dir;
static struct proc_dir_entry *proc_battery_dir;
static struct proc_dir_entry *proc_typec_dir;

static void sf_proc_create(struct hm_sysfs_chip *chip)
{
	proc_charge_dir = proc_mkdir("Charge", NULL);
	proc_battery_dir = proc_mkdir("Battery", NULL);
	proc_typec_dir = proc_mkdir("TypeC", NULL);
	if (!proc_charge_dir || !proc_battery_dir || !proc_typec_dir) {
		hm_warn("proc mkdir fail, proc nodes degraded\n");
		return;
	}

	proc_create_data("Ibat_Limit", 0644, proc_charge_dir,
			&proc_ibat_limit_ops, chip);
	proc_create_data("Vbus", 0444, proc_charge_dir,
			&proc_vbus_ops, chip);
	proc_create_data("charge_type", 0444, proc_charge_dir,
			&proc_chg_type_ops, chip);
	proc_create_data("Stop_CHG", 0644, proc_charge_dir,
			&proc_stop_chg_ops, chip);

	proc_create_data("Ibat", 0444, proc_battery_dir,
			&proc_ibat_ops, chip);
	proc_create_data("Ibat_Max", 0444, proc_battery_dir,
			&proc_ibat_max_ops, chip);
	proc_create_data("Vbat_Max", 0444, proc_battery_dir,
			&proc_vbat_max_ops, chip);

	proc_create_data("CC_Role", 0444, proc_typec_dir,
			&proc_cc_role_ops, chip);
}

static void sf_proc_remove(void)
{
	if (proc_charge_dir) {
		proc_remove(proc_charge_dir);
		proc_charge_dir = NULL;
	}
	if (proc_battery_dir) {
		proc_remove(proc_battery_dir);
		proc_battery_dir = NULL;
	}
	if (proc_typec_dir) {
		proc_remove(proc_typec_dir);
		proc_typec_dir = NULL;
	}
}

/* ================================================================ */
/* /sys/devices/deviceinfo 接口(充电 IC / 电池信息)                  */
/* ================================================================ */

/* ---- Charger: 充电 IC 信息 ----
 * TODO(chgic): 主充驱动可提供 model/manufacturer/revision 属性;
 * 当前框架无此属性口, 先返回框架名占位 */
static ssize_t deviceinfo_charger_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	return sprintf(buf, "hm_charger framework\n"
			    "primary: scv89601p(SC89602D)\n"
			    "charge_pump: sc854x(SC8548D)\n");
}
static DEVICE_ATTR_RO(deviceinfo_charger);

/* ---- Battery: 电池信息 ----
 * TODO(battery): 需从 FG/电池算法获取电池型号/厂商/容量;
 * 当前框架无此属性口, 先返回框架名占位 */
static ssize_t deviceinfo_battery_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	return sprintf(buf, "hm_battery framework\n"
			    "TODO: model/manufacturer from FG\n");
}
static DEVICE_ATTR_RO(deviceinfo_battery);

static struct attribute *deviceinfo_attrs[] = {
	&dev_attr_deviceinfo_charger.attr,
	&dev_attr_deviceinfo_battery.attr,
	NULL,
};
ATTRIBUTE_GROUPS(deviceinfo);

/* ---- probe / remove ---- */
static int hm_sysfs_probe(struct platform_device *pdev)
{
	struct hm_sysfs_chip *chip;
	struct power_supply_config cfg = { };

	hm_info("probe enter\n");

	chip = devm_kzalloc(&pdev->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;
	chip->dev = &pdev->dev;

	cfg.drv_data = chip;
	chip->psy = power_supply_register(&pdev->dev, &sf_psy_desc, &cfg);
	if (IS_ERR(chip->psy)) {
		hm_err("register hm_factory psy fail(%ld)\n",
				PTR_ERR(chip->psy));
		return PTR_ERR(chip->psy);
	}

	if (sysfs_create_groups(&chip->psy->dev.kobj, sf_groups)) {
		hm_err("factory attrs create fail\n");
		power_supply_unregister(chip->psy);
		return -ENOMEM;
	}

	platform_set_drvdata(pdev, chip);

	/* /proc 接口(Charge/Battery/TypeC, HAL/ATP 按路径访问);
	 * 失败只降级不阻 probe */
	sf_proc_create(chip);

	/* /sys/devices/deviceinfo(充电 IC/电池信息, 只读占位);
	 * ATTRIBUTE_GROUPS() 生成的是 NULL 结尾的 groups 数组, 要用
	 * 复数接口 sysfs_create_groups(单数版收单个 group, 指针类型
	 * 不符直接 -Werror) */
	if (sysfs_create_groups(&pdev->dev.kobj, deviceinfo_groups))
		hm_warn("deviceinfo group create fail, degraded\n");

	/* netlink 事件通道: 代码就绪但默认不启用(hm_netlink_init
	 * 幂等, 调一次即激活); 启用时取消下行注释, 用户态 demo 见
	 * tools/hm_netlink_demo.c */
	/* hm_netlink_init(); */

	hm_info("probe ok: /sys/class/power_supply/hm_factory/ + /proc/{Charge,Battery,TypeC}/ + deviceinfo\n");
	return 0;
}

static int hm_sysfs_remove(struct platform_device *pdev)
{
	struct hm_sysfs_chip *chip = platform_get_drvdata(pdev);

	/* hm_netlink_exit();  与 init 配对, 启用时取消注释 */

	sf_proc_remove();
	sysfs_remove_groups(&pdev->dev.kobj, deviceinfo_groups);
	sysfs_remove_groups(&chip->psy->dev.kobj, sf_groups);
	power_supply_unregister(chip->psy);

	/* usb/bat psy 句柄不再 put: 公共封装的口径是永期持有
	 * (与 engine/cms/fchg 一致), 见 sf_usb_psy 注释 */

	return 0;
}

static const struct of_device_id hm_sysfs_of_match[] = {
	{ .compatible = "hm,sysfs", },
	{ },
};
MODULE_DEVICE_TABLE(of, hm_sysfs_of_match);

static struct platform_driver hm_sysfs_driver = {
	.driver = {
		.name = "hm-sysfs",
		.of_match_table = hm_sysfs_of_match,
	},
	.probe = hm_sysfs_probe,
	.remove = hm_sysfs_remove,
};

module_platform_driver(hm_sysfs_driver);
MODULE_AUTHOR("ranxuefeng2022");
MODULE_DESCRIPTION("HM userspace interface layer (factory/debug via psy+votable)");
MODULE_LICENSE("GPL");
