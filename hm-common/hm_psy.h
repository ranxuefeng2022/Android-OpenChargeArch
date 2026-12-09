/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2026 ranxuefeng2022
 *
 * hm_psy.h - hm 模块私有 psy 之间的内核空间通信协议(伞形头)
 *
 * 每个 hm 模块(hm-charger / 充电 IC / 电池 FG / ...)注册自己的
 * 私有 psy; 模块间不引用对方符号, 只经 power_supply get/set
 * property 通信.
 *
 * 本头按域拆分后是伞形入口(拆分动机: 原单头 500+ 行同时承担属性
 * ID/类型/ctx/故障位图/名字注册表/读写 API 六种职责, 每加一个属性
 * 全框架重编)。四个域头:
 *   hm_psy_props.h - 属性 ID / 检测类型 / 类型映射表 / 协议枚举
 *                    (变动最频繁的契约域)
 *   hm_chg_ctx.h   - 引擎上下文 + 快充步进载荷(引擎/cms/fchg 三方)
 *   hm_cp.h        - 电荷泵变比与故障位图(cp 域)
 *   hm_tcpc.h      - typec/PD 域(镜像枚举 + hm_tcpc_info 快照)
 * 此处全部包含: 既有消费方零改动(hm_tcpc.h 同款先例); 新模块若
 * 只需单一域, 可直接 include 对应域头收窄重编范围。
 * 本文件自身保留: psy 名注册表 + 属性读写 API(全模块通用)。
 *
 * 自定义属性的内核可见性规则(详见 hm_psy_props.h):
 *   - 不放进 power_supply_desc.properties -- 建 sysfs 属性时按标准
 *     枚举索引 power_supply_attrs[], 自定义 ID 落在表外即越界读,
 *     于是不建 sysfs 属性, 用户空间不可见;
 *   - 但 5.1 起 power_supply_get_property() 先用 psy_has_property()
 *     按 desc->properties 过滤, 没列出的一律 -EINVAL; 两头堵死,
 *     故 HM_PSY_GET_PROP() 对自定义区直接调驱动回调(见 hm_psy_get_prop()),
 *     标准属性仍交核心分发(保留 use_cnt 保护与 battery_info 回退)。
 *     power_supply_set_property() 不按属性表校验, SET 照走核心;
 *   - 读写一律走 HM_PSY_GET_PROP()/HM_PSY_SET_PROP() 宏, 枚举
 *     强转在宏里做, 调用方不会混用两套枚举.
 *
 * 其它模块用法示例(hm-charger 的私有 psy 名 "chg_psy"):
 *
 *	rc = hm_psy_get_by_name(&chip->chg_psy, "chg_psy");
 *	if (rc)
 *		return rc;		// hm-charger 还没起来, 重试 probe
 *	val.intval = 1;
 *	HM_PSY_SET_PROP(chip->chg_psy,
 *			HM_POWER_SUPPLY_PROP_CHARGING_ENABLED, &val);
 *	rc = HM_PSY_GET_PROP(chip->chg_psy,
 *			HM_POWER_SUPPLY_PROP_CHARGE_DONE, &val);
 *	...
 *	// 引用持有到本驱动生命周期结束, 无需 power_supply_put()
 */
#ifndef __HM_PSY_H__
#define __HM_PSY_H__

#include <linux/bits.h>
#include <linux/power_supply.h>

#include "hm_cp.h"
#include "hm_chg_ctx.h"
#include "hm_psy_props.h"
#include "hm_tcpc.h"

/* ---- 框架各模块注册的 psy 名(跨模块契约, 单一 ID 空间) ----
 * 生产者/消费者两侧都用本常量, 不要散落字符串字面量:
 *   生产者: 注册 psy 时 desc.name 用本常量;
 *   消费者: hm_psy_get_by_name()/power_supply_get_by_name() 用本常量 */
#define HM_PSY_USB			"usb"		/* hm-charger */
#define HM_PSY_BATTERY			"battery"	/* hm-battery */
#define HM_PSY_PRIMARY_CHG		"primary_chg_psy" /* scv89601p(主充) */
#define HM_PSY_CP_MAIN			"fc_main_psy"	/* sc854x(电荷泵) */
#define HM_PSY_TCPC			"hm_tcpc"	/* hm_mtk_tcpc(平台胶水) */
#define HM_PSY_CMS			"cms_psy"	/* hm-cms */
#define HM_PSY_FCHG_ALGO		"fchg_algo_psy" /* hm_fchg_algo */
#define HM_PSY_UFCS			"hm_ufcs"	/* hm_ufcs(协议适配器) */
#define HM_PSY_SCP			"hm_scp"	/* hm_scp(协议适配器) */
#define HM_PSY_PE			"hm_pe"		/* hm_mtk_pe(协议适配器) */
#define HM_PSY_FG			"mtk_battery"	/* MTK 电池算法(外部) */

/*
 * 自定义属性区(>= HM_POWER_SUPPLY_PROP_BASE)的 GET 专用入口.
 *
 * 自定义 ID 不能进 desc->properties(建 sysfs 属性时按标准枚举索引
 * power_supply_attrs[], 越界即读越界), 而 5.1 起的
 * power_supply_get_property() 又先用 psy_has_property() 按该表过滤,
 * 没列出的一律 -EINVAL —— 于是自定义区绕开核心直接调驱动回调.
 * 标准区仍走核心: 保留 use_cnt 生命周期保护与 battery_info 回退.
 * SET 侧核心不查属性表, 无需特殊处理.
 */
static inline int hm_psy_get_prop(struct power_supply *psy, int psp,
		union power_supply_propval *val)
{
	if (!psy)
		return -ENODEV;

	if (psp < HM_POWER_SUPPLY_PROP_BASE)
		return power_supply_get_property(psy,
				(enum power_supply_property)psp, val);

	if (!psy->desc || !psy->desc->get_property)
		return -EOPNOTSUPP;

	return psy->desc->get_property(psy,
			(enum power_supply_property)psp, val);
}

/*
 * get/set 一律走这两个宏(标准与 hm 自定义属性通用): psp 总被
 * 强转, 消除枚举类型不匹配告警; val 是调用方构造的
 * union power_supply_propval, 可带 intval/strval.
 */
#define HM_PSY_GET_PROP(psy, psp, val) \
	hm_psy_get_prop((psy), (int)(psp), (val))

#define HM_PSY_SET_PROP(psy, psp, val) \
	power_supply_set_property((psy), \
			(enum power_supply_property)(psp), (val))

/*
 * psy 的持久获取: 首次成功缓存在 *psy, 之后直接复用不再取引用,
 * 因此永远不需要 power_supply_put(); 持有的引用也让对端 psy 在
 * 下面一直活着. 适合 probe 这类单线程上下文; 同一 *psy 的并发
 * 调用方需自行串行化. 对端未注册时返回 -EPROBE_DEFER, probe
 * 返回它会触发内核重试.
 */
static inline int hm_psy_get_by_name(struct power_supply **psy,
		const char *name)
{
	if (*psy)
		return 0;

	*psy = power_supply_get_by_name(name);
	if (!*psy)
		return -EPROBE_DEFER;

	return 0;
}

/*
 * int 属性读写一站式封装(替代各模块自养的私有薄封装):
 *   - psy 未就绪(NULL)返回 -ENODEV, 其余错误码透传;
 *   - 读失败 *out 不动 —— 框架"读失败保持旧值"的惯例在此收口,
 *     调用方 `if (!hm_psy_read_int(psy, psp, &old)) ...` 一行写完;
 *   - 单位换算只收在 read_mv/read_ma: psy ABI 是 µV/µA, 框架内部
 *     口径 mV/mA, 边界只此一处, 杜绝调用点散落 /1000、*1000
 *     (错一位就是 1000 倍事故)。负值按 C 截断除法, 与既有
 *     val.intval / 1000 调用点语义一致。
 */
static inline int hm_psy_read_int(struct power_supply *psy, int psp,
		int *out)
{
	union power_supply_propval val = { };
	int rc;

	if (!psy)
		return -ENODEV;

	rc = HM_PSY_GET_PROP(psy, psp, &val);
	if (rc)
		return rc;

	*out = val.intval;
	return 0;
}

static inline int hm_psy_write_int(struct power_supply *psy, int psp,
		int value)
{
	union power_supply_propval val = { .intval = value };

	if (!psy)
		return -ENODEV;

	return HM_PSY_SET_PROP(psy, psp, &val);
}

static inline int hm_psy_read_mv(struct power_supply *psy, int psp,
		int *mv)
{
	int uv, rc;

	rc = hm_psy_read_int(psy, psp, &uv);
	if (rc)
		return rc;

	*mv = uv / 1000;
	return 0;
}

static inline int hm_psy_read_ma(struct power_supply *psy, int psp,
		int *ma)
{
	int ua, rc;

	rc = hm_psy_read_int(psy, psp, &ua);
	if (rc)
		return rc;

	*ma = ua / 1000;
	return 0;
}

#endif /* __HM_PSY_H__ */
