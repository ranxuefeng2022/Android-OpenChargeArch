/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2026 ranxuefeng2022
 *
 * hm_bootmode.h - 启动模式(LK ATAG)框架统一查询口
 *
 * 数据源: /chosen 的 "atag,boot" 原始属性(LK 把 boot ATAG 原样
 * memcpy 写入 DT), 即 MTK 各驱动各自解析的 struct tag_bootmode;
 * hm 收敛到本库解析一次, 全体模块共用, 零 DT 配置。
 *
 * 契约:
 *   - 枚举镜像 MTK enum boot_mode_t(同序锚定, 不重排只尾追加,
 *     见 include/linux/mfd/mt6397/rtc.h), 可与 MTK 常量直接比较;
 *   - 启动模式一次开机内不变: 纯静态查询, 不做 psy 属性(boot
 *     mode 无属主模块)也不上事件总线(事件是边沿, 这不是);
 *   - 首调惰性解析并缓存(含失败缓存——DT 固定, 重试无意义),
 *     probe/work 等可睡眠上下文安全; 解析失败回 HM_BOOT_UNKNOWN,
 *     消费方按常规开机路径处理。
 *
 * 用法:
 *	if (hm_boot_is_kpoc())
 *		...	// KPOC: 拔线限时优雅关机等(引擎 exec 落地清单)
 */
#ifndef __HM_BOOTMODE_H__
#define __HM_BOOTMODE_H__

#include <linux/types.h>

/* 镜像 enum boot_mode_t: 同序锚定, 不得重排, 只在尾部追加 */
enum hm_boot_mode {
	HM_BOOT_NORMAL = 0,	/* 正常开机 */
	HM_BOOT_META,		/* META 工厂模式 */
	HM_BOOT_RECOVERY,	/* recovery */
	HM_BOOT_SW_REBOOT,	/* 软重启 */
	HM_BOOT_FACTORY,	/* 工厂测试 */
	HM_BOOT_ADVMETA,	/* 高级 META */
	HM_BOOT_ATE_FACTORY,	/* ATE 产测 */
	HM_BOOT_ALARM,		/* 关机闹钟开机(电池开机, 无适配器) */
	HM_BOOT_KPOC,		/* 8: 关机充电(KERNEL_POWER_OFF_CHARGING) */
	HM_BOOT_KPOC_LOW_POWER,/* 9: 低电关机充电(LOW_POWER_OFF_CHARGING) */
	HM_BOOT_DONGLE,		/* dongle */
	HM_BOOT_UNKNOWN,	/* 未知/解析失败(同 MTK UNKNOWN_BOOT) */
};

int hm_boot_mode(void);		/* enum hm_boot_mode */
int hm_boot_type(void);		/* LK 侧 boottype, 原样透传 */
bool hm_boot_is_kpoc(void);	/* 8 || 9: hm 统一口径(MTK 侧有只判 8 的) */

#endif /* __HM_BOOTMODE_H__ */
