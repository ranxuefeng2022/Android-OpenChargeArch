/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2026 ranxuefeng2022
 *
 * hm_log.h - hm 模块共用日志宏
 *
 * 每条消息前缀 "HMCHG <tag> <function> ".
 *   - HMCHG: 框架公共前缀, dmesg | grep HMCHG 一次抓全
 *     hm_charger 目录下所有模块(含子目录芯片驱动)的日志;
 *   - <tag>: 模块细分标签, 缺省 KBUILD_MODNAME(包含文件的目标名,
 *     如 "hm_charger", "voter"), 包含本头文件前定义 HM_LOG_TAG
 *     可覆盖(惯例带结尾冒号, 如 "hm_battery:").
 *
 * 模块约定: 每个模块固定自己的 tag, 便于在公共前缀下再按模块
 * 过滤(dmesg | grep HMCHG | grep "<tag>"): hm_charger /
 * hm_battery / voter / SC89602D(芯片驱动用型号名). 定义必须放在
 * 第一个本地 include 之前——voter.h 等本地头会传递引入本文件,
 * 晚了会被缺省 KBUILD_MODNAME 抢先锁定.
 *
 * 用法:
 *   - hm_dbg() 映射 pr_debug: 不带 -DDEBUG 且未开
 *     CONFIG_DYNAMIC_DEBUG 时编译期消除; 开了 dynamic_debug 可经
 *     /sys/kernel/debug/dynamic_debug/control 运行时开关;
 *   - 格式串必须以 '\n' 结尾; 不许裸调 printk();
 *   - 周期路径(轮询 work/中断)用 *_ratelimited 变体, 防故障刷屏;
 *   - 前缀只带函数名不带行号: __LINE__ 随编辑漂移, 现场日志
 *     与手上源码版本常对不上, 定位依赖 tag + 函数名.
 */
#ifndef __HM_LOG_H__
#define __HM_LOG_H__

#include <linux/kernel.h>
#include <linux/printk.h>

#ifndef HM_LOG_TAG
#define HM_LOG_TAG KBUILD_MODNAME
#endif

/* 公共过滤前缀: 所有 hm 模块(hm_chg_engine/hm_battery/scv89601p/...)
 * 统一带, 排查框架级时序问题时一条 grep 即可按时间顺序看全链路 */
#define HM_LOG_PREFIX ""

#define hm_err(fmt, ...) \
	pr_err(HM_LOG_PREFIX " " HM_LOG_TAG " %s " fmt, \
			__func__, ##__VA_ARGS__)
#define hm_warn(fmt, ...) \
	pr_warn(HM_LOG_PREFIX " " HM_LOG_TAG " %s " fmt, \
			__func__, ##__VA_ARGS__)
#define hm_info(fmt, ...) \
	pr_info(HM_LOG_PREFIX " " HM_LOG_TAG " %s " fmt, \
			__func__, ##__VA_ARGS__)
#define hm_dbg(fmt, ...) \
	pr_debug(HM_LOG_PREFIX " " HM_LOG_TAG " %s " fmt, \
			__func__, ##__VA_ARGS__)

#define hm_err_ratelimited(fmt, ...) \
	pr_err_ratelimited(HM_LOG_PREFIX " " HM_LOG_TAG " %s " fmt, \
			__func__, ##__VA_ARGS__)

#endif /* __HM_LOG_H__ */
