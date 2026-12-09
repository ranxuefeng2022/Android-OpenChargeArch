// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2026 ranxuefeng2022
 */
/*
 * hm_bootmode.c - /chosen "atag,boot" 的惰性解析与缓存
 *
 * 与 MTK 原生解析(fg_check_bootmode / mt6357 charger-type 的
 * check_boot_mode)逐字节同语义: 属性字节流按 native u32 数组直读
 * (LK memcpy 写入, 不做字节序翻转——按 DT 大端规范反转反而读出
 * 错值, 与 MTK 侧保持同读法)。差别仅在不经各设备节点的
 * bootmode=<&chosen> phandle, 直接按路径取 /chosen, hm 各模块
 * 零 DT 配置即可查询。
 */
#define HM_LOG_TAG "HMCHG_BOOTM:"

#include "hm_log.h"
#include <linux/mutex.h>
#include <linux/of.h>
#include "hm_bootmode.h"

/* LK 写入 /chosen "atag,boot" 的原样结构(与 rtc.h tag_bootmode 对齐) */
struct hm_tag_bootmode {
	u32	size;
	u32	tag;
	u32	bootmode;
	u32	boottype;
};

static DEFINE_MUTEX(parse_lock);
static bool parsed;				/* 已尝试(成败皆算), 不再重试 */
static int cached_mode = HM_BOOT_UNKNOWN;
static int cached_type;

/* 惰性解析一次并缓存; DT 在开机后固定, 失败也不重试 */
static void hm_bootmode_parse(void)
{
	const struct hm_tag_bootmode *tag;
	struct device_node *chosen;
	int len;

	if (READ_ONCE(parsed))
		return;

	mutex_lock(&parse_lock);
	if (parsed)
		goto out;

	chosen = of_find_node_by_path("/chosen");
	if (!chosen) {
		hm_warn("chosen node not found, boot mode unknown\n");
		goto done;
	}

	tag = of_get_property(chosen, "atag,boot", &len);
	of_node_put(chosen);
	if (!tag || len < (int)sizeof(*tag)) {
		hm_warn("atag,boot missing/short(len=%d), boot mode unknown\n",
				tag ? len : -1);
		goto done;
	}

	cached_mode = tag->bootmode;
	cached_type = tag->boottype;
	hm_info("bootmode=%d boottype=%d\n", cached_mode, cached_type);

done:
	WRITE_ONCE(parsed, true);
out:
	mutex_unlock(&parse_lock);
}

int hm_boot_mode(void)
{
	hm_bootmode_parse();
	return cached_mode;
}
EXPORT_SYMBOL_GPL(hm_boot_mode);

int hm_boot_type(void)
{
	hm_bootmode_parse();
	return cached_type;
}
EXPORT_SYMBOL_GPL(hm_boot_type);

bool hm_boot_is_kpoc(void)
{
	int m = hm_boot_mode();

	/* MTK 侧口径不一(is_kernel_power_off_charging 只判 8,
	 * mt6357-charger-type 判 8||9); hm 统一两者都算——低电 KPOC
	 * 同样没有上层可托付关机(见 mtk-battery-manager hm 分支) */
	return m == HM_BOOT_KPOC || m == HM_BOOT_KPOC_LOW_POWER;
}
EXPORT_SYMBOL_GPL(hm_boot_is_kpoc);
