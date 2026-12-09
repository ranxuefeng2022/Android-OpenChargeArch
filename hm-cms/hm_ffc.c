// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2026 ranxuefeng2022
 */
/*
 * hm_ffc.c - FFC 阶梯充电参数的查表与 DT 解析
 *
 * 查表纯函数(无状态无锁): 引擎每拍调 hm_ffc_lookup 拿当前步骤电流;
 * DT 解析在 probe 一次性完成(devm 持有), 运行时只读。
 *
 * DT 绑定(温区/老化段界 DT 可配, 表按序号命名):
 *   hm,cms,ffc-temp-bounds  = <0 150 450 550>;		温区分界(0.1°C)
 *   hm,cms,ffc-cycle-bounds = <0 300 500 800 1200 1500>;	段分界(次)
 *   hm,cms,ffc-<cycle段号>-<温区号> = <每步 6 个 u32 ...>
 * bounds 未配或非法(不足 2 点/非严格递增/超容量)时回缺省(hm_ffc.h
 * 的 *_DLFT)并告警; 查表语义不变: [t[i], t[i+1)), cycle 超最高段
 * 复用末段(最保守)。
 */
#define HM_LOG_TAG "HMCHG_FFC:"

#include "hm_log.h"
#include "hm_ffc.h"

#include <linux/device.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/of.h>

/* 段界缺省(DT 未配/非法时) */
static const int ffc_temp_bounds_dflt[HM_FFC_TEMP_N_DFLT] =
	HM_FFC_TEMP_BOUNDS_DFLT;
static const int ffc_cycle_bounds_dflt[HM_FFC_CYCLE_N_DFLT] =
	HM_FFC_CYCLE_BOUNDS_DFLT;

/* ---- 内部: 定位 cycle 段 / 温度区间 ---- */
static int ffc_find_cycle_idx(const struct hm_ffc_table *tbl, int cycle)
{
	int i;

	for (i = 0; i < tbl->n_cycles; i++)
		if (cycle >= tbl->cycles[i].cycle_lo &&
				cycle < tbl->cycles[i].cycle_hi)
			return i;

	/* 超出最高段(如 >1500): 用最后一段(最保守) */
	return tbl->n_cycles > 0 ? tbl->n_cycles - 1 : -1;
}

static int ffc_find_zone_idx(const struct hm_ffc_table *tbl,
		const struct hm_ffc_cycle *cy, int tbat_dc)
{
	int i;

	/* 温区数 = 分界点数 - 1(运行时值, DT 配多少段就查多少) */
	for (i = 0; i < tbl->n_temp_bounds - 1; i++)
		if (tbat_dc >= cy->zones[i].t_lo_dc &&
				tbat_dc < cy->zones[i].t_hi_dc)
			return i;

	/* 表外(低于最低/高于最高): 无数据(禁充由 tbat 表管) */
	return -1;
}

/* ---- 公共查表 ---- */
const struct hm_ffc_step *hm_ffc_step(const struct hm_ffc_table *tbl,
		int tbat_dc, int cycle, int vbat_mv)
{
	const struct hm_ffc_zone *zone;
	int cy_idx, zn_idx, i;

	if (!tbl || !tbl->valid)
		return NULL;

	cy_idx = ffc_find_cycle_idx(tbl, cycle);
	if (cy_idx < 0)
		return NULL;

	zn_idx = ffc_find_zone_idx(tbl, &tbl->cycles[cy_idx], tbat_dc);
	if (zn_idx < 0)
		return NULL;

	zone = &tbl->cycles[cy_idx].zones[zn_idx];
	if (!zone->steps || zone->n_steps <= 0)
		return NULL;

	/* 找第一个 cv > vbat 的步骤(还没到该步截止电压) */
	for (i = 0; i < zone->n_steps; i++)
		if (vbat_mv < zone->steps[i].cv_mv)
			return &zone->steps[i];

	/* 全部 cv ≤ vbat: 已到最后一步(CV 段) */
	return &zone->steps[zone->n_steps - 1];
}

int hm_ffc_lookup(const struct hm_ffc_table *tbl,
		int tbat_dc, int cycle, int vbat_mv)
{
	const struct hm_ffc_step *s = hm_ffc_step(tbl, tbat_dc, cycle,
			vbat_mv);

	return s ? s->cur_ma : 0;
}

const struct hm_ffc_step *hm_ffc_last_step(const struct hm_ffc_table *tbl,
		int tbat_dc, int cycle)
{
	const struct hm_ffc_zone *zone;
	int cy_idx, zn_idx;

	if (!tbl || !tbl->valid)
		return NULL;

	cy_idx = ffc_find_cycle_idx(tbl, cycle);
	if (cy_idx < 0)
		return NULL;

	zn_idx = ffc_find_zone_idx(tbl, &tbl->cycles[cy_idx], tbat_dc);
	if (zn_idx < 0)
		return NULL;

	zone = &tbl->cycles[cy_idx].zones[zn_idx];
	if (!zone->steps || zone->n_steps <= 0)
		return NULL;

	return &zone->steps[zone->n_steps - 1];
}

int hm_ffc_zone_idx(const struct hm_ffc_table *tbl,
		int tbat_dc, int cycle)
{
	int cy_idx;

	if (!tbl || !tbl->valid)
		return -1;

	cy_idx = ffc_find_cycle_idx(tbl, cycle);
	if (cy_idx < 0)
		return -1;

	return ffc_find_zone_idx(tbl, &tbl->cycles[cy_idx], tbat_dc);
}

/* ---- DT 解析 ---- */
/* 读段界数组: 校验(≥2 点/严格递增/≤容量), 非法回缺省 */
static void ffc_parse_bounds(struct device_node *np, const char *prop,
		const int *dflt, int n_dflt,
		int *out, int *out_n, int max_n)
{
	u32 tmp[HM_FFC_CYCLE_BOUNDS_MAX];	/* 两界 max 同值, 取其一 */
	int n, i;

	n = of_property_count_u32_elems(np, prop);
	if (n < 2 || n > max_n) {
		hm_err("%s absent/invalid (%d elems), use default\n",
				prop, n);
		memcpy(out, dflt, n_dflt * sizeof(*out));
		*out_n = n_dflt;
		return;
	}

	for (i = 0; i < n; i++) {
		if (of_property_read_u32_index(np, prop, i, &tmp[i])) {
			hm_err("%s read elem %d failed, use default\n",
					prop, i);
			memcpy(out, dflt, n_dflt * sizeof(*out));
			*out_n = n_dflt;
			return;
		}
	}

	for (i = 1; i < n; i++) {
		if (tmp[i] <= tmp[i - 1]) {
			hm_err("%s not ascending at %d, use default\n",
					prop, i);
			memcpy(out, dflt, n_dflt * sizeof(*out));
			*out_n = n_dflt;
			return;
		}
	}

	for (i = 0; i < n; i++)
		out[i] = tmp[i];
	*out_n = n;
}

/*
 * 属性命名: "hm,cms,ffc-<cycle段号>-<温区号>"(纯序号, 段界由
 *   hm,cms,ffc-temp-bounds / hm,cms,ffc-cycle-bounds 定义)
 *
 * 值格式: 每步 6 个 u32(24 字节), 步骤数自动 = size/24:
 *   <cur_ma  cv_mv  iterm_ma  fault_cv_mv  fault_iterm_ma  norm_cv_mv>
 *   列号与 struct hm_ffc_step 字段一一对应, 见头文件注释 */
void hm_ffc_parse_dt(struct device *dev, struct device_node *np,
		struct hm_ffc_table *tbl)
{
	int cy, zn, i, n_cycle_zones;

	if (!np)
		return;

	memset(tbl, 0, sizeof(*tbl));

	ffc_parse_bounds(np, "hm,cms,ffc-temp-bounds",
			ffc_temp_bounds_dflt, HM_FFC_TEMP_N_DFLT,
			tbl->temp_bounds, &tbl->n_temp_bounds,
			HM_FFC_TEMP_BOUNDS_MAX);
	ffc_parse_bounds(np, "hm,cms,ffc-cycle-bounds",
			ffc_cycle_bounds_dflt, HM_FFC_CYCLE_N_DFLT,
			tbl->cycle_bounds, &tbl->n_cycle_bounds,
			HM_FFC_CYCLE_BOUNDS_MAX);

	n_cycle_zones = tbl->n_cycle_bounds - 1;

	for (cy = 0; cy < n_cycle_zones; cy++) {
		char prop[64];
		const __be32 *val;
		bool has_steps = false;
		int size, n_steps;

		tbl->cycles[cy].cycle_lo = tbl->cycle_bounds[cy];
		tbl->cycles[cy].cycle_hi = tbl->cycle_bounds[cy + 1];

		for (zn = 0; zn < tbl->n_temp_bounds - 1; zn++) {
			struct hm_ffc_zone *zone =
					&tbl->cycles[cy].zones[zn];

			zone->t_lo_dc = tbl->temp_bounds[zn];
			zone->t_hi_dc = tbl->temp_bounds[zn + 1];

			snprintf(prop, sizeof(prop),
					"hm,cms,ffc-%d-%d", cy, zn);

			val = of_get_property(np, prop, &size);
			if (!val || size < 24) { /* 至少 1 步 6 个 u32 */
				hm_dbg("ffc: %s not found\n", prop);
				continue;
			}

			n_steps = size / 24;	/* 每步 6 个 u32 */
			if (n_steps > HM_FFC_STEPS_MAX)
				n_steps = HM_FFC_STEPS_MAX;

			zone->steps = devm_kcalloc(dev, n_steps,
					sizeof(struct hm_ffc_step),
					GFP_KERNEL);
			if (!zone->steps)
				continue;
			zone->n_steps = n_steps;

			for (i = 0; i < n_steps; i++) {
				const __be32 *p = val + i * 6;

				zone->steps[i].cur_ma =
						be32_to_cpu(p[0]);
				zone->steps[i].cv_mv =
						be32_to_cpu(p[1]);
				zone->steps[i].iterm_ma =
						be32_to_cpu(p[2]);
				zone->steps[i].fault_cv_mv =
						be32_to_cpu(p[3]);
				zone->steps[i].fault_iterm_ma =
						be32_to_cpu(p[4]);
				zone->steps[i].norm_cv_mv =
						be32_to_cpu(p[5]);
			}
		}

		/* 该 cycle 段至少一个区间有数据才计入 n_cycles;
		 * 同时回显该段全部数据(与 dtsi 同排版, 便于对比核对) */
		for (zn = 0; zn < tbl->n_temp_bounds - 1; zn++)
			if (tbl->cycles[cy].zones[zn].n_steps > 0) {
				has_steps = true;
				tbl->n_cycles = cy + 1;
				tbl->valid = true;
				break;
			}

		if (has_steps) {
			hm_info("ffc cycle %d~%d:\n",
					tbl->cycles[cy].cycle_lo,
					tbl->cycles[cy].cycle_hi);
			for (zn = 0; zn < tbl->n_temp_bounds - 1; zn++) {
				struct hm_ffc_zone *zone =
						&tbl->cycles[cy].zones[zn];

				if (!zone->n_steps)
					continue;

				hm_info("  [%d,%d) %d steps:\n",
						zone->t_lo_dc,
						zone->t_hi_dc,
						zone->n_steps);
				hm_info("  %6s %6s %6s %8s %10s %8s\n",
					"cur", "cv", "iterm",
					"fault_cv", "fault_irm", "norm_cv");
				for (i = 0; i < zone->n_steps; i++)
					hm_info("  %6d %6d %6d %8d %10d %8d\n",
						zone->steps[i].cur_ma,
						zone->steps[i].cv_mv,
						zone->steps[i].iterm_ma,
						zone->steps[i].fault_cv_mv,
						zone->steps[i].fault_iterm_ma,
						zone->steps[i].norm_cv_mv);
			}
		}
	}

	if (tbl->valid)
		hm_info("ffc: %d cycle zones, %d temp zones from dt\n",
				tbl->n_cycles, tbl->n_temp_bounds - 1);
	else
		hm_info("ffc: no dt data, ichg_ffc falls back\n");
}
