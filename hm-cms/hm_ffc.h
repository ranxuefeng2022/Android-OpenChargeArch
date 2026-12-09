/* SPDX-License-Identifier: GPL-2.0
 *
 * Copyright (c) 2026 ranxuefeng2022
 *
 * hm_ffc.h - FFC(Flash Fast Charge)阶梯充电参数的数据结构与查表
 *
 * 数据模型(三层):
 *
 *   cycle 段 → 温度区间 → 步骤数组
 *
 *   ┌ cycle=0~300 ─────────────────────────────────────────┐
 *   │  [0°C, 15°C):  step[0]  (0.2C 一步到 FV)            │
 *   │  [15°C, 45°C): step[0] step[1]  (两段式)            │
 *   │  [45°C, 55°C): step[0]  (0.5C/4.2V 一步到 FV)       │
 *   └─────────────────────────────────────────────────────┘
 *   ┌ cycle=300~500 ──── 老化后整体降流 ────────────────────┐
 *   │  ...                                                │
 *   └─────────────────────────────────────────────────────┘
 *
 * DT 绑定(温区/老化段界由 DT 配置, 表按序号命名):
 *   hm,cms,ffc-temp-bounds  = <0 150 450 550>;	温区分界(0.1°C)
 *   hm,cms,ffc-cycle-bounds = <0 300 500 800 1200 1500>; 老化段分界(次)
 *   hm,cms,ffc-<cycle段号>-<温区号> = <每步 6 个 u32 ...>
 * 即 ffc-0-1 = cycle 段 0 × 温区 1; 段界直接按电池规格书温区划,
 * 不再是编译期常量(缺省值见下方 *_DLFT 宏)。
 *
 * 每一步(step, 对应 DT 每步 6 个 u32, 顺序一致):
 *   cur_ma    该步充电电流(mA)
 *   cv_mv     该步截止电压(mV)—— vbat 达到即切下一步
 *   iterm_ma  截止电流(mA)—— 仅最后一步有效(≤ 此值正常截止)
 *   fault_cv_mv / fault_iterm_ma  防呆保护(仅最后一步生效)
 *   norm_cv_mv 普通充电(非 FFC 路径)的 FV(仅最后一步生效)
 * 中间步骤只有 cur/cv 被消费, 其余列固定填 0; 单步区间该步即末步,
 * 6 列全部有效。
 *
 * 步骤语义(引擎消费):
 *   充电从 step[0] 开始, vbat ≥ cv_mv 时切下一步;
 *   最后一步 cv_mv = FV(恒压点), ibat ≤ iterm_ma 时正常截止。
 *
 * 无代码默认表——FFC 是电池厂规格书数据, 缺表时 ichg_ffc=0
 * (无意见, 回落 tbat/tboard 温区表), 不用猜值。
 */
#ifndef __HM_FFC_H__
#define __HM_FFC_H__

#include <linux/types.h>

/* 前向声明(避免引内核头, hm_ffc.c 内部引完整的) */
struct device;
struct device_node;

/* DT 段界配置的容量上限(分界点数; 区间数 = 点数 - 1) */
#define HM_FFC_TEMP_BOUNDS_MAX		9	/* 温区最多 8 个 */
#define HM_FFC_CYCLE_BOUNDS_MAX		9	/* cycle 段最多 8 个 */

#define HM_FFC_TEMP_ZONES_MAX		(HM_FFC_TEMP_BOUNDS_MAX - 1)
#define HM_FFC_CYCLE_ZONES_MAX		(HM_FFC_CYCLE_BOUNDS_MAX - 1)

/* 单个温区最大步骤数 */
#define HM_FFC_STEPS_MAX			5

/* 段界缺省(DT 未配/非法时): 对齐 6850mAh 电池规格书温区 */
#define HM_FFC_TEMP_BOUNDS_DFLT	{ 0, 150, 450, 550 }	/* [0,15)[15,45)[45,55) */
#define HM_FFC_TEMP_N_DFLT		4	/* 分界点数(区间数 = 3) */

#define HM_FFC_CYCLE_BOUNDS_DFLT	{ 0, 300, 500, 800, 1200, 1500 }
#define HM_FFC_CYCLE_N_DFLT		6	/* 分界点数(区间数 = 5) */

/* 单步充电参数(对应 DT 每步 6 个 u32, 顺序一致) */
struct hm_ffc_step {
	int	cur_ma;			/* DT 第 1 列: 该步充电电流 mA */
	int	cv_mv;			/* DT 第 2 列: 该步截止电压 mV
						 * (达到切下一步; 最后一步 = FFC 的 FV) */
	int	iterm_ma;		/* DT 第 3 列: 截止电流 mA
						 * (仅最后一步有效; ≤ 此值正常截止; 0=沿用全局) */
	int	fault_cv_mv;		/* DT 第 4 列: 防呆截止电压 mV
						 * (vbat 超过此值仍在充 = 异常; 0=不判) */
	int	fault_iterm_ma;		/* DT 第 5 列: 防呆截止电流 mA
						 * (ibat 低于此值但不在最后一步 = 异常; 0=不判) */
	int	norm_cv_mv;		/* DT 第 6 列: 普通充电截止电压 mV
						 * (非 FFC 路径的 FV; 如高温降压满充;
						 *  0=沿用全局 fv votable; 取最后一步) */
};

/* 单个温度区间(一个步骤数组) */
struct hm_ffc_zone {
	int			t_lo_dc;	/* 区间下限 0.1°C(含) */
	int			t_hi_dc;	/* 区间上限 0.1°C(不含) */
	struct hm_ffc_step	*steps;		/* 步骤数组(DT 解析, devm 持有) */
	int			n_steps;	/* 步骤数(1~HM_FFC_STEPS_MAX) */
};

/* 单个 cycle 段(一组温度区间) */
struct hm_ffc_cycle {
	int	cycle_lo;	/* cycle 下限(含) */
	int	cycle_hi;	/* cycle 上限(不含) */
	struct hm_ffc_zone	zones[HM_FFC_TEMP_ZONES_MAX];
};

/* FFC 参数总表(probe 时 DT 解析填充) */
struct hm_ffc_table {
	int			temp_bounds[HM_FFC_TEMP_BOUNDS_MAX];
						/* 温区分界点 0.1°C, 区间 [t[i],t[i+1]) */
	int	n_temp_bounds;	/* 分界点数(温区数 = n-1) */
	int			cycle_bounds[HM_FFC_CYCLE_BOUNDS_MAX];
						/* cycle 分界点(次), 区间 [c[i],c[i+1]) */
	int	n_cycle_bounds;	/* 分界点数(段数 = n-1) */
	struct hm_ffc_cycle	cycles[HM_FFC_CYCLE_ZONES_MAX];
	int	n_cycles;	/* 已填充的 cycle 段数 */
	bool	valid;		/* DT 解析成功(至少 1 段) */
};

/*
 * 查表: 定位当前步骤(根据 tbat + cycle + vbat)
 *
 * 返回: 当前步骤的完整参数指针(只读); NULL = 无数据
 *
 * 消费方从返回的 step 取全部参数:
 *   step->cur_ma     当前充电电流
 *   step->cv_mv      本步截止电压(达到切下一步; 最后一步 = FV)
 *   step->iterm_ma   截止电流(仅最后一步有意义)
 *   step->fault_cv_mv / fault_iterm_ma  防呆保护值
 *
 * vbat 定步: 第一个 cv_mv > vbat 的步骤(还没到截止电压);
 * 全部 cv ≤ vbat → 最后一步(CV 段)
 */
const struct hm_ffc_step *hm_ffc_step(const struct hm_ffc_table *tbl,
		int tbat_dc, int cycle, int vbat_mv);

/*
 * 便捷查表: 返回当前步骤的充电电流(mA); 0 = 无数据
 * (等价于 hm_ffc_step(...)->cur_ma, 高频调用场景的简写)
 */
int hm_ffc_lookup(const struct hm_ffc_table *tbl,
		int tbat_dc, int cycle, int vbat_mv);

/*
 * 获取最后一步(截止/防呆参数的权威来源)
 *
 * 消费方从最后一步取:
 *   step->cv_mv           → 该温区的 FV(可覆盖全局 fv votable)
 *   step->iterm_ma        → 截止电流(可覆盖全局 iterm votable)
 *   step->fault_cv_mv     → 防呆: vbat 超过此值仍充 → 异常
 *   step->fault_iterm_ma  → 防呆: ibat 低于此值不在最后一步 → 异常
 *   step->norm_cv_mv      → 普充路径 FV(引擎投 FV votable)
 *
 * 返回: 最后一步指针(只读); NULL = 无数据
 */
const struct hm_ffc_step *hm_ffc_last_step(const struct hm_ffc_table *tbl,
		int tbat_dc, int cycle);

/*
 * 获取当前温度区间索引(0 ~ 温区数-1)
 * 消费方(cms)用它做"同区间单调递减"的判定: 索引没变 → 不允许
 * 电流回升; 索引变了 → 重置(新区间可以从大电流重新开始)。
 * 返回 -1 = 无数据(表外/未配)
 */
int hm_ffc_zone_idx(const struct hm_ffc_table *tbl,
		int tbat_dc, int cycle);

/*
 * DT 解析(在 cms probe 里调)
 */
void hm_ffc_parse_dt(struct device *dev, struct device_node *np,
		struct hm_ffc_table *tbl);

#endif /* __HM_FFC_H__ */
