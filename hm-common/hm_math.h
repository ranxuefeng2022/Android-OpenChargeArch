/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2026 ranxuefeng2022
 *
 * hm_math.h - 充电框架的纯函数库(查表/折算/前馈数学)
 *
 * 约定(为了宿主机可单测——本机无内核树时唯一可行的验证门):
 *   - 只依赖纯 C: 不 include 任何内核头, 不引内核宏
 *     (DIV_ROUND_UP/clamp 各自内联实现, 避免与内核宏撞定义);
 *   - 无状态无副作用: 输入全走参数, 不碰 chip/ctx;
 *   - 单位在函数名上(_ma/_mv/_mohm/_dc), 与框架口径一致。
 *
 * 消费方: hm_cms_core.c(温区查表)/hm_fchg_sm.c(2:1 泵折算与
 * 前馈, fchg 决策核)。这些函数错一位就是 1000 倍事故(单位换算/取整方向),
 * 表驱动用例见 tests/hm_math_test.c(make check)。
 *
 * 这是"策略层的可测核": 查表/数学抽到本头后, 模块 .c 只剩编排
 * 与 IO, 纯逻辑在宿主机 cc 即可回归——改温控表语义/泵折算公式
 * 时先跑 tests 再上机。
 */
#ifndef __HM_MATH_H__
#define __HM_MATH_H__

/* 向上取整除(内核 DIV_ROUND_UP 的无宏版本, 正数域等价) */
static inline int hm_round_up_div(int n, int d)
{
	return (n + d - 1) / d;
}

/* 快充请求值按协议粒度向下取整(多协议域):
 * 向下是安全方向——电压不超请求上限, 电流不超折算目标;
 * 落格必须发生在决策核(而非适配器静默取整), 否则去抖缓存
 * (vbus_sent)与总线实际值失配, "值未变跳过"判断失效 */
static inline int hm_round_down_step(int val, int step)
{
	if (step <= 1)
		return val;
	return val / step * step;
}

/* ---- 温区限流查表(cms 域) ----
 * 行结构: [lo, hi) 区间(0.1°C, 含 lo 不含 hi, 行间首尾相接) + 电流
 * (mA); cur=0 表示该区禁充; 表外(低于首行/高于末行/行间空隙)同样
 * 按禁充方向返回 0(安全方向)。查表本身无状态无回滞——防边界抖动
 * 的回滞如需要加在消费侧(cms 的 FFC 单调约束即是), 表本体保持
 * 可替换可 dump。 */
struct hm_temp_row {
	int	lo_dc;		/* 区间下限 0.1°C(含) */
	int	hi_dc;		/* 区间上限 0.1°C(不含) */
	int	cur_ma;		/* 电流 mA; 0 = 该区禁充 */
};

static inline int hm_temp_tbl_cur(const struct hm_temp_row *rows, int n,
		int temp_dc)
{
	int i;

	for (i = 0; i < n; i++)
		if (temp_dc >= rows[i].lo_dc && temp_dc < rows[i].hi_dc)
			return rows[i].cur_ma;

	return 0;		/* 表外/空表: 禁充方向 */
}

/* ---- 快充 CC 闭环的非线性调压步长(fchg 域) ----
 * 入参为电流误差绝对值(mA), 返回电压步长(mV), 升降压通用; 严格
 * 对齐 20mV 粒度(20*N, PPS 规范 20mV 步进的整数倍)。档位按引擎
 * 快充拍(HM_ENG_PERIOD_FAST_MS = 1s)标定——每拍一步, 改拍长或改
 * 死区需重标本表。误差大粗调、误差小细调, 阶梯边界连续无跳变。
 */
static inline int hm_fchg_nl_step_mv(int error_ma)
{
	if (error_ma >= 1000)
		return 180;
	if (error_ma >= 500)
		return 140;
	if (error_ma >= 300)
		return 80;
	if (error_ma >= 150)
		return 60;
	return 40;
}

/* ---- 2:1 电荷泵折算(fchg 域) ----
 * 电池电流 → 适配器电流: Iin = Iout / (2 × η), 向上取整(保守:
 * 请求侧多要一点, 源端 CC 先到, 不欠流); 结果按 IBUS 请求上限
 * 封顶——目标不可超过源能给的电流, 避免积分器顶着物理上限爬。
 * eff_pct: 泵效率百分数(100 = 理想), 非正值按 100 兜底。
 */
static inline int hm_cp_ichg_to_ibus_ma(int ichg_ma, int eff_pct,
		int ibus_max_ma)
{
	int eff = eff_pct > 0 ? eff_pct : 100;
	int ibus = hm_round_up_div(ichg_ma * 100, 2 * eff);

	if (ibus > ibus_max_ma)
		ibus = ibus_max_ma;
	return ibus;
}

/* ---- 1:1 直通(bypass)折算(fchg 域) ----
 * 旁路模式导通管直通: Iin = Iout(无变比, FET 导通损耗近似无流损),
 * 只按 IBUS 请求上限封顶(1:1 下 IBUS=IBAT, 适配器电流能力是硬边界)。
 */
static inline int hm_cp_ichg_to_ibus_1t1_ma(int ichg_ma, int ibus_max_ma)
{
	return ichg_ma > ibus_max_ma ? ibus_max_ma : ichg_ma;
}

/* 前馈裕量: 让泵有调节余量而不是顶在折返点上(mV, 编译期常量,
 * 非 DT 配置项) */
#define HM_FCHG_VBUS_MARGIN_MV	50

/*
 * 2:1 泵目标 VBUS 前馈估算(fchg 域):
 *   Vbus = 2 × (Vcell + Ichg × R_batt) + Iin × R_cable + 裕量
 *   - vcell 必须是电芯(IR 补偿后)电压, 不能传端子实测电压,
 *     否则电池侧 IR 压降会被重复计算一次;
 *   - Iin 用 Ichg / 2 近似(2:1 理想关系), 线缆压降只作用在输入侧;
 *   - 最后按 [vbus_min, vbus_max] 钳位(手写钳位不依赖内核 clamp)。
 */
static inline int hm_cp_calc_vbus_mv(int vcell_mv, int ichg_ma,
		int r_batt_mohm, int r_cable_mohm,
		int vbus_min_mv, int vbus_max_mv)
{
	int ibus_ma = hm_round_up_div(ichg_ma, 2);
	int vbus;

	vbus = 2 * vcell_mv + 2 * ichg_ma * r_batt_mohm / 1000 +
		ibus_ma * r_cable_mohm / 1000 + HM_FCHG_VBUS_MARGIN_MV;

	if (vbus < vbus_min_mv)
		vbus = vbus_min_mv;
	if (vbus > vbus_max_mv)
		vbus = vbus_max_mv;
	return vbus;
}

/*
 * 1:1 直通(bypass)模式目标 VBUS 前馈估算(fchg 域):
 *   Vbus = Vcell + Ichg × (R_batt + R_cable) + 裕量
 *   - 1:1 下 IBUS = Ichg, 线缆压降按全电流作用(2:1 时只有一半
 *     电流走线缆, 这是两模式前馈的本质差异);
 *   - 电池侧与线缆侧合并成一项: 对适配器而言总回路阻抗就是
 *     两者之和(1:1 无变比折算);
 *   - vcell 同样必须是 IR 补偿后的电芯电压;
 *   - 钳位窗是 bypass 专属窗(约 3.4~4.9V), 与 2:1 的 7~11V 窗
 *     由消费方(fchg_vbus_lo/hi)按会话模式选择。
 */
static inline int hm_cp_calc_vbus_1t1_mv(int vcell_mv, int ichg_ma,
		int r_batt_mohm, int r_cable_mohm,
		int vbus_min_mv, int vbus_max_mv)
{
	int vbus = vcell_mv + ichg_ma * (r_batt_mohm + r_cable_mohm) / 1000 +
		HM_FCHG_VBUS_MARGIN_MV;

	if (vbus < vbus_min_mv)
		vbus = vbus_min_mv;
	if (vbus > vbus_max_mv)
		vbus = vbus_max_mv;
	return vbus;
}

#endif /* __HM_MATH_H__ */
