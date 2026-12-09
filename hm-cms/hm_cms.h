/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2026 ranxuefeng2022
 *
 * hm_cms.h - 温区限流表的公共结构与两套功率档缺省参数
 *
 * 仅供 hm_cms_core.c 包含(数组以 static const 定义于此)。两套参数对应
 * 两种充电功率设计(33W / 44W), 编译期用 HM_CMS_PWR_LEVEL 选缺省套;
 * DT 侧同款二选一: 项目 dtsi 的 &hm_cms 里 include
 * bat_setting/hm_charger_thermal_33w.dtsi 或 _44w.dtsi(未 include /
 * 单表未配时回落这里的代码缺省)。
 *
 * 表形态: 非均匀颗粒度的"阻尼曲线"——低温/高温临界区细密(1~3°C
 * 一行, 台阶 ≤ ~1.2A, 曲线陡: 离限越近压得越狠且无大跳变, 边界
 * 抖动只引起小纹波), 常温全额区粗放(整段一行)。注意: 颗粒度是
 * 斜率的分辨率, 阻尼强度由电流台阶(斜率 dI/dT)表达; 表是 T 的
 * 函数, 不含 dT/dt 预判(温升趋势预判归将来的反馈调节器)。
 *
 * 数值为行业经验占位(标定状态), 上机按电池规格书 + 温升测试核定:
 *   - 电流口径 = 电池侧充电电流(mA), 单电芯 2:1 泵全额 ≈ 2×适配器
 *     电流: 33W(11V/3A)→6A, 44W(11V/4A)→8A(实际再与算法
 *     hm,fchg-ichg-max-ma 及 buck 能力取小);
 *   - tbat: <0°C 禁充, 0~10°C 低温细密回升(~0.2C 起步),
 *     10~43°C 全额, 43~55°C 高温细密阶梯(渐陡), >55°C 禁充;
 *   - tboard(主充 TDIE): 响应快(几十秒), 1°C 颗粒合适; 33W 60°C
 *     起降, 44W 热大 58°C 起降, 65°C 禁充;
 *   - 亮屏/灭屏全额同值(能力不打折), 亮屏高温细密区起点前移
 *     (tbat 40°C / tboard 55~58°C)。
 */
#ifndef __HM_CMS_H__
#define __HM_CMS_H__

/* 温区行结构/查表在 hm-common 的纯函数头(宿主机可单测, 见
 * tests/hm_math_test.c): 本头只保留表内容与档位选择 */
#include "hm_math.h"

/* 功率档选择: 与项目 dtsi 侧 include 的温升参数文件保持一致 */
#define HM_CMS_PWR_33W		33
#define HM_CMS_PWR_44W		44
#ifndef HM_CMS_PWR_LEVEL
#define HM_CMS_PWR_LEVEL	HM_CMS_PWR_33W	/* 实片 缺省 33W 档
						 * (适配器 11V/3A, 与
						 * dtsi include 的 _33w 表
						 * 一致; 44W 项目改此处+
						 * dtsi 同步) */
#endif

/* 温区限流表结构(行结构 struct hm_temp_row 与查表在 hm_math.h;
 * DT 解析见 hm_cms_core.c) */
struct hm_cms_temp_table {
	const char		*name;
	const struct hm_temp_row	*dflt;
	int				dflt_rows;
	struct hm_temp_row		*dt;
	int				dt_rows;
};

/* ================ 33W 档(11V/3A → 电池侧全额 6A) ================ */
static const struct hm_temp_row hm_cms_tbat_33w[] = {
	{  -200,    0,     0 },	/* <0°C 禁充 */
	{     0,   30,   900 },	/* 0~3°C 低温细密回升 */
	{    30,   50,  1500 },
	{    50,   80,  2400 },
	{    80,  100,  4000 },
	{   100,  430,  6000 },	/* 10~43°C 全额(粗放) */
	{   430,  450,  5200 },	/* 高温细密阶梯, 渐陡 */
	{   450,  470,  4200 },
	{   470,  490,  3000 },
	{   490,  510,  2000 },
	{   510,  530,  1200 },
	{   530,  550,   600 },
	{   550,  900,     0 },	/* >55°C 禁充 */
};

static const struct hm_temp_row hm_cms_tboard_33w[] = {
	{  -200,    0,     0 },
	{     0,   30,   900 },
	{    30,   50,  1500 },
	{    50,   80,  2400 },
	{    80,  100,  4000 },
	{   100,  430,  6000 },
	{   430,  450,  5200 },
	{   450,  470,  4200 },
	{   470,  490,  3000 },
	{   490,  510,  2000 },
	{   510,  530,  1200 },
	{   530,  550,   600 },
	{   550,  900,     0 },
};

static const struct hm_temp_row hm_cms_tbat_fchg_on_33w[] = {
	{  -200,    0,     0 },
	{     0,   30,   900 },
	{    30,   50,  1500 },
	{    50,   80,  2400 },
	{    80,  100,  4000 },
	{   100,  400,  6000 },	/* 较凉吃满; 亮屏 40°C 起降(提前 3°C) */
	{   400,  420,  5200 },
	{   420,  440,  4200 },
	{   440,  460,  3200 },
	{   460,  480,  2200 },
	{   480,  500,  1400 },
	{   500,  520,   800 },
	{   520,  550,   400 },
	{   550,  900,     0 },
};

static const struct hm_temp_row hm_cms_tbat_fchg_off_33w[] = {
	{  -200,    0,     0 },
	{     0,   30,   900 },
	{    30,   50,  1500 },
	{    50,   80,  2400 },
	{    80,  100,  4000 },
	{   100,  430,  6000 },
	{   430,  450,  5200 },
	{   450,  470,  4200 },
	{   470,  490,  3000 },
	{   490,  510,  2000 },
	{   510,  530,  1200 },
	{   530,  550,   600 },
	{   550,  900,     0 },
};

static const struct hm_temp_row hm_cms_tboard_fchg_on_33w[] = {
	{  -200,    0,     0 },
	{     0,   30,   900 },
	{    30,   50,  1500 },
	{    50,   80,  2400 },
	{    80,  100,  4000 },
	{   100,  400,  6000 },
	{   400,  420,  5200 },
	{   420,  440,  4200 },
	{   440,  460,  3200 },
	{   460,  480,  2200 },
	{   480,  500,  1400 },
	{   500,  520,   800 },
	{   520,  550,   400 },
	{   550,  900,     0 },
};

static const struct hm_temp_row hm_cms_tboard_fchg_off_33w[] = {
	{  -200,    0,     0 },
	{     0,   30,   900 },
	{    30,   50,  1500 },
	{    50,   80,  2400 },
	{    80,  100,  4000 },
	{   100,  430,  6000 },
	{   430,  450,  5200 },
	{   450,  470,  4200 },
	{   470,  490,  3000 },
	{   490,  510,  2000 },
	{   510,  530,  1200 },
	{   530,  550,   600 },
	{   550,  900,     0 },
};

/* ================ 44W 档(11V/4A → 电池侧全额 8A) ================ */
static const struct hm_temp_row hm_cms_tbat_44w[] = {
	{  -200,    0,     0 },	/* <0°C 禁充 */
	{     0,   30,  1200 },	/* 0~3°C 低温细密回升 */
	{    30,   50,  2000 },
	{    50,   80,  3200 },
	{    80,  100,  5200 },
	{   100,  430,  8000 },	/* 10~43°C 全额(=2×4A; 实际与 fchg-ichg-max 取小) */
	{   430,  450,  6800 },	/* 高温细密阶梯, 渐陡 */
	{   450,  470,  5600 },
	{   470,  490,  4000 },
	{   490,  510,  2600 },
	{   510,  530,  1600 },
	{   530,  550,   800 },
	{   550,  900,     0 },	/* >55°C 禁充 */
};

static const struct hm_temp_row hm_cms_tboard_44w[] = {
	{  -200,    0,     0 },
	{     0,   30,  1200 },
	{    30,   50,  2000 },
	{    50,   80,  3200 },
	{    80,  100,  5200 },
	{   100,  430,  8000 },
	{   430,  450,  6800 },
	{   450,  470,  5600 },
	{   470,  490,  4000 },
	{   490,  510,  2600 },
	{   510,  530,  1600 },
	{   530,  550,   800 },
	{   550,  900,     0 },
};

static const struct hm_temp_row hm_cms_tbat_fchg_on_44w[] = {
	{  -200,    0,     0 },
	{     0,   30,  1200 },
	{    30,   50,  2000 },
	{    50,   80,  3200 },
	{    80,  100,  5200 },
	{   100,  400,  8000 },	/* 较凉吃满; 亮屏 40°C 起降(提前 3°C) */
	{   400,  420,  6800 },
	{   420,  440,  5600 },
	{   440,  460,  4400 },
	{   460,  480,  3000 },
	{   480,  500,  2000 },
	{   500,  520,  1200 },
	{   520,  540,   800 },
	{   540,  550,   400 },
	{   550,  900,     0 },
};

static const struct hm_temp_row hm_cms_tbat_fchg_off_44w[] = {
	{  -200,    0,     0 },
	{     0,   30,  1200 },
	{    30,   50,  2000 },
	{    50,   80,  3200 },
	{    80,  100,  5200 },
	{   100,  430,  8000 },
	{   430,  450,  6800 },
	{   450,  470,  5600 },
	{   470,  490,  4000 },
	{   490,  510,  2600 },
	{   510,  530,  1600 },
	{   530,  550,   800 },
	{   550,  900,     0 },
};

static const struct hm_temp_row hm_cms_tboard_fchg_on_44w[] = {
	{  -200,    0,     0 },
	{     0,   30,  1200 },
	{    30,   50,  2000 },
	{    50,   80,  3200 },
	{    80,  100,  5200 },
	{   100,  400,  8000 },
	{   400,  420,  6800 },
	{   420,  440,  5600 },
	{   440,  460,  4400 },
	{   460,  480,  3000 },
	{   480,  500,  2000 },
	{   500,  520,  1200 },
	{   520,  540,   800 },
	{   540,  550,   400 },
	{   550,  900,     0 },
};

static const struct hm_temp_row hm_cms_tboard_fchg_off_44w[] = {
	{  -200,    0,     0 },
	{     0,   30,  1200 },
	{    30,   50,  2000 },
	{    50,   80,  3200 },
	{    80,  100,  5200 },
	{   100,  430,  8000 },
	{   430,  450,  6800 },
	{   450,  470,  5600 },
	{   470,  490,  4000 },
	{   490,  510,  2600 },
	{   510,  530,  1600 },
	{   530,  550,   800 },
	{   550,  900,     0 },
};

/* 缺省套选择: hm_cms_core.c 经别名引用, 换档只动 HM_CMS_PWR_LEVEL */
#if HM_CMS_PWR_LEVEL == HM_CMS_PWR_33W
#define hm_cms_tbat_dflt			hm_cms_tbat_33w
#define hm_cms_tboard_dflt			hm_cms_tboard_33w
#define hm_cms_tbat_fchg_on_dflt		hm_cms_tbat_fchg_on_33w
#define hm_cms_tbat_fchg_off_dflt		hm_cms_tbat_fchg_off_33w
#define hm_cms_tboard_fchg_on_dflt		hm_cms_tboard_fchg_on_33w
#define hm_cms_tboard_fchg_off_dflt		hm_cms_tboard_fchg_off_33w
#else /* 44W */
#define hm_cms_tbat_dflt			hm_cms_tbat_44w
#define hm_cms_tboard_dflt			hm_cms_tboard_44w
#define hm_cms_tbat_fchg_on_dflt		hm_cms_tbat_fchg_on_44w
#define hm_cms_tbat_fchg_off_dflt		hm_cms_tbat_fchg_off_44w
#define hm_cms_tboard_fchg_on_dflt		hm_cms_tboard_fchg_on_44w
#define hm_cms_tboard_fchg_off_dflt		hm_cms_tboard_fchg_off_44w
#endif

#endif /* __HM_CMS_H__ */
