// SPDX-License-Identifier: GPL-2.0
/*
 * hm_math_test.c - hm_math.h 纯函数的宿主机单测
 *
 * 跑法: make check(本目录)。无内核依赖, 本机无内核树也能跑——
 * 这是框架目前唯一可自动执行的验证门(设计评审 D8):
 * 温控查表/泵折算/前馈这类"错一位就是 1000 倍事故"的逻辑,
 * 改公式或改表先在这里回归再上机。
 *
 * 用例原则: 每个函数至少覆盖 边界含 lo/不含 hi/表外/钳位两侧/
 * 取整方向; 数值来自公式手算, 与实现独立推导(不是抄运行结果)。
 */
#include <stdio.h>

#include "hm_math.h"

/* 测试包装: 保留老签名可读性, 内部调统一接口 */
static inline int hm_cp_ichg_to_ibus_r2(int ichg, int eff, int max)
{ return hm_cp_ichg_to_ibus(ichg, eff, 2, max); }
static inline int hm_cp_ichg_to_ibus_r1(int ichg, int max)
{ return hm_cp_ichg_to_ibus(ichg, 100, 1, max); }
static inline int hm_cp_calc_vbus_r2(int vc, int i, int rb, int rc, int lo, int hi)
{ return hm_cp_calc_vbus(vc, i, rb, rc, 2, lo, hi); }
static inline int hm_cp_calc_vbus_r1(int vc, int i, int rb, int rc, int lo, int hi)
{ return hm_cp_calc_vbus(vc, i, rb, rc, 1, lo, hi); }

static int fails, runs;

#define CHECK_EQ(expr, want) do {					\
	int got_ = (expr);						\
	runs++;								\
	if (got_ != (want)) {						\
		fails++;						\
		printf("FAIL %s:%d  %s = %d, want %d\n",		\
				__FILE__, __LINE__, #expr, got_, (want));	\
	}								\
} while (0)

/* ---- hm_temp_tbl_cur: 温区查表 ---- */
static void test_temp_tbl(void)
{
	/* 33W tbat 表的截取(行间首尾相接) */
	static const struct hm_temp_row tbl[] = {
		{  -200,    0,     0 },
		{     0,   30,   900 },
		{    30,   50,  1500 },
		{   100,  430,  6000 },
		{   550,  900,     0 },
	};
	enum { N = sizeof(tbl) / sizeof(tbl[0]) };

	/* 含 lo 不含 hi 的区间语义 */
	CHECK_EQ(hm_temp_tbl_cur(tbl, N, -200), 0);	/* 首行 lo 边界 */
	CHECK_EQ(hm_temp_tbl_cur(tbl, N, -1), 0);
	CHECK_EQ(hm_temp_tbl_cur(tbl, N, 0), 900);	/* lo 含 */
	CHECK_EQ(hm_temp_tbl_cur(tbl, N, 29), 900);
	CHECK_EQ(hm_temp_tbl_cur(tbl, N, 30), 1500);	/* hi 不含 → 下一行 */
	CHECK_EQ(hm_temp_tbl_cur(tbl, N, 49), 1500);
	CHECK_EQ(hm_temp_tbl_cur(tbl, N, 50), 0);	/* 行间空隙: 禁充方向 */
	CHECK_EQ(hm_temp_tbl_cur(tbl, N, 100), 6000);
	CHECK_EQ(hm_temp_tbl_cur(tbl, N, 429), 6000);
	CHECK_EQ(hm_temp_tbl_cur(tbl, N, 430), 0);	/* 空隙 */
	CHECK_EQ(hm_temp_tbl_cur(tbl, N, 550), 0);
	CHECK_EQ(hm_temp_tbl_cur(tbl, N, 899), 0);
	/* 表外两侧: 禁充方向 */
	CHECK_EQ(hm_temp_tbl_cur(tbl, N, -201), 0);
	CHECK_EQ(hm_temp_tbl_cur(tbl, N, 900), 0);
	CHECK_EQ(hm_temp_tbl_cur(tbl, N, 100000), 0);
	/* 空表 */
	CHECK_EQ(hm_temp_tbl_cur(tbl, 0, 250), 0);
}

/* ---- hm_fchg_nl_step_mv: CC 闭环非线性步长 ---- */
static void test_nl_step(void)
{
	/* 阶梯边界(>= 语义: 边界值取上一档) */
	CHECK_EQ(hm_fchg_nl_step_mv(1000), 180);
	CHECK_EQ(hm_fchg_nl_step_mv(999), 140);
	CHECK_EQ(hm_fchg_nl_step_mv(500), 140);
	CHECK_EQ(hm_fchg_nl_step_mv(499), 80);
	CHECK_EQ(hm_fchg_nl_step_mv(300), 80);
	CHECK_EQ(hm_fchg_nl_step_mv(299), 60);
	CHECK_EQ(hm_fchg_nl_step_mv(150), 60);
	CHECK_EQ(hm_fchg_nl_step_mv(149), 40);
	CHECK_EQ(hm_fchg_nl_step_mv(0), 40);
	CHECK_EQ(hm_fchg_nl_step_mv(5000), 180);

	/* 全档位对齐 20mV 粒度(PPS 规范步进整数倍) */
	CHECK_EQ(hm_fchg_nl_step_mv(1000) % 20, 0);
	CHECK_EQ(hm_fchg_nl_step_mv(140) % 20, 0);
}

/* ---- hm_cp_ichg_to_ibus_ma: 2:1 泵折算 ---- */
static void test_ichg_to_ibus(void)
{
	/* 理想效率: Iin = Iout/2, 向上取整 */
	CHECK_EQ(hm_cp_ichg_to_ibus_r2(6000, 100, 3000), 3000);
	CHECK_EQ(hm_cp_ichg_to_ibus_r2(500, 100, 3000), 250);
	CHECK_EQ(hm_cp_ichg_to_ibus_r2(501, 100, 3000), 251); /* 250.5 进位 */
	/* 非理想效率: 6000mA @90% → ceil(600000/180) = 3334 */
	CHECK_EQ(hm_cp_ichg_to_ibus_r2(6000, 90, 5700), 3334);
	/* 请求上限封顶: 6000mA @80% → ceil(600000/160) = 3750 > 3000 */
	CHECK_EQ(hm_cp_ichg_to_ibus_r2(6000, 80, 3000), 3000);
	/* 非法效率按 100 兜底 */
	CHECK_EQ(hm_cp_ichg_to_ibus_r2(6000, 0, 3000), 3000);
	CHECK_EQ(hm_cp_ichg_to_ibus_r2(6000, -1, 3000), 3000);
}

/* ---- hm_cp_calc_vbus_mv: 2:1 泵前馈 ---- */
static void test_calc_vbus(void)
{
	/* 基准: vcell=4400, ichg=6000, R=50mΩ, 无线缆阻抗
	 *   ibus = ceil(6000/2) = 3000
	 *   vbus = 8800 + 2*6000*50/1000(=600) + 0 + 50 = 9450 */
	CHECK_EQ(hm_cp_calc_vbus_r2(4400, 6000, 50, 0, 7000, 11000), 9450);
	/* 线缆阻抗入项: +3000*100/1000 = 300 → 9750 */
	CHECK_EQ(hm_cp_calc_vbus_r2(4400, 6000, 50, 100, 7000, 11000), 9750);
	/* 上限钳位: 2*5000+600+3000*300/1000(=900)+50 = 11050 → 11000 */
	CHECK_EQ(hm_cp_calc_vbus_r2(5000, 6000, 50, 300, 7000, 11000), 11000);
	/* 下限钳位: 2*3400+0+0+50 = 6850 → 7000 */
	CHECK_EQ(hm_cp_calc_vbus_r2(3400, 0, 50, 0, 7000, 11000), 7000);
	/* 零电流只剩裕量: 2*3500+50 = 7050 */
	CHECK_EQ(hm_cp_calc_vbus_r2(3500, 0, 50, 0, 7000, 11000), 7050);
	/* 取整方向: ichg=6001 → ibus=ceil(6001/2)=3001,
	 * 2*6001*50/1000 = 600.1 截断为 600(C 截断除法, 与原实现一致):
	 * 8800 + 600 + 3001*100/1000(=300 截断) + 50 = 9750 */
	CHECK_EQ(hm_cp_calc_vbus_r2(4400, 6001, 50, 100, 7000, 11000), 9750);
}

/* ---- hm_round_up_div ---- */
static void test_round_up_div(void)
{
	CHECK_EQ(hm_round_up_div(6000, 2), 3000);
	CHECK_EQ(hm_round_up_div(6001, 2), 3001);
	CHECK_EQ(hm_round_up_div(5999, 2), 3000);
	CHECK_EQ(hm_round_up_div(0, 2), 0);
}

/* ---- hm_cp_ichg_to_ibus_1t1_ma: 1:1 直通折算 ---- */
static void test_ichg_to_ibus_1t1(void)
{
	/* 直通无变比: Iin = Iout, 只按上限封顶 */
	CHECK_EQ(hm_cp_ichg_to_ibus_r1(2000, 3000), 2000);
	CHECK_EQ(hm_cp_ichg_to_ibus_r1(3000, 3000), 3000);
	CHECK_EQ(hm_cp_ichg_to_ibus_r1(6000, 3000), 3000);	/* 封顶 */
	CHECK_EQ(hm_cp_ichg_to_ibus_r1(300, 3000), 300);
}

/* ---- hm_cp_calc_vbus_1t1_mv: 1:1 直通前馈 ---- */
static void test_calc_vbus_1t1(void)
{
	/* 基准: vcell=4400, ichg=1500, R_batt=50mΩ, R_cable=100mΩ
	 *   vbus = 4400 + 1500*150/1000(=225) + 50 = 4675
	 * 对照 2:1 同参数只有 8800+150+75+50=9075——线缆压降按全流 */
	CHECK_EQ(hm_cp_calc_vbus_r1(4400, 1500, 50, 100, 3400, 4900),
			4675);
	/* 零电流只剩裕量: 4400 + 50 */
	CHECK_EQ(hm_cp_calc_vbus_r1(4400, 0, 50, 100, 3400, 4900), 4450);
	/* 上限钳位: 4400 + 3000*150/1000(=450) + 50 = 4900 恰在界 */
	CHECK_EQ(hm_cp_calc_vbus_r1(4400, 3000, 50, 100, 3400, 4900),
			4900);
	/* 越上限: ichg=3300 → 4400+495+50=4945 → 钳 4900 */
	CHECK_EQ(hm_cp_calc_vbus_r1(4400, 3300, 50, 100, 3400, 4900),
			4900);
	/* 下限钳位(深放电低温场景): 3500+0+50=3550 > 3400 不触发;
	 * 3350+50=3400 恰在界; 再低钳到 3400 */
	CHECK_EQ(hm_cp_calc_vbus_r1(3350, 0, 50, 100, 3400, 4900), 3400);
	CHECK_EQ(hm_cp_calc_vbus_r1(3200, 0, 50, 100, 3400, 4900), 3400);
	/* 取整方向: ichg=2001 → 2001*150/1000=300.15 截断 300(C 截断) */
	CHECK_EQ(hm_cp_calc_vbus_r1(4400, 2001, 50, 100, 3400, 4900),
			4750);
}

int main(void)
{
	test_temp_tbl();
	test_nl_step();
	test_ichg_to_ibus();
	test_calc_vbus();
	test_round_up_div();
	test_ichg_to_ibus_1t1();
	test_calc_vbus_1t1();

	printf("%d checks, %d failures\n", runs, fails);
	return fails ? 1 : 0;
}
