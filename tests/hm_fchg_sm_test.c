// SPDX-License-Identifier: GPL-2.0
/*
 * hm_fchg_sm_test.c - 快充状态机决策核的宿主单测
 *
 * 验证门(make check): 状态迁移逻辑改一次, 宿主先回归再上机——
 * 喂测量/故障/时钟序列, 断言状态轨迹与关键 io 写序列。
 * 决策核经 struct hm_fchg_io 访问外界, 本文件提供脚本化假后端:
 *   - 读: 按 prop 脚本值(可逐拍改);
 *   - 写: 记录 (prop, val) 日志供断言; 可对指定 prop 注入失败码;
 *   - 时钟: fake.now_ms 手动推进(退避/超时/喂狗全可控)。
 */
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include "../hm-fchg/hm_fchg_sm.h"

static int g_checks, g_fails;
#define CHECK(cond, fmt, ...) do { \
	g_checks++; \
	if (!(cond)) { \
		g_fails++; \
		printf("FAIL %s:%d: " fmt "\n", __func__, __LINE__, \
				##__VA_ARGS__); \
	} \
} while (0)

/* ---- 脚本化假后端 ---- */
#define WR_LOG_MAX 256

struct fake {
	unsigned long	now_ms;
	int		rd_val[FCHG_IO_PROP_NR];	/* 读返回值 */
	int		rd_rc[FCHG_IO_PROP_NR];		/* 读返回码 */
	int		wr_fail_prop;	/* 注入写失败: 该 prop 返回 wr_fail_rc */
	int		wr_fail_rc;
	int		wr_prop[WR_LOG_MAX], wr_val[WR_LOG_MAX];
	int		wr_n;
	int		vote_en[16];
	int		vote_n;
	int		eff_ichg;
	bool		ready;
	int		drv_vbus_ovp;	/* 驱动侧按模式重配的输入 OVP/IBUS OCP
				 * (仿真 set_mode/fast_exit 的副作用; 输入侧
				 * 阈值已非核的 io prop, 归驱动管) */
	int		drv_ibus_ocp;
	int		src_nr;		/* 脚本化源 PDO 列表条数(0=未知) */
	int		src_min_mv[2], src_max_mv[2], src_max_ma[2];
};

static unsigned long fake_now(void *priv) { return ((struct fake *)priv)->now_ms; }
static bool fake_ready(void *priv) { return ((struct fake *)priv)->ready; }

static int fake_rd(void *priv, int prop, int *val)
{
	struct fake *f = priv;

	if (prop < 0 || prop >= FCHG_IO_PROP_NR)
		return -1;
	if (f->rd_rc[prop])
		return f->rd_rc[prop];
	*val = f->rd_val[prop];
	return 0;
}

static int fake_wr(void *priv, int prop, int val)
{
	struct fake *f = priv;

	if (prop == f->wr_fail_prop && f->wr_fail_rc)
		return f->wr_fail_rc;	/* 失败的写不进日志(未生效) */

	/* 写-读镜像(真硬件行为): 使能类/变比/阈值寄存器写后读回即所写;
	 * MODE 写附带仿真驱动 set_mode 的按模式重配(输入侧两路, 每模式
	 * 一组"DT"值: 2:1=12350/5700, 1:1=2x5000/3300);
	 * EXIT_FAST 仿真驱动 fast_exit(停泵 + 回 2:1 组);
	 * REG_RST 复位寄存器组——使能归零、锁存故障清空、变比/阈值回
	 * "DT 重放值"(fake 以 2:1 组占位) */
	if (prop == FCHG_IO_CP_CHG_EN)
		f->rd_val[FCHG_IO_CP_CHG_EN] = val;
	else if (prop == FCHG_IO_CP_SLAVE_EN)
		f->rd_val[FCHG_IO_CP_SLAVE_EN] = val;
	else if (prop == FCHG_IO_CP_MODE) {
		f->rd_val[FCHG_IO_CP_MODE] = val;
		if (val == HM_CP_MODE_1_TO_1) {
			f->drv_vbus_ovp = 10000;
			f->drv_ibus_ocp = 3300;
		} else {
			f->drv_vbus_ovp = 12350;
			f->drv_ibus_ocp = 5700;
		}
	} else if (prop == FCHG_IO_CP_EXIT_FAST) {
		f->rd_val[FCHG_IO_CP_CHG_EN] = 0;
		f->rd_val[FCHG_IO_CP_MODE] = HM_CP_MODE_2_TO_1;
		f->drv_vbus_ovp = 12350;
		f->drv_ibus_ocp = 5700;
	} else if (prop == FCHG_IO_CP_REG_RST) {
		f->rd_val[FCHG_IO_CP_CHG_EN] = 0;
		f->rd_val[FCHG_IO_CP_SLAVE_EN] = 0;
		f->rd_val[FCHG_IO_CP_FAULTS] = 0;
		f->rd_val[FCHG_IO_CP_MODE] = HM_CP_MODE_2_TO_1;
		f->drv_vbus_ovp = 12350;
		f->drv_ibus_ocp = 5700;
	}
	if (f->wr_n < WR_LOG_MAX) {
		f->wr_prop[f->wr_n] = prop;
		f->wr_val[f->wr_n] = val;
	}
	f->wr_n++;
	return 0;
}

static int fake_vote(void *priv, bool en)
{
	struct fake *f = priv;

	if (f->vote_n < 16)
		f->vote_en[f->vote_n] = en;
	f->vote_n++;
	return 0;
}

static int fake_ichg(void *priv) { return ((struct fake *)priv)->eff_ichg; }

static int fake_src_cap(void *priv, struct fchg_src_caps *out)
{
	struct fake *f = priv;
	int i;

	out->nr = f->src_nr;
	for (i = 0; i < f->src_nr && i < FCHG_SRC_PDO_MAX; i++) {
		out->pdo[i].min_mv = f->src_min_mv[i];
		out->pdo[i].max_mv = f->src_max_mv[i];
		out->pdo[i].max_ma = f->src_max_ma[i];
	}
	return 0;
}

/* 写日志查询: 最后一次匹配的写值; 没写过返回 0 */
static int fake_wr_find(struct fake *f, int prop, int *val)
{
	int i;

	for (i = f->wr_n - 1; i >= 0; i--)
		if (f->wr_prop[i] == prop) {
			*val = f->wr_val[i];
			return 1;
		}
	return 0;
}

static int fake_wr_count(struct fake *f, int prop)
{
	int i, n = 0;

	for (i = 0; i < f->wr_n && i < WR_LOG_MAX; i++)
		if (f->wr_prop[i] == prop)
			n++;
	return n;
}

/* 写日志序位查询: 自 from 起第一个 (prop, val) 的下标, 无则 -1。
 * bypass 切换时序断言用: 各步写入必须严格递增(fchg_max 内联来自
 * hm_fchg_sm.h, 本文件已 include) */
static int fake_wr_idx(struct fake *f, int prop, int val, int from)
{
	int i;

	for (i = fchg_max(from, 0); i < f->wr_n && i < WR_LOG_MAX; i++)
		if (f->wr_prop[i] == prop && f->wr_val[i] == val)
			return i;
	return -1;
}

/* ---- 测试脚手架 ---- */
struct h {
	struct hm_fchg_algo	a;
	struct fake		fk;
	struct hm_chg_ctx	ctx;
	struct hm_fchg_io	io;	/* 实例私有(priv 指回 fake) */
};

static void h_init(struct h *h)
{
	memset(h, 0, sizeof(*h));

	h->io = (struct hm_fchg_io){
		.priv		= &h->fk,
		.now_ms		= fake_now,
		.ready		= fake_ready,
		.rd		= fake_rd,
		.wr		= fake_wr,
		.vote_suspend	= fake_vote,
		.effective_ichg	= fake_ichg,
		.src_pdo_get	= fake_src_cap,
	};
	h->a.io = &h->io;

	/* 缺省配置(与 hm_fchg_psy.c parse_dt 的 DT 缺省一致);
	 * bypass_enter_ma 缺省 0 = 直通关闭——既有用例的限流脚本
	 * (如 T7h 的 1000mA 开泵地板)不受新路径影响, bypass 用例
	 * 自行打开 */
	h->a.cfg = (struct hm_fchg_cfg){
		.ichg_max_ma = 6000, .ibus_max_ma = 3000,
		.vbus_min_mv = 7000, .vbus_max_mv = 11000, .cv_step_ma = 200,
		.tbat_min_dc = 160, .tbat_max_dc = 450, .tboard_max_dc = 600,
		.pump_add_ibus_ma = 2800, .pump_shed_ibus_ma = 1200,
		.pump_imbal_ibus_ma = 1000,
		.bypass_enter_ma = 0,
		.bypass_return_ma = 2600,
		.bypass_ichg_max_ma = 3000,
		.bypass_vbus_min_mv = 3400, .bypass_vbus_max_mv = 4900,
		.bypass_pump_add_ibus_ma = 0,     /* 缺省: 单泵 bypass */
		.bypass_pump_shed_ibus_ma = 0,
	};
	hm_fchg_sm_init(&h->a);
	/* 兜底必须在 init 之后写: init 清零该字段, 写在前是死赋值
	 * (glue 的 probe 同款次序, 见 fchg_psy.c) */
	h->a.master_vbat_ovp_mv = 4550;

	/* 缺省 ctx: 常温 PPS 头, 电量中段 */
	h->a.proto_req = FCHG_PROTO_PPS;	/* 引擎缺省(策略归引擎) */
	h->ctx = (struct hm_chg_ctx){
		.usb = {
			.chg_type = 14,	/* 历史检测档(核已不消费, 仅日志) */
			.fast_cap = { .pps = true },
			.usb_online = true,
			.vbus_mv = 9000, .ibus_ma = 2000, .tboard = 300,
		},
		.bat = {
			.vbat_mv = 4000, .ibat_ma = 4000,
			.batt_r_mohm = 50, .tbat = 250,
			.series_cells = 1,
		},
		.cms = {
			.fv_mv = 4500, .iterm_ma = 300,
		},
	};
	h->a.ctx = &h->ctx;
	h->a.enable = true;

	/* 缺省假后端: 依赖就绪, 泵正常在开关无故障 */
	h->fk.ready = true;
	h->fk.eff_ichg = 6000;
	h->fk.rd_val[FCHG_IO_CP_VBUS_MV] = 9000;	/* 泵 ADC 正常值 */
	h->fk.rd_val[FCHG_IO_CP_SWITCHING] = 1;
	h->fk.rd_val[FCHG_IO_CP_MODE] = HM_CP_MODE_2_TO_1;
	h->fk.rd_val[FCHG_IO_CP_VBAT_OVP_MV] = 4550;
	h->fk.drv_vbus_ovp = 12350;	/* 干净 2:1 组 */
	h->fk.drv_ibus_ocp = 5700;
	h->fk.rd_val[FCHG_IO_CP_EFF_PCT] = 100;	/* 泵效率(理想档) */
}

/* 一拍: 引擎 SET 的宿主等价(含电池侧数据刷新——新鲜度判据
 * 的引擎侧语义; 要测陈旧场景则手动钉住 ctx.bat.meas_ms) */
static void step(struct h *h)
{
	h->ctx.bat.meas_ms = h->fk.now_ms;
	hm_fchg_sm_tick(&h->a);
}

static const char *st(struct h *h) { return hm_fchg_state_name[h->a.state]; }

/* 走完进场景话四拍: IDLE→SUSPEND→PPS_REQ→PUMP_EN→CC */
static void enter_cc(struct h *h)
{
	step(h);
	step(h);
	step(h);
	step(h);
	step(h);	/* 第 5 拍: 起振确认 */
}

/* 走完退场两拍: EXIT_STOP(VBUS 已 5V)→EXIT_RESUME→IDLE */
static void finish_exit(struct h *h)
{
	h->fk.rd_val[FCHG_IO_CP_VBUS_MV] = 5000;
	h->ctx.bat.vbat_mv = 4460;
	step(h);
	step(h);
}

/* ---- T1: 正常快充会话全轨迹 ---- */
static void t1_full_session(void)
{
	struct h h;
	int v;

	h_init(&h);

	step(&h);	CHECK(h.a.state == HM_FCHG_ST_SUSPEND, "t0 %s", st(&h));
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_FAST_REQ, "t1 %s", st(&h));
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_PUMP_EN, "t2 %s", st(&h));

	/* PUMP_EN 受理拍: vbus 9000 在 [2*4000+200, 2*(4550-50)] 窗内
	 * → 写 CHG_EN, 本拍 KEEP 等软启动 */
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_PUMP_EN, "t3 accept %s",
			st(&h));
	CHECK(fake_wr_find(&h.fk, FCHG_IO_CP_CHG_EN, &v) && v == 1, "pump on");
	/* 确认拍: 使能位在+起振 → 进 CC */
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_CC, "t4 confirm %s", st(&h));
	CHECK(fake_wr_find(&h.fk, FCHG_IO_FAST_MODE, &v) &&
			v == 1, "fast mode enter");
	CHECK(fake_wr_find(&h.fk, FCHG_IO_USB_VBUS_REQ_MV, &v) && v >= 7000,
			"pps vbus req");

	/* CC 稳态: 电芯电压离 fv-20 还远, 保持 CC */
	for (int i = 0; i < 3; i++) {
		h.fk.now_ms += 1000;
		step(&h);
		CHECK(h.a.state == HM_FCHG_ST_CC, "cc hold %d: %s", i, st(&h));
	}

	/* fv-10 = 4490(CV_ENTER=10): 4480 仍 CC, 4495 转 CV */
	h.ctx.bat.vbat_mv = 4480;
	h.fk.now_ms += 1000;
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_CC, "pre-cv %s", st(&h));
	h.ctx.bat.vbat_mv = 4495;
	h.fk.now_ms += 1000;
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_CV, "enter cv %s", st(&h));

	/* CV: ibat 压到 iterm(300) 以下, 连续 3 拍 → 截止 */
	h.ctx.bat.ibat_ma = 200;
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_CV, "term 1/3");
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_CV, "term 2/3");
	h.fk.now_ms += 1000;
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_EXIT_STOP, "term %s", st(&h));
	CHECK(h.a.done_latch, "done latch");

	finish_exit(&h);
	CHECK(h.a.state == HM_FCHG_ST_IDLE, "idle %s", st(&h));
	CHECK(fake_wr_find(&h.fk, FCHG_IO_FAST_MODE, &v) &&
			v == 0, "fast mode exit");
	CHECK(h.a.done_latch, "latch kept after session");

	/* done_latch 挡重进: 门开着也不再入泵(补电归主充) */
	h.fk.now_ms += 10000;
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_IDLE, "no re-entry: %s", st(&h));
}

/* ---- T2: PPS 请求写 -EAGAIN → 重试用尽 → fault abort → 退避 ---- */
static void t2_backoff(void)
{
	struct h h;

	h_init(&h);
	step(&h);	/* SUSPEND: vote(true) */
	step(&h);	/* PPS_REQ 迁移完成(本拍还没跑 st_fast_req) */

	/* 注入: 电压请求写恒 -EAGAIN(检测未完成的瞬态错误) */
	h.fk.wr_fail_prop = FCHG_IO_USB_VBUS_REQ_MV;
	h.fk.wr_fail_rc = -EAGAIN;

	for (int i = 0; i < 4; i++) {
		h.fk.now_ms += 1000;
		step(&h);
		CHECK(h.a.state == HM_FCHG_ST_FAST_REQ, "retry %d: %s", i, st(&h));
	}
	CHECK(h.a.fast_enter_retry == 4, "retry counted %d", h.a.fast_enter_retry);

	/* 第 5 次失败: 计数到上限 → abort(fault) → EXIT_STOP */
	h.fk.now_ms += 1000;
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_EXIT_STOP, "abort %s", st(&h));
	CHECK(h.a.fail_count == 1, "fail counted");
	CHECK(h.a.fast_enter_retry == 0, "D2 exit cleaned pps_enter_retry");

	finish_exit(&h);
	CHECK(h.a.state == HM_FCHG_ST_IDLE, "idle");

	/* 退避期内(FCHG_RETRY_BACKOFF_MS=3s)不重进 */
	h.fk.wr_fail_prop = 0;	/* 解除注入 */
	h.fk.now_ms += 2000;
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_IDLE, "backoff hold: %s", st(&h));

	/* 退避到点: 重新入会话 */
	h.fk.now_ms += 1100;	/* 总计 >3s */
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_SUSPEND, "re-enter %s", st(&h));
	CHECK(h.a.fail_count == 1, "fail_count kept until pump starts");
}

/* ---- T3: CC 中限流消失 → 策略退出(非故障, 不退避, 立即重进) ---- */
static void t3_policy_exit(void)
{
	struct h h;
	int v;

	h_init(&h);
	enter_cc(&h);
	CHECK(h.a.state == HM_FCHG_ST_CC, "cc %s", st(&h));

	h.fk.eff_ichg = 0;	/* cms 限流收回 */
	h.fk.now_ms += 1000;
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_EXIT_STOP, "abort %s", st(&h));
	CHECK(h.a.fail_count == 0, "non-fault: no fail count");

	finish_exit(&h);
	CHECK(h.a.state == HM_FCHG_ST_IDLE, "idle");
	CHECK(fake_wr_find(&h.fk, FCHG_IO_CP_CHG_EN, &v) && v == 0,
			"pump off during exit");

	/* 非故障退出无退避: 限流恢复立即重进 */
	h.fk.eff_ichg = 6000;
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 9000;
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_SUSPEND, "re-enter %s", st(&h));
}

/* ---- T4: CC 中安全故障(基线外新故障位) → 立即 abort ---- */
static void t4_safety_fault(void)
{
	struct h h;

	h_init(&h);
	enter_cc(&h);

	h.fk.rd_val[FCHG_IO_CP_FAULTS] = HM_CP_FAULT_VBAT_OVP;
	h.fk.now_ms += 1000;
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_EXIT_STOP, "fault abort %s",
			st(&h));
	CHECK(h.a.fail_count == 1, "fail counted");
}

/* ---- T5: 门收回(适配器在)→有序退出; 拔线→快速通道 ---- */
static void t5_disable_paths(void)
{
	struct h h;
	int v, cnt;

	h_init(&h);
	enter_cc(&h);
	CHECK(h.a.state == HM_FCHG_ST_CC, "cc");

	/* 5a: 收回放行, 适配器还在 → 同拍进 EXIT_STOP 编排 */
	h.a.enable = false;
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_EXIT_STOP, "reclaim %s",
			st(&h));
	CHECK(fake_wr_find(&h.fk, FCHG_IO_CP_CHG_EN, &v) && v == 0,
			"pump stopped");

	finish_exit(&h);
	CHECK(h.a.state == HM_FCHG_ST_IDLE, "idle");

	/* 5b: 重入会话到 CC 后拔线 → 快速通道直跳 IDLE
	 * (vbat 回中段: 4460 时开泵窗口下限 9120 > 实测 9000,
	 *  PUMP_EN 会正确地抬压重试, 走不到 CC) */
	h.a.enable = true;
	h.ctx.bat.vbat_mv = 4000;
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 9000;	/* 恢复泵 ADC 正常值 */
	h.fk.now_ms += 1000;
	enter_cc(&h);
	CHECK(h.a.state == HM_FCHG_ST_CC, "cc again");

	cnt = fake_wr_count(&h.fk, FCHG_IO_FAST_MODE);
	h.ctx.usb.usb_online = false;
	h.a.enable = false;
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 11000;	/* VBUS 残值高压 */
	h.fk.now_ms += 1000;
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_IDLE, "unplug fast path %s",
			st(&h));
	CHECK(h.a.done_latch == false, "latch cleared on unplug");
	CHECK(fake_wr_find(&h.fk, FCHG_IO_CP_CHG_EN, &v) && v == 0,
			"pump off on unplug");
	CHECK(fake_wr_count(&h.fk, FCHG_IO_FAST_MODE) == cnt,
			"no proto write on unplug fast path");
	CHECK(h.fk.vote_n >= 2, "resume voted(suspend+resume)");
}

/* ---- T6: D2 收尸契约(exit 清 + entry 兜底清) ---- */
static void t6_priv_reset(void)
{
	struct h h;

	h_init(&h);
	enter_cc(&h);

	/* 泵停摆去抖: switching=0 连续 2 拍(未达 3 拍阈值) */
	h.fk.rd_val[FCHG_IO_CP_SWITCHING] = 0;
	h.fk.now_ms += 1000; step(&h);
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.cp_off_hits == 2, "debounce counting %d", h.a.cp_off_hits);
	CHECK(h.a.state == HM_FCHG_ST_CC, "still cc");

	/* 温度越界 abort → 离开 CC 必清 cp_off_hits */
	h.ctx.bat.tbat = 500;
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.state == HM_FCHG_ST_EXIT_STOP, "temp abort");
	CHECK(h.a.cp_off_hits == 0, "D2 exit cleanup");

	/* EXIT_STOP 中拔线 → IDLE entry 兜底清 sent/exit_5v_sent */
	h.a.exit_5v_sent = true;	/* 模拟 5V 已发 */
	h.ctx.usb.usb_online = false;
	h.a.enable = false;
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.state == HM_FCHG_ST_IDLE, "unplug during exit");
	CHECK(h.a.exit_5v_sent == false, "D2 idle entry cleanup");
	CHECK(h.a.vbus_sent_mv == 0 && h.a.ibus_sent_ma == 0, "sent cleared");
}


/* ---- T7: 开泵窗口全家族(过低/过高/重试用尽/故障退让/EIO) ---- */
static void t7_pump_window(void)
{
	struct h h;
	int v, v0;

	/* 7a: 实测过低(8000 < 2*4000+200)→ 抬压一档 KEEP 重试 */
	h_init(&h);
	step(&h); step(&h); step(&h);	/* → PUMP_EN */
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 8000;
	v0 = h.a.vbus_req_mv;
	step(&h);
	CHECK(h.a.state == HM_FCHG_ST_PUMP_EN, "low keep: %s", st(&h));
	CHECK(h.a.pump_start_retry == 1, "retry counted");
	CHECK(h.a.vbus_req_mv > v0, "nudged up %d -> %d", v0,
			h.a.vbus_req_mv);

	/* 7b: 抬进窗内(9000)→ 受理 + 确认两拍到 CC, D2 清 retry */
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 9000;
	step(&h);			/* 受理: 写 CHG_EN */
	step(&h);			/* 确认: 起振 → CC */
	CHECK(h.a.state == HM_FCHG_ST_CC, "window ok: %s", st(&h));
	CHECK(h.a.pump_start_retry == 0, "D2 exit cleaned retry");

	/* 7c: 实测过高(9500 > 2*(4550-50)=9000)→ 降档 */
	h_init(&h);
	step(&h); step(&h); step(&h);
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 9500;
	v0 = h.a.vbus_req_mv;
	step(&h);
	CHECK(h.a.state == HM_FCHG_ST_PUMP_EN, "high keep: %s", st(&h));
	CHECK(h.a.vbus_req_mv < v0, "nudged down %d -> %d", v0,
			h.a.vbus_req_mv);

	/* 7d: 窗口重试用尽(4 拍都够不着)→ abort(fault) */
	h_init(&h);
	step(&h); step(&h); step(&h);
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 8000;
	step(&h); step(&h); step(&h);	/* retry 1~3 */
	step(&h);			/* ++pump_start_retry=4 > 3 */
	CHECK(h.a.state == HM_FCHG_ST_EXIT_STOP, "retry exhausted: %s", st(&h));
	CHECK(h.a.fail_count == 1, "fault counted");

	/* 7e: 开泵写失败 + OVP 类新故障 → 低压方向退让 + REG_RST 清基线 */
	h_init(&h);
	step(&h); step(&h); step(&h);
	h.fk.wr_fail_prop = FCHG_IO_CP_CHG_EN;
	h.fk.wr_fail_rc = -ENOENT;		/* 非 -EIO: 走退让重试 */
	h.fk.rd_val[FCHG_IO_CP_FAULTS] = HM_CP_FAULT_VBAT_OVP;
	v0 = h.a.vbus_req_mv;
	step(&h);
	CHECK(h.a.state == HM_FCHG_ST_PUMP_EN, "ovp retry: %s", st(&h));
	CHECK(h.a.vbus_req_mv < v0, "ovp nudged down %d -> %d", v0,
			h.a.vbus_req_mv);
	CHECK(fake_wr_find(&h.fk, FCHG_IO_CP_REG_RST, &v) && v == 1,
			"reg rst written");
	CHECK(h.a.master_faults_base == 0, "baseline cleared after rst");
	h.fk.wr_fail_prop = 0;
	h.fk.wr_fail_rc = 0;

	/* 7f: -EIO(引脚自检失败)→ 不重试直接 abort */
	h_init(&h);
	step(&h); step(&h); step(&h);
	h.fk.wr_fail_prop = FCHG_IO_CP_CHG_EN;
	h.fk.wr_fail_rc = -EIO;
	step(&h);
	CHECK(h.a.state == HM_FCHG_ST_EXIT_STOP, "eio abort: %s", st(&h));
	CHECK(h.a.fail_count == 1, "eio fault counted");

	/* 7g: precheck 的 OVP 天花板——前馈(ichg×R 项)算出高于
	 * 2×(OVP-50) 的初值直接钳到窗口上限, 不留给 PUMP_EN 逐档
	 * -100mV 走下来白烧预算; OVP 未知(0)不钳, 与窗口判定缺省
	 * 一致(两侧同开同关) */
	h_init(&h);
	h.ctx.bat.vbat_mv = 4380;
	h.ctx.bat.ibat_ma = 0;		/* vcell=4380: 前馈 9410 > 上限 9000 */
	step(&h);			/* IDLE: precheck 完成初值 */
	CHECK(h.a.state == HM_FCHG_ST_SUSPEND, "7g precheck pass: %s",
			st(&h));
	CHECK(h.a.vbus_req_mv == 2 * (4550 - 50), "7g clamped: %d",
			h.a.vbus_req_mv);

	h_init(&h);
	h.ctx.bat.vbat_mv = 4380;
	h.ctx.bat.ibat_ma = 0;
	h.fk.rd_val[FCHG_IO_CP_VBAT_OVP_MV] = 0;	/* OVP 不可知 */
	h.a.master_vbat_ovp_mv = 0;
	step(&h);
	/* 9410 是未落格的原值(落格只在 apply 内做, vbus_sent 才是
	 * 9400)——断言的是 precheck 的钳位行为, 不是网格 */
	CHECK(h.a.vbus_req_mv == 9410, "7g no ceiling keeps ff: %d",
			h.a.vbus_req_mv);

	/* 7h: 适配器稳态 sag 250mV——旧"拍顶 apply + 拍中读"的差一拍
	 * 交错下第 4 拍空烧完重试预算 abort 的档位; 读-调-发同拍后
	 * 每档重试都判已稳态读数, 3 档内收敛进 CC(写请求在下拍生效) */
	h_init(&h);
	h.fk.eff_ichg = 1000;		/* IR 项薄: 初值落在开泵地板
					 * (2*4000+200=8200) */
	step(&h); step(&h); step(&h);	/* → PUMP_EN, 初值已发 */
	{
		int i;

		for (i = 0; i < 6 && h.a.state == HM_FCHG_ST_PUMP_EN; i++) {
			/* 稳态模型: 实测 = 上一笔成功下发请求 - sag */
			h.fk.rd_val[FCHG_IO_CP_VBUS_MV] =
					h.a.vbus_sent_mv - 250;
			h.fk.now_ms += 1000;
			step(&h);
		}
		CHECK(h.a.state == HM_FCHG_ST_CC, "7h converges: %s", st(&h));
		CHECK(h.a.fail_count == 0, "7h no fail burn");
	}
}

/* ---- T18: 退出 VBUS 超时强放 + 停振确认续期(只一次) ---- */
static void t18_exit_timeout(void)
{
	struct h h;

	/* a) 泵已停: 首个 10s 超时即强放进 EXIT_RESUME(不续期) */
	h_init(&h);
	enter_cc(&h);
	h.a.enable = false;
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 11000;	/* 高压永不跌 */
	h.fk.rd_val[FCHG_IO_CP_SWITCHING] = 0;		/* 泵已停 */
	h.fk.now_ms += 1000;
	step(&h);			/* CC → EXIT_STOP(entry 武装 10s) */
	CHECK(h.a.state == HM_FCHG_ST_EXIT_STOP, "in exit: %s", st(&h));
	h.fk.now_ms += 9900;
	step(&h);			/* 未到点: 继续等 */
	CHECK(h.a.state == HM_FCHG_ST_EXIT_STOP, "waiting: %s", st(&h));
	h.fk.now_ms += 500;		/* 过点 */
	step(&h);
	CHECK(h.a.state == HM_FCHG_ST_EXIT_RESUME, "force proceed: %s",
			st(&h));
	CHECK(h.a.exit_extended == false, "no extension needed");

	/* b) 停泵写被无视(泵仍在开关): 超时续期一次挡双路同充,
	 * 二次超时无条件放行 */
	h_init(&h);
	enter_cc(&h);
	h.a.enable = false;
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 11000;
	h.fk.rd_val[FCHG_IO_CP_SWITCHING] = 1;	/* 命令被无视 */
	h.fk.now_ms += 1000;
	step(&h);			/* → EXIT_STOP */
	h.fk.now_ms += 10500;
	step(&h);			/* 首次超时: 泵在开关 → 续期 */
	CHECK(h.a.state == HM_FCHG_ST_EXIT_STOP, "extended: %s", st(&h));
	CHECK(h.a.exit_extended, "extension granted");
	h.fk.now_ms += 10500;
	step(&h);			/* 二次超时: 无条件放行 */
	CHECK(h.a.state == HM_FCHG_ST_EXIT_RESUME, "second force: %s",
			st(&h));

	/* 收尾到 IDLE: 续期标志随会话末梢清(D2 兜底, 拔线直跳同款) */
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 5000;
	h.ctx.bat.vbat_mv = 4400;		/* < fv-30: 不等浮高 */
	step(&h);
	CHECK(h.a.state == HM_FCHG_ST_IDLE, "idle: %s", st(&h));
	CHECK(h.a.exit_extended == false, "flag cleared at session end");
}

/* ---- T8: CV 阶梯降流(触发/只降不升) + 请求压到 iterm 截止 ---- */
static void t8_cv_taper(void)
{
	struct h h;

	h_init(&h);
	enter_cc(&h);
	h.ctx.bat.vbat_mv = 4495;		/* >= fv-10: 转 CV(CV_ENTER=10) */
	h.fk.now_ms += 1000;
	step(&h);
	CHECK(h.a.state == HM_FCHG_ST_CV, "in cv: %s", st(&h));
	CHECK(h.a.ichg_req_ma == 6000, "start taper from 6000");

	/* 贴近 fv-10(4515 >= 4490)累计去抖(CV_STEP_HITS=5): 进 CV 的
	 * 迁移拍跑的是 run_cc 不计数, CV 首拍从 1 计——补 4 拍到 4
	 * 都不满, 第 5 拍降一档 200 */
	h.ctx.bat.vbat_mv = 4515;
	for (int i = 0; i < 4; i++) {
		h.fk.now_ms += 1000;
		step(&h);
		CHECK(h.a.ichg_req_ma == 6000, "debounce %d no taper", i);
	}
	h.fk.now_ms += 1000;
	step(&h);
	CHECK(h.a.ichg_req_ma == 5800, "tapered to %d", h.a.ichg_req_ma);

	/* 电压回落(4485 < 4490): 只降不升, 设定保持 */
	h.ctx.bat.vbat_mv = 4485;
	h.fk.now_ms += 1000;
	step(&h);
	CHECK(h.a.ichg_req_ma == 5800, "monotonic down-only: %d",
			h.a.ichg_req_ma);

	/* 持续贴近: 一路降到 iterm 地板 → 请求截止路径(第二条)
	 * (每档 5 拍去抖, 5800→300 约 28 档 ≈ 140 拍, 界放宽到 200) */
	h.ctx.bat.vbat_mv = 4515;
	for (int i = 0; i < 200 && h.a.state == HM_FCHG_ST_CV; i++) {
		h.fk.now_ms += 1000;
		step(&h);
	}
	CHECK(h.a.state == HM_FCHG_ST_EXIT_STOP, "req floor term: %s", st(&h));
	CHECK(h.a.done_latch, "done latch via request floor");
	CHECK(h.a.ichg_req_ma <= h.ctx.cms.iterm_ma, "floored at %d",
			h.a.ichg_req_ma);
}

/* ---- T9: 连续失败 5 次 → fail_locked 锁死 → 拔线清锁 ---- */
static void t9_fail_lock(void)
{
	struct h h;

	h_init(&h);
	for (int i = 0; i < 5; i++) {
		/* 每会话: 开泵即 -EIO 失败 → abort → EXIT_STOP */
		h.fk.wr_fail_prop = FCHG_IO_CP_CHG_EN;
		h.fk.wr_fail_rc = -EIO;
		step(&h); step(&h); step(&h); step(&h);
		CHECK(h.a.state == HM_FCHG_ST_EXIT_STOP, "fail %d: %s", i + 1,
				st(&h));
		CHECK(h.a.fail_count == i + 1, "fail count %d", h.a.fail_count);
		finish_exit(&h);
		/* 恢复窗口值 + 推进退避(非锁定失败有 3s 退避) */
		h.fk.wr_fail_prop = 0;
		h.fk.wr_fail_rc = 0;
		h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 9000;
		h.ctx.bat.vbat_mv = 4000;
		h.fk.now_ms += 3100;
	}
	CHECK(h.a.fail_count >= 5, "locked after 5 (derived)");

	/* 锁死: 退避/时钟都不救, 门开着也不重进 */
	h.fk.now_ms += 60000;
	step(&h);
	CHECK(h.a.state == HM_FCHG_ST_IDLE, "locked: %s", st(&h));

	/* 拔线清锁 → 重插可重进 */
	h.ctx.usb.usb_online = false;
	h.a.enable = false;
	h.fk.now_ms += 1000;
	step(&h);
	CHECK(h.a.fail_count == 0, "unlocked on unplug");
	h.ctx.usb.usb_online = true;
	h.a.enable = true;
	h.fk.now_ms += 1000;
	step(&h);
	CHECK(h.a.state == HM_FCHG_ST_SUSPEND, "re-enter after unlock: %s",
			st(&h));
}

/* ---- T10: PPS 喂狗(>5s 值不变也强制重发) ---- */
static void t10_pps_keepalive(void)
{
	struct h h;
	int c0, c1;

	h_init(&h);
	enter_cc(&h);

	/* 稳态: ibus 实测=目标(3000)在死区内 → 值不变不重发 */
	h.ctx.usb.ibus_ma = 3000;
	h.fk.now_ms += 1000;
	step(&h);
	c0 = fake_wr_count(&h.fk, FCHG_IO_USB_VBUS_REQ_MV);
	h.fk.now_ms += 1000;
	step(&h);
	CHECK(fake_wr_count(&h.fk, FCHG_IO_USB_VBUS_REQ_MV) == c0,
			"steady: no rewrite");

	/* 时钟推进 >5s: 值没变也强制重发(PD 10s 规范的喂狗) */
	h.fk.now_ms += 6000;
	step(&h);
	c1 = fake_wr_count(&h.fk, FCHG_IO_USB_VBUS_REQ_MV);
	CHECK(c1 == c0 + 1, "keepalive rewrite: %d -> %d", c0, c1);

	/* 重发后重新计时: 1s 内不再重发 */
	h.fk.now_ms += 1000;
	step(&h);
	CHECK(fake_wr_count(&h.fk, FCHG_IO_USB_VBUS_REQ_MV) == c1,
			"no rewrite within window");
}


/* ---- T11: 双泵板——主先开, 电流迟滞加减从泵 ---- */
static void t11_dual_pump(void)
{
	struct h h;
	int v;

	h_init(&h);
	h.fk.rd_val[FCHG_IO_CP_PUMPS_AVAIL] = 2;
	enter_cc(&h);
	CHECK(h.a.state == HM_FCHG_ST_CC, "cc");
	CHECK(fake_wr_count(&h.fk, FCHG_IO_CP_SLAVE_EN) == 0,
			"master-first: no slave write at start");

	/* a: 实测爬过加泵门(2800) → 开从泵 */
	h.ctx.usb.ibus_ma = 2900;
	h.fk.rd_val[FCHG_IO_CP_SLAVE_SWITCHING] = 1;
	h.fk.now_ms += 1000; step(&h);
	CHECK(fake_wr_find(&h.fk, FCHG_IO_CP_SLAVE_EN, &v) && v == 1,
			"slave on");
	CHECK(h.a.slave_on, "slave_on flag");

	/* b: 迟滞中间带(1200 < 1500 < 2800) → 保持 */
	h.ctx.usb.ibus_ma = 1500;
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.slave_on, "hysteresis hold");

	/* c: 低电流去抖 2 拍 → 减泵 */
	h.ctx.usb.ibus_ma = 1000;
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.slave_on, "shed debounce 1/2");
	h.fk.now_ms += 1000; step(&h);
	CHECK(!h.a.slave_on, "slave shed");
	CHECK(fake_wr_find(&h.fk, FCHG_IO_CP_SLAVE_EN, &v) && v == 0,
			"slave off written");

	/* d: 电流回升重新加泵, 之后门收回 → 退场关从泵 */
	h.ctx.usb.ibus_ma = 2900;
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.slave_on, "slave re-on");
	h.a.enable = false;
	step(&h);		/* 同拍进 EXIT_STOP 并关从泵 */
	CHECK(fake_wr_find(&h.fk, FCHG_IO_CP_SLAVE_EN, &v) && v == 0,
			"slave off on exit");
}

/* ---- T11b: 从泵起振失败 → 撤回 + 本会话禁再开 ---- */
static void t11b_slave_ban(void)
{
	struct h h;
	int v;

	h_init(&h);
	h.fk.rd_val[FCHG_IO_CP_PUMPS_AVAIL] = 2;
	h.fk.rd_val[FCHG_IO_CP_SLAVE_SWITCHING] = 0;	/* 从泵永不起振 */
	h.fk.rd_val[FCHG_IO_CP_SLAVE_EN] = 1;	/* 命令位在(非自清) */
	enter_cc(&h);

	h.ctx.usb.ibus_ma = 2900;
	h.fk.now_ms += 1000; step(&h);	/* 请求开 */
	CHECK(h.a.slave_on, "requested");
	h.fk.now_ms += 1000; step(&h);	/* start_hits 1 */
	h.fk.now_ms += 1000; step(&h);	/* 2 */
	CHECK(h.a.slave_on, "still waiting 2/3");
	h.fk.now_ms += 1000; step(&h);	/* 3 → 撤回+禁 */
	CHECK(!h.a.slave_on, "shed after no-start");
	CHECK(h.a.slave_banned, "banned");
	CHECK(fake_wr_find(&h.fk, FCHG_IO_CP_SLAVE_EN, &v) && v == 0,
			"slave off written");

	/* 禁令生效: 电流再高也不自动加泵; 且目标封到单泵容量
	 * (6000/2=3000, 防闭环拿双泵目标逼死主泵) */
	h.fk.now_ms += 1000; step(&h);
	h.fk.now_ms += 1000; step(&h);
	CHECK(!h.a.slave_on, "banned holds");
	CHECK(h.a.ichg_req_ma == 3000, "target halved after ban: %d",
			h.a.ichg_req_ma);
	CHECK(fake_wr_find(&h.fk, FCHG_IO_CP_SLAVE_EN, &v) && v == 0,
			"no re-enable");
}

/* ---- T12: 单泵板回归——任何电流都不碰从泵 ---- */
static void t12_single_board_no_slave(void)
{
	struct h h;

	h_init(&h);		/* PUMPS_AVAIL 缺省 0 → 按 1 */
	enter_cc(&h);
	CHECK(h.a.pumps_avail == 1, "single board avail");

	h.ctx.usb.ibus_ma = 4500;		/* 远超加泵门 */
	h.fk.now_ms += 1000; step(&h);
	h.fk.now_ms += 1000; step(&h);
	h.fk.now_ms += 1000; step(&h);
	CHECK(fake_wr_count(&h.fk, FCHG_IO_CP_SLAVE_EN) == 0,
			"single board: never writes slave");

	/* 退场也不写从泵 */
	h.a.enable = false;
	step(&h);
	CHECK(fake_wr_count(&h.fk, FCHG_IO_CP_SLAVE_EN) == 0,
			"exit: no slave write on single board");
}


/* ---- T14: 多协议——同一状态机跑不同协议 ---- */
static void t14_multi_protocol(void)
{
	struct h h;
	int v;

	/* 14a: 引擎选 UFCS → 会话正常, 选档写 UFCS, 请求值落 10mV 网格 */
	h_init(&h);
	h.a.proto_req = FCHG_PROTO_UFCS;
	v = 0;
	enter_cc(&h);
	CHECK(h.a.state == HM_FCHG_ST_CC, "ufcs cc: %s", st(&h));
	CHECK(h.a.proto == FCHG_PROTO_UFCS, "proto picked");
	CHECK(fake_wr_find(&h.fk, FCHG_IO_FAST_MODE, &v) &&
			v == 1, "fast mode enter (ufcs)");
	CHECK(fake_wr_find(&h.fk, FCHG_IO_SESSION_PROTO, &v) &&
			v == FCHG_PROTO_UFCS, "session proto told");
	CHECK(fake_wr_find(&h.fk, FCHG_IO_USB_VBUS_REQ_MV, &v) &&
			v % 10 == 0 && v >= 7000, "ufcs vbus on 10mV grid: %d", v);

	/* UFCS 退场回 5V */
	h.a.enable = false;
	step(&h);
	CHECK(fake_wr_find(&h.fk, FCHG_IO_FAST_MODE, &v) &&
			v == 0, "ufcs exit");

	/* 14b: 引擎选 PE(粗粒度 100mV, 无喂狗) → 会话正常, 落 100mV 网格 */
	h_init(&h);
	h.a.proto_req = FCHG_PROTO_PE;
	enter_cc(&h);
	CHECK(h.a.state == HM_FCHG_ST_CC, "pe cc: %s", st(&h));
	CHECK(fake_wr_find(&h.fk, FCHG_IO_USB_VBUS_REQ_MV, &v) &&
			v % 100 == 0, "pe vbus on 100mV grid: %d", v);

	/* PE 无喂狗: 稳态值不变 + 时钟推 6s(旧 PPS 窗口)也不重发 */
	h.ctx.usb.ibus_ma = 3000;		/* 死区内 */
	h.fk.now_ms += 1000; step(&h);
	{
		int c0 = fake_wr_count(&h.fk, FCHG_IO_USB_VBUS_REQ_MV);

		h.fk.now_ms += 6000; step(&h);
		CHECK(fake_wr_count(&h.fk, FCHG_IO_USB_VBUS_REQ_MV) == c0,
				"no keepalive for pe");
	}

	/* 14c: PPS 仍是 20mV 网格(既有行为回归由 131 检查守着) */
	h_init(&h);
	enter_cc(&h);
	CHECK(fake_wr_find(&h.fk, FCHG_IO_USB_VBUS_REQ_MV, &v) &&
			v % 20 == 0, "pps vbus on 20mV grid: %d", v);

	/* 14d: 非法协议值 → precheck 挡, 停 IDLE(引擎误传的防御) */
	h_init(&h);
	h.a.proto_req = 99;
	h.fk.now_ms += 1000; step(&h); step(&h);
	CHECK(h.a.state == HM_FCHG_ST_IDLE, "invalid proto rejected: %s",
			st(&h));
	CHECK(fake_wr_count(&h.fk, FCHG_IO_USB_VBUS_REQ_MV) == 0,
			"no request for invalid proto");

	/* 14e: 会话中引擎切换协议 → 有序退场 → 按新协议重开 */
	h_init(&h);
	enter_cc(&h);
	CHECK(h.a.proto == FCHG_PROTO_PPS, "session on pps");
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 5000;	/* 退场等待直接过 */
	h.ctx.bat.vbat_mv = 4460;
	h.a.proto_req = FCHG_PROTO_UFCS;	/* 引擎换协议 */
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.state == HM_FCHG_ST_EXIT_STOP ||
			h.a.state == HM_FCHG_ST_EXIT_RESUME ||
			h.a.state == HM_FCHG_ST_IDLE, "switch exits: %s",
			st(&h));
	step(&h);				/* EXIT_RESUME → IDLE(entry 跑,
						 * st_idle 本拍未派发) */
	CHECK(h.a.state == HM_FCHG_ST_IDLE, "back idle");
	CHECK(h.a.fail_count == 0, "fail budget reset on switch");
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 9000;	/* 新会话窗口正常 */
	h.ctx.bat.vbat_mv = 4000;
	h.fk.now_ms += 1000; step(&h);		/* IDLE: precheck 绑 UFCS */
	CHECK(h.a.proto == FCHG_PROTO_UFCS, "new session on ufcs");
	CHECK(h.a.state == HM_FCHG_ST_SUSPEND, "re-enter on ufcs");
	step(&h); step(&h); step(&h); step(&h);
						/* FAST→PUMP受理→确认→CC */
	CHECK(h.a.state == HM_FCHG_ST_CC, "ufcs session reaches cc: %s",
			st(&h));
	{
		int c0 = fake_wr_count(&h.fk, FCHG_IO_FAST_MODE);

		h.fk.now_ms += 1000; step(&h);
		CHECK(fake_wr_count(&h.fk, FCHG_IO_FAST_MODE) == c0,
				"no spurious mode flaps in steady ufcs");
	}
}


/* ---- T11c: 从泵使能被硬件自清 → 立即撤回, 不走去抖 ---- */
static void t11c_slave_hw_clear(void)
{
	struct h h;
	int v;

	h_init(&h);
	h.fk.rd_val[FCHG_IO_CP_PUMPS_AVAIL] = 2;
	h.fk.rd_val[FCHG_IO_CP_SLAVE_SWITCHING] = 0;
	h.fk.rd_val[FCHG_IO_CP_SLAVE_EN] = 0;	/* 命令位被自清 */
	enter_cc(&h);

	h.ctx.usb.ibus_ma = 2900;		/* 过加泵门 → 请求开 */
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.slave_on, "requested");
	/* 模拟硬件保护自清: 写镜像已把命令位置 1, 手动清回
	 * (真硬件是保护动作清, fake 无保护逻辑由脚本扮演) */
	h.fk.rd_val[FCHG_IO_CP_SLAVE_EN] = 0;
	h.fk.now_ms += 1000; step(&h);
	CHECK(!h.a.slave_on, "immediate shed on hw clear");
	CHECK(h.a.slave_banned, "banned");
	CHECK(fake_wr_find(&h.fk, FCHG_IO_CP_SLAVE_EN, &v) && v == 0,
			"slave off written");
}

/* ---- T11d: 从泵使能写失败 → 不置位, 下一拍自然重试 ---- */
static void t11d_slave_wr_fail(void)
{
	struct h h;
	int v;

	h_init(&h);
	h.fk.rd_val[FCHG_IO_CP_PUMPS_AVAIL] = 2;
	h.fk.rd_val[FCHG_IO_CP_SLAVE_SWITCHING] = 1;
	h.fk.rd_val[FCHG_IO_CP_SLAVE_EN] = 1;
	enter_cc(&h);

	h.ctx.usb.ibus_ma = 2900;
	h.fk.wr_fail_prop = FCHG_IO_CP_SLAVE_EN;
	h.fk.wr_fail_rc = -EIO;
	h.fk.now_ms += 1000; step(&h);
	CHECK(!h.a.slave_on, "write failed: not latched");
	CHECK(fake_wr_count(&h.fk, FCHG_IO_CP_SLAVE_EN) == 0,
			"failed write not logged");

	h.fk.wr_fail_prop = 0;		/* 写恢复 */
	h.fk.wr_fail_rc = 0;
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.slave_on, "retry next tick succeeds");
	CHECK(fake_wr_find(&h.fk, FCHG_IO_CP_SLAVE_EN, &v) && v == 1,
			"slave on after retry");
}


/* ---- T11e: 从泵未确认前目标封单泵(起步防逼死主泵) ---- */
static void t11e_single_cap_before_add(void)
{
	struct h h;

	h_init(&h);
	h.fk.rd_val[FCHG_IO_CP_PUMPS_AVAIL] = 2;
	enter_cc(&h);
	/* 满请求(6000)但实测 2000 < 加泵门 2800: 从泵未加,
	 * 首个 CC 拍目标必须封到单泵(3000)——不封则闭环拿
	 * 双泵目标逼主泵, 过单泵额定后才等来加泵门 */
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.ichg_req_ma == 3000, "capped before slave: %d",
			h.a.ichg_req_ma);

	/* 实测过门 + 从泵起振(管理先于 pick, 同拍解除封顶) */
	h.ctx.usb.ibus_ma = 2900;
	h.fk.rd_val[FCHG_IO_CP_SLAVE_SWITCHING] = 1;
	h.fk.now_ms += 1000; step(&h);	/* 加泵拍: manage 后半才置
					 * slave_on, 本拍 pick 仍封 */
	CHECK(h.a.slave_on, "slave on");
	CHECK(h.a.ichg_req_ma == 3000, "still capped on request tick: %d",
			h.a.ichg_req_ma);
	h.fk.now_ms += 1000; step(&h);	/* 确认拍: active=true 解除 */
	CHECK(h.a.ichg_req_ma == 6000, "uncapped after confirm: %d",
			h.a.ichg_req_ma);

	/* 掉开关(未 ban): 封顶即刻回来(缺一即封) */
	h.fk.rd_val[FCHG_IO_CP_SLAVE_SWITCHING] = 0;
	h.ctx.usb.ibus_ma = 1500;		/* 迟滞中间带, 不触发减泵 */
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.ichg_req_ma == 3000, "re-cap on dropout: %d",
			h.a.ichg_req_ma);
}


/* ---- T11f: 从泵故障位 → 立即降级, 会话不中止 ---- */
static void t11f_slave_fault(void)
{
	struct h h;
	int v;

	h_init(&h);
	h.fk.rd_val[FCHG_IO_CP_PUMPS_AVAIL] = 2;
	h.fk.rd_val[FCHG_IO_CP_SLAVE_SWITCHING] = 1;
	enter_cc(&h);
	h.ctx.usb.ibus_ma = 2900;		/* 过门加泵 */
	h.fk.now_ms += 1000; step(&h);	/* 请求 */
	h.fk.now_ms += 1000; step(&h);	/* 确认 active */
	CHECK(h.a.slave_on && h.a.slave_active, "slave running");

	/* 从泵弹 OCP(基线外): 立即撤回+ban, 状态仍 CC, 目标封半 */
	h.fk.rd_val[FCHG_IO_CP_SLAVE_FAULTS] = HM_CP_FAULT_IBUS_OCP;
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.state == HM_FCHG_ST_CC, "session continues: %s", st(&h));
	CHECK(!h.a.slave_on && h.a.slave_banned, "fault sheds & bans");
	CHECK(fake_wr_find(&h.fk, FCHG_IO_CP_SLAVE_EN, &v) && v == 0,
			"slave off written");
	CHECK(h.a.ichg_req_ma == 3000, "capped: %d", h.a.ichg_req_ma);

	/* 对照: 主泵故障(同位) → 仍走 abort(安全门) */
	h_init(&h);
	enter_cc(&h);
	h.fk.rd_val[FCHG_IO_CP_FAULTS] = HM_CP_FAULT_IBUS_OCP;
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.state == HM_FCHG_ST_EXIT_STOP, "master fault aborts: %s",
			st(&h));
}


/* ---- T15: 泵热关断走冷却退避, 不烧失败预算 ---- */
static void t15_pump_thermal(void)
{
	struct h h;
	int v;

	/* 主泵 TSHUT → abort 但 fail_count 不涨, 退避 60s */
	h_init(&h);
	enter_cc(&h);
	h.fk.rd_val[FCHG_IO_CP_FAULTS] = HM_CP_FAULT_TSHUT;
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.state == HM_FCHG_ST_EXIT_STOP, "tshut aborts: %s", st(&h));
	CHECK(h.a.fail_count == 0, "no fail budget burn");
	CHECK(h.a.master_pump_thermal, "thermal marked");
	finish_exit(&h);
	CHECK(h.a.state == HM_FCHG_ST_IDLE, "idle");

	h.fk.rd_val[FCHG_IO_CP_FAULTS] = 0;
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 9000;
	h.ctx.bat.vbat_mv = 4000;
	h.fk.now_ms += 30000; step(&h);	/* 30s: 仍在冷却 */
	CHECK(h.a.state == HM_FCHG_ST_IDLE, "cooldown holds");
	h.fk.now_ms += 31000; step(&h);	/* >60s: 重开 */
	CHECK(h.a.state == HM_FCHG_ST_SUSPEND, "retry after cooldown: %s",
			st(&h));

	/* 从泵 TSHUT → shed 不 ban, 冷却后可重加 */
	h_init(&h);
	h.fk.rd_val[FCHG_IO_CP_PUMPS_AVAIL] = 2;
	h.fk.rd_val[FCHG_IO_CP_SLAVE_SWITCHING] = 1;
	enter_cc(&h);
	h.ctx.usb.ibus_ma = 2900;
	h.fk.now_ms += 1000; step(&h);
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.slave_active, "slave running");

	h.fk.rd_val[FCHG_IO_CP_SLAVE_FAULTS] = HM_CP_FAULT_TSHUT;
	h.fk.now_ms += 1000; step(&h);
	CHECK(!h.a.slave_on && !h.a.slave_banned, "thermal shed, not ban");
	CHECK(h.a.ichg_req_ma == 3000, "capped during cooldown");

	/* 冷却期内电流再高也不加 */
	h.ctx.usb.ibus_ma = 2900;
	h.fk.now_ms += 1000; step(&h);
	CHECK(!h.a.slave_on, "cooldown no re-add");
	/* 过冷却: 重新加泵 */
	h.fk.rd_val[FCHG_IO_CP_SLAVE_FAULTS] = 0;	/* 锁存位已吸进基线 */
	h.fk.now_ms += 60000; step(&h);
	CHECK(h.a.slave_on, "re-add after cooldown");
	h.fk.now_ms += 1000; step(&h);	/* 确认拍解除封顶 */
	CHECK(h.a.ichg_req_ma == 6000, "uncapped");
	(void)v;
}

/* ---- T16: ctx 陈旧退场 + 请求连续失败直通 ---- */
static void t16_stale_and_apply_fail(void)
{
	struct h h;

	/* a) 电池侧数据陈旧(>3s) → safety abort */
	h_init(&h);
	enter_cc(&h);
	h.fk.now_ms += 1000;
	h.ctx.bat.meas_ms = 0;	/* 钉住: 模拟 FG 冻结 */
	step(&h);		/* +0 内部刷? step 会覆盖! */
	/* step 会刷新 meas_ms——直接手动调 tick 绕过脚手架 */
	{
		struct h h2;

		h_init(&h2);
		enter_cc(&h2);
		h2.ctx.bat.meas_ms = 0;
		h2.fk.now_ms += 4000;
		hm_fchg_sm_tick(&h2.a);		/* 绕过 step 的刷新 */
		CHECK(h2.a.state == HM_FCHG_ST_EXIT_STOP,
				"stale aborts: %s", st(&h2));
	}

	/* b) CC 中请求写连续失败 3 次 → 第 4 拍 abort */
	h_init(&h);
	enter_cc(&h);
	h.fk.wr_fail_prop = FCHG_IO_USB_VBUS_REQ_MV;
	h.fk.wr_fail_rc = -ETIMEDOUT;
	h.fk.now_ms += 1000; step(&h);
	h.fk.now_ms += 1000; step(&h);
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.state == HM_FCHG_ST_CC, "3 fails tolerated: %s", st(&h));
	h.fk.now_ms += 1000; step(&h);		/* 计数达 3, 本拍 active_meas 查 */
	CHECK(h.a.state == HM_FCHG_ST_EXIT_STOP, "apply budget aborts: %s",
			st(&h));
}

/* ---- T17: 双泵失衡 → 去抖后 abort 整会话 ---- */
static void t17_imbalance(void)
{
	struct h h;

	h_init(&h);
	h.fk.rd_val[FCHG_IO_CP_PUMPS_AVAIL] = 2;
	h.fk.rd_val[FCHG_IO_CP_SLAVE_SWITCHING] = 1;
	enter_cc(&h);
	h.ctx.usb.ibus_ma = 2900;		/* 聚合 */
	h.fk.rd_val[FCHG_IO_CP_SLAVE_IBUS_MA] = 1450;	/* 均衡 */
	h.fk.now_ms += 1000; step(&h);
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.slave_active, "slave running balanced");

	/* 失衡: 主 2650 / 从 250, 差 2400 > 1000 */
	h.fk.rd_val[FCHG_IO_CP_SLAVE_IBUS_MA] = 250;
	h.fk.now_ms += 1000; step(&h);	/* hits 1 */
	CHECK(h.a.state == HM_FCHG_ST_CC, "imbal debounce 1: %s", st(&h));
	h.fk.now_ms += 1000; step(&h);	/* hits 2 → abort */
	CHECK(h.a.state == HM_FCHG_ST_EXIT_STOP, "imbal aborts: %s", st(&h));

	/* 对照: 从泵电流读 0(芯片不暴露)→ 检测自动关闭 */
	h_init(&h);
	h.fk.rd_val[FCHG_IO_CP_PUMPS_AVAIL] = 2;
	h.fk.rd_val[FCHG_IO_CP_SLAVE_SWITCHING] = 1;
	enter_cc(&h);
	h.ctx.usb.ibus_ma = 2900;
	h.fk.rd_val[FCHG_IO_CP_SLAVE_IBUS_MA] = 0;
	h.fk.now_ms += 1000; step(&h);
	h.fk.now_ms += 1000; step(&h);
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.state == HM_FCHG_ST_CC, "no read = no check: %s", st(&h));
}

/* ---- T19: CC 电流目标低于 enter → 停泵重绑 → PUMP_EN 以 1:1 重开 ---- */
static void t19_bypass_down_flip(void)
{
	struct h h;
	int i_en0, i_mode, i_en1;
	int v;

	h_init(&h);
	h.a.cfg.bypass_enter_ma = 2000;
	enter_cc(&h);
	CHECK(h.a.state == HM_FCHG_ST_CC, "cc");

	/* 限流压到 enter 以下 → 停泵 + 翻模式 + 交 PUMP_EN(同拍把
	 * 请求对降到电芯水平) */
	h.fk.eff_ichg = 1500;
	h.fk.now_ms += 1000;
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_PUMP_EN, "flip to pump-en %s",
			st(&h));
	CHECK(h.a.session_bypass && h.a.flip_pending, "rebound to 1:1");
	/* 1:1 前馈目标: 4000+75+50=4125, 落 20mV 网格后 4120 已发 */
	CHECK(h.a.vbus_req_mv == 4125, "1:1 target %d", h.a.vbus_req_mv);
	i_en0 = fake_wr_idx(&h.fk, FCHG_IO_CP_CHG_EN, 0, 0);
	CHECK(fake_wr_idx(&h.fk, FCHG_IO_USB_VBUS_REQ_MV, 4120, i_en0) >= 0,
			"low vbus requested at flip");

	/* PUMP_EN 受理(适配器已跟到电芯水平): cp_prepare 只写 MODE=1
	 * (输入侧阈值由驱动随 MODE 写入自动重配——手册 9.4 的
	 * "MODE→按模式重配阈值"收进驱动), 再 CHG_EN=1 */
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 4200;
	h.fk.rd_val[FCHG_IO_CP_FAULTS] = HM_CP_FAULT_IBUS_UCP;
	h.fk.now_ms += 1000;
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_PUMP_EN, "accept %s", st(&h));
	i_mode = fake_wr_idx(&h.fk, FCHG_IO_CP_MODE, HM_CP_MODE_1_TO_1,
			i_en0);
	i_en1 = fake_wr_idx(&h.fk, FCHG_IO_CP_CHG_EN, 1, i_mode);
	CHECK(i_mode > i_en0, "chg_en=0 before mode=1");
	CHECK(i_en1 > i_mode, "chg_en=1 after mode");
	/* 驱动侧按模式重配(仿真镜像): 1:1 组 OVP=2x5000(实际减半补偿) */
	CHECK(h.fk.drv_vbus_ovp == 10000 && h.fk.drv_ibus_ocp == 3300,
			"driver reconfigured 1:1 thresholds");

	/* 起振确认: flip 不计新会话, 重取故障基线(停泵沿 UCP 吸收) */
	h.fk.now_ms += 1000;
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_CC, "restarted in cc(1:1): %s",
			st(&h));
	CHECK(h.a.master_faults_base == HM_CP_FAULT_IBUS_UCP, "faults rebased");
	CHECK(!h.a.flip_pending, "flip consumed");

	/* 1:1 CC 正常闭环无 phantom abort, 目标电流到位 */
	h.fk.now_ms += 1000;
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_CC, "cc 1:1 runs %s", st(&h));
	CHECK(h.a.ichg_req_ma == 1500, "target kept");

	/* CV 收尾(1:1 共用): 转 CV → 欠流停摆豁免 → 截止 */
	h.ctx.bat.vbat_mv = 4495;		/* >= fv-10: 转 CV */
	h.ctx.bat.ibat_ma = 200;
	h.fk.rd_val[FCHG_IO_CP_SWITCHING] = 0;
	h.fk.now_ms += 1000;
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_CV, "cv(1:1) %s", st(&h));
	h.fk.now_ms += 1000; step(&h);	CHECK(h.a.state == HM_FCHG_ST_CV,
			"term 1/3");
	h.fk.now_ms += 1000; step(&h);	CHECK(h.a.state == HM_FCHG_ST_CV,
			"term 2/3");
	h.fk.now_ms += 1000; step(&h);	CHECK(h.a.state == HM_FCHG_ST_EXIT_STOP,
			"term %s", st(&h));
	CHECK(h.a.done_latch, "done latch");
	(void)v;

	finish_exit(&h);
	CHECK(h.a.state == HM_FCHG_ST_IDLE, "idle %s", st(&h));
}

/* ---- T20: 迟滞带保持 + 上切回 2:1(MODE 写入驱动自动恢复 2:1 组) ---- */
static void t20_bypass_hysteresis_up_flip(void)
{
	struct h h;

	h_init(&h);
	h.a.cfg.bypass_enter_ma = 2000;
	enter_cc(&h);
	/* 下切到 1:1: 驱动随 MODE 写入切到 1:1 阈值组(仿真镜像) */
	h.fk.eff_ichg = 1500;
	h.fk.now_ms += 1000; step(&h);	/* → PUMP_EN */
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 4200;
	h.fk.now_ms += 1000; step(&h);	/* 受理: MODE=1 */
	h.fk.now_ms += 1000; step(&h);	/* 确认 → CC(1:1) */
	CHECK(h.a.state == HM_FCHG_ST_CC && h.a.session_bypass, "in 1:1");
	CHECK(h.fk.drv_vbus_ovp == 10000, "1:1 ovp group active");

	/* a) 迟滞带内(2000 <= 2500 <= 2600): 保持 1:1, 电流可回升 */
	h.fk.eff_ichg = 2500;
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 4400;
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.state == HM_FCHG_ST_CC && h.a.session_bypass,
			"band holds 1:1");
	CHECK(h.a.ichg_req_ma == 2500, "band current follows: %d",
			h.a.ichg_req_ma);

	/* b) 越过 return(6000, pick 封到 cap 3000 > 2600) → 上切 2:1 */
	h.fk.eff_ichg = 6000;
	h.fk.now_ms += 1000; step(&h);	/* flip → PUMP_EN */
	CHECK(h.a.state == HM_FCHG_ST_PUMP_EN && !h.a.session_bypass,
			"flip to 2:1");
	CHECK(h.a.vbus_req_mv >= 7000, "2:1 target back to hv: %d",
			h.a.vbus_req_mv);

	/* cp_prepare 写 MODE=2:1: 驱动随写恢复 2:1 阈值组(算法侧零
	 * 阈值状态, 无 REG_RST/无回写) */
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 8400;
	h.fk.now_ms += 1000; step(&h);	/* 受理 */
	CHECK(fake_wr_idx(&h.fk, FCHG_IO_CP_MODE, HM_CP_MODE_2_TO_1, 0) >= 0,
			"mode=0 written for up-flip");
	CHECK(fake_wr_idx(&h.fk, FCHG_IO_CP_REG_RST, 1, 0) < 0,
			"no reg_rst: restore rides mode write");
	CHECK(h.fk.drv_vbus_ovp == 12350 && h.fk.drv_ibus_ocp == 5700,
			"driver restored 2:1 group");
	h.fk.now_ms += 1000; step(&h);	/* 确认 → CC(2:1) */
	CHECK(h.a.state == HM_FCHG_ST_CC && !h.a.session_bypass,
			"back in cc(2:1)");

	/* c) 边界死锁回归: return 配到与直通上限相等(胶水钳位允许),
	 * 高需求仍必须能上切——判据用未封顶需求, 不是 pick 钳后目标
	 * (旧逻辑 3000 <= 3000 恒真, 永远困在 1:1) */
	h.a.cfg.bypass_return_ma = 3000;	/* == bypass_ichg_max_ma */
	h.fk.eff_ichg = 1500;
	h.fk.now_ms += 1000; step(&h);	/* 下切 → PUMP_EN */
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 4200;
	h.fk.now_ms += 1000; step(&h);	/* 受理 */
	h.fk.now_ms += 1000; step(&h);	/* 确认 → CC(1:1) */
	CHECK(h.a.state == HM_FCHG_ST_CC && h.a.session_bypass, "in 1:1 again");

	h.fk.eff_ichg = 6000;		/* 需求 6A > return(=cap) */
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.state == HM_FCHG_ST_PUMP_EN && !h.a.session_bypass,
			"up-flip escapes even return==cap");
}

/* ---- T21: 冷启模式初选——插线即低限流直接以 1:1 起会话 ---- */
static void t21_bypass_cold_start(void)
{
	struct h h;

	h_init(&h);
	h.a.cfg.bypass_enter_ma = 2000;
	h.fk.eff_ichg = 1500;
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 4200;	/* 适配器跟到电芯水平 */

	step(&h);	CHECK(h.a.state == HM_FCHG_ST_SUSPEND, "precheck 1:1");
	CHECK(h.a.session_bypass, "cold mode 1:1");
	CHECK(h.a.vbus_req_mv < 5000, "1:1 first request");

	step(&h);	/* SUSPEND -> FAST_REQ */
	step(&h);	/* FAST_REQ -> PUMP_EN */
	step(&h);	/* PUMP_EN 受理: cp_prepare 配 MODE=1+保护 */
	step(&h);	/* 起振确认 → CC(1:1) */
	CHECK(fake_wr_idx(&h.fk, FCHG_IO_CP_MODE, HM_CP_MODE_1_TO_1, 0) >= 0,
			"mode=1 in prepare");
	CHECK(h.fk.drv_vbus_ovp == 10000, "1:1 ovp group via mode write");
	CHECK(h.a.state == HM_FCHG_ST_CC && h.a.session_bypass, "cold 1:1 cc");

	/* 拔线重插高限流: 回 2:1 初选 */
	h.ctx.usb.usb_online = false;
	h.a.enable = false;
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.state == HM_FCHG_ST_IDLE, "idle");

	h.ctx.usb.usb_online = true;
	h.a.enable = true;
	h.fk.eff_ichg = 6000;
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 9000;
	h.ctx.bat.vbat_mv = 4000;
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.state == HM_FCHG_ST_SUSPEND && !h.a.session_bypass,
			"replug selects 2:1");
}

/* ---- T22: 双泵——下切先收从泵, 1:1 不再加载, 上切后可重加 ---- */
static void t22_bypass_dual_pump(void)
{
	struct h h;
	int i_shed;

	h_init(&h);
	h.a.cfg.bypass_enter_ma = 2000;
	h.fk.rd_val[FCHG_IO_CP_PUMPS_AVAIL] = 2;
	enter_cc(&h);

	/* 2:1 阶段加从泵 */
	h.ctx.usb.ibus_ma = 2900;
	h.fk.rd_val[FCHG_IO_CP_SLAVE_SWITCHING] = 1;
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.slave_on, "slave on in 2:1");

	/* 下切: flip 收从泵(与停泵同拍) */
	h.fk.eff_ichg = 1500;
	h.fk.now_ms += 1000; step(&h);	/* → PUMP_EN */
	i_shed = fake_wr_idx(&h.fk, FCHG_IO_CP_SLAVE_EN, 0, 0);
	CHECK(i_shed >= 0 && !h.a.slave_on && !h.a.slave_active,
			"slave shed at flip");

	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 4200;
	h.fk.now_ms += 1000; step(&h);	/* 受理 */
	h.fk.now_ms += 1000; step(&h);	/* 确认 → CC(1:1) */
	CHECK(h.a.state == HM_FCHG_ST_CC && h.a.session_bypass, "1:1 cc");

	/* 1:1 会话内电流再高也不加从泵 */
	h.ctx.usb.ibus_ma = 4500;
	h.fk.now_ms += 1000; step(&h);
	h.fk.now_ms += 1000; step(&h);
	CHECK(fake_wr_idx(&h.fk, FCHG_IO_CP_SLAVE_EN, 1, i_shed) < 0,
			"no slave re-add in 1:1");

	/* 上切回 2:1: 从泵管理复活, 电流过门重新加泵 */
	h.fk.eff_ichg = 6000;
	h.fk.now_ms += 1000; step(&h);	/* flip → PUMP_EN */
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 8400;
	h.fk.now_ms += 1000; step(&h);	/* 受理(REG_RST 恢复) */
	h.fk.now_ms += 1000; step(&h);	/* 确认 → CC(2:1) */
	CHECK(h.a.state == HM_FCHG_ST_CC && !h.a.session_bypass, "2:1 cc");
	h.ctx.usb.ibus_ma = 2900;
	h.fk.now_ms += 1000; step(&h);
	CHECK(fake_wr_idx(&h.fk, FCHG_IO_CP_SLAVE_EN, 1, i_shed) >= 0,
			"slave re-add after up-flip");
	CHECK(h.a.slave_on, "slave on again");
}

/* ---- T23: 停泵写失败 → 不翻模式原地重试(防"假 1:1"口径) ---- */
static void t23_flip_stop_fail(void)
{
	struct h h;

	h_init(&h);
	h.a.cfg.bypass_enter_ma = 2000;
	enter_cc(&h);

	/* 停泵写被注入失败: 模式标志不翻, 会话留在 CC(下拍重试) */
	h.fk.wr_fail_prop = FCHG_IO_CP_CHG_EN;
	h.fk.wr_fail_rc = -EIO;
	h.fk.eff_ichg = 1500;
	h.fk.now_ms += 1000;
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_CC, "stay cc on stop fail");
	CHECK(!h.a.session_bypass && !h.a.flip_pending,
			"mode not rebound on failure");

	/* 写恢复: 下拍切换正常推进 */
	h.fk.wr_fail_prop = 0;
	h.fk.wr_fail_rc = 0;
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 4200;
	h.fk.now_ms += 1000;
	step(&h);	CHECK(h.a.state == HM_FCHG_ST_PUMP_EN, "flip proceeds: %s",
			st(&h));
	CHECK(h.a.session_bypass, "rebound after retry");
}

/* ---- T26: 使能窗下界走硬件口径(VOUT 基准的 0.02×VOUT rising 沿) ---- */
static void t26_start_window_hw_basis(void)
{
	struct h h;

	h_init(&h);
	/* 泵输出脚读到 4300(端子电压), 电芯估计 4000(IR 补偿差 300mV
	 * 的脚本): 下界必须跟 VOUT 走(硬件比较器的基准), 不是跟电芯
	 * 估计走 */
	h.fk.rd_val[FCHG_IO_CP_VOUT_MV] = 4300;
	h.fk.eff_ichg = 1000;		/* IR 项薄: 前馈 8150, 低于下界 */

	step(&h);	CHECK(h.a.state == HM_FCHG_ST_SUSPEND, "precheck");
	/* 2 x (4300 + 4300/50) + 30 = 2 x 4386 + 30 = 8802 */
	CHECK(h.a.vbus_req_mv == 8802, "hw-spec floor: %d", h.a.vbus_req_mv);

	/* PUMP_EN 的窗口判定同一口径: 实测 8700 低于 8802 → 抬一档 */
	step(&h);	/* FAST_REQ */
	step(&h);	/* PUMP_EN */
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 8700;
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.state == HM_FCHG_ST_PUMP_EN, "below hw floor: %s", st(&h));
	CHECK(h.a.vbus_req_mv == 8902, "nudged above hw floor: %d",
			h.a.vbus_req_mv);

	/* 对照: VOUT 不可达(读 0)回退电芯估计+绝对余量的旧口径 */
	h_init(&h);
	h.fk.eff_ichg = 1000;
	step(&h);
	CHECK(h.a.vbus_req_mv == 8200, "fallback floor: %d",
			h.a.vbus_req_mv);
}

/* ---- T27: CC 慢速外环——系统负载修偏(Isys 补偿) ---- */
static void t27_cc_isys_trim(void)
{
	struct h h;

	/* 有裕量场景: 温控限流 4A(折算目标 2A, ibus_max 3A 留 1A 头寸),
	 * 系统负载 1A(ibus 2000 下 ibat 只有 3000: 2x2000-3000=1000) */
	h_init(&h);
	h.fk.eff_ichg = 4000;
	enter_cc(&h);
	h.ctx.usb.ibus_ma = 2000;
	h.ctx.bat.ibat_ma = 3000;	/* Isys = 2x2000 - 3000 = 1000 */
	{
		int v0 = h.a.vbus_req_mv;

		h.fk.now_ms += 1000; step(&h);
		CHECK(h.a.isys_trim_ma == 125, "ema step1: %d",
				h.a.isys_trim_ma);
		CHECK(h.a.ichg_req_ma == 4000, "policy limit untouched");
		h.fk.now_ms += 1000; step(&h);
		CHECK(h.a.isys_trim_ma == 234, "ema step2: %d",
				h.a.isys_trim_ma);
		/* 目标被抬高: (4000+234)/2 = 2117, 实测 2000 低于死区
		 * 下沿 -> 抬压自救(外环给方向, 内环执行) */
		CHECK(h.a.vbus_req_mv > v0, "inner loop chasing trimmed target");
	}

	/* 负估计钳 0: ibat 高于折算值(口径失配瞬态)不压流 */
	h_init(&h);
	h.ctx.usb.ibus_ma = 2000;
	h.ctx.bat.ibat_ma = 4500;	/* Isys 估计 = -500 */
	enter_cc(&h);
	h.ctx.usb.ibus_ma = 2000;
	h.ctx.bat.ibat_ma = 4500;
	h.fk.now_ms += 1000; step(&h);
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.isys_trim_ma == 0, "negative estimate clamped: %d",
			h.a.isys_trim_ma);
	CHECK(h.a.state == HM_FCHG_ST_CC, "session healthy");
}

/* ---- T28: 串联双电芯(2S)闸门——直充不入场, 交主充 ---- */
static void t28_series_cells_gate(void)
{
	struct h h;

	h_init(&h);
	h.ctx.bat.series_cells = 2;
	/* fv 按堆叠口径(2S 语义: 2×4400): 2×8800 的 VBUS 需求
	 * 够不着 11V 窗 → 窗口 sanity 拒绝 */
	h.ctx.cms.fv_mv = 8800;

	/* 任意条件(限流/温度/协议全正常)下 precheck 都否决 */
	h.fk.now_ms += 1000; step(&h);
	h.fk.now_ms += 5000; step(&h);
	CHECK(h.a.state == HM_FCHG_ST_IDLE, "2S gated: %s", st(&h));
	CHECK(fake_wr_count(&h.fk, FCHG_IO_CP_CHG_EN) == 0,
			"pump never touched");
}

/* ---- T29: 源能力前置钳位——泵窗 ∩ APDO 包络, 电流随源封顶 ---- */
static void t29_src_cap_clamp(void)
{
	struct h h;

	/* 源: 5.0~9.0V / 2.5A; DT 泵窗: 7~11V -> 交集 [7000, 9000] */
	h_init(&h);
	h.fk.src_nr = 1;
	h.fk.src_min_mv[0] = 5000;
	h.fk.src_max_mv[0] = 9000;
	h.fk.src_max_ma[0] = 2500;

	step(&h);	CHECK(h.a.state == HM_FCHG_ST_SUSPEND, "precheck");
	CHECK(h.a.vbus_req_mv <= 9000, "first req <= src max: %d",
			h.a.vbus_req_mv);
	CHECK(h.a.ibus_req_ma <= 2500, "ibus capped by src: %d",
			h.a.ibus_req_ma);
	CHECK(h.fk.eff_ichg == 6000, "policy limit untouched");

	/* 源上界生效: PUMP_EN 实测 9200 > 9000(OVP 折算也是 9000,
	 * 但源窗收紧后 fchg_vbus_hi=9000, 微调往下走而不是往上) */
	step(&h);	/* FAST_REQ */
	step(&h);	/* PUMP_EN */
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 8600;
	h.fk.now_ms += 1000; step(&h);
	CHECK(h.a.state == HM_FCHG_ST_CC || h.a.state == HM_FCHG_ST_PUMP_EN,
			"in src window: %s", st(&h));

	/* 对照: 源未知(缺省)退 DT 窗——8600 同样受理起振, 行为一致 */
	h_init(&h);
	step(&h); step(&h);
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 8600;
	h.fk.now_ms += 1000; step(&h);	/* FAST_REQ -> PUMP_EN */
	step(&h);			/* 受理 */
	step(&h);			/* 起振确认 -> CC */
	CHECK(h.a.state == HM_FCHG_ST_CC, "unknown src: dt window: %s",
			st(&h));
}

/* ---- T30: 2S + 高压 PDO 预设——选档落 20V 档, 直充可跑 ---- */
static void t30_series_dual_cell_preset(void)
{
	struct h h;

	/* 2S 板预设: vbus 窗 14~18V(泵/板按高压设计), 堆叠 fv 8600
	 * (2×4300), vbat=堆叠 7400; 源报两条 PDO: 5~11V/3A 与
	 * 5.9~20V/5A——14~18V 窗与 20V 档交集最大, 选它 */
	h_init(&h);
	h.ctx.bat.series_cells = 2;
	h.ctx.cms.fv_mv = 8600;
	h.ctx.bat.vbat_mv = 7400;
	h.a.cfg.vbus_min_mv = 14000;
	h.a.cfg.vbus_max_mv = 18000;
	h.fk.rd_val[FCHG_IO_CP_VBAT_OVP_MV] = 9100;	/* 堆叠 OVP-50 折算 2×9050 */
	h.fk.src_nr = 2;
	h.fk.src_min_mv[0] = 3300;	h.fk.src_max_mv[0] = 11000;
	h.fk.src_max_ma[0] = 3000;
	h.fk.src_min_mv[1] = 5900;	h.fk.src_max_mv[1] = 20000;
	h.fk.src_max_ma[1] = 5000;

	step(&h);	CHECK(h.a.state == HM_FCHG_ST_SUSPEND, "precheck 2S");
	/* 选档命中 20V 档: 电流封顶 5A(非 3A), 首笔 ≥ 2×7400 */
	CHECK(h.a.src.max_mv == 20000, "20V pdo selected: %d",
			h.a.src.max_mv);
	CHECK(h.a.ibus_req_ma <= 5000, "ibus by 20V pdo: %d",
			h.a.ibus_req_ma);
	CHECK(h.a.vbus_req_mv >= 14800, "stack ff: %d", h.a.vbus_req_mv);

	/* PUMP_EN: 喂 16V 实测(窗 [14800+ 起, 2×9050]) -> 受理 */
	step(&h);	/* FAST_REQ */
	step(&h);	/* PUMP_EN */
	h.fk.rd_val[FCHG_IO_CP_VBUS_MV] = 16000;
	h.fk.now_ms += 1000; step(&h);
	step(&h);
	CHECK(h.a.state == HM_FCHG_ST_CC || h.a.state == HM_FCHG_ST_PUMP_EN,
			"2S session runs: %s", st(&h));
}

int main(void)
{
	t1_full_session();
	t2_backoff();
	t3_policy_exit();
	t4_safety_fault();
	t5_disable_paths();
	t6_priv_reset();
	t7_pump_window();
	t18_exit_timeout();
	t8_cv_taper();
	t9_fail_lock();
	t10_pps_keepalive();
	t11_dual_pump();
	t11b_slave_ban();
	t11c_slave_hw_clear();
	t11d_slave_wr_fail();
	t11e_single_cap_before_add();
	t11f_slave_fault();
	t15_pump_thermal();
	t16_stale_and_apply_fail();
	t17_imbalance();
	t12_single_board_no_slave();
	t14_multi_protocol();
	t19_bypass_down_flip();
	t20_bypass_hysteresis_up_flip();
	t21_bypass_cold_start();
	t22_bypass_dual_pump();
	t23_flip_stop_fail();
	t26_start_window_hw_basis();
	t27_cc_isys_trim();
	t28_series_cells_gate();
	t29_src_cap_clamp();
	t30_series_dual_cell_preset();

	printf("%d checks, %d failures\n", g_checks, g_fails);
	return g_fails ? 1 : 0;
}
