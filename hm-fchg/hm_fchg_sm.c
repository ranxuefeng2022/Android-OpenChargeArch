// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2026 ranxuefeng2022
 */
/*
 * hm_fchg_sm.c - 快充直充状态机决策核(宿主两端可编译)
 *
 * 与 hm_fchg_psy.c(目标胶水)的分工:
 *   本文件 = 状态机 + 算法决策, 只经 a->io 访问外界(psy/votable/
 *   时钟), 可在宿主机编译运行(tests/hm_fchg_sm_test.c 喂测量序列
 *   断言状态轨迹); 胶水 = psy 注册/DT/真实 io 后端。
 *
 * 状态机纪律(D1~D4, 借鉴 TCPC PE 的四个机制, 与"是否表驱动"无关):
 *   D1 单点迁移: a->state 只在 fchg_sm_set_state() 一处更新(init
 *      初值除外), 迁移日志/合法性兜底/私有变量收尸/超时武装全在
 *      这一个点。
 *   D2 迁移自动收尸 + 进入武装: 状态私有运行时变量(重试/去抖/阶梯
 *      计数/sent 记录)的归属契约见 fchg_sm_state_exit(); 进入态的
 *      兜底清与超时武装见 fchg_sm_state_entry()——状态的寿命 = 其
 *      私有变量的寿命。分工: exit=纯收尸(无方向副作用), entry=
 *      兜底清+武装(必须只对新态执行)。会话级变量(fail_count,
 *      done_latch, retry_until, 请求值, master_faults_base,
 *      last_req_jf)不属状态, 归 abort/disable/precheck 管。
 *   D3 申请/执行分离: st_*() 是申请者(跑本拍动作、返回目标态,
 *      KEEP=原地不动), tick 是执行者(统一交给 set_state 提交)。
 *      st_* 内的硬件写发生在拍内是安全的: 引擎单线程驱动本 psy
 *      的 SET, 无并发、无锁。
 *   D4 名字表+迁移日志: hm_fchg_state_name[] 与 enum 同步维护,
 *      每次真实迁移 hm_info 一行, 日志即完整状态轨迹。
 */
#ifdef HM_FCHG_SM_HOST
/* 宿主单测门: 日志 shim(格式串约定与 hm_log.h 一致, '\n' 结尾) */
#include <stdio.h>
#include <errno.h>
#define hm_err(fmt, ...)	printf("ERR " fmt, ##__VA_ARGS__)
#define hm_warn(fmt, ...)	printf("WRN " fmt, ##__VA_ARGS__)
#define hm_info(fmt, ...)	printf("INF " fmt, ##__VA_ARGS__)
#define hm_dbg(fmt, ...)	(void)0
#else
#include "hm_log.h"
#include "hm_psy_props.h"
#include <linux/build_bug.h>
#endif

#include "hm_math.h"
#include "hm_fchg_sm.h"

#ifndef HM_FCHG_SM_HOST
/* 中性常量与 psy 契约域的编译期钉子(见 hm_fchg_sm.h 注释):
 * 契约域重排/插入时这里立即编译错, 杜绝第二事实源静默漂移 */
static_assert((int)FCHG_PROTO_5V == (int)HM_CHG_PROTO_5V, "proto drift");
static_assert((int)FCHG_PROTO_PPS == (int)HM_CHG_PROTO_PPS, "proto drift");
static_assert((int)FCHG_PROTO_PE == (int)HM_CHG_PROTO_PE, "proto drift");
static_assert((int)FCHG_PROTO_UFCS == (int)HM_CHG_PROTO_UFCS, "proto drift");
static_assert((int)FCHG_PROTO_SCP == (int)HM_CHG_PROTO_SCP, "proto drift");
#endif

/* ---- 电流/电压基本档 ---- */
#define FCHG_ICHG_MIN_MA	500	/* 直充有意义的最小电池电流 */
#define FCHG_VBUS_SAFE_MV	6000	/* VBUS 安全跌落阈值(解挂主充前) */
/* 退出等待 VBUS 跌落超时: 5V 请求已主动下发, 正常 1~2 拍落到位;
 * 等不到说明适配器没响应, 再等也不会落, 主充不能一直挂着。
 * 用绝对时间而非拍数: 引擎周期 FAST/CHG/ABSENT 分别是 1s/5s/10s,
 * 按拍计会让同一条超时在不同场景下差 10 倍 */
#define FCHG_EXIT_SAFE_TIMEOUT_MS	10000
/* 解挂主充前等端子浮高退掉的回落量: 泵停后端子要回到 fv-此值以下,
 * 主充才不会一上电就撞 VREG 误 EOC(见 st_exit_resume 注释) */
#define FCHG_RESUME_DROP_MV		30

/* 前馈裕量与折算/前馈纯函数收在 hm_math.h(宿主机可单测, tests/) */

/* 输出侧(电池端)裕量: 前馈算出的 Vbus/2 与泵 VBAT OVP 之间保留的
 * 余量, 防止 IR 前馈把泵输出顶进 OVP 而停泵 */
#define FCHG_VOUT_MARGIN_MV	50

/* 升流(开泵瞬间不吃阶跃电流) */
#define FCHG_ENTER_IBUS_MA	1000	/* 进 PPS 首笔: 泵未起, 保守值 */

/* CV 阶梯降流 */
#define FCHG_CV_ENTER_MV	10	/* vbat_cell 距 fv 小于此值转 CV */
#define FCHG_CV_STEP_HITS	5	/* 连续顶穿 CV 点多少拍降一档 */
#define FCHG_CV_STEP_OV_MV	10	/* vbat_cell 高出 fv 这么多算顶穿 */
#define FCHG_TERM_HITS		3	/* ibat<=iterm 连续多少拍截止 */

/* 泵停摆去抖: PPS 调压/UCP 去抖窗内可能短暂读到 CP_SWITCHING=0,
 * 连续 N 拍才判真实停泵; 有故障位时仍立即退出 */
#define FCHG_CP_OFF_HITS	3

/* 双泵从泵管理: 主先开是硬约定(PUMP_EN 只碰主泵), 从泵按电流需求
 * 迟滞加/减。加泵看实测(不是目标): 目标高但源饱和/限流压着时实测
 * 上不来, 此时开从泵只会多一份空载损耗 */
#define FCHG_SLAVE_START_HITS	3	/* 从泵请求开后连续未起振 → 撤回禁再开 */
#define FCHG_PUMP_SHED_HITS	2	/* 实测低于 shed 阈值连续 N 拍 → 关从泵 */

/* battery 侧内阻兜底; 正常口径见 ctx->bat.batt_r_mohm */
#define FCHG_BATT_R_DFLT_MOHM	50

/* CC 闭环: 实测 IBUS 跟随目标 IBUS(ichg_req 按 2:1/效率折算) */
#define FCHG_CC_IBUS_DB_MIN_MA	80
/* CC 慢速外环(系统负载修偏): EMA 分母 1/8(1s 拍下 τ≈8s, 远慢于
 * 内环 2~4 拍的收敛时间尺度); 修偏上限=系统负载口径, 目标侧还有
 * ibus_max/源限自然封顶 */
#define FCHG_ISYS_TRIM_DIV	8
#define FCHG_ISYS_TRIM_MAX_MA	2000
#define FCHG_CC_IBUS_DB_PCT	2	/* 升压方向 */
#define FCHG_CC_IBUS_DB_DOWN_PCT 3	/* 降压方向 */

/* 故障退避 */
#define FCHG_RETRY_BACKOFF_MS	3000	/* 失败后固定退避时间(与拍数解耦) */
#define FCHG_TSHUT_COOLDOWN_MS	60000	/* 泵热关断冷却: 环境性故障走
					 * 冷却重试, 不烧失败预算(热循环
					 * 是合法的占空比行为) */
#define FCHG_CTX_STALE_MS	3000	/* 电池侧数据陈旧阈值(3 个 FAST 拍) */
#define FCHG_APPLY_FAIL_MAX	3	/* CC/CV 请求连续失败上限(适配器
					 * 僵死直通道, 不等物理后果绕路) */
#define FCHG_IMBAL_HITS		2	/* 失衡连续拍数(瞬态容错) */
#define FCHG_FAIL_MAX		5	/* 连续失败上限: 锁到门限收回/拔线 */
#define FCHG_ENTER_RETRY_MAX	5	/* 进 PPS 的 -EAGAIN 重试上限 */

/* 开泵头部余量: 2:1 泵输出 VOUT = VBUS/2, 泵未起(无电流)时
 * VBUS 必须明显高于 2×VBAT 才能建立正向电流。实测适配器实际
 * 输出比请求低 50~80mV(源端容差 + 线缆/ADC 口径), VBUS 落到
 * 2×VBAT 以下时 sc854x VBUS_ERRORLO 置位且不切换, 写 CHG_EN
 * 只会等满 300ms 超时并计一次故障。开泵前按此余量校验, 不够
 * 就抬压下一拍再试 */
#define FCHG_START_MARGIN_MV	200	/* VOUT 不可达时回退电芯估计的
				 * 2:1 下界余量(补 IR+ADC 口径差) */
#define FCHG_START_STEP_MV	100	/* 余量不足/过高时单次调压 */
#define FCHG_START_RETRY_MAX	3	/* 开泵重试上限(窗口微调/起振确认共用
					 * 预算, 每档一拍且判的是已稳态读
					 * 数——见 start_adjust); 期间不烧
					 * 失败预算 */
#define FCHG_START_OVP_MARGIN_MV	50	/* 输入侧离泵 VBAT OVP 的余量 */

#define FCHG_BYPASS_START_MARGIN_MV	100	/* VOUT 不可达时的 1:1 回退
						 * 下界余量(电芯估计基准,
						 * 补 IR+ADC 口径差) */
#define FCHG_START_ADC_SLOP_MV		30	/* VOUT 基准路径的小额口径
						 * 保险(软件读 VOUT 到写
						 * CHG_EN 之间的邻拍差) */

/* 缺省档位值归胶水的 DT 填充(hm_fchg_psy.c parse_dt), 决策核
 * 只消费 cfg——不在两头各放一份 */

const char * const hm_fchg_state_name[HM_FCHG_ST_EXIT_RESUME + 1] = {
	"idle", "suspend", "fast-req", "pump-en",
	"cc", "cv", "exit-stop", "exit-resume",
};

/* ---- 多协议: 协议固有能力表 + 名字表 ----
 * 粒度/喂狗是协议规范固有量; PPS 外的数值为占位, 各协议适配器
 * 联调时按规范校准(改表不改逻辑)。窗口/上限不在表里——那是
 * 泵与电池物理(cfg), 协议侧窗口由适配器钳 */
const struct fchg_proto_caps fchg_proto_caps_tbl[FCHG_PROTO_NR] = {
	[FCHG_PROTO_PPS]	= { .vbus_step_mv = 20, .ibus_step_ma = 50,
				    .keepalive_ms = 5000 },
	[FCHG_PROTO_PE]		= { .vbus_step_mv = 100, .ibus_step_ma = 100,
				    .keepalive_ms = 0 },
	[FCHG_PROTO_UFCS]	= { .vbus_step_mv = 10, .ibus_step_ma = 50,
				    .keepalive_ms = 0 },
	[FCHG_PROTO_SCP]	= { .vbus_step_mv = 50, .ibus_step_ma = 50,
				    .keepalive_ms = 0 },
};

const char * const fchg_proto_name[FCHG_PROTO_NR] = {
	[FCHG_PROTO_5V] = "5v",
	[FCHG_PROTO_PPS] = "pps",
	[FCHG_PROTO_PE] = "pe",
	[FCHG_PROTO_UFCS] = "ufcs",
	[FCHG_PROTO_SCP] = "scp",
};

/* ---- D2: 离开状态 = 纯收尸(无方向副作用, 对旧态单向执行) ----
 * 契约: 列在这里的变量只属于该状态——在该状态内产生、离开时清零。
 * 同一变量出现在相邻两态(如 cp_off_hits 属 CC/CV 共用的安全门去抖)
 * 时, CC->CV 边界会多清一次: 去抖最多晚 1~2 拍判停泵, 安全方向。 */
static void fchg_sm_state_exit(struct hm_fchg_algo *a, enum hm_fchg_state st)
{
	switch (st) {
	case HM_FCHG_ST_FAST_REQ:
		a->fast_enter_retry = 0;
		break;
	case HM_FCHG_ST_PUMP_EN:
		a->pump_start_retry = 0;
		break;
	case HM_FCHG_ST_CC:
		a->cp_off_hits = 0;
		a->slave_start_hits = 0;
		a->slave_shed_hits = 0;
		break;
	case HM_FCHG_ST_CV:
		a->cv_ov_hits = 0;
		a->term_hits = 0;
		a->cp_off_hits = 0;
		a->slave_start_hits = 0;
		a->slave_shed_hits = 0;
		break;
	default:
		break;
	}
}

/* ---- D2': 进入状态 = 兜底清 + 武装(只对新态单向执行) ----
 * 兜底清覆盖"跳过程序化退场"的路径(拔线快速通道从在途状态直跳
 * IDLE、EXIT_STOP 中拔线直跳), 保证进入时是干净的——不依赖上一个
 * 离开的人守没守规矩。武装只能放这里(单向), 放进 exit 方向会让
 * "路过离开"也带上期限。 */
static void fchg_sm_state_entry(struct hm_fchg_algo *a,
		enum hm_fchg_state st)
{
	switch (st) {
	case HM_FCHG_ST_EXIT_STOP:
		/* 新一轮退出的 exit_5v_sent 重新可发(disable 路径进来
		 * 时可能残留上轮的 true), 停振确认的续期额度重新授予 */
		a->exit_5v_sent = false;
		a->exit_extended = false;
		/* 迁移是唯一入口, 不管从哪个状态跌进来都只计一次。
		 * EXIT_RESUME 复用同一字段给端子回落等待兜底
		 * (EXIT_STOP 已走完, 不冲突) */
		a->exit_until = fchg_io_now(a) +
				FCHG_EXIT_SAFE_TIMEOUT_MS;
		break;
	case HM_FCHG_ST_EXIT_RESUME:
		a->exit_until = fchg_io_now(a) +
				FCHG_EXIT_SAFE_TIMEOUT_MS;
		break;
	case HM_FCHG_ST_IDLE:
		/* 会话末梢的 sent 记录: 正常路径(EXIT_RESUME -> IDLE)与
		 * 拔线快速通道(在途直跳)都汇聚到本 entry 清——EXIT_STOP
		 * 的 exit 不清这几个字段(exit 侧无 case): exit_5v_sent/
		 * exit_extended 由下轮 entry(EXIT_STOP) 重置即可, 但
		 * vbus/ibus_sent 必须在会话末梢归零, 新会话 FAST_REQ 的
		 * 首笔才必发 */
		a->vbus_sent_mv = 0;
		a->ibus_sent_ma = 0;
		a->exit_5v_sent = false;
		a->exit_extended = false;
		a->slave_on = false;	/* 从泵已随退场关断, 这里只清标记 */
		break;
	default:
		break;
	}
}

/* ---- D1+D3: 状态迁移唯一应用点 ----
 * tick 每拍把派发结果(st_* 的申请)交给它统一提交: 日志(D4)、
 * 合法性兜底、收尸+武装(D2)全在此。
 * KEEP 与同状态都表示原地不动, 不迁移、不清、不刷日志。 */
static void fchg_sm_set_state(struct hm_fchg_algo *a,
		enum hm_fchg_state next)
{
	if (next == HM_FCHG_ST_KEEP || a->state == next)
		return;

	if ((unsigned)next >= (HM_FCHG_ST_EXIT_RESUME + 1) ||
			(unsigned)a->state >= (HM_FCHG_ST_EXIT_RESUME + 1)) {
		hm_warn("invalid state %d -> %d, refuse to transit\n",
				a->state, next);
		return;
	}

	hm_info("state: %s -> %s\n", hm_fchg_state_name[a->state],
			hm_fchg_state_name[next]);

	/* exit(旧) -> entry(新): TCPC pd_pe_state_change 同构 */
	fchg_sm_state_exit(a, a->state);
	fchg_sm_state_entry(a, next);

	a->state = next;
}

/* ---- 会话变比与请求窗(1:1 直通域的模式感知层) ----
 * session_bypass 是全部换算/钳位的唯一分支点: false 时与既有 2:1
 * 行为逐位一致(回归门守护), true 时折算/前馈/窗口全走 1:1 口径。 */
static int fchg_ratio(const struct hm_fchg_algo *a)
{
	return a->session_bypass ? 1 : 2;
}

/* 请求电压窗: 2:1 用 DT 快充窗(7~11V), 1:1 用电芯水平窗(约 3.4~4.9V)。
 * 泵窗 ∩ 源能力窗: 源未知(src.min>=src.max)时不收窄(退 DT 静态
 * 窗)。apply_req/apply_vbus/cc_step/start_adjust 四处钳位必须全走
 * 这对 helper——漏任何一处, 1:1 的 ~4.5V 请求会被 2:1 的 7000mV
 * 下限默默顶回 7V */
static int fchg_vbus_lo(const struct hm_fchg_algo *a)
{
	int lo = a->session_bypass ? a->cfg.bypass_vbus_min_mv :
			a->cfg.vbus_min_mv;

	if (a->src.max_mv > a->src.min_mv && a->src.min_mv > lo)
		lo = a->src.min_mv;
	return lo;
}

static int fchg_vbus_hi(const struct hm_fchg_algo *a)
{
	int hi = a->session_bypass ? a->cfg.bypass_vbus_max_mv :
			a->cfg.vbus_max_mv;

	if (a->src.max_mv > a->src.min_mv && a->src.max_mv < hi)
		hi = a->src.max_mv;
	return hi;
}

/* ---- 源 PDO 选档: 可用功率最大化 ----
 * 对每条与所需电压窗([lo, hi] = 模式感知的 DT 预设窗)有交集的
 * PDO, 计算"可用顶电压 × PDO 电流"= 该档能给的最大功率, 选
 * 功率最大的一条进 a->src。CC 段电池要的是功率, 不是电压覆盖
 * 面积——窄幅高压/大流的档(如 6.9~9V/6A=54W)比宽幅低流的档
 * (如 3.3~11V/3A=33W)更值得选, 即使后者覆盖了更多电压范围。
 * 可用顶电压 = min(窗上界, PDO 上界): PDO 上界超出窗的部分
 * 用不到(请求被 DT 窗钳住), 窗上界超出 PDO 的部分该档给不了。
 * 硬门槛: 交集必须 > 0(进不了窗的档不参与); 交集为正但顶不到
 * 窗上界的档仍参与(功率按 PDO 实际能给的计算——电池没到窗顶
 * 之前该档照样在干活, 够不着的那段由 fv sanity 把关)。全表无
 * 交集/读失败 = 未知(a->src 全 0, 退 DT 静态窗)。模式翻转时
 * 所需窗变化, 调用方负责重选 */
static void fchg_src_select(struct hm_fchg_algo *a)
{
	struct fchg_src_caps list = { };
	int dt_lo, dt_hi, i, best_pwr = 0;

	/* 先清旧档再取窗: fchg_vbus_lo/hi 会用 a->src 收窄,
	 * 重选时旧档不该约束新窗; 清后取到的即纯 DT 预设窗
	 * (模式感知: bypass 用 bypass_vbus_*, 2:1 用 vbus_*) */
	a->src = (struct fchg_src_pdo){ };
	dt_lo = fchg_vbus_lo(a);
	dt_hi = fchg_vbus_hi(a);

	if (!a->io->src_pdo_get ||
			a->io->src_pdo_get(a->io->priv, &list) || list.nr <= 0)
		return;

	for (i = 0; i < list.nr && i < FCHG_SRC_PDO_MAX; i++) {
		const struct fchg_src_pdo *p = &list.pdo[i];
		int ov, pwr;

		if (p->max_ma <= 0 || p->min_mv >= p->max_mv)
			continue;

		/* 交集硬门槛: PDO 与 DT 窗无重叠则不参与——
		 * 没有这道门, 纯高压档(min > bypass_max)会被
		 * 选中, fchg_vbus_lo/hi 随之窗反转(lo > hi),
		 * bypass 模式下请求超出安全范围 */
		ov = fchg_min(dt_hi, p->max_mv) -
				fchg_max(dt_lo, p->min_mv);
		if (ov <= 0)
			continue;

		/* 可用功率 = 可用顶电压 × 可用电流(mV×mA = µW)。
		 * 可用顶 = min(DT 窗顶[模式感知], PDO 顶);
		 * 可用流 = min(PDO 流, DT ibus_max)——DT 钳住时
		 * PDO 的大流用不上, 不带的话误选"大流低压"档 */
		pwr = fchg_min(dt_hi, p->max_mv) *
			fchg_min(p->max_ma, a->cfg.ibus_max_ma);
		if (pwr > best_pwr) {
			best_pwr = pwr;
			a->src = *p;	/* 选档 = 列表元素整体拷贝 */
		}
	}
}

/* ---- 启动段 VBUS 上界(mV, 输入侧): 输出侧保护折算出的请求天花板 ----
 * 泵输出节点(VOUT)由 VBAT_OVP 把守, 两模式同此(2:1 时 VOUT=VBUS/2,
 * ×2 折到 VBUS 域; 1:1 时 VOUT≈VBUS×1)。1:1 的输入侧 VBUS_OVP(实际
 * 阈值)归泵驱动 DT 管, 标定上恒不低于 VBAT_OVP——若项目配反, 起振
 * 时硬件拒, PUMP_EN 的重试收敛。留 FCHG_START_OVP_MARGIN_MV 余量
 * 防把输出顶进 OVP。返回 0 = 阈值未知(或低于余量), 不设上界 */
static int fchg_start_vbus_max_mv(const struct hm_fchg_algo *a)
{
	if (a->master_vbat_ovp_mv > FCHG_START_OVP_MARGIN_MV)
		return fchg_ratio(a) * (a->master_vbat_ovp_mv -
				FCHG_START_OVP_MARGIN_MV);
	/* OVP 未知: 回退通用窗顶(DT ∩ 已选 PDO), 保证调用侧
	 * 永远拿到有效上界, 不需要每次判 >0 */
	return fchg_vbus_hi(a);
}

/* ---- 启动段 VBUS 下界(mV, 输入侧): 硬件使能窗 rising 沿的手册口径 ----
 * CHG_EN=1 瞬间硬件判 |VBUS/ratio − VOUT|, 下限 rising 沿为
 * 0.02×VOUT(falling 沿降为 0)——即首次使能要求
 * VBUS ≥ ratio × 1.02 × VOUT。基准用泵输出脚 VOUT 实测: 正是
 * 比较器自己看到的那个点(电芯估计是 IR 补偿模型值, 放电负载下
 * 比端子低 ~百 mV, 旧口径偶发"软件判在窗/硬件拒使能"白烧重试);
 * 读失败回退电芯估计 + 绝对余量(旧口径)。
 * 上界不抄硬件(0.2×VOUT 宽得没用), 用 OVP 折算的 max helper;
 * 软件不做 rising/falling 双门: 本判定是一次性门控(使能后硬件
 * 自退窗), 无振荡源, 重试的 ±100mV 步进即事实上的逼近滞回。
 * 无反馈环: floor 只在泵停态被算(precheck 在 IDLE, start_window
 * 在受理分支——前置即 CHG_EN=0), 泵停时 VBUS 与 VOUT 间无导电
 * 路径, 调 VBUS 不动 VOUT, floor 在整个调整环内是常数; 泵起振
 * (VOUT 开始跟随 VBUS)之时恰是本判定停用之时, CC/CV 闭环不
 * 消费 VOUT */
static int fchg_start_vbus_min_mv(struct hm_fchg_algo *a)
{
	int ratio = fchg_ratio(a);
	int vout = 0;

	if (!fchg_io_rd(a, FCHG_IO_CP_VOUT_MV, &vout) && vout > 0)
		return ratio * (vout + vout / 50) + FCHG_START_ADC_SLOP_MV;
	return ratio * hm_ctx_vbat_cell(a->ctx) +
			(a->session_bypass ? FCHG_BYPASS_START_MARGIN_MV :
				FCHG_START_MARGIN_MV);
}

/* ---- 请求电流选择: 读 ichg votable 统一上限 ----
 * 引擎每拍把 min(cms 三路温区限流) 投进 ichg votable, 直接读生效
 * 值即为"电池电流许可上限" */
static int hm_fchg_pick_ichg(struct hm_fchg_algo *a)
{
	int ichg = fchg_io_ichg(a);

	if (ichg <= 0)
		return 0;

	/* 限流低到直创不划算(如极低温压到几百 mA): 交主充 */
	if (ichg < FCHG_ICHG_MIN_MA)
		return 0;

	ichg = fchg_min(ichg, a->cfg.ichg_max_ma);

	/* 1:1 会话电流封顶: 锁定后限流回升不越过(直通路径的电流能力/
	 * 热设计上限), 也使"越过 enter 阈值回 2:1"的模式振荡无从
	 * 发生。bypass_pump_add > 0(支持双泵 bypass)时, 从泵未确认
	 * 期间目标封到 bypass_ichg_max / 2(与 2:1 半封顶同构);
	 * bypass_pump_add = 0(始终单泵)时直接用 bypass_ichg_max */
	if (a->session_bypass) {
		ichg = fchg_min(ichg, a->cfg.bypass_ichg_max_ma);
		if (a->cfg.bypass_pump_add_ibus_ma > 0 &&
				a->pumps_avail >= 2 && !a->slave_active)
			ichg = fchg_min(ichg,
					a->cfg.bypass_ichg_max_ma / 2);
	}

	/* 双泵板从泵未确认在开关(未加/确认中/已减/判死): 目标封到
	 * 单泵容量——起步未加泵与判死降级是同一问题的两个相位,
	 * 不封的话闭环拿双泵目标逼单泵, vbus 一路抬到主泵自身
	 * OVP 才停。slave_active 由从泵管理每拍维护(请求在+实测
	 * 在开关); 加泵门刻意低于本封顶, 目标能爬过门限触发加泵,
	 * 从泵确认后封顶解除——不构成死锁。对半是同构双泵的
	 * 合理缺省, 非对称泵将来加 DT 单泵上限细化。
	 * bypass 会话不适用: 直通路径电流能力由上面的
	 * bypass_ichg_max 单独定义(FET 导通, 不经开关电容),
	 * 半封顶是 2:1 开关电容的单泵概念 */
	if (!a->session_bypass && a->pumps_avail >= 2 && !a->slave_active)
		ichg = fchg_min(ichg, a->cfg.ichg_max_ma / 2);

	return ichg;
}

/* ---- 电池电流 -> 适配器电流: 折算收在 hm_math.h(可单测) ----
 * 模式感知: 1:1 直通无变比(Iin=Iout, 导通管近似无流损), 2:1 按
 * 效率折半——两个纯函数都在 hm_math.h, 各自单测覆盖 */
static int hm_fchg_ichg_to_ibus(struct hm_fchg_algo *a, int ichg_ma)
{
	int ibus_max = a->cfg.ibus_max_ma;

	/* 源电流能力封顶(APDO 上限): 目标不可超过源能给的 */
	if (a->src.max_ma > 0 && a->src.max_ma < ibus_max)
		ibus_max = a->src.max_ma;

	return hm_cp_ichg_to_ibus(ichg_ma, a->master_eff_pct,
			fchg_ratio(a), ibus_max);
}

/* 回路总阻抗: 唯一口径在 hm-battery(引擎每拍采进 ctx);
 * 未就绪时回退编译期缺省, 不让 IR 项退化成 0 */
static int hm_fchg_batt_r_mohm(const struct hm_fchg_algo *a)
{
	if (a->ctx->bat.batt_r_mohm > 0)
		return a->ctx->bat.batt_r_mohm;

	return FCHG_BATT_R_DFLT_MOHM;
}

/* ---- 目标 VBUS: 前馈估算(公式与取整收在 hm_math.h, 可单测) ----
 * 模式感知: 1:1 直通 Vbus = Vcell + Ichg×(R_batt+R_cable)+裕量
 * (线缆按全电流), 2:1 为 Vbus = 2×(Vcell+Ichg×R_batt)+Iin×R_cable+裕量。
 * 注意传电芯电压 hm_ctx_vbat_cell(): 函数内部自己补电池侧 IR 压降,
 * 传端子实测会把 IR 压降重复计算一次。
 * 电压项与电流项同理从 a 自取: 全部调用点要的都是"当前状态
 * 的前馈"——CV 态用 min(cell, fv) 守压(端子虚高不推), 其余
 * 用 cell 全值 */
static int hm_fchg_calc_vbus(struct hm_fchg_algo *a)
{
	int vcell = hm_ctx_vbat_cell(a->ctx);

	if (a->state == HM_FCHG_ST_CV)
		vcell = fchg_min(vcell, a->ctx->cms.fv_mv);

	return hm_cp_calc_vbus(vcell, a->ichg_req_ma,
			hm_fchg_batt_r_mohm(a), a->cfg.cable_mohm,
			fchg_ratio(a), fchg_vbus_lo(a), fchg_vbus_hi(a));
}

/* ---- 预检: 依赖/输入条件齐备才起步 ---- */
static bool hm_fchg_precheck(struct hm_fchg_algo *a)
{
	const struct hm_chg_ctx *ctx = a->ctx;
	int ichg, v;

	/* 会话协议绑定(引擎选定, 策略归引擎): 载荷的 proto_req 即
	 * 本会话协议, 核只校验值域。依赖检查/请求路由都依赖它——
	 * 先绑定并告知胶水, 再问依赖。会话与协议绑定, 中途引擎换
	 * 值由 tick 的切换检测处理(有序退场后重开) */
	if (a->proto_req < 0 || a->proto_req >= FCHG_PROTO_NR)
		return false;
	a->proto = a->proto_req;
	a->caps = fchg_proto_caps_tbl[a->proto];
	fchg_io_wr(a, FCHG_IO_SESSION_PROTO, a->proto);

	if (!fchg_io_ready(a))
		return false;
	if (ctx->bat.vbat_mv <= 0 || ctx->cms.fv_mv <= 0)
		return false;

	if (ctx->bat.tbat < a->cfg.tbat_min_dc ||
			ctx->bat.tbat > a->cfg.tbat_max_dc)
		return false;
	if (ctx->usb.tboard > a->cfg.tboard_max_dc)
		return false;

	/* 会话模式初选(迟滞下门): 判据用原始 votable 生效值——与
	 * CC 重评估同口径(fchg_bypass_reeva 也传 fchg_io_ichg),
	 * 模式选择看"需求"不看"封顶后能执行多少"(封顶是模式内的
	 * 执行约束, 不是模式选择依据)。PE 档只有离散高压档调不到
	 * 电芯水平, 排除 */
	a->session_bypass = a->cfg.bypass_enter_ma > 0 &&
			a->proto != FCHG_PROTO_PE &&
			fchg_io_ichg(a) < a->cfg.bypass_enter_ma;

	/* 模式已定, pick 内部自动施加 bypass 封顶 */
	ichg = hm_fchg_pick_ichg(a);
	if (ichg <= 0)
		return false;

	/* 源 PDO 选档(会话期, 模式已定): 预设窗 ∩ 最优覆盖——电芯
	 * 方案经 vbus_req 的堆叠口径参与(见下方首笔计算), 单电芯
	 * 7~11V 窗落 11V 档, 2S 预设 14~18V 窗落 20V 档 */
	fchg_src_select(a);

	/* 板级泵数(io 读, DT 决定): 读失败/异常一律按 1——保守方向,
	 * 从泵管理整体不参与, 行为与单泵板完全一致 */
	v = 1;
	if (!fchg_io_rd(a, FCHG_IO_CP_PUMPS_AVAIL, &v) && v >= 2)
		a->pumps_avail = 2;
	else
		a->pumps_avail = 1;

	/* 从泵管理(会话级): 每会话从"仅主泵"起步; 上会话的起振失败
	 * 禁令不跨会话(新会话硬件已重新过 REG_RST/自检) */
	a->slave_on = false;
	a->slave_banned = false;
	a->slave_active = false;
	a->flip_pending = false;
	a->isys_trim_ma = 0;	/* 会话边界重学(静置期负载可能已变) */
	a->apply_fail_hits = 0;
	a->master_pump_thermal = false;
	a->slave_imbal_hits = 0;
	a->slave_thermal_until = 0;
	a->slave_start_hits = 0;
	a->slave_shed_hits = 0;

	/* 故障基线: 只对进泵后"新增"的故障位动作(主/从各一条道:
	 * 主泵故障走安全门 abort, 从泵故障走降级 shed+ban) */
	if (!fchg_io_rd(a, FCHG_IO_CP_FAULTS, &v))
		a->master_faults_base = (u32)v;
	else
		a->master_faults_base = 0;
	v = 0;
	if (!fchg_io_rd(a, FCHG_IO_CP_SLAVE_FAULTS, &v))
		a->slave_faults_base = (u32)v;
	else
		a->slave_faults_base = 0;

	/* 前馈封顶用的 VBAT OVP 与折算用的泵效率以泵实际配置为准
	 * (芯片特性, 随泵 DT), 读失败沿用上次值/缺省, 不阻断快充 */
	if (!fchg_io_rd(a, FCHG_IO_CP_VBAT_OVP_MV, &v) && v > 0)
		a->master_vbat_ovp_mv = v;
	v = 0;
	if (!fchg_io_rd(a, FCHG_IO_CP_EFF_PCT, &v) && v >= 80 && v <= 100)
		a->master_eff_pct = v;

	a->ichg_req_ma = ichg;
	/* 进 PPS 首笔只请求保守电流(泵未开无真实负载, 阶跃保护) */
	a->ibus_req_ma = fchg_min(hm_fchg_ichg_to_ibus(a, ichg),
			FCHG_ENTER_IBUS_MA);
	/* 必须传电芯电压: 函数内部自己补电池侧 IR 压降 */
	a->vbus_req_mv = hm_fchg_calc_vbus(a);
	/* 开泵窗口钳位: 前馈值钳进 [使能窗下界, OVP 折算上界]。
	 * 下界 = 硬件使能窗 rising 沿(低于它 PUMP_EN 逐档空走);
	 * 上界 = OVP 折算(高于它靠 PUMP_EN 逐档走下来白烧重试);
	 * OVP 未知时退化为只抬不压(值已被前馈的通用钳位兜住) */
	a->vbus_req_mv = fchg_clamp(a->vbus_req_mv,
			fchg_start_vbus_min_mv(a),
			fchg_start_vbus_max_mv(a));

	/* fv 可达性: ratio × fv > 窗顶 = 充到满之前前馈必然被钳死
	 * (方案错配: 2S 板配单电芯窗的泵 / 泵/源预设过窄)。没有这
	 * 道门, 会话能正常起步并充到接近 fv, 然后电流归零 → 泵停振
	 * → abort → 回主充——用户看到"快充到 80% 停了", 排查数小时
	 * 才发现是错配; 有它, 插上直接不走快充, 一行日志说清原因 */
	if (fchg_ratio(a) * ctx->cms.fv_mv > fchg_vbus_hi(a)) {
		hm_info("scheme unreachable: fv-need %dmV > window top %dmV, leave to main charger\n",
				fchg_ratio(a) * ctx->cms.fv_mv,
				fchg_vbus_hi(a));
		return false;
	}

	/* 状态私有变量的清零归 D2 的 entry/exit(IDLE->SUSPEND 迁移时
	 * 收尾/兜底各执行一次): 首笔必发由"sent 已在 IDLE 收尾清零 +
	 * 新值 != 0"共同保证。precheck 保持纯"条件检查+首笔计算" */

	hm_info("precheck ok: proto=%s mode=%s cells=%d ichg=%dmA ibus=%dmA vbus=%dmV fv=%dmV iterm=%dmA tbat=%d tboard=%d\n",
			fchg_proto_name[a->proto],
			a->session_bypass ? "1:1" : "2:1",
			ctx->bat.series_cells,
			a->ichg_req_ma, a->ibus_req_ma, a->vbus_req_mv,
			ctx->cms.fv_mv, ctx->cms.iterm_ma, ctx->bat.tbat, ctx->usb.tboard);
	return true;
}

/* ---- PPS 请求对: 成对写齐(胶水两半齐了才发一条请求) ----
 * force=false: 值不变跳过(省协议消息, 供 FAST_REQ 重试场景);
 * force=true: 强制重发(喂狗/值已确认要变, 供 apply_vbus 调用) */
/* ---- 下发请求对: 钳位 → 落格 → 回抬 → 去抖/喂狗 → 写 ----
 * 变换链必须完整且只在这一处(clamp → round_down → floor):
 * sent 缓存的是本函数实际发出的值, 去抖比较用同口径的本地值。
 * 落格后回抬: 非格对齐的下限(如 PDO min=7050)落格后掉到下限
 * 以下, 不抬回去适配器会拒收。
 * 去抖: 值未变且未到期时跳过(省 PD 消息); PPS 喂狗: 距上次
 * 成功 >5s 必须重发(PD 规范 10s 折半), 稳态没有喂狗会 Hard Reset。
 * 新会话(fast_req 入口): last_req_jf 很旧 → stale=true → 必发。
 * 写失败计数(apply_fail_hits): 适配器僵死直通道, 连续超限 abort */
static int hm_fchg_apply(struct hm_fchg_algo *a)
{
	unsigned long now = fchg_io_now(a);
	int vbus_mv, ibus_ma = a->ibus_req_ma;
	bool stale;
	int rc;

	/* 电压源按状态: CC/起步路径用 a->vbus_req_mv(积分器,
	 * 调用方已写好), CV 用前馈现算(无记忆, 不污染积分器) */
	vbus_mv = (a->state == HM_FCHG_ST_CV) ?
			hm_fchg_calc_vbus(a) : a->vbus_req_mv;

	/* 变换链(与去抖缓存同口径) */
	vbus_mv = fchg_clamp(vbus_mv, fchg_vbus_lo(a), fchg_vbus_hi(a));
	vbus_mv = hm_round_down_step(vbus_mv, a->caps.vbus_step_mv);
	ibus_ma = hm_round_down_step(ibus_ma, a->caps.ibus_step_ma);
	vbus_mv = fchg_max(vbus_mv, fchg_vbus_lo(a));

	/* 喂狗按协议能力: 0 = 无周期重发要求, >0 = 超时必重发 */
	stale = a->caps.keepalive_ms && fchg_time_after(now,
			a->last_req_jf + a->caps.keepalive_ms);

	/* 去抖: 值未变且未到期 → 跳过 */
	if (!stale && vbus_mv == a->vbus_sent_mv &&
			ibus_ma == a->ibus_sent_ma)
		return 0;

	rc = fchg_io_wr(a, FCHG_IO_USB_VBUS_REQ_MV, vbus_mv);
	if (rc) {
		a->apply_fail_hits++;
		hm_warn("apply vbus %dmV fail: %d\n", vbus_mv, rc);
		return rc;
	}
	rc = fchg_io_wr(a, FCHG_IO_USB_IBUS_REQ_MA, ibus_ma);
	if (rc) {
		a->apply_fail_hits++;
		hm_warn("apply ibus %dmA fail: %d\n", ibus_ma, rc);
		return rc;
	}

	a->apply_fail_hits = 0;
	a->vbus_sent_mv = vbus_mv;
	a->ibus_sent_ma = ibus_ma;
	a->last_req_jf = now;
	if (stale)
		hm_dbg("keepalive refresh %dmV/%dmA\n", vbus_mv, ibus_ma);
	return 0;
}

/* ---- 泵变比配置(开泵前, 每次使能尝试都重放) ----
 * 只写变比: 输入侧 OVP/OCP 的按模式重配由泵驱动在 CP_MODE 写入时
 * 自带完成(手册 9.4 "MODE→按新模式重配阈值"收进驱动, 每模式一组
 * DT 标定, 1:1 实际阈值减半的寄存器补偿也在驱动内消化)——上切/
 * 冷启/REG_RST 后重放, 走的都是这一个写口, 算法侧零阈值状态。
 * MODE 仅 CHG_EN=0 可写, 驱动门禁双查命令位/实测位, 本函数只在
 * 停泵态被调(PUMP_EN 受理分支与模式切换路径都满足) */
static int hm_fchg_cp_prepare(struct hm_fchg_algo *a)
{
	int want = a->session_bypass ? HM_CP_MODE_1_TO_1 :
			HM_CP_MODE_2_TO_1;
	int mode = 0;
	int rc;

	rc = fchg_io_rd(a, FCHG_IO_CP_MODE, &mode);
	if (rc)
		return rc;

	if (mode != want) {
		rc = fchg_io_wr(a, FCHG_IO_CP_MODE, want);
		if (rc)
			return rc;
	}
	return 0;
}

/* ---- 开泵调压一档并即刻下发 ----
 * 拍内次序是"先读(稳态) -> 调 -> 发": 窗口判定读的是上一笔请求
 * 的稳态输出(PD 往返 + 适配器 slew 为百 ms 级, 装得进 1s 拍间隔),
 * 微调后立刻 apply, 下一拍的读数即本档稳态——每一档重试都对应
 * 一次"已稳态仍不在窗"的真实观测, 不存在"自己刚发的请求还没
 * 生效就被判失败"的空烧(取代旧"拍顶统一 apply + 拍中读"的差一
 * 拍交错, 典型 sag 一档收敛还省一拍)。
 * 调档数学就地展开(原独立的 start_nudge 在 adjust 拆出后只剩这
 * 一个调用方, 已折叠): down=true 往低方向每步 -100mV 钳到
 * vbus_min(高于上窗), false 往高方向每步 +100mV 钳到 vbus_max
 * (低于下窗, 或窗口内仍不起振时抬一档逼) */
static void hm_fchg_start_adjust(struct hm_fchg_algo *a, bool down)
{
	if (down)
		a->vbus_req_mv = fchg_max(a->vbus_req_mv - FCHG_START_STEP_MV,
				fchg_vbus_lo(a));
	else
		a->vbus_req_mv = fchg_min(a->vbus_req_mv + FCHG_START_STEP_MV,
				fchg_vbus_hi(a));
	hm_fchg_apply(a);
}

/* ---- 开泵电压窗口判定(纯谓词: 只读, 不动请求值) ----
 * 泵起振失败基本都是输入电压不在窗内:
 *   过低: 2:1 时 VOUT=VBUS/2 顶不到 VBAT, 泵 VBUS_ERRORLO 且 300ms
 *         内不切换(1:1 同理 VBUS 顶不到 VBAT);
 *   过高: 输出过驱, 可能触发 VBAT/VOUT OVP 或软启动超时。
 * 窗口(ratio 感知): 下界 = ratio×电芯电压+开泵余量(空载也要
 * VBUS/ratio > VBAT 才起振), 上界 = fchg_start_vbus_max_mv(输出侧
 * OVP 折算到 VBUS 域, 起振后 VOUT=VBUS/ratio, 不许顶进 OVP),
 * 未知(0)不设上界。
 * 判定与调整分离(safety_ok 同款纯谓词风格):
 * 返回 -1 = 实测低于下窗 / 0 = 在窗 / +1 = 高于上窗, vbus_mv 回带
 * 实测值(调用方日志用)。适配器实测输出常比请求低 50~80mV, 读数
 * 取泵侧 VBUS——正是泵自己 VBUS_ERRORLO 比较器看到的电压(含线缆
 * 压降); 泵 ADC 不可达回退 ctx 输入电压 */
static int hm_fchg_start_window(struct hm_fchg_algo *a, int *vbus_mv)
{
	int vmin = fchg_start_vbus_min_mv(a);
	int vmax = fchg_start_vbus_max_mv(a);
	int vbus = 0;

	if (fchg_io_rd(a, FCHG_IO_CP_VBUS_MV, &vbus) ||
			vbus <= 0)
		vbus = a->ctx->usb.vbus_mv;
	if (vbus_mv)
		*vbus_mv = vbus;

	if (vbus > 0 && vbus < vmin)
		return -1;
	if (vbus > vmax)
		return 1;
	return 0;
}

/* ---- 一拍测量: 电池侧引擎快照, 输入侧优先泵 ADC ---- */
static void hm_fchg_read_meas(struct hm_fchg_algo *a,
		struct hm_fchg_meas *m)
{
	const struct hm_chg_ctx *ctx = a->ctx;
	int v;

	m->vbat_mv = ctx->bat.vbat_mv;
	m->ibat_ma = ctx->bat.ibat_ma;
	m->tbat_dc = ctx->bat.tbat;
	m->tboard_dc = ctx->usb.tboard;
	m->vbus_mv = ctx->usb.vbus_mv;
	m->ibus_ma = ctx->usb.ibus_ma;
	m->master_faults = 0;
	m->master_switching = false;
	m->master_cp_en = true;	/* 读失败按"命令位在"处理: 停泵另有 switching 去抖兜底 */

	if (ctx->usb.vbus_mv <= 0 &&
			!fchg_io_rd(a, FCHG_IO_CP_VBUS_MV, &v))
		m->vbus_mv = v;
	if (ctx->usb.ibus_ma <= 0 &&
			!fchg_io_rd(a, FCHG_IO_CP_IBUS_MA, &v))
		m->ibus_ma = v;
	if (!fchg_io_rd(a, FCHG_IO_CP_SWITCHING, &v))
		m->master_switching = !!v;
	if (!fchg_io_rd(a, FCHG_IO_CP_CHG_EN, &v))
		m->master_cp_en = !!v;
	/* 从泵两标志同点采集(单泵板跳过, 零开销): 测量快照是唯一
	 * 采集点, 消费者(从泵管理)只读快照不做自己的 io */
	if (a->pumps_avail >= 2) {
		if (!fchg_io_rd(a, FCHG_IO_CP_SLAVE_SWITCHING, &v))
			m->slave_switching = !!v;
		if (!fchg_io_rd(a, FCHG_IO_CP_SLAVE_EN, &v))
			m->slave_cp_en = !!v;
		if (!fchg_io_rd(a, FCHG_IO_CP_SLAVE_FAULTS, &v))
			m->slave_faults = (u32)v;
		if (!fchg_io_rd(a, FCHG_IO_CP_SLAVE_IBUS_MA, &v))
			m->slave_ibus_ma = v;
	}
	if (!fchg_io_rd(a, FCHG_IO_CP_FAULTS, &v))
		m->master_faults = (u32)v;
}

/* ---- 主泵故障位图检查(fchg_master_pump_ok 的位图半边) ----
 * 新增位(base 之外)= 硬件已判死: CP_FAULTS OR 锁存, 读清模型下
 * 事件不会重复上报, 每个新位只看一次。非纯谓词: CV 豁免吸基线、
 * TSHUT 打标都会动 a。
 * CV 末尾欠流的 UCP_FALL 吸进基线: iterm 低于 UCP 阈值(~100mA)
 * 的项目, 判满前输入电流会先跌破阈值, 硬件停泵+锁事件——收尾
 * 正常形态不是故障, 交截止判据收尾 */
static bool fchg_master_fault_ok(struct hm_fchg_algo *a,
		const struct hm_fchg_meas *m)
{
	if (!(m->master_faults & ~a->master_faults_base))
		return true;

	if (a->state == HM_FCHG_ST_CV && m->ibat_ma >= 0 &&
			m->ibat_ma <= a->ctx->cms.iterm_ma)
		a->master_faults_base |= m->master_faults &
				HM_CP_FAULT_IBUS_UCP;
	if (!(m->master_faults & ~a->master_faults_base))
		return true;

	hm_info("safety: pump fault 0x%x (base 0x%x)\n",
			m->master_faults,
			a->master_faults_base);
	/* 热关断单独标记: 环境性故障, abort 走冷却退避不烧失败预算
	 * (泵凉了是能回来干活的) */
	if (m->master_faults & HM_CP_FAULT_TSHUT &
			~a->master_faults_base)
		a->master_pump_thermal = true;
	return false;
}

/* ---- 主泵健康检查: 故障位图 + 开关状态(合并自原 safety_ok 故障块) ----
 * 两路信号都指向同一问题——"泵还能干活吗":
 *   故障位图: 见上方 fchg_master_fault_ok;
 *   开关状态: 三种"不在开关"分开判(见下方各分支)。
 * CV 末尾的共同豁免: 欠流停摆和 UCP_FALL 都是收尾的正常形态
 * 不是故障, 交截止判据收尾(哲学: "泵停了" ≠ "泵坏了") */
static bool fchg_master_pump_ok(struct hm_fchg_algo *a,
		const struct hm_fchg_meas *m)
{
	if (!fchg_master_fault_ok(a, m))
		return false;

	/* ---- 开关状态 ----
	 * bypass 会话: 直通路径 FET 常通, 无开关活动——
	 * CP_SWITCHING_STAT 可能是电流阈值检测, 低电流时读 0
	 * 不代表故障(通道物理在, 只是电流小)。跳过 switching
	 * 检查, 只看命令位: 硬件保护清 CHG_EN 才是真停。故障
	 * 位图已在上方检查, 安全网完整 */
	if (a->session_bypass)
		return m->master_cp_en;

	/* 命令位被自清(手册 9.9, 不自恢复): 立即判死不等去抖——
	 * 同时兜住 CP_FAULTS OR 锁存位被 base 掩码吃掉的情况;
	 * 其余停振: cp_off_hits 去抖(PPS 调压/UCP 瞬态容错) */
	if (m->master_switching) {
		a->cp_off_hits = 0;
		return true;
	}

	/* CV 末尾电流很小, 泵可能因欠流停摆: 交截止判据收尾 */
	if (a->state == HM_FCHG_ST_CV && m->ibat_ma <= a->ctx->cms.iterm_ma)
		return true;

	if (!m->master_cp_en) {
		hm_info("safety: pump chg_en cleared by hw\n");
		return false;
	}

	if (++a->cp_off_hits < FCHG_CP_OFF_HITS) {
		hm_dbg("pump not switching (%d/%d), wait\n",
				a->cp_off_hits, FCHG_CP_OFF_HITS);
		return true;
	}
	hm_info("safety: pump not switching %d ticks\n", a->cp_off_hits);
	return false;
}

static bool hm_fchg_safety_ok(struct hm_fchg_algo *a,
		const struct hm_fchg_meas *m)
{
	/* 数据源新鲜度(最先查——后面所有判据都建立在测量可信上):
	 * 引擎仅在电池侧读链成功时刷新 meas_ms, 陈旧 = FG/psy 管线
	 * 僵死, 冻结的 vbat 会让 CV 永不触发, 立即退场交主充
	 * (主充硬件 VREG 兜底不等于软件可以瞎跑) */
	if (fchg_time_after(fchg_io_now(a),
			a->ctx->bat.meas_ms + FCHG_CTX_STALE_MS)) {
		hm_info("safety: ctx stale (meas_ms=%lu)\n",
				a->ctx->bat.meas_ms);
		return false;
	}

	if (m->tbat_dc < a->cfg.tbat_min_dc ||
			m->tbat_dc > a->cfg.tbat_max_dc) {
		hm_info("safety: tbat=%d out of [%d,%d]\n", m->tbat_dc,
				a->cfg.tbat_min_dc, a->cfg.tbat_max_dc);
		return false;
	}
	if (m->tboard_dc > a->cfg.tboard_max_dc) {
		hm_info("safety: tboard=%d over %d\n", m->tboard_dc,
				a->cfg.tboard_max_dc);
		return false;
	}

	/* 端子硬顶: 大电流下端子高于本体(IR 压降), 留 250mV 余量 */
	if (m->vbat_mv > a->ctx->cms.fv_mv + 250) {
		hm_info("safety: vbat=%d over fv=%d+250\n", m->vbat_mv,
				a->ctx->cms.fv_mv);
		return false;
	}

	return true;
}

/* ---- 失败收尾: 计数退避, 连续失败锁到收回放行 ----
 * 返回 EXIT_STOP, 由调用方上抛给 tick 统一应用 */
static enum hm_fchg_state hm_fchg_abort(struct hm_fchg_algo *a, bool fault)
{
	/* 主泵热关断: 冷却退避, 不烧失败预算(热循环 = 合法占空比;
	 * 真故障 5 次锁死, 热 60s 重来, 两种失败分开记账) */
	if (a->master_pump_thermal) {
		a->retry_until = fchg_io_now(a) + FCHG_TSHUT_COOLDOWN_MS;
		return HM_FCHG_ST_EXIT_STOP;
	}

	if (fault) {
		a->fail_count++;
		if (a->fail_count >= FCHG_FAIL_MAX) {
			hm_warn("fast charge locked after %d failures\n",
					a->fail_count);
			/* 锁定是派生量(fail_count >= MAX 即锁,
			 * IDLE 门槛直接比较), 不另设字段——两个
			 * 表面状态永远无法漂移 */
			a->retry_until = fchg_io_now(a);
							/* 锁定: 不再退避 */
		} else {
			a->retry_until = fchg_io_now(a) +
					FCHG_RETRY_BACKOFF_MS;
		}
	}
	return HM_FCHG_ST_EXIT_STOP;
}

/* ---- 双泵从泵管理: 主先开, 电流需求驱动迟滞加减 ----
 * 挂载点: active_guard(safety_ok 之后), CC/CV 每拍各跑一次。
 * 单泵板(pumps_avail<2)整体不参与——所有分支都被首行挡掉。
 * 判据全用实测 IBUS: 加泵看"真实需求到了"(目标高但源给不出时
 * 不开), 减泵看"确实用不上了"(CV taper 电流自然回落)。
 * 迟滞: add > shed + 余量(DT 钳位保证), 中间带保持现状;
 * 减泵带去抖, 加泵瞬时(需求到了等一拍都是损耗)。 */
/* ---- 从泵管理 1/3: 故障通道(降级, 不走 abort) ----
 * 返回 false = 已处置(撤回/冷却), 本拍不做其余从泵管理。
 * 两种失败都把锁存位吸进基线防复触发: cp 驱动的 CP_FAULTS 是
 * 读清事件的 OR 锁存(REG_RST 是全局的不能单清从泵), 处置完成后
 * 位仍在——不吸基线的话 CC/CV 每拍都会重新检出同一批"新"故障,
 * 重复 shed + pump_off 统计虚高 + 日志刷屏(ban/冷却本身已记住
 * 禁令, 吸基线不影响)。热关断走冷却(凉了允许再加), 真故障走
 * ban(本会话禁开)。 */
static bool fchg_slave_fault_ok(struct hm_fchg_algo *a,
		const struct hm_fchg_meas *m)
{
	u32 fresh;
	bool thermal;

	fresh = m->slave_faults & ~a->slave_faults_base;
	if (!fresh)
		return true;

	thermal = !!(fresh & HM_CP_FAULT_TSHUT);
	hm_warn("slave pump %sfault 0x%x, shed\n",
			thermal ? "thermal " : "", fresh);
	fchg_io_wr(a, FCHG_IO_CP_SLAVE_EN, 0);
	a->slave_on = false;
	a->slave_active = false;	/* 终局动作同拍生效 */
	a->slave_start_hits = 0;
	a->slave_faults_base |= fresh;
	if (thermal)
		a->slave_thermal_until = fchg_io_now(a) +
				FCHG_TSHUT_COOLDOWN_MS;
	else
		a->slave_banned = true;
	return false;
}

/* ---- 从泵管理 2/3: 起振确认 ----
 * 返回 false = 确认未完成或刚撤回(本拍不做加/减判断)。
 * 两种失败分开: 命令位不在(写丢/保护自清, 重写=和保护电路
 * 打架)→ 立即撤回禁再开; 命令位在但不起振(调压/UCP 瞬态)
 * → 去抖后撤回禁再开。降级单泵容量, 不中止会话 */
static bool fchg_slave_confirmed(struct hm_fchg_algo *a,
		const struct hm_fchg_meas *m)
{
	bool hw_cleared;

	if (!a->slave_on || m->slave_switching) {
		a->slave_start_hits = 0;
		return true;
	}

	hw_cleared = !m->slave_cp_en;
	if (hw_cleared ||
			++a->slave_start_hits >= FCHG_SLAVE_START_HITS) {
		hm_warn("slave pump %s, shed & ban this session\n",
				hw_cleared ? "chg_en cleared by hw" :
					"not switching");
		fchg_io_wr(a, FCHG_IO_CP_SLAVE_EN, 0);
		a->slave_on = false;
		a->slave_banned = true;
		a->slave_start_hits = 0;
	}
	return false;
}

/* ---- 从泵管理 3/3: 迟滞加减泵(管理本体) ---- */
static void fchg_slave_add_shed(struct hm_fchg_algo *a,
		const struct hm_fchg_meas *m)
{
	/* 模式感知阈值: bypass 下 IBUS=IBAT(无减半), 同样的电池
	 * 电流对应的 IBUS 读数是 2:1 的两倍——门限值独立标定 */
	int add_th = a->session_bypass ?
			a->cfg.bypass_pump_add_ibus_ma :
			a->cfg.pump_add_ibus_ma;
	int shed_th = a->session_bypass ?
			a->cfg.bypass_pump_shed_ibus_ma :
			a->cfg.pump_shed_ibus_ma;
	/* add_th=0(缺省: bypass 不做泵管理)时 >= 0 恒真会误加泵 */
	bool over_add = add_th > 0 && m->ibus_ma >= add_th;
	bool under_shed = m->ibus_ma <= shed_th;

	if (!a->slave_on && over_add && !a->slave_banned &&
			!fchg_time_before(fchg_io_now(a),
					a->slave_thermal_until)) {
		/* 使能写失败不置位请求: 下一拍过流条件自然重试——写丢
		 * 在源头把关, 而不是事后靠未起振计数兜 */
		if (fchg_io_wr(a, FCHG_IO_CP_SLAVE_EN, 1)) {
			hm_dbg("slave enable write failed, retry next tick\n");
			return;
		}
		a->slave_on = true;
		hm_info("pump2 on: ibus=%dmA >= %dmA\n", m->ibus_ma,
				a->cfg.pump_add_ibus_ma);
	} else if (a->slave_on && under_shed) {
		if (++a->slave_shed_hits >= FCHG_PUMP_SHED_HITS) {
			fchg_io_wr(a, FCHG_IO_CP_SLAVE_EN, 0);
			a->slave_on = false;
			a->slave_shed_hits = 0;
			hm_info("pump2 shed: ibus=%dmA <= %dmA\n", m->ibus_ma,
					a->cfg.pump_shed_ibus_ma);
		}
	} else {
		a->slave_shed_hits = 0;	/* 迟滞中间带: 复位关泵去抖 */
	}
}

/* ---- 从泵管理(总调度): 健康两查 + 迟滞加减 ----
 * 单泵板整体不参与(pumps_avail<2 首行挡掉, 零开销); 1:1 会话同样
 * 不参与——直通路径电流被 bypass_ichg_max 封顶(单泵路径额定内),
 * 加从泵只多一份空载损耗, 切换序列里也已先收从泵 */
static void fchg_slave_pump_manage(struct hm_fchg_algo *a,
		const struct hm_fchg_meas *m)
{
	/* bypass 会话也参与泵管理(阈值模式感知, 见 add_shed):
	 * bypass_pump_add = 0 时 add 分支恒假, 等效于不做加泵 */
	if (a->pumps_avail < 2)
		return;

	/* 单泵容量封顶的解除条件: 请求在 + 实测在开关(缺一即封) */
	a->slave_active = a->slave_on && m->slave_switching;

	if (!fchg_slave_fault_ok(a, m))		/* 1: 故障(降级) */
		return;

	if (!fchg_slave_confirmed(a, m))	/* 2: 起振确认 */
		return;

	/* 测量无效(泵停摆/ADC 失败)时保持现状: 判据全依赖实测 */
	if (m->ibus_ma <= 0 || !m->master_switching)
		return;

	fchg_slave_add_shed(a, m);		/* 3: 迟滞加减 */
}

/* ---- 双泵失衡(整会话 abort): 主从电流差的系统级检查 ----
 * 不归属任一泵(哪颗漂了都判会话), 挂 active_guard、从泵管理之后:
 * 主从输入电流差持续超阈值(被动均流漂移/单颗退化的慢性征兆,
 * 一热一凉)→ abort(减哪颗都不对: 减轻泵等于重泵全扛)。
 * 排在 manage 之后读当拍刷新的 slave_active: fault shed 同拍
 * 置 false, 失衡不会对着已处置的从泵再开火。
 * 从泵电流读 0 = 芯片不暴露, 检测自动关闭 */
static enum hm_fchg_state fchg_imbal_check(struct hm_fchg_algo *a,
		const struct hm_fchg_meas *m)
{
	int master_ibus, imbal;

	if (!a->slave_active || m->slave_ibus_ma <= 0 ||
			m->ibus_ma <= m->slave_ibus_ma)
		return HM_FCHG_ST_KEEP;

	master_ibus = m->ibus_ma - m->slave_ibus_ma;
	imbal = master_ibus > m->slave_ibus_ma ?
			master_ibus - m->slave_ibus_ma :
			m->slave_ibus_ma - master_ibus;

	if (imbal <= a->cfg.pump_imbal_ibus_ma) {
		a->slave_imbal_hits = 0;
		return HM_FCHG_ST_KEEP;
	}
	if (++a->slave_imbal_hits < FCHG_IMBAL_HITS)
		return HM_FCHG_ST_KEEP;

	hm_warn("pump imbalance: master=%dmA slave=%dmA, abort\n",
			master_ibus, m->slave_ibus_ma);
	return hm_fchg_abort(a, true);
}

/* ---- CC 一拍: IBUS 目标闭环 + 末尾派发 ----
 * 目标 IBUS = ichg_req(含 Isys 修偏) 按会话变比折算(2:1 为
 * Iin = Iout/(2η), 1:1 为 Iin = Iout), 按 PDO/APDO 电流上限封顶;
 * 实测 IBUS 用非对称步长跟随该目标。
 * 系统负载修偏见函数内慢速外环块; 源上限内无裕量时修偏自然无效
 * (源容量物理现实)。FG 电流只保留在安全/截止判据里。 */
static void hm_fchg_cc_step(struct hm_fchg_algo *a,
		struct hm_fchg_meas *m)
{
	int target_ibus;
	int db_down, db_up;
	bool ibus_high, ibus_low;
	bool source_saturated;

	/* ---- 慢速外环: 系统负载修偏 ----
	 * 内环把 IBUS 钉在折算目标, 但泵输出节点上系统负载先取电:
	 * IBAT = ratio·η·IBUS − Isys, 重载下电池电流比 ichg_req 少
	 * 一个 Isys——而限流语义是电池电流。外环用实测反推 Isys 做
	 * 重滤波 EMA(τ≈8s), 把折算基数抬高 trim, IBAT 渐近收敛到
	 * ichg_req。稳定性: Isys 是外生量(系统负载, 不随本环设定
	 * 变化), 外环只是低通跟踪, 无环路增益问题; 快环看 IBUS(泵
	 * ADC, 即时)慢环看 IBAT(FG, 滤波滞后), 时间尺度分离不添振。
	 * 只修正向(欠流), 负估计(两路口径失配的瞬态)钳 0 不压流。
	 * 源上限内无裕量(ichg_req 已顶满 ibus_max 折算)时修偏自然
	 * 无效——那是源容量物理现实, 不是控制缺陷; 限流回落出现
	 * 裕量时学到的 trim 立即生效 */
	if (m->ibus_ma > 0 && m->master_switching && m->ibat_ma >= 0) {
		int equiv = m->ibus_ma * fchg_ratio(a);
		int isys;

		if (!a->session_bypass)
			equiv = equiv * a->master_eff_pct / 100;
		isys = equiv - m->ibat_ma;

		a->isys_trim_ma += (isys - a->isys_trim_ma) /
				FCHG_ISYS_TRIM_DIV;
		a->isys_trim_ma = fchg_clamp(a->isys_trim_ma, 0,
				FCHG_ISYS_TRIM_MAX_MA);
	}

	/* ichg(含修偏) -> IBUS: 2:1+效率向上取整, 按 PDO/APDO 上限封顶 */
	target_ibus = hm_fchg_ichg_to_ibus(a,
			a->ichg_req_ma + a->isys_trim_ma);

	/* 死区按目标电流缩放(下限 80mA), 升压/降压取不同百分比 */
	db_down = fchg_max(FCHG_CC_IBUS_DB_MIN_MA,
			target_ibus * FCHG_CC_IBUS_DB_DOWN_PCT / 100);
	db_up   = fchg_max(FCHG_CC_IBUS_DB_MIN_MA,
			target_ibus * FCHG_CC_IBUS_DB_PCT / 100);

	/* IBUS 请求 = 目标电流(与 CV 段一致), 作为源端限流上限 */
	a->ibus_req_ma = target_ibus;

	/* IBUS 读数无效(泵刚起/ADC 失败)或泵未在开关: 保持当前电压。
	 * 泵停后 IBUS 只剩漏电, 若照常按"低于目标"抬压会 windup:
	 * PPS 调压/UCP/VBAT_OVP 停泵的去抖窗内每拍抬一档, 且抬压对
	 * 已停的泵毫无作用(见 safety_ok 的 cp_off_hits) */
	if (m->ibus_ma > 0 && m->master_switching) {
		ibus_high = m->ibus_ma > target_ibus + db_down;
		ibus_low  = m->ibus_ma < target_ibus - db_up;

		/* 源已顶到请求上限: 再抬压不会有电流, 冻结积分(防 windup) */
		source_saturated = m->ibus_ma >= a->ibus_req_ma - 100;

		if (ibus_high)
			a->vbus_req_mv -= hm_fchg_nl_step_mv(
					m->ibus_ma - target_ibus);
		else if (ibus_low && !source_saturated)
			a->vbus_req_mv += hm_fchg_nl_step_mv(
					target_ibus - m->ibus_ma);
		/* else: 死区内/源饱和 -> 冻结积分保持 */
	} else {
		hm_dbg("ibus invalid or pump off (ibus=%dmA sw=%d), hold vbus %dmV\n",
				m->ibus_ma, m->master_switching, a->vbus_req_mv);
	}

	/* 积分限幅: 防止 vbus_req 在饱和/下发失败时越界累积 */
	a->vbus_req_mv = fchg_clamp(a->vbus_req_mv, fchg_vbus_lo(a),
			fchg_vbus_hi(a));

	/* 末尾派发本拍请求对(含去抖/喂狗, 见 apply_vbus): 至此构成
	 * 完整的"CC 一拍"——目标折算 -> 积分步进 -> 派发 */
	hm_fchg_apply(a);
}

/* ---- 模式切换执行: 停泵 -> 重绑模式 -> 交 PUMP_EN 重新开泵 ----
 * 不设独立切换状态: 切换 = "停泵 + 按新模式重算请求" + PUMP_EN 既有
 * 的"窗口检查 -> cp_prepare(按会话模式配 MODE+保护) -> 使能 -> 起振
 * 确认"受理/确认机制, 手册 9.4 的时序要求(CHG_EN=0 先于 MODE、按
 * 模式重配阈值)由本函数 + cp_prepare 分担。
 * 停泵读回确认后才翻 session_bypass: 写丢/未生效时不让会话以"已切
 * 模式"的口径继续(换算/前馈会全错), 下拍条件仍在则重试。
 * 请求对即刻按新模式重算并下发: 适配器压摆(9V<->电芯水平)与
 * PUMP_EN 的窗口检查天然在两个引擎拍内完成。 */
static enum hm_fchg_state fchg_mode_flip(struct hm_fchg_algo *a,
		bool to_bypass, int ichg_ma)
{
	int en = 0;

	/* 从泵先收(双泵板): 1:1 不参与从泵; 上切 2:1 后由从泵管理重新加 */
	if (a->slave_on) {
		fchg_io_wr(a, FCHG_IO_CP_SLAVE_EN, 0);
		a->slave_on = false;
		a->slave_active = false;
	}

	if (fchg_io_wr(a, FCHG_IO_CP_CHG_EN, 0)) {
		hm_dbg("mode flip: stop write failed, retry next tick\n");
		return HM_FCHG_ST_KEEP;
	}

	if (fchg_io_rd(a, FCHG_IO_CP_CHG_EN, &en) || en) {
		hm_dbg("mode flip: pump not stopped yet, retry next tick\n");
		return HM_FCHG_ST_KEEP;
	}

	a->session_bypass = to_bypass;
	a->flip_pending = true;
	a->ichg_req_ma = to_bypass ?
			fchg_min(ichg_ma, a->cfg.bypass_ichg_max_ma) : ichg_ma;

	/* 保守电流起步(泵已停, 与 FAST_REQ 首笔同哲学);
	 * 折算在 session_bypass 置位后自动按新模式 */
	a->ibus_req_ma = fchg_min(hm_fchg_ichg_to_ibus(a, a->ichg_req_ma),
			FCHG_ENTER_IBUS_MA);
	fchg_src_select(a);
	a->vbus_req_mv = hm_fchg_calc_vbus(a);

	hm_fchg_apply(a);
	hm_info("mode flip %s: ichg=%dmA\n",
			to_bypass ? "2:1 -> 1:1" : "1:1 -> 2:1", ichg_ma);

	return HM_FCHG_ST_PUMP_EN;
}

/* ---- bypass 迟滞重评估(CC/CV 每拍, 电流需求驱动双向切换) ----
 * 低于 enter 切 1:1(2:1 泵小电流段开关损耗占比高), 高于 return
 * 切回 2:1(直通路径电流能力有限), [enter, return] 保持带防振荡。
 * ichg_ma 是"未封顶的需求": CC 传 votable 生效值(pick 封顶前的
 * 原始限流——封顶是 1:1 模式内的执行约束, 不是模式选择依据),
 * CV 传 taper 后的目标(只降不升, 故上切只会发生在 CC); PE 档
 * 调不到电芯电压, 不下切(precheck 已保证 1:1 会话不会绑在 PE)。
 * 返回 KEEP = 模式不变; PUMP_EN = 已停泵重绑, 交受理/确认重开 */
static enum hm_fchg_state fchg_bypass_check(struct hm_fchg_algo *a,
		int ichg_ma)
{
	bool want;

	if (a->cfg.bypass_enter_ma <= 0 || ichg_ma <= 0)
		return HM_FCHG_ST_KEEP;

	/* want = 期望处于 1:1: 已在 1:1 时高于 return 才离场(迟滞上
	 * 门), 已在 2:1 时低于 enter 才进场(迟滞下门) */
	if (a->session_bypass)
		want = ichg_ma <= a->cfg.bypass_return_ma;
	else
		want = a->proto != FCHG_PROTO_PE &&
				ichg_ma < a->cfg.bypass_enter_ma;
	if (want == a->session_bypass)
		return HM_FCHG_ST_KEEP;

	return fchg_mode_flip(a, want, ichg_ma);
}

/* ---- CC: 目标电流 + vbus 闭环 ----
 * 每拍: 跟随限流 → IBUS 目标跟踪(vbus 非对称步长)
 * → 下发; vbat_cell 到 fv 附近转 CV。 */
static enum hm_fchg_state hm_fchg_run_cc(struct hm_fchg_algo *a,
		struct hm_fchg_meas *m)
{
	const struct hm_chg_ctx *ctx = a->ctx;
	enum hm_fchg_state flip;
	int ichg;

	ichg = hm_fchg_pick_ichg(a);
	if (ichg <= 0) {
		hm_warn("limit below fast-charge floor, abort\n");
		return hm_fchg_abort(a, false);
	}

	flip = fchg_bypass_check(a, fchg_io_ichg(a));
	if (flip != HM_FCHG_ST_KEEP)
		return flip;

	if (hm_ctx_vbat_cell(a->ctx) >= ctx->cms.fv_mv - FCHG_CV_ENTER_MV) {
		hm_info("enter CV: vbat=%dmV cell=%dmV fv=%dmV ibat=%dmA\n",
				m->vbat_mv, hm_ctx_vbat_cell(a->ctx),
				ctx->cms.fv_mv, m->ibat_ma);
		return HM_FCHG_ST_CV;
	}

	a->ichg_req_ma = ichg;	/* 每拍跟随 cms 限流 */
	hm_fchg_cc_step(a, m);

	return HM_FCHG_ST_KEEP;
}

/* ---- CV: 前馈守 fv + 阶梯降流(数字 CV), ibat 到 iterm 正常截止 ---- */
static enum hm_fchg_state hm_fchg_run_cv(struct hm_fchg_algo *a,
		struct hm_fchg_meas *m)
{
	const struct hm_chg_ctx *ctx = a->ctx;
	enum hm_fchg_state flip;
	int flush = fchg_max(ctx->cms.iterm_ma, 1);	/* CV 降流地板 */
	int ichg;

	/* 限流收紧立即跟随(只降不升: CV 上限是 taper 截止值, 温度
	 * 回升不抬回——否则与阶梯降流/截止逻辑打架) */
	ichg = hm_fchg_pick_ichg(a);
	if (ichg <= 0) {
		hm_warn("limit below floor in cv, abort\n");
		/* 限流不足=策略退出, 非故障 */
		return hm_fchg_abort(a, false);
	}
	if (ichg < a->ichg_req_ma) {
		a->ichg_req_ma = ichg;
		a->ibus_req_ma = hm_fchg_ichg_to_ibus(a, ichg);
	}

	/* bypass 迟滞重评估(CV 只降不升, 这里只会切向 1:1) */
	flip = fchg_bypass_check(a, a->ichg_req_ma);
	if (flip != HM_FCHG_ST_KEEP)
		return flip;

	/* 阶梯降流是 CV 的执行机构: 泵侧是开环前馈(VBUS = 2*cell + IR
	 * 补偿), 只有把电流设定一档档降下去、前馈的 IR 补偿同步收小,
	 * 才能把电芯压回 fv, 所以触发量必须是电压误差, 不能用 IBAT:
	 * 重载时 ibat 比 ichg_req 少一个 Isys, 小电流段 10% 死区会被
	 * Isys 直接吃掉, 造成提前降档甚至提前判满。
	 * 判据取 fv+OV 而不是 fv: 稳态下前馈本来就把 cell 顶在 fv 上,
	 * 零死区会每拍触发、一路降到地板。设定只降不升(单调递减), 电压
	 * 回落/限流回弹都不抬回, 否则与截止判据互相打架;
	 * 泵停摆时电压掉零, 本身不会触发, 这里仍显式排除 */
	if (m->master_switching && hm_ctx_vbat_cell(a->ctx) >=
			ctx->cms.fv_mv - FCHG_CV_STEP_OV_MV) {
		if (++a->cv_ov_hits >= FCHG_CV_STEP_HITS) {
			a->cv_ov_hits = 0;
			if (a->ichg_req_ma > flush) {
				a->ichg_req_ma = fchg_max(a->ichg_req_ma -
						a->cfg.cv_step_ma, flush);
				a->ibus_req_ma = hm_fchg_ichg_to_ibus(a,
						a->ichg_req_ma);
				hm_info("cv taper: ichg=%dmA ibus=%dmA\n",
						a->ichg_req_ma, a->ibus_req_ma);
			}
		}
	} else {
		a->cv_ov_hits = 0;
	}

	/* 请求电压守住 fv: 以 min(vbat_cell, fv) 为基准, 叠加按请求电流
	 * 估算的 IR 压降, 钳位在 cfg 电压窗(hm_cp_calc_vbus 内)。
	 * 次序刻意在 taper 之后: 降档当拍的新 ichg/ibus 同拍下发,
	 * 与 CC 的"目标更新→执行"同拍对称——放 taper 前会把降档的
	 * 执行推迟一拍(5 拍去抖实际拖成 6 拍)。前馈无 OVP 感知封顶:
	 * ichg_req 高于实际 taper 电流时 IR 项高估, 真顶穿泵 OVP 由
	 * 硬件停泵 + 安全门退出兜底。
	 * 局部量而非写 a->vbus_req_mv: 那是 CC 闭环的积分器状态
	 * (cc_step/start_adjust 的增量对象, 有记忆), CV 的目标是每拍
	 * 现算的前馈(无记忆)——taper 靠"电流设定降→IR 项收小"推动,
	 * 复用积分器槽位会让两种控制律同槽混居 */
	hm_fchg_apply(a);	/* CV 态自动走前馈(见 apply 头注) */

	/* 截止: 实测电池电流到 iterm 连续 N 拍, 或请求已压到 iterm。
	 * ibat >= 0 是硬前提: 系统重载把电池抽成放电时 ibat 为负,
	 * "ibat <= iterm" 恒真, 会把没充满的会话判满 */
	if (m->ibat_ma >= 0 && m->ibat_ma <= ctx->cms.iterm_ma) {
		if (++a->term_hits < FCHG_TERM_HITS)
			return HM_FCHG_ST_KEEP;
		hm_info("terminate: ibat=%dmA <= iterm=%dmA, done\n",
				m->ibat_ma, ctx->cms.iterm_ma);
		a->done_latch = true;
		return HM_FCHG_ST_EXIT_STOP;
	}
	a->term_hits = 0;

	if (a->ichg_req_ma <= ctx->cms.iterm_ma) {
		hm_info("terminate: ichg request %dmA <= iterm=%dmA\n",
				a->ichg_req_ma, ctx->cms.iterm_ma);
		a->done_latch = true;
		return HM_FCHG_ST_EXIT_STOP;
	}

	return HM_FCHG_ST_KEEP;
}

/* ---- 退出第一步: 停泵 + 主动拉回 5V + 等 VBUS 落安全区 ----
 * 停泵只关 CP, 适配器的 PPS 合约仍挂在高压上, 母线不会自己跌; 必须先
 * 把协议切回 5V——这才是 VBUS 跌落的触发源, 必须排在等待之前,
 * 否则等待必然跑满超时。
 * 5V 请求失败(-EAGAIN: 检测未完成)时下一拍重试; 成功后置位不再重发,
 * 避免每拍重复 apply 刷日志。
 * 停振确认(入口起振确认的退出对称版, "写成功≠已停"): 超时强放前
 * 查 CP_SWITCHING, 泵仍在开关则续期等待一次——强放会让主充接管
 * 可能仍高压的轨, 与在开关的泵形成双路同充 */
static enum hm_fchg_state hm_fchg_st_exit_stop(struct hm_fchg_algo *a)
{
	int rc;
	int vbus_mv = 0;
	int sw = 0;

	/* 0. 从泵先收(双泵板): 收泵顺序与开泵对称——先减从再停主 */
	if (a->slave_on)
		fchg_io_wr(a, FCHG_IO_CP_SLAVE_EN, 0);

	/* 1. 确保主泵已关闭 */
	rc = fchg_io_wr(a, FCHG_IO_CP_CHG_EN, 0);
	if (rc && rc != -ESHUTDOWN && rc != -ENODEV)
		hm_warn("pump stop failed: %d\n", rc);

	/* 1.5 快充退场硬件初始化: 变比/输入侧阈值回 DT 2:1 标定——
	 * 1:1 会话退出后主充/工具看到的是文档化缺省态。驱动侧幂等,
	 * -EBUSY(停泵未完成)下一拍重试; 硬停泵写(上面)独立保留,
	 * 退场清理不绑架停泵保证 */
	rc = fchg_io_wr(a, FCHG_IO_CP_EXIT_FAST, 1);
	if (rc && rc != -EBUSY && rc != -ESHUTDOWN && rc != -ENODEV)
		hm_warn("fast exit hw init failed: %d\n", rc);

	/* 2. 主动退出 PPS/快充档, 让适配器把 VBUS 降回 5V */
	if (!a->exit_5v_sent) {
		rc = fchg_io_wr(a, FCHG_IO_FAST_MODE, 0);
		if (!rc || rc == -ENODEV || rc == -ESHUTDOWN) {
			/* 成功/无适配器: 不再重发, 避免每拍重复 apply */
			a->exit_5v_sent = true;
		} else {
			/* -EAGAIN(检测未完成)等瞬态错误: 下一拍重试,
			 * 真要一直不成功由下方超时兜底放行 */
			hm_dbg("back to 5V failed: %d, retry next tick\n", rc);
		}
	}

	/* 3. 读 VBUS, 未落安全区就多等几拍 */
	if (fchg_io_rd(a, FCHG_IO_CP_VBUS_MV, &vbus_mv))
		vbus_mv = a->ctx->usb.vbus_mv;

	if (vbus_mv > FCHG_VBUS_SAFE_MV &&
			fchg_time_before(fchg_io_now(a),
					a->exit_until)) {
		hm_dbg("waiting vbus drop: vbus=%dmV\n", vbus_mv);
		return HM_FCHG_ST_KEEP; /* 保持在 EXIT_STOP 状态继续等待 */
	}

	if (vbus_mv > FCHG_VBUS_SAFE_MV) {
		/* 停振确认(超时强放前的最后门): 强放 = 主充接管可能仍
		 * 高压的轨, 泵若仍在开关即双路同充(电池电流 = 泵残余 +
		 * 主充 ichg)。停泵写每拍都在重发(上方步骤 1), 这里挡的
		 * 是"命令被无视"的罕见场景——续期只给一次, 第二次超时
		 * 无条件放行: 卡死退出序列(主充永久挂起)比双路同充更
		 * 糟, 且泵 VBAT OVP/主充 VREG/适配器 Hard Reset 仍在
		 * 物理兜底 */
		if (!fchg_io_rd(a, FCHG_IO_CP_SWITCHING, &sw) && sw &&
				!a->exit_extended) {
			a->exit_extended = true;
			a->exit_until = fchg_io_now(a) +
					FCHG_EXIT_SAFE_TIMEOUT_MS;
			hm_warn("vbus %dmV high & pump still switching, extend wait\n",
					vbus_mv);
			return HM_FCHG_ST_KEEP;
		}
		hm_warn("vbus drop timeout (%dmV > %dmV), force proceeding\n",
				vbus_mv, FCHG_VBUS_SAFE_MV);
	} else {
		hm_info("vbus safely dropped to %dmV, proceeding exit\n", vbus_mv);
	}

	/* sent 记录/5V 标志不在此收尾: 读侧只在本状态内, 离开后的
	 * 清零归 entry(IDLE)(兜底)与下轮 entry(EXIT_STOP)(重置
	 * exit_5v_sent)——见 fchg_sm_state_entry 的 IDLE case 注释 */
	return HM_FCHG_ST_EXIT_RESUME;
}

/* idle: 退避到点 -> 放行/未截止/未锁 -> precheck 后进挂起 */
static enum hm_fchg_state hm_fchg_st_idle(struct hm_fchg_algo *a)
{
	/* 退避中/未放行/已截止/已锁 -> 原地; 全过了才 precheck(有副作用,
	 * 必须在最后短路) */
	if (fchg_time_before(fchg_io_now(a), a->retry_until) ||
			!a->enable || a->done_latch ||
			a->fail_count >= FCHG_FAIL_MAX ||
			!hm_fchg_precheck(a))
		return HM_FCHG_ST_KEEP;

	return HM_FCHG_ST_SUSPEND;
}

/* suspend: 挂起主充(输入 HIZ); 仲裁失败即中止会话 */
static enum hm_fchg_state hm_fchg_st_suspend(struct hm_fchg_algo *a)
{
	int rc;

	rc = fchg_io_vote_suspend(a, true);

	if (rc) {
		hm_err("suspend main charger failed: %d\n", rc);
		return hm_fchg_abort(a, true);
	}

	return HM_FCHG_ST_FAST_REQ;
}

/* fast_req: 请求对先行(适配器以它作为协议首笔目标), 再选快充档;
 * 协议由 precheck 选定(a->proto), 本状态对协议无感知。
 * -EAGAIN 重试, 其余错误中止 */
static enum hm_fchg_state hm_fchg_st_fast_req(struct hm_fchg_algo *a)
{
	int rc;

	rc = hm_fchg_apply(a);
	if (!rc)
		rc = fchg_io_wr(a, FCHG_IO_FAST_MODE, 1);//default: pps enable.

	if (!rc) {
		hm_info("fast in (%s) %dmV %dmA\n",
				fchg_proto_name[a->proto], a->vbus_req_mv,
				a->ibus_req_ma);
		return HM_FCHG_ST_PUMP_EN;
	}

	if (rc == -EAGAIN && ++a->fast_enter_retry < FCHG_ENTER_RETRY_MAX)
		return HM_FCHG_ST_KEEP;

	hm_err("fast enter failed: %d\n", rc);
	return hm_fchg_abort(a, true);
}

/* pump_en: 调压进开泵窗口 -> 配保护 -> 开泵; 失败按故障方向微调
 * 电压后重试, 次数用尽/引脚自检失败则中止 */
static enum hm_fchg_state hm_fchg_st_pump_en(struct hm_fchg_algo *a)
{
	int faults = 0;
	u32 fresh;
	bool down;
	int rc;
	int en = 0, sw = 0;
	int vbus = 0;
	int dir;

	/* 本状态不做拍顶统一 apply: 请求只经 start_adjust 的
	 * "调一档即刻下发"发出(FAST_REQ 已发过初值), 拍内先读
	 * 稳态再决定是否微调——见 start_adjust 头注的次序论证。
	 * 无微调拍(受理/确认通过)到 CC 首拍之间最长 3s 无请求,
	 * 仍在 PPS 5s 喂狗窗内 */

	/* ---- 起振确认模式: 使能位已在(上拍受理或残留) ----
	 * 写成功 ≠ 在充: 软启动 300ms 已在上拍内走完, VBUS 边缘
	 * 不足时泵收了命令也不切换。与其放行到 CC 里盲等 3 拍
	 * 去抖再 abort(重型整会话重启), 不如在这里按窗口方向
	 * 调压逼它起振——确认通过才进 CC, CC 拿到"泵在开关"的
	 * 干净不变量, 之后掉开关 = 真运行时故障 */
	if (!fchg_io_rd(a, FCHG_IO_CP_CHG_EN, &en) && en) {
		if (!fchg_io_rd(a, FCHG_IO_CP_SWITCHING, &sw) && sw)
			goto pump_started;

		if (++a->pump_start_retry > FCHG_START_RETRY_MAX) {
			hm_warn("start: pump not switching after enable, abort\n");
			return hm_fchg_abort(a, true);
		}
		/* 未起振: 窗口外按窗口方向调, 窗口内(测量正常仍不起振,
		 * 多为边缘余量)抬一档逼——dir=0 时 down=false 即抬 */
		dir = hm_fchg_start_window(a, &vbus);
		hm_fchg_start_adjust(a, dir > 0);
		hm_info("start: not switching, vbus=%dmV dir=%d, req->%dmV (%d/%d)\n",
				vbus, dir, a->vbus_req_mv,
				a->pump_start_retry, FCHG_START_RETRY_MAX);
		return HM_FCHG_ST_KEEP;
	}

	/* ---- 受理模式: 使能位不在 ----
	 * 电压不在窗内: 调一档即刻下发, 下一拍读新档稳态; 不写
	 * CHG_EN 就不会白等 300ms 软启动超时, 也不烧失败预算 */
	dir = hm_fchg_start_window(a, &vbus);
	if (dir) {
		if (++a->pump_start_retry > FCHG_START_RETRY_MAX) {
			hm_warn("start: vbus=%dmV still out of window after %d adjusts, abort\n",
					vbus, a->pump_start_retry);
			return hm_fchg_abort(a, true);
		}
		hm_fchg_start_adjust(a, dir > 0);
		hm_info("start: vbus=%dmV %s window, req->%dmV (%d/%d)\n",
				vbus, dir < 0 ? "below" : "above",
				a->vbus_req_mv, a->pump_start_retry,
				FCHG_START_RETRY_MAX);
		return HM_FCHG_ST_KEEP;
	}

	rc = hm_fchg_cp_prepare(a);
	if (!rc)
		rc = fchg_io_wr(a, FCHG_IO_CP_CHG_EN, 1);

	if (rc) {
		hm_err("pump enable failed: %d\n", rc);

		/* 引脚自检失败重试无意义; 其余清锁存+调一档再试 */
		if (rc == -EIO || ++a->pump_start_retry >
				FCHG_START_RETRY_MAX)
			return hm_fchg_abort(a, true);

		/* 其余错误: 清锁存后按故障方向微调电压再试 */
		fchg_io_rd(a, FCHG_IO_CP_FAULTS, &faults);
		fresh = (u32)faults & ~a->master_faults_base;

		/* OVP/OCP/软启动超时: 往低压方向退; 其余按余量
		 * 不足处理, 往高压方向补 */
		down = !!(fresh & (HM_CP_FAULT_VBAT_OVP |
				HM_CP_FAULT_VOUT_OVP |
				HM_CP_FAULT_VBUS_OVP |
				HM_CP_FAULT_IBAT_OCP |
				HM_CP_FAULT_IBUS_OCP |
				HM_CP_FAULT_SS_TIMEOUT));
		hm_fchg_start_adjust(a, down);
		hm_info("start retry %d/%d: fault=0x%x, req vbus=%dmV\n",
				a->pump_start_retry, FCHG_START_RETRY_MAX,
				fresh, a->vbus_req_mv);

		/* 锁存故障只有 REG_RST 能清, 同时重放 init 配置;
		 * 复位后硬件故障快照归零, 基线同步清零, 否则新
		 * 故障落到旧基线上会被 ~master_faults_base 掩掉。重放同时
		 * 把阈值/变比带回 DT 标定, 脏标记一并收回 */
		if (!fchg_io_wr(a, FCHG_IO_CP_REG_RST, 1))
			a->master_faults_base = 0;
		return HM_FCHG_ST_KEEP;
	}

	/* 写已受理: 不直接进 CC——下一拍走确认模式验起振
	 * (软启动需 ~300ms, 本拍读必是未开关) */
	hm_dbg("pump enable accepted, confirm switching next tick\n");
	return HM_FCHG_ST_KEEP;

pump_started:
	/* 泵真起来了(起振已确认), 退避解除、连续失败重新计。
	 * pump_start_retry 等状态私有由 PUMP_EN 迁移点统一收(D2),
	 * 这里不重复。模式切换的重新开泵(flip_pending)重取故障基线
	 * ——停泵沿锁存的 IBUS_UCP 等事件若不吸进基线, CC/CV 安全门
	 * 会把它们当"新故障"误 abort(切换路径不经 precheck, 基线
	 * 不会自然刷新) */
	a->retry_until = fchg_io_now(a);
	a->fail_count = 0;
	if (a->flip_pending) {
		int faults = 0;

		if (!fchg_io_rd(a, FCHG_IO_CP_FAULTS, &faults))
			a->master_faults_base = (u32)faults;
		a->flip_pending = false;
	}

	hm_info("fast charge start: mode=%s ichg=%dmA ibus=%dmA->%dmA vbus_send=%dmV\n",
			a->session_bypass ? "1:1" : "2:1",
			a->ichg_req_ma, a->ibus_req_ma,
			hm_fchg_ichg_to_ibus(a, a->ichg_req_ma),
			a->vbus_sent_mv);
	return HM_FCHG_ST_CC;
}

/* CC/CV 共用: 活跃段每拍前置守卫——采集快照 -> 请求失败预算 ->
 * 安全门 -> 从泵管理, 全过才放行闭环继续跑。
 * 返回 KEEP = 放行; 其余 = 守卫的裁决(abort/上抛), 调用方直接返回 */
static enum hm_fchg_state hm_fchg_active_guard(struct hm_fchg_algo *a,
		struct hm_fchg_meas *m)
{
	hm_fchg_read_meas(a, m);

	/* 请求连续下发失败: 适配器侧僵死, 直通 abort */
	if (a->apply_fail_hits >= FCHG_APPLY_FAIL_MAX) {
		hm_warn("request apply failed %d times, abort\n",
				a->apply_fail_hits);
		return hm_fchg_abort(a, true);
	}

	/* 环境安全门: 温度/新鲜度/端子硬顶 */
	if (!hm_fchg_safety_ok(a, m))
		return hm_fchg_abort(a, true);

	/* 主泵健康门: 故障位图 + 开关状态 */
	if (!fchg_master_pump_ok(a, m))
		return hm_fchg_abort(a, true);

	/* 从泵管理: 故障降级 + 起振确认 + 迟滞加减(单泵板零开销) */
	fchg_slave_pump_manage(a, m);

	/* 双泵失衡: 主从电流差的系统级检查(不归属任一泵), abort */
	return fchg_imbal_check(a, m);
}

/* cc: IBUS 目标闭环 */
static enum hm_fchg_state hm_fchg_st_cc(struct hm_fchg_algo *a)
{
	struct hm_fchg_meas m = { };
	enum hm_fchg_state next;

	next = hm_fchg_active_guard(a, &m);

	if (next != HM_FCHG_ST_KEEP)
		return next;

	return hm_fchg_run_cc(a, &m);
}

/* cv: 电压环 + 阶梯降流 + 截止判据 */
static enum hm_fchg_state hm_fchg_st_cv(struct hm_fchg_algo *a)
{
	struct hm_fchg_meas m = { };
	enum hm_fchg_state next;

	next = hm_fchg_active_guard(a, &m);

	if (next != HM_FCHG_ST_KEEP)
		return next;

	return hm_fchg_run_cv(a, &m);
}

/* exit_resume: 等端子浮高退掉再解挂主充, 回 idle 判退避
 *
 * 泵按 1.5A 退出时端子还压着 IR/极化残余(前馈的 ibat*R 补偿在泵停
 * 瞬间释放), 而主充的普充 VREG 是 norm_cv——常温 4490, 比 FFC 的
 * fv=4500 还低 10mV(老化段两者相等)。带着浮高解挂, 主充一上电就看
 * 到 VBAT >= VREG, 不推电流, 芯片直接进 EOC; 引擎会把这条假 EOC
 * 按拍收成 full_latched, 投 chg_disable 关 CE——芯片原生
 * auto-recharge 一并禁掉, 软件重充要等 vbat_cell <= fv-150, 用户看到
 * "插着停在 ~90% 却报满"。
 * 判据取 vbat > fv-30 而不是直接比 VREG: 主充还挂着, cms 仍按快充
 * 口径给 fv, 这里拿不到 norm_cv; 而 norm_cv 恒不高于 fv, fv-30 已
 * 覆盖 10mV 差与 ADC 偏差, 保证主充从 CC 干净起步。静置 OCV 本来就
 * 贴着 fv(真满)时由 exit_until 超时兜底放行, 此时报满不丢容量。
 * 拔线没有主充可解挂, 不等待。 */
static enum hm_fchg_state hm_fchg_st_exit_resume(struct hm_fchg_algo *a)
{
	int rc;

	if (a->ctx->usb.usb_online && a->ctx->cms.fv_mv > 0 &&
			a->ctx->bat.vbat_mv > a->ctx->cms.fv_mv - FCHG_RESUME_DROP_MV &&
			fchg_time_before(fchg_io_now(a),
					a->exit_until)) {
		hm_dbg("waiting vbat relax: vbat=%dmV fv=%dmV\n",
				a->ctx->bat.vbat_mv, a->ctx->cms.fv_mv);
		return HM_FCHG_ST_KEEP;
	}

	rc = fchg_io_vote_suspend(a, false);

	if (rc)
		hm_dbg("resume main charger: %d\n", rc);

	return HM_FCHG_ST_IDLE;	/* 退避在 IDLE 里判 */
}

/* 引擎收回放行: 在途会话统一有序退出。故障锁/计数随门限收回清除
 * (拔线同样清)——温度/门限恢复后允许重新入场, 否则一次瞬态故障会
 * 把直充锁到拔插。
 * 正常截止锁 done_latch 是例外: 截止后门会因余量门(电芯就在 fv
 * 附近)/温区门短暂开合, 每拍都会进来 disable, 顺手清掉的话电池
 * 掉到 fv-100mV 以下门重开就会重新入泵快充——补电归主充, 同一次
 * 插线内不该再回泵。只有真拔线才清, 重插是新的会话。
 * 返回下一状态(与 st_* 同形, 由 tick 统一 set_state 迁移):
 * KEEP = 无在途会话不用动 */
static enum hm_fchg_state hm_fchg_st_disable(struct hm_fchg_algo *a)
{
	/* 门开着: 无申请(条件属申请者语义, tick 不预判) */
	if (a->enable)
		return HM_FCHG_ST_KEEP;

	if (!a->ctx->usb.usb_online)
		a->done_latch = false;
	a->fail_count = 0;
	a->retry_until = fchg_io_now(a);

	/* 拔线快速通道: 输入已经没了, 停泵/弹 5V/VBUS 跌落检查都没有
	 * 对象。那套流程是给"适配器还在、只是不再放行快充"设计的: 泵
	 * 还挂在高压 PPS 合约上, 不主动退回 5V 母线不会跌。拔线时 PPS
	 * 合约随 VBUS 一起消失, 5V 请求只会打到已经拔掉的端口; VBUS
	 * 读数还可能是残值, 会把状态机卡满 FCHG_EXIT_SAFE_TIMEOUT_MS,
	 * 期间主充一直被挂着——重插后要等超时才恢复充电。
	 * 直接按"没电"收会话: 关一次泵(CP 没有拔线复位, 寄存器状态
	 * 可能残留, 防止下次插线泵被带着电)、解挂主充、回 IDLE。
	 * sent 记录的收尾由迁移点的 IDLE 兜底清负责(D2) */
	if (!a->ctx->usb.usb_online && a->state != HM_FCHG_ST_IDLE) {
		if (a->slave_on)
			fchg_io_wr(a, FCHG_IO_CP_SLAVE_EN, 0);
		if (fchg_io_wr(a, FCHG_IO_CP_CHG_EN, 0))
			hm_dbg("pump stop on unplug failed\n");
		if (fchg_io_wr(a, FCHG_IO_CP_EXIT_FAST, 1))
			hm_dbg("fast exit hw init on unplug failed\n");
		if (fchg_io_vote_suspend(a, false))
			hm_dbg("resume main charger on unplug failed\n");
		return HM_FCHG_ST_IDLE;
	}

	/* 无在途会话(空闲/已在退出流程)只管清锁: 退出进度和 5V 已发标志
	 * 必须保留, 每拍清零会让 exit_stop 的超时永远不触发。
	 * 注: KEEP 不迁移, D2 的收尸不执行——这正是想要的 */
	if (a->state == HM_FCHG_ST_IDLE ||
			a->state == HM_FCHG_ST_EXIT_STOP ||
			a->state == HM_FCHG_ST_EXIT_RESUME)
		return HM_FCHG_ST_KEEP;

	return HM_FCHG_ST_EXIT_STOP;	/* 迁移里武装退出超时+清 exit_5v_sent */
}

/* 协议切换申请(引擎改选): 会话在途(SUSPEND~CV)且引擎换了协议
 * → 申请有序退场重开。退场编排复用既有 EXIT_*(停泵→退协议回
 * 5V→等跌落→解挂), 不计失败/不退避/不置 done_latch——切换是
 * 策略不是故障, 退完立即按新协议起新会话 */
static enum hm_fchg_state fchg_st_proto_switch(struct hm_fchg_algo *a)
{
	if (!a->enable || a->state <= HM_FCHG_ST_IDLE ||
			a->state >= HM_FCHG_ST_EXIT_STOP ||
			a->proto_req == a->proto)
		return HM_FCHG_ST_KEEP;

	hm_info("proto switch %s -> %s, exit session\n",
			fchg_proto_name[a->proto],
			fchg_proto_name[a->proto_req]);
	/* 旧协议的失败预算不带入新协议: fail_count/retry_until
	 * 只在泵成功或门收回时清, 若上一会话族在起步段
	 * (SUSPEND~PUMP_EN)失败过, 计数会跨切换继承——新协议
	 * 不该替旧协议烧锁定额度。其余会话字段由退场经 IDLE
	 * entry + 新 precheck 全量重置, 无需在此重复 */
	a->fail_count = 0;
	a->retry_until = fchg_io_now(a);
	return HM_FCHG_ST_EXIT_STOP;
}

void hm_fchg_sm_tick(struct hm_fchg_algo *a)
{
	/* ctx 非空是下方全调用链的前置不变量: 全树仅两个写入者——
	 * init(清 NULL, 探测前)与胶水 SET(校验 step->ctx 后挂上), tick
	 * 路径内无人再改写。过此守卫后各状态函数与 helper 直接解引用,
	 * 不再各自判空 */
	if (!a->ctx)
		return;

	/* 两个 tick 级守卫申请(条件自查, 不适用即 KEEP): 门收回 +
	 * 协议切换。细节见各自函数头注。D3 两段派发: 申请先裁决并
	 * 提交(可能迁移进 EXIT_*), 下面 switch 再让新状态跑一拍
	 * ——同一拍完成"裁决 + 开始动作", 不浪费引擎周期 */
	fchg_sm_set_state(a, hm_fchg_st_disable(a));
	fchg_sm_set_state(a, fchg_st_proto_switch(a));

	switch (a->state) {
	case HM_FCHG_ST_IDLE:
		fchg_sm_set_state(a, hm_fchg_st_idle(a));
		break;
	case HM_FCHG_ST_SUSPEND:
		fchg_sm_set_state(a, hm_fchg_st_suspend(a));
		break;
	case HM_FCHG_ST_FAST_REQ:
		fchg_sm_set_state(a, hm_fchg_st_fast_req(a));
		break;
	case HM_FCHG_ST_PUMP_EN:
		fchg_sm_set_state(a, hm_fchg_st_pump_en(a));
		break;
	case HM_FCHG_ST_CC:
		fchg_sm_set_state(a, hm_fchg_st_cc(a));
		break;
	case HM_FCHG_ST_CV:
		fchg_sm_set_state(a, hm_fchg_st_cv(a));
		break;
	case HM_FCHG_ST_EXIT_STOP:
		fchg_sm_set_state(a, hm_fchg_st_exit_stop(a));
		break;
	case HM_FCHG_ST_EXIT_RESUME:
		fchg_sm_set_state(a, hm_fchg_st_exit_resume(a));
		break;
	default:
		fchg_sm_set_state(a, HM_FCHG_ST_IDLE);
		break;
	}
}

void hm_fchg_sm_init(struct hm_fchg_algo *a)
{
	unsigned long now = a->io ? fchg_io_now(a) : 0;

	a->state = HM_FCHG_ST_IDLE;
	a->enable = false;
	a->ctx = NULL;
	a->done_latch = false;
	a->fail_count = 0;
	a->pumps_avail = 1;
	a->slave_banned = false;
	a->slave_active = false;
	a->apply_fail_hits = 0;
	a->master_pump_thermal = false;
	a->slave_imbal_hits = 0;
	a->slave_thermal_until = 0;
	a->ichg_req_ma = 0;
	a->ibus_req_ma = 0;
	a->vbus_req_mv = 0;
	a->master_faults_base = 0;
	a->slave_faults_base = 0;
	a->master_vbat_ovp_mv = 0;
	a->master_eff_pct = 100;
	a->proto = -1;
	a->proto_req = FCHG_PROTO_PPS;	/* 引擎未下发前的防御缺省 */
	a->caps = (struct fchg_proto_caps){ };
	a->src = (struct fchg_src_pdo){ };
	a->last_req_jf = 0;

	a->fast_enter_retry = 0;
	a->pump_start_retry = 0;
	a->cp_off_hits = 0;
	a->cv_ov_hits = 0;
	a->term_hits = 0;
	a->exit_5v_sent = false;
	a->exit_extended = false;
	a->vbus_sent_mv = 0;
	a->ibus_sent_ma = 0;
	a->slave_on = false;
	a->slave_start_hits = 0;
	a->slave_shed_hits = 0;
	a->session_bypass = false;
	a->flip_pending = false;
	a->isys_trim_ma = 0;
	/* 截止时间初值 = 当前时刻: 零不是合法"无截止"哨兵,
	 * 这样首拍一定不在退避/等待中 */
	a->retry_until = now;
	a->exit_until = now;
}
/* 本文件是 hm_fchg 模块的组件(MODULE_ 元数据在入口文件 hm_fchg_psy.c) */
