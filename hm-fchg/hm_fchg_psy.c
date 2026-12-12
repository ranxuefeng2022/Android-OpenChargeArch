// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2026 ranxuefeng2022
 */
/*
 * hm_fchg_psy.c - 快充算法的目标侧胶水(psy 注册/DT/真实 io 后端)
 *
 * 命名: 本文件已不含算法(算法在 hm_fchg_sm.c), 只做平台接线,
 * 按"psy 契约层"命名; 模块名/驱动名/psy 名(hm-fchg-algo,
 * "fchg_algo_psy")是对外契约, 保持不变——改它们要连动引擎侧
 * 取数与 DT compatible, 不随文件名走。
 *
 * 与 hm_fchg_sm.c(决策核)的分工:
 *   决策核 = 状态机+算法, 只经 struct hm_fchg_io 访问外界, 宿主机
 *   可编译可单测(tests/hm_fchg_sm_test.c); 本文件 = 平台接线——
 *   把中性 io 枚举映射到 psy 属性/votable, 提供 DT 配置与 psy
 *   "fchg_algo_psy" 的 FCHG_STEP 入口(引擎每拍 SET 一次)。
 *
 * 一、psy 交互面
 *   - 输入请求(psy "usb"): VBUS_REQ_MV/IBUS_REQ_MA(PPS 请求对)、
 *     PROTOCOL_SELECT(进/出 PPS);
 *   - 功率执行(psy "fc_main_psy"): 开/停泵、变比(MODE 写入时驱动
 *     按目标模式自动重配输入侧 OVP/OCP)、退场硬件初始化;
 *   - 主充挂起: votable "chg_suspend"(走仲裁);
 *   - 测量: 电池侧用引擎采集的 ctx(FG 口径), 输入侧优先泵 ADC。
 *
 * 二、驱动方式: 由 hm_chg_engine_loop 驱动
 * 引擎每拍 SET 本 psy 的 FCHG_STEP(门评估先行), 算法在该 SET
 * 里同步跑一拍状态机(单线程、无并发、无锁、无自有节拍)。
 * enable=true 放行, false 收回(拔线/门控), 按状态机有序退出。
 */
#define HM_LOG_TAG "HMCHG_FCHGALGO:"

#include "hm_log.h"
#include "hm_psy.h"
#include "voter.h"
#include "hm_fchg_sm.h"
#include "hm_tcpc.h"

#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/suspend.h>
#include <linux/sysfs.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/types.h>

/* ---- 中性 io 枚举 -> psy 属性映射(唯一映射点) ---- */
struct fchg_glue {
	struct hm_fchg_algo	algo;		/* 内嵌状态机本体 */
	struct hm_fchg_io	io;		/* 实例私有 io 后端(probe 拷模板+回填 priv) */
	struct power_supply	*cp_psy;	/* 主泵(会话锚: safety/窗口/CHG_EN) */
	struct power_supply	*cp2_psy;	/* 从泵(DT 未配 = 单泵板, 永为 NULL) */
	const char		*cp_psy_name;
	const char		*cp2_psy_name;	/* NULL = 单泵板 */
	int			session_proto;	/* 决策核告知的会话协议, 请求路由用 */
	struct power_supply	*adp_psy[FCHG_PROTO_NR];	/* 适配器 psy 惰性缓存 */
	struct notifier_block	pm_nb;		/* suspend 观测 */
	u64			suspend_kt;	/* 挂起时刻(boottime 毫秒域, 计穿挂起时长) */
};

/* 会话协议 -> 适配器 psy 名。PPS 走既有 usb psy(hub -> tcpc 胶水)
 * 保持兼容; 其余协议走各自的适配器 psy(见各适配器 .c 骨架) */
static const char * const fchg_adapter_psy_name[FCHG_PROTO_NR] = {
	[FCHG_PROTO_PPS]	= HM_PSY_USB,
	[FCHG_PROTO_PE]		= HM_PSY_PE,
	[FCHG_PROTO_UFCS]	= HM_PSY_UFCS,
	[FCHG_PROTO_SCP]	= HM_PSY_SCP,
};

static struct power_supply *fchg_adapter_psy(struct fchg_glue *g)
{
	int proto = g->session_proto;
	struct power_supply **slot;

	if (proto < 0 || proto >= FCHG_PROTO_NR)
		proto = FCHG_PROTO_PPS;	/* 未告知: 兼容缺省 PPS 路径 */
	slot = &g->adp_psy[proto];

	if (!*slot)
		hm_psy_get_by_name(slot, fchg_adapter_psy_name[proto]);
	return *slot;
}

/* 双泵在位: DT 配了从泵名且 psy 已解析 */
#define CP2_ON(g)	((g)->cp2_psy_name && (g)->cp2_psy)

static struct fchg_glue *algo_to_glue(struct hm_fchg_algo *a)
{
	return container_of(a, struct fchg_glue, algo);
}

/* ---- io 后端: 时钟/依赖/读写/仲裁 ----
 * 命名契约: 消费侧包装叫 fchg_io_*(hm_fchg_sm.h, 决策核 36 处调用),
 * 提供侧后端叫 fchg_be_*(本文件, 只在 fchg_io_backend 表里各引用一次)。
 * 两侧刻意不同名——同名 static 跨编译单元会让 ctags/cscope 跳转
 * 打架, 也让 grep 结果混入另一侧 */

static unsigned long fchg_be_now_ms(void *priv)
{
	return jiffies_to_msecs(jiffies);
}

static bool fchg_be_ready(void *priv)
{
	struct fchg_glue *g = priv;

	/* psy 惰性解析 + votable 存在性: 全齐才允许起步。
	 * 协议适配器按会话协议解析(SESSION_PROTO 先于 ready 到达,
	 * 见 precheck 顺序); PPS 缺省路径 = usb psy(hub->tcpc)。
	 * 双泵板从泵也必须就绪——缺一颗按"不允许开快充"处理,
	 * 而不是降级跑(降级语义归决策核的从泵管理, 不在依赖检查里) */
	if (!fchg_adapter_psy(g) ||
			hm_psy_get_by_name(&g->cp_psy, g->cp_psy_name) ||
			(g->cp2_psy_name &&
			 hm_psy_get_by_name(&g->cp2_psy, g->cp2_psy_name)) ||
			!hm_vot(HM_VOT_CHG_SUSPEND))
		return false;

	return true;
}

static int fchg_be_rd(void *priv, int prop, int *val)
{
	struct fchg_glue *g = priv;
	enum power_supply_property psp;
	int v2, rc;

	switch (prop) {
	case FCHG_IO_CP_PUMPS_AVAIL:
		*val = g->cp2_psy_name ? 2 : 1;
		return 0;
	case FCHG_IO_CP_SLAVE_SWITCHING:
		/* 从泵读失败按"未开关"处理: 决策核的起振确认会
		 * 走撤回禁开, 不让一颗读不通的泵挂住会话 */
		*val = 0;
		if (CP2_ON(g))
			hm_psy_read_int(g->cp2_psy,
					HM_POWER_SUPPLY_PROP_CP_SWITCHING, val);
		return 0;
	case FCHG_IO_CP_SLAVE_EN:
		*val = 0;
		if (CP2_ON(g))
			hm_psy_read_int(g->cp2_psy,
					HM_POWER_SUPPLY_PROP_CHARGING_ENABLED, val);
		return 0;
	case FCHG_IO_CP_SLAVE_FAULTS:
		*val = 0;
		if (CP2_ON(g))
			hm_psy_read_int(g->cp2_psy,
					HM_POWER_SUPPLY_PROP_CP_FAULTS, val);
		return 0;
	case FCHG_IO_CP_SLAVE_IBUS_MA:
		/* 芯片不暴露从泵电流 = 读 0, 决策核的失衡检测自动关闭 */
		*val = 0;
		if (CP2_ON(g))
			hm_psy_read_int(g->cp2_psy,
					HM_POWER_SUPPLY_PROP_IBUS_MA, val);
		return 0;
	default:
		break;
	}

	switch (prop) {
	case FCHG_IO_CP_FAULTS:
		psp = HM_POWER_SUPPLY_PROP_CP_FAULTS;
		break;
	case FCHG_IO_CP_VBAT_OVP_MV:
		psp = HM_POWER_SUPPLY_PROP_CP_VBAT_OVP_MV;
		break;
	case FCHG_IO_CP_VOUT_MV:
		psp = HM_POWER_SUPPLY_PROP_CP_VOUT_MV;
		break;
	case FCHG_IO_CP_EFF_PCT:
		psp = HM_POWER_SUPPLY_PROP_CP_EFF_PCT;
		break;
	case FCHG_IO_CP_MODE:
		psp = HM_POWER_SUPPLY_PROP_CP_MODE;
		break;
	case FCHG_IO_CP_VBUS_MV:
		psp = HM_POWER_SUPPLY_PROP_VBUS_MV;
		break;
	case FCHG_IO_CP_IBUS_MA:
		psp = HM_POWER_SUPPLY_PROP_IBUS_MA;
		break;
	case FCHG_IO_CP_SWITCHING:
		psp = HM_POWER_SUPPLY_PROP_CP_SWITCHING;
		break;
	case FCHG_IO_CP_CHG_EN:
		psp = HM_POWER_SUPPLY_PROP_CHARGING_ENABLED;
		break;
	default:
		return -EINVAL;
	}

	rc = hm_psy_read_int(g->cp_psy, psp, val);

	/* 双泵聚合(从泵尽力而为, 读失败不影响主泵口径):
	 *   故障不聚合——主/从故障分道: 主泵故障进安全门(abort),
	 *   从泵故障走独立通道(降级 shed+ban), OR 在一起会让从泵
	 *   故障误杀整个会话(违反"从泵坏降级不断充");
	 *   电压 max——保护看最坏值;
	 *   电流 sum——IBUS/IBAT 是两泵分流之和 */
	if (!rc && CP2_ON(g)) {
		switch (prop) {
		case FCHG_IO_CP_VBUS_MV:
			if (!hm_psy_read_int(g->cp2_psy, psp, &v2) &&
					v2 > *val)
				*val = v2;
			break;
		case FCHG_IO_CP_IBUS_MA:
			if (!hm_psy_read_int(g->cp2_psy, psp, &v2) &&
					v2 > 0)
				*val += v2;
			break;
		}
	}

	return rc;
}

static int fchg_be_wr(void *priv, int prop, int val)
{
	struct fchg_glue *g = priv;

	/* ---- 泵域(主泵直映射; 从泵带单板守卫): 与 fchg_be_rd 的
	 * 分块对称, 每 case 一句直达写——不做"先分解 (psy,psp) 再
	 * 统一写"的两段式(那要求读的人跳到函数尾才知道发生什么,
	 * 且漏填 psp 编译器不查) ---- */
	switch (prop) {
	case FCHG_IO_CP_EXIT_FAST:
		/*
		 * 快充退场硬件初始化(停泵 + 变比/输入侧阈值回 DT 2:1):
		 * 与 CP_MODE 同款对两颗同步下发——从泵的旁路口径也要
		 * 收干净; 写失败 best-effort(调用方幂等重试), 不阻断退场
		 */
		if (CP2_ON(g))
			hm_psy_write_int(g->cp2_psy,
					HM_POWER_SUPPLY_PROP_CP_FAST_EXIT, val);
		return hm_psy_write_int(g->cp_psy,
				HM_POWER_SUPPLY_PROP_CP_FAST_EXIT, val);
	case FCHG_IO_CP_MODE:
		/*
		 * 双泵板变比是板级形态: 主/从必须同变比, 只写主泵的
		 * 话, 从泵若残留另一变比(上会话 1:1/DT 改配), 迟滞加泵
		 * 瞬间两颗换比分压不一致——并联输出电压跳变, 轻则
		 * 触发主泵 PMID2OUT 窗口保护, 重则从泵反灌。这里对
		 * 两颗同步下发; 写入时机是 PUMP_EN(两颗均未使能/未
		 * 开关), cp 驱动的 MODE 门禁(工作中 -EBUSY)天然放行。
		 * 从泵写失败按会话级失败上抛(变比不确定不允许开泵)。
		 */
		if (CP2_ON(g)) {
			int rc = hm_psy_write_int(g->cp2_psy,
					HM_POWER_SUPPLY_PROP_CP_MODE, val);

			if (rc)
				return rc;
		}
		return hm_psy_write_int(g->cp_psy,
				HM_POWER_SUPPLY_PROP_CP_MODE, val);
	case FCHG_IO_CP_CHG_EN:
		return hm_psy_write_int(g->cp_psy,
				HM_POWER_SUPPLY_PROP_CHARGING_ENABLED, val);
	case FCHG_IO_CP_REG_RST:
		return hm_psy_write_int(g->cp_psy,
				HM_POWER_SUPPLY_PROP_REG_RST, val);
	case FCHG_IO_CP_SLAVE_EN:
		/* 单泵板(未配从泵)收到从泵写: 静默忽略——决策核的
		 * 泵管理已被 pumps_avail 挡住, 这里的写只可能来自
		 * 退场路径的防御性关断, 忽略是安全方向 */
		if (!CP2_ON(g))
			return 0;
		return hm_psy_write_int(g->cp2_psy,
				HM_POWER_SUPPLY_PROP_CHARGING_ENABLED, val);
	default:
		break;
	}

	/* ---- 协议适配器域: 按会话协议路由到对应适配器 psy ---- */
	switch (prop) {
	case FCHG_IO_SESSION_PROTO:
		/* 会话协议告知(决策核在请求对之前下发): 只锁存路由,
		 * 不落到任何 psy */
		g->session_proto = val;
		return 0;
	case FCHG_IO_USB_VBUS_REQ_MV:
		return hm_psy_write_int(fchg_adapter_psy(g),
				HM_POWER_SUPPLY_PROP_VBUS_REQ_MV, val);
	case FCHG_IO_USB_IBUS_REQ_MA:
		return hm_psy_write_int(fchg_adapter_psy(g),
				HM_POWER_SUPPLY_PROP_IBUS_REQ_MA, val);
	case FCHG_IO_FAST_MODE: {
		/* 意图翻译: 核只表达"进/退快充模式", 协议值在这里补——
		 * 进 = 会话协议(路由键同步翻译), 退 = 经典 5V。
		 * 适配器 psy 契约仍是 PROTOCOL_SELECT(协议值), 三件套不变 */
		int proto = val ? g->session_proto : FCHG_PROTO_5V;

		if (proto < 0 || proto >= FCHG_PROTO_NR)
			proto = FCHG_PROTO_PPS;	/* 防御: 未告知时的兼容缺省 */
		return hm_psy_write_int(fchg_adapter_psy(g),
				HM_POWER_SUPPLY_PROP_PROTOCOL_SELECT, proto);
	}
	default:
		return -EINVAL;
	}
}

static int fchg_be_vote(void *priv, bool en)
{
	return hm_vot_vote(HM_VOT_CHG_SUSPEND, HM_VOTER_FCHG, en,
			en ? 1 : 0);
}

static int fchg_be_ichg(void *priv)
{
	return hm_vot_effective(HM_VOT_ICHG);
}

/* ---- 源 PDO 列表: 按会话协议路由到对应适配器 ----
 * 各协议的获取通道:
 *   PPS  → tcpc psy 的 TCPC_INFO_PTR(既有指针载荷, 含 APDO 表)
 *   UFCS → ufcs 适配器 psy 的 SRC_CAPS_PTR(通用源能力口)
 *   SCP  → scp 适配器 psy 的 SRC_CAPS_PTR(同上)
 *   PE   → 无连续调压档(离散 5/9/12V), 不报源能力(核退 DT 窗)
 * 失败/空表 = 未知, 核退回 DT 静态窗(兼容未实现上报的适配器骨架) */

/* PPS: tcpc 快照 -> APDO 表(含限功率折算) */
static int fchg_src_pps_get(struct fchg_glue *g,
		struct fchg_src_caps *out)
{
	struct power_supply *tcpc_psy = NULL;
	struct hm_tcpc_info info = { };
	union power_supply_propval val = {
		.strval = (const char *)&info,
	};
	int i;

	if (hm_psy_get_by_name(&tcpc_psy, HM_PSY_TCPC))
		return -ENODEV;
	if (hm_psy_get_prop(tcpc_psy, HM_POWER_SUPPLY_PROP_TCPC_INFO_PTR,
			&val))
		return -ENODATA;

	out->nr = 0;
	for (i = 0; i < info.nr_apdo_pdo && out->nr < FCHG_SRC_PDO_MAX; i++) {
		const struct hm_pd_pdo *p = &info.apdo_pdo[i];
		struct fchg_src_pdo *o = &out->pdo[out->nr];

		o->min_mv = p->min_mv;
		o->max_mv = p->max_mv;
		/* PPS 限功率档: ma 不可信, 按 pdp(W) 折算 */
		o->max_ma = p->ma;
		if (p->pwr_limit && p->max_mv > 0)
			o->max_ma = info.pdp * 1000 * 1000 / p->max_mv;
		out->nr++;
	}
	return out->nr > 0 ? 0 : -ENODATA;
}

/* UFCS/SCP: 适配器 psy 的通用源能力口(strval 指针载荷,
 * 契约同 fchg_src_pdo; 适配器实现后自动接入, 骨架期回 -ENOSYS) */
static int fchg_src_adapter_get(struct fchg_glue *g,
		struct fchg_src_caps *out)
{
	struct power_supply *adp = fchg_adapter_psy(g);
	union power_supply_propval val = {
		.strval = (const char *)out,
	};

	if (!adp)
		return -ENODEV;
	if (hm_psy_get_prop(adp, HM_POWER_SUPPLY_PROP_SRC_CAPS_PTR,
			&val))
		return -ENODATA;
	return out->nr > 0 ? 0 : -ENODATA;
}

static int fchg_be_src_pdo_get(void *priv, struct fchg_src_caps *out)
{
	struct fchg_glue *g = priv;

	switch (g->session_proto) {
	case FCHG_PROTO_PPS:
		return fchg_src_pps_get(g, out);
	case FCHG_PROTO_UFCS:
	case FCHG_PROTO_SCP:
		return fchg_src_adapter_get(g, out);
	default:
		/* PE: 离散电压档, 无连续调压——核退 DT 窗 */
		return -ENOSYS;
	}
}

static const struct hm_fchg_io fchg_io_backend = {
	.priv		= NULL,		/* probe 时回填 */
	.now_ms		= fchg_be_now_ms,
	.ready		= fchg_be_ready,
	.rd		= fchg_be_rd,
	.wr		= fchg_be_wr,
	.vote_suspend	= fchg_be_vote,
	.effective_ichg	= fchg_be_ichg,
	.src_pdo_get	= fchg_be_src_pdo_get,
};

/************************** psy 接口 **************************/
/* 唯一入口: FCHG_STEP(引擎每拍写一次, 不上 sysfs) */
static int hm_fchg_algo_psy_set(struct power_supply *psy,
		enum power_supply_property psp,
		const union power_supply_propval *val)
{
	struct fchg_glue *g = power_supply_get_drvdata(psy);
	struct hm_fchg_algo *a = &g->algo;
	const struct hm_fchg_step *step;

	switch ((int)psp) {
	case HM_POWER_SUPPLY_PROP_FCHG_STEP:
		if (!val->strval)
			return -EINVAL;
		step = (const struct hm_fchg_step *)val->strval;
		if (!step->ctx)
			return -EINVAL;
		a->ctx = step->ctx;
		a->enable = step->enable;
		/* 引擎选定的会话协议(值域 = hm_chg_proto, 与中性枚举
		 * 同值已钉)。越界防御: 回兼容缺省 PPS */
		a->proto_req = (step->proto >= 0 &&
				step->proto < FCHG_PROTO_NR) ?
				step->proto : FCHG_PROTO_PPS;
		hm_fchg_sm_tick(a);
		return 0;
	default:
		return -EINVAL;
	}
}

static int hm_fchg_algo_psy_get(struct power_supply *psy,
		enum power_supply_property psp,
		union power_supply_propval *val)
{
	return -EINVAL;
}

static const enum power_supply_property hm_fchg_algo_psy_props[] = {
	POWER_SUPPLY_PROP_TYPE,
};

static const struct power_supply_desc hm_fchg_algo_psy_desc = {
	.name			= HM_PSY_FCHG_ALGO,
	.type			= POWER_SUPPLY_TYPE_UNKNOWN,
	.properties		= hm_fchg_algo_psy_props,
	.num_properties		= ARRAY_SIZE(hm_fchg_algo_psy_props),
	.get_property		= hm_fchg_algo_psy_get,
	.set_property		= hm_fchg_algo_psy_set,
};

/* ---- DT ---- */
static void hm_fchg_algo_parse_dt(struct fchg_glue *g,
		struct device_node *np)
{
	struct hm_fchg_cfg *cfg = &g->algo.cfg;

	g->cp_psy_name = HM_PSY_CP_MAIN;
	g->cp2_psy_name = NULL;		/* 缺省单泵板 */
	cfg->ichg_max_ma = 6000;
	cfg->ibus_max_ma = 3000;
	cfg->vbus_min_mv = 7000;
	cfg->vbus_max_mv = 11000;
	cfg->cv_step_ma = 200;
	cfg->tbat_min_dc = 160;
	cfg->tbat_max_dc = 450;
	cfg->tboard_max_dc = 600;
	/* 双泵从泵管理缺省: 阈值按"单泵输入容量"推导, 不按双泵
	 * 总量——加泵门必须低于单泵容量(留爬升滞后+加泵确认窗的
	 * 余量), 否则门限触发前主泵已过单泵额定; 减泵门再加 400
	 * 迟滞。热分流型板(单泵可扛全额, 双泵纯为散热)用 DT 抬高
	 * 加泵门即可 */
	cfg->pump_add_ibus_ma = cfg->ibus_max_ma / 2 - 300;
	cfg->pump_shed_ibus_ma = cfg->pump_add_ibus_ma - 400;
	/* 失衡阈值: 总量的 1/3(被动均流下正常差异远小于此) */
	cfg->pump_imbal_ibus_ma = cfg->ibus_max_ma / 3;
	of_property_read_u32(np, "hm,fchg-pump-imbal-ibus-ma",
			(u32 *)&cfg->pump_imbal_ibus_ma);
	/* 1:1 直通缺省: 迟滞双门(低于 enter 切 1:1, 高于 return 切回
	 * 2:1, 中间保持带)、直通电流封顶(直通路径热设计上限, 须不
	 * 低于 return——上切先于封顶发生)、1:1 请求电压窗(电芯水平)。
	 * 输入侧 OVP/OCP 的按模式标定归泵驱动 DT(sc854x,bypass-bus-
	 * ovp/ocp-threshold), 本侧不配置 */
	cfg->bypass_enter_ma = 2000;
	cfg->bypass_return_ma = 2600;
	cfg->bypass_ichg_max_ma = 3000;
	cfg->bypass_vbus_min_mv = 3400;
	cfg->bypass_vbus_max_mv = 4900;
	of_property_read_u32(np, "hm,fchg-bypass-enter-ma",
			(u32 *)&cfg->bypass_enter_ma);
	of_property_read_u32(np, "hm,fchg-bypass-return-ma",
			(u32 *)&cfg->bypass_return_ma);
	of_property_read_u32(np, "hm,fchg-bypass-ichg-max-ma",
			(u32 *)&cfg->bypass_ichg_max_ma);
	of_property_read_u32(np, "hm,fchg-bypass-vbus-min-mv",
			(u32 *)&cfg->bypass_vbus_min_mv);
	of_property_read_u32(np, "hm,fchg-bypass-vbus-max-mv",
			(u32 *)&cfg->bypass_vbus_max_mv);
	/* bypass 泵管理缺省不做(单泵 bypass); 配了加泵门即启用
	 * 双泵 bypass, shed 随之(须留迟滞) */
	cfg->bypass_pump_add_ibus_ma = 0;
	cfg->bypass_pump_shed_ibus_ma = 0;
	of_property_read_u32(np, "hm,fchg-bypass-pump-add-ibus-ma",
			(u32 *)&cfg->bypass_pump_add_ibus_ma);
	of_property_read_u32(np, "hm,fchg-bypass-pump-shed-ibus-ma",
			(u32 *)&cfg->bypass_pump_shed_ibus_ma);

	of_property_read_string(np, "hm,fchg-cp-psy-name",
			&g->cp_psy_name);
	of_property_read_string(np, "hm,fchg-cp2-psy-name",
			&g->cp2_psy_name);	/* 未配置 = 单泵板 */
	of_property_read_u32(np, "hm,fchg-pump-add-ibus-ma",
			(u32 *)&cfg->pump_add_ibus_ma);
	of_property_read_u32(np, "hm,fchg-pump-shed-ibus-ma",
			(u32 *)&cfg->pump_shed_ibus_ma);
	of_property_read_u32(np, "hm,fchg-ichg-max-ma",
			(u32 *)&cfg->ichg_max_ma);
	of_property_read_u32(np, "hm,fchg-ibus-req-max-ma",
			(u32 *)&cfg->ibus_max_ma);
	of_property_read_u32(np, "hm,fchg-vbus-min-mv",
			(u32 *)&cfg->vbus_min_mv);
	of_property_read_u32(np, "hm,fchg-vbus-max-mv",
			(u32 *)&cfg->vbus_max_mv);
	of_property_read_u32(np, "hm,fchg-cv-step-ma",
			(u32 *)&cfg->cv_step_ma);
	of_property_read_u32(np, "hm,fchg-tbat-min-dc",
			(u32 *)&cfg->tbat_min_dc);
	of_property_read_u32(np, "hm,fchg-tbat-max-dc",
			(u32 *)&cfg->tbat_max_dc);
	of_property_read_u32(np, "hm,fchg-tboard-max-dc",
			(u32 *)&cfg->tboard_max_dc);

	/* 配置自洽性钳位(镜像 sm 核的档位常量语义) */
	cfg->ichg_max_ma = clamp(cfg->ichg_max_ma, 500, 6000);
	cfg->ibus_max_ma = clamp(cfg->ibus_max_ma, 1000, 5700);
	cfg->vbus_min_mv = clamp(cfg->vbus_min_mv, 5000, 11000);
	cfg->vbus_max_mv = clamp(cfg->vbus_max_mv, cfg->vbus_min_mv, 11000);
	cfg->cv_step_ma = clamp(cfg->cv_step_ma, 50, 500);
	/* 迟滞双门自洽: add 有下限(太低等于总开双泵), shed 与 add
	 * 之间保 400mA 迟滞带宽, 否则中间负载会振荡加减泵 */
	cfg->pump_add_ibus_ma = clamp(cfg->pump_add_ibus_ma, 1000, 5000);
	cfg->pump_shed_ibus_ma = clamp(cfg->pump_shed_ibus_ma, 500,
			cfg->pump_add_ibus_ma - 400);
	/* 1:1 直通自洽: enter 不越过电流封顶; return 与 enter 之间保
	 * 400mA 迟滞带宽(中间负载防模式振荡)且不越过直通上限(需求
	 * 超出 1:1 能力的本就该切回 2:1——上切判据用未封顶需求,
	 * 越界不构成死锁, 只是迟滞上限失去意义); 电压窗套住电芯工作区;
	 * OVP 高于窗上限(正常充电不误触发)且 2 倍值仍落在泵
	 * VBUS_OVP 量程(6000~12350)内——1:1 实际阈值减半的寄存器
	 * 补偿, 量程约束在核侧写 2 倍时生效 */
	cfg->bypass_ichg_max_ma = clamp(cfg->bypass_ichg_max_ma, 500,
			cfg->ichg_max_ma);
	/* enter 允许显式 0 = 关闭直通(无旁路需求的产品); 缺省 2000 */
	cfg->bypass_enter_ma = clamp(cfg->bypass_enter_ma, 0,
			cfg->bypass_ichg_max_ma);
	if (cfg->bypass_enter_ma > 0)
		cfg->bypass_return_ma = clamp(cfg->bypass_return_ma,
				cfg->bypass_enter_ma + 400,
				cfg->bypass_ichg_max_ma);
	cfg->bypass_vbus_min_mv = clamp(cfg->bypass_vbus_min_mv, 3300, 5000);
	cfg->bypass_vbus_max_mv = clamp(cfg->bypass_vbus_max_mv,
			cfg->bypass_vbus_min_mv + 100, 5500);
	/* bypass 泵管理阈值钳位: add=0 不做(始终单泵); add>0 时
	 * shed 与 add 之间保 400mA 迟滞, 且不越过 bypass_ichg_max */
	if (cfg->bypass_pump_add_ibus_ma > 0) {
		cfg->bypass_pump_add_ibus_ma = clamp(
				cfg->bypass_pump_add_ibus_ma, 500,
				cfg->bypass_ichg_max_ma);
		cfg->bypass_pump_shed_ibus_ma = clamp(
				cfg->bypass_pump_shed_ibus_ma, 200,
				cfg->bypass_pump_add_ibus_ma - 400);
	} else {
		cfg->bypass_pump_shed_ibus_ma = 0;
	}
}

/* ---- suspend 观测: 真机验证项的现场证据 ----
 * suspend 期间引擎 tick 停 → PPS 喂狗丢 → 适配器 Hard Reset 回 5V
 * → 泵自然停(5V 下 2:1 输出低于电池, 无流, 无害)→ resume 后状态
 * 机走 abort 重试。行为安全但路径脏; 此处记录"挂了多久 + 挂前
 * 状态", 供现场核对 resume 后的 abort/重试轨迹是否如期 */
static int hm_fchg_algo_pm(struct notifier_block *nb,
		unsigned long event, void *p)
{
	struct fchg_glue *g = container_of(nb, struct fchg_glue, pm_nb);

	switch (event) {
	case PM_SUSPEND_PREPARE:
		g->suspend_kt = ktime_get_boottime_ns() / NSEC_PER_MSEC;
		hm_info("system suspending, fchg state=%s\n",
				hm_fchg_state_name[g->algo.state]);
		break;
	case PM_POST_SUSPEND:
		hm_info("resumed after %llums, fchg state=%s\n",
				ktime_get_boottime_ns() / NSEC_PER_MSEC - g->suspend_kt,
				hm_fchg_state_name[g->algo.state]);
		break;
	}
	return NOTIFY_DONE;
}

static int hm_fchg_algo_probe(struct platform_device *pdev)
{
	struct fchg_glue *g;
	struct power_supply_config psy_cfg = { };
	struct power_supply *psy;
	struct hm_fchg_algo *a;

	hm_info("probe enter\n");

	g = devm_kzalloc(&pdev->dev, sizeof(*g), GFP_KERNEL);
	if (!g)
		return -ENOMEM;
	a = &g->algo;

	hm_fchg_algo_parse_dt(g, pdev->dev.of_node);

	g->session_proto = FCHG_PROTO_PPS;	/* 未告知时的兼容缺省 */
	g->pm_nb.notifier_call = hm_fchg_algo_pm;
	register_pm_notifier(&g->pm_nb);
	/* 实例私有 io: 拷模板 + 回填句柄(const 正确, 多实例安全) */
	g->io = fchg_io_backend;
	g->io.priv = g;
	a->io = &g->io;
	hm_fchg_sm_init(a);
	/* 泵 VBAT OVP 兜底值: 必须在 sm_init 之后写——init 清零该
	 * 字段, 写在前是死赋值(此前即如此, 兜底从未生效过); 首次
	 * precheck 时从泵 psy 读实配值覆盖 */
	a->master_vbat_ovp_mv = 4550;

	psy_cfg.drv_data = g;
	psy_cfg.of_node = pdev->dev.of_node;
	psy = devm_power_supply_register(&pdev->dev,
			&hm_fchg_algo_psy_desc, &psy_cfg);
	if (IS_ERR(psy)) {
		hm_err("register fchg psy fail(%ld)\n", PTR_ERR(psy));
		return PTR_ERR(psy);
	}

	platform_set_drvdata(pdev, g);

	hm_info("probe ok: cp=%s%s ichg_max=%dmA ibus_max=%dmA vbus=[%d,%d]mV pump_add/shed=%d/%dmA bypass: enter<%dmA return>%dmA cap=%dmA vbus=[%d,%d]mV ovp=%dmV\n",
			g->cp_psy_name, g->cp2_psy_name ? "+dual" : "",
			a->cfg.ichg_max_ma,
			a->cfg.ibus_max_ma,
			a->cfg.vbus_min_mv, a->cfg.vbus_max_mv,
			a->cfg.pump_add_ibus_ma, a->cfg.pump_shed_ibus_ma,
			a->cfg.bypass_enter_ma, a->cfg.bypass_return_ma,
			a->cfg.bypass_ichg_max_ma,
			a->cfg.bypass_vbus_min_mv, a->cfg.bypass_vbus_max_mv);
	return 0;
}

static const struct of_device_id hm_fchg_algo_of_match[] = {
	{ .compatible = "hm,fchg-algo", },
	{ },
};
MODULE_DEVICE_TABLE(of, hm_fchg_algo_of_match);

static int hm_fchg_algo_remove(struct platform_device *pdev)
{
	struct fchg_glue *g = platform_get_drvdata(pdev);

	unregister_pm_notifier(&g->pm_nb);
	return 0;
}

static struct platform_driver hm_fchg_algo_driver = {
	.driver = {
		.name = "hm-fchg-algo",
		.of_match_table = hm_fchg_algo_of_match,
	},
	.probe = hm_fchg_algo_probe,
	.remove = hm_fchg_algo_remove,
};

module_platform_driver(hm_fchg_algo_driver);
MODULE_AUTHOR("ranxuefeng2022");
MODULE_DESCRIPTION("HM fast charge algorithm glue (PPS + 2:1 charge pump)");
MODULE_LICENSE("GPL");
