// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2026 ranxuefeng2022
 */
/*
 * hm_chg_engine.c - 充电总状态机
 *
 * 专属工作队列跑单循环, 每拍一份冻结快照, 步骤平铺(拍平形态,
 * 2026-12 定稿——各步自守卫, 无编排器):
 *   collect(感知: usb/battery psy 采集) → poll_cms(查询: cms 同步
 *   填参数+看护, 本引擎是看护的唯一节拍源) → ichg/fv_iterm 落地
 *   (votable 投票) → normal_chg_term(普充截止/重充) → check_fchg
 *   (快充域: 门评估 + 算法节拍) → check_hvdcp(QC 域: 协议升降档)。
 * 请求值(vbus/ibus)的闭环不自算, 归快充算法模块(分工见其头注)。
 *
 * 插拔/类型事件(USB_STATUS_CHANGED / CHG_TYPE_CHANGED)0 延时踢
 * loop; 无事件时按在位 1s / 离线 10s 自转, 循环不停。
 * 命名带单位: 电压 _mv / 电流 _ma / 温度 _dc(0.1°C) / 电量 _pct。
 */
#define HM_LOG_TAG "HMCHG_CHGENGINE:"

#include "hm_log.h"
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/workqueue.h>
#include <linux/power_supply.h>
#include "hm_psy.h"
#include "hm_event.h"
#include "hm_bootmode.h"
#include "voter.h"

#define HM_ENG_PERIOD_FAST_MS		1000	/* 快充会话(PPS 在线/放行门
						 * 开): 1s 快轮——算法步进/
						 * 闭环调压/截止判据的节拍
						 * 基准 */
#define HM_ENG_PERIOD_CHG_MS		5000	/* 普充: 5s——ichg/fv/iterm
						 * 与温区限流都是分钟级慢
						 * 变量, 5s 足够, 省功耗与
						 * 日志量; 软件截止判据最坏
						 * 慢 4s, 硬件 EOC 不受影响 */
#define HM_ENG_PERIOD_ABSENT_MS	10000	/* 不在位: 慢轮, 只感知兜底 */

/* ---- 输入协议治理: fchg(PPS) > HVDCP > 5V(见 check_hvdcp) ----
 * 拖尾回落(9V 轨小电流时降 5V 提效率)与近满入场门(原 200mV 余量,
 * vbat_cell 距 fv)均暂移除: 在轨即持有, 策略条件按实测数据回加
 * (回加位置: check_hvdcp 的条件一行, 见 git 历史) */
#define HM_ENG_HVDCP_RAIL_MV	7000	/* vbus 高于此值判在 9V 轨(与
					 * hm-charger 的 CHG_HVDCP_RAIL_MV
					 * 同值: 9V±5%≥8.55V 与 5V 轨
					 * ≤5.5V 的干净分界) */

/* ---- 普充软件截止/重充(见 hm_chg_engine_normal_chg_term) ---- */
#define HM_ENG_TERM_VBAT_MARGIN_MV	50	/* 软截止: vbat_cell 距 fv 余量 */
#define HM_ENG_TERM_HITS		3	/* 截止判据(SW/HW 合用)连续拍数
									 * (滤瞬态/状态保持窗) */
#define HM_ENG_RECHG_FALL_MV		150	/* 重充: vbat_cell 跌到 fv-此值
										 * 以下(芯片 vrechg=100mV,
										 * 软件留裕量) */
#define HM_ENG_RECHG_HITS		3	/* 重充连续拍数(滤重载瞬态跌落) */
/* 引擎落地的智能充电票(ichg/fv/iterm): 独立于 hm-charger 的
 * DEFAULT_VOTER(DT 值), 两票 VOTE_MIN 取小——engine 有意见时
 * cms 温区/FFC 值生效, 无意见(非正常开机/未起)时撤票回 DT 值 */
/* 非正常开机(KPOC/META/...)的安全普充电流: cms 三限流被模式门清 0,
 * engine 无法取 cms 温区值, 投此安全值兜底(而非撤票回 DT——DT 已是
 * "电池最大电流"上限, 撤票会把非正常开机的普充推到硬件上限) */
#define HM_ENG_SAFE_ICHG_MA		3000

/* ---- ichg/fv/iterm 统一落 votable(普充/快充共用) ----
 * votable 名集中在 voter.h(HM_VOTABLE_*), 这里不重复定义 */

/* ---- 直充温度硬门(见 fchg_want) ---- */
#define HM_ENG_FCHG_TBAT_MIN_DC		160	/* 0.1°C: 与 hm_fchg_algo 的 DT
						 * 配置同值(16.0°C, 对齐温控表
						 * 全额起点, 低于它只有 0.2C
						 * 走主充), 算法 DT 调整时
						 * 这里需同步(后续可改由
						 * cms 统一下发) */
#define HM_ENG_FCHG_TBAT_MAX_DC		450	/* 45.0°C(规格 6.6A 区上界,
						 * 45°C 以上只剩 0.5C/4.2V) */
#define HM_ENG_FCHG_TBOARD_MAX_DC	600	/* 60.0°C: 板温细粒度降流归
						 * tboard 温控表(58°C 起), 此为
						 * 直充硬顶(原 450 与温控表降流
						 * 起点矛盾——44W 泵热会把板温
						 * 顶过 45°C 造成直充反复退出) */

/* hm_chg_ctx 定义在 hm_psy.h(引擎/cms 共享) */

struct hm_chg_engine_chip {
	struct device		*dev;
	struct workqueue_struct	*wq;	/* 专属工作队列 */
	struct delayed_work	loop_work;
	struct notifier_block	nb;

	struct hm_chg_ctx	ctx;
	/* psy 惰性句柄 */
	struct power_supply	*usb_psy;
	struct power_supply	*bat_psy;
	struct power_supply	*cms_psy;	/* cms 交接口 */
	struct power_supply	*fchg_psy;	/* 快充算法交接口 */
	struct power_supply	*primary_psy;	/* 主充(硬件截止沿直读, 见
										 * hm_chg_engine_hw_full) */

	/* ③计算的产物: 本拍是否放行快充(④执行时交给算法模块);
	 * 离线分支直接清 false, 让算法有序退出 */
	bool			fchg_enable;

	/* 普充软件截止/重充(见 hm_chg_engine_normal_chg_term) */
	bool			full_latched;	/* 截止态: chg_disable 已投票且 FULL
								 * latch 已写(重充/拔线清) */
	int			term_hits;	/* 截止条件连续拍数 */
	int			rechg_hits;	/* 重充条件连续拍数 */

	/* 协议治理(见 check_hvdcp) */
	bool			hv_stay_5v;	/* 本会话锁定 5V(select 失败防每拍重试,
							 * select 含 ~2s 阻塞握手); 拔线复位后
							 * 重插重试 */
};

/* ---- ① 感知: usb/battery 两 psy 一次性采集 ----
 * 读统一走 hm_psy_read_int/mv/ma: 读失败 *out 不动 = 字段保持
 * 上一 tick 值(psy 未就绪/单字段失败都天然跳过); µV/µA→mV/mA
 * 的 ABI 单位换算收在封装内, 此处只见框架口径 */
static void hm_chg_engine_collect(struct hm_chg_engine_chip *chip)
{
	struct hm_chg_ctx *s = &chip->ctx;
	int v;

	/* usb psy */
	if (!hm_psy_get_by_name(&chip->usb_psy, HM_PSY_USB)) {
		if (!hm_psy_read_int(chip->usb_psy,
					POWER_SUPPLY_PROP_ONLINE, &v))
			s->usb.usb_online = !!v;
		hm_psy_read_mv(chip->usb_psy,
				POWER_SUPPLY_PROP_VOLTAGE_NOW, &s->usb.vbus_mv);
		hm_psy_read_ma(chip->usb_psy,
				POWER_SUPPLY_PROP_CURRENT_NOW, &s->usb.ibus_ma);
		/* 头端电压: 每拍读。PPS 期间这一读 = 一条 PD 消息
		 * (Get_PPS_Status, 正常几十 ms 应答, 超时上限 500ms),
		 * 对 1s tick 影响 <5%; 非 PPS 拍 tcpc 直接回 0 不发
		 * 消息, 天然零开销 */
		hm_psy_read_int(chip->usb_psy,
				HM_POWER_SUPPLY_PROP_ADAPTER_VBUS_MV,
				&s->usb.adapter_vbus_mv);
		/* 快充 IC(泵)输入 VBUS: 与 adapter/VOLTAGE_NOW 对照,
		 * 用于核对线缆压降与前馈模型; 非直充时泵未就绪,
		 * 读失败天然跳过(保持旧值) */
		hm_psy_read_int(chip->usb_psy,
				HM_POWER_SUPPLY_PROP_CP_VBUS_MV,
				&s->usb.cp_vbus_mv);
		hm_psy_read_int(chip->usb_psy,
				HM_POWER_SUPPLY_PROP_CHG_TYPE, &s->usb.chg_type);
		/* 过渡桥: 检测侧(usb psy/hub)上报 FAST_CAP 属性前, 由
		 * chg_type 单点推导 PPS 能力位。真多协议检测落地时删此行,
		 * 改为读检测侧的 fast_cap——位图与推导互不冲突 */
		s->usb.fast_cap = (struct hm_fast_cap){
			.pps = (s->usb.chg_type == HM_POWER_SUPPLY_TYPE_USB_PPS),
		};
		/* 当前生效协议(在轨), 与 chg_type(能力)区分: 治理/日志用 */
		hm_psy_read_int(chip->usb_psy,
				HM_POWER_SUPPLY_PROP_PROTOCOL_NOW, &s->usb.sel_proto);
		hm_psy_read_int(chip->usb_psy,
				HM_POWER_SUPPLY_PROP_HV_BANNED, &s->usb.hv_banned);
		hm_psy_read_int(chip->usb_psy,
				HM_POWER_SUPPLY_PROP_TBOARD_DC, &s->usb.tboard);
	}

	/* battery psy: 读链成功才刷新 meas_ms(新鲜度判据的语义
	 * 是"电池侧数据可信", 读失败保持旧时间戳, 消费方超时退场) */
	if (!hm_psy_get_by_name(&chip->bat_psy, HM_PSY_BATTERY)) {
		if (!hm_psy_read_int(chip->bat_psy,
					POWER_SUPPLY_PROP_STATUS, &s->bat.chg_status) &&
				!hm_psy_read_mv(chip->bat_psy,
					POWER_SUPPLY_PROP_VOLTAGE_NOW, &s->bat.vbat_mv) &&
				!hm_psy_read_ma(chip->bat_psy,
					POWER_SUPPLY_PROP_CURRENT_NOW, &s->bat.ibat_ma))
			s->bat.meas_ms = jiffies_to_msecs(jiffies);
		/* 回路总阻抗: cms(vbat_cell 补偿)与 fchg(IR 前馈)
		 * 共用的唯一口径, 由 battery psy 持有; 纯内存读 */
		hm_psy_read_int(chip->bat_psy,
				HM_POWER_SUPPLY_PROP_BATT_R_MOHM,
				&s->bat.batt_r_mohm);
		hm_psy_read_int(chip->bat_psy,
				POWER_SUPPLY_PROP_TEMP, &s->bat.tbat);
		hm_psy_read_int(chip->bat_psy,
				HM_POWER_SUPPLY_PROP_RAW_SOC, &s->bat.soc);
		hm_psy_read_int(chip->bat_psy,
				POWER_SUPPLY_PROP_CAPACITY, &s->bat.ui_soc);
		/* 电量上限(battery psy 缓存值): 执行在 cms 的 smart_chg
		 * (投 chg_disable), 快充门在本模块 fchg_want 同判据关 */
		hm_psy_read_int(chip->bat_psy,
				POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT,
				&s->bat.chg_limit_soc);
		/* 屏幕亮/灭(battery psy 快照): cms 温区表亮/灭屏档选表 */
		if (!hm_psy_read_int(chip->bat_psy,
					HM_POWER_SUPPLY_PROP_SCREEN_ON, &v))
			s->bat.screen_on = !!v;
		/* 循环数/电池 ID: 变化以分钟计, psy 缓存读代价可忽略,
		 * 每拍取保持 ctx 新鲜(FFC 老化段选择用) */
		hm_psy_read_int(chip->bat_psy,
				POWER_SUPPLY_PROP_CYCLE_COUNT, &s->bat.bat_cycle);
		hm_psy_read_int(chip->bat_psy,
				HM_POWER_SUPPLY_PROP_BAT_ID, &s->bat.bat_id);
		/* 串联电芯数(静态方案属性): 与 bat_id 同性质, 每拍取
		 * 保持 ctx 完整——快充算法的电压语义换算消费 */
		hm_psy_read_int(chip->bat_psy,
				HM_POWER_SUPPLY_PROP_SERIES_CELLS,
				&s->bat.series_cells);
	}
}

/* ---- ② 查询: GET cms_psy, cms 的 case 同步用感知数据查表 ----
 * 填充 ctx 参数结果段(阶梯电流/温度限流), 返回即填充完毕;
 * cms 未 probe 时本调用失败, 本 tick 参数段保持旧值, 下 tick 重试。
 *
 * 查询返回后 ctx 测量段(①感知)与参数段(cms 查表)都新鲜, 在此
 * 合并打印一条全量日志(原 collect 感知日志 + cms params 参数日志
 * 去重合一): usb 输入侧 / bat 电池侧 / cms 策略参数 三段布局 */
static void hm_chg_engine_poll_cms(struct hm_chg_engine_chip *chip)
{
	struct hm_chg_ctx *s = &chip->ctx;

	if (!hm_psy_get_by_name(&chip->cms_psy, HM_PSY_CMS)) {
		union power_supply_propval val = {
			.strval = (const char *)&chip->ctx,
		};
		int rc = HM_PSY_GET_PROP(chip->cms_psy,
				HM_POWER_SUPPLY_PROP_CTX_PTR, &val);

		/* 失败(理论仅 NULL 载荷防御触发): 本拍参数段保持旧值,
		 * 下拍重试——留一行痕防静默 */
		if (rc)
			hm_dbg("cms ctx fill fail: %d\n", rc);
	}

	/* 每拍全量汇总(1~10s 周期): 量产 hm_dbg(dynamic-debug 运行时
	 * 可开), 沿/门/状态迁移仍是 hm_info——bring-up 需要时
	 * echo 'file hm_chg_engine.c +p' > dynamic_debug/control 打开。
	 * type=检测能力, proto=当前在轨(5V/HVDCP/PPS), 一眼分清
	 * "什么适配器"与"现在跑什么轨" */
	hm_dbg("usb: online=%d vbus=%dmV ibus=%dmA adapter=%dmV cpvbus=%dmV type=%d proto=%d tboard=%d | "
			"bat: vbat=%dmV vcell=%dmV ibat=%dmA tbat=%d soc=%d%% ui=%d%% cyc=%d id=%d st=%d | "
			"cms: boot=%d ffc=%dmA tbat_lim=%dmA tboard_lim=%dmA fv=%dmV iterm=%dmA norm_cv=%dmV fault_cv=%dmV fault_iterm=%dmA screen=%d\n",
			s->usb.usb_online, s->usb.vbus_mv, s->usb.ibus_ma,
			s->usb.adapter_vbus_mv, s->usb.cp_vbus_mv, s->usb.chg_type,
			s->usb.sel_proto, s->usb.tboard,
			s->bat.vbat_mv, hm_ctx_vbat_cell(s), s->bat.ibat_ma, s->bat.tbat, s->bat.soc,
			s->bat.ui_soc, s->bat.bat_cycle, s->bat.bat_id, s->bat.chg_status,
			hm_boot_mode(),
			s->cms.ichg_ffc_ma, s->cms.ichg_tbat_ma, s->cms.ichg_tboard_ma,
			s->cms.fv_mv, s->cms.iterm_ma, s->cms.norm_cv_mv,
			s->cms.ffc_fault_cv_mv, s->cms.ffc_fault_iterm_ma, s->bat.screen_on);
}

/* 主充挂起判断: 直接读 chg_suspend 的仲裁生效值——它的回调就是把
 * 结果下发成主充的 INPUT_SUSPEND, 生效值即"主充当前不是充电路径"
 * 的物理事实, 对任何挂起来源都成立, 不依赖任何 client 的投票名
 * (按名查票会把算法侧实现细节当契约, 换名/换挂起主体即静默失效)。
 * 用作普充截止的门: 不看引擎自己的放行位(fchg_enable)——放行位
 * 只表达"允许", 算法故障退避/连续失败锁定/模块未 probe 时会话
 * 实际已不在跑而放行位仍真, 拿它当门会把普充截止饿死。算法自主
 * 退出第一步就是撤票, 生效值随之回落, 会话事实经框架既有仲裁
 * 结果传递, 零新增接口。OTG 也挂起主充, 但 OTG 自己 override
 * 强制了不挂起且 usb_online 已翻 false, 调用方早走离线分支,
 * 语义不冲突。快充入场余量门也用它判"会话是否在跑"(见
 * check_fchg_condition): 会话中不拿余量收门。 */
static bool hm_chg_engine_main_chg_suspended(struct hm_chg_engine_chip *chip)
{
	/* SET_ANY 无票时生效值非正, >0 即"有挂起" */
	return hm_vot_effective(HM_VOT_CHG_SUSPEND) > 0;
}

/* ---- ③ 计算 ----
 * 当前唯一产物是快充放行门; 其余请求 vbus/ibus 的通用闭环归快充
 * 算法模块(hm-fchg: 决策核 hm_fchg_sm.c + 胶水 hm_fchg_psy.c),
 * 引擎只负责"能不能/该不该"。
 *
 * 放行门只判引擎能看到的稳定条件, 任一不满足即 false:
 *   - 在位且输入类型是 PPS(2:1 直充要求可调压; 固定档 5V/9V
 *     不做软件闭环, 由主充 buck 自己充);
 *   - cms 三路限流都有意见(0 = 无意见; 非正常开机 cms 全清 0,
 *     等价于禁止快充);
 *   - 电池/主板温度在直充硬门内(HM_ENG_FCHG_*_DC, 与算法侧温度
 *     保护同值): 温度出界即收回放行——这同时解除算法的失败锁定
 *     (lockout 随 enable 收回清除), 温度回界后直充可重新入场;
 *     没有这一维, 一次温度越界后直充锁到拔插为止;
 *   - 电池本体电压(已挤掉 IR 压降)离满充点还有足够余量——已到
 *     CV 点再进直充只会立刻退出, 让主充走常规 CC/CV 更合理。该
 *     判据只作入场门(见 check_fchg_condition): 会话进行中不再生效,
 *     否则 vbat_cell 到 fv-100mV 就把放行收回, 算法自己的 CV
 *     (fv-20mV 进入)/taper/截止永远跑不到。
 * 进入后的过温/故障/截止判断归算法模块自治(它每拍拿得到 ctx)。 */
#define HM_ENG_FCHG_VBAT_HEADROOM_MV	100	/* 新会话入场时 VBAT 距 fv 的最小余量 */

static bool hm_chg_engine_fchg_want(struct hm_chg_engine_chip *chip)
{
	struct hm_chg_ctx *s = &chip->ctx;

	if (!s->usb.usb_online)
		return false;
	/* 协议无关: 有直充能力位即开快充门, 具体协议由算法核按
	 * 偏好序自选——引擎不绑定任何具体协议 */
	if (!hm_fast_cap_any(&s->usb.fast_cap))
		return false;
	/* chg_disable 生效值: 任何关充票(cms 电量上限/温区禁充/截止/
	 * OTG/AP thermal/未来票源)都关快充门——泵不受主充
	 * CHARGING_ENABLED 管, 靠此通用检查兜底, 各票源不需要
	 * 单独联动快充 */
	if (hm_vot_effective(HM_VOT_CHG_DISABLE) > 0)
		return false;
	if (!s->cms.ichg_ffc_ma || !s->cms.ichg_tbat_ma || !s->cms.ichg_tboard_ma)
		return false;
	if (s->cms.fv_mv <= 0 || s->cms.vbat_cell_mv <= 0)
		return false;
	if (s->bat.tbat < HM_ENG_FCHG_TBAT_MIN_DC ||
			s->bat.tbat > HM_ENG_FCHG_TBAT_MAX_DC ||
			s->usb.tboard > HM_ENG_FCHG_TBOARD_MAX_DC)
		return false;

	return true;
}

/* 放行门沿留痕: 开关瞬间打一行, 带上门的全部输入——哪一维翻转
 * 了从日志可直接推断(算法侧只能看到结果, 引擎侧决策此前不可见) */
static void hm_chg_engine_check_fchg_condition(struct hm_chg_engine_chip *chip)
{
	struct hm_chg_ctx *s = &chip->ctx;
	bool want = hm_chg_engine_fchg_want(chip);

	/* 入场余量门只拦"新会话": 主充已被挂起 = 直充会话在跑, 中途
	 * 不再用它收门——否则 vbat_cell 到 fv-100mV 就收回放行, 算法
	 * 的 CV(fv-20mV 进入)/taper/截止永远跑不到。会话收尾归算法
	 * 自身(CV 的 iterm 3 拍/请求压到 iterm), 截止后的会话锁也在
	 * 算法里(done_latch, 拔线才清), 引擎不再参与终止判定 */
	if (want && !hm_chg_engine_main_chg_suspended(chip) &&
			s->cms.vbat_cell_mv + HM_ENG_FCHG_VBAT_HEADROOM_MV >=
				s->cms.fv_mv)
		want = false;

	if (want == chip->fchg_enable)
		return;

	hm_info("fchg gate: %d -> %d (online=%d type=%d tbat=%d tboard=%d cell=%dmV fv=%dmV ffc=%d tbatlim=%d tboardlim=%d)\n",
			chip->fchg_enable, want, s->usb.usb_online,
			s->usb.chg_type, s->bat.tbat, s->usb.tboard, s->cms.vbat_cell_mv,
			s->cms.fv_mv, s->cms.ichg_ffc_ma, s->cms.ichg_tbat_ma,
			s->cms.ichg_tboard_ma);
	chip->fchg_enable = want;
}

/* ---- ④ 执行 ----
 * 在位专属动作(exec): 快充算法节拍(每拍, 见 check_fchg)。
 *
 * 快充算法是独立模块(psy "fchg_algo_psy"), 与 cms 一样走"引擎同步
 * 调用一拍"的模型: 引擎③算出放行位, 这里带 ctx 指针 SET 过去, 算法
 * 的 SET case 同步跑完一拍状态机(进泵/闭环/降流/退出)。跨模块不引
 * 符号, 与框架其它模块的通信方式一致。
 *
 * 节拍(FCHG_STEP)每拍一发(check_fchg): 门评估先行, 载荷必为本拍
 * 新值; 拔线/门收回的 disable 节拍驱动算法有序退出(也是算法清理
 * 的唯一时钟), IDLE 态的 enable=false 节拍是无害空转。
 *
 * 关机看护(KPOC 拔线限时关机 + 低电硬底兜底)已移驻 cms: 判定归
 * 策略层, 且硬底判据(vbat_cell)本就产自 cms 的查询填充。本引擎为
 * 看护供两样东西——②查询每拍必调(含离线慢轮, 看护的节拍源), 以及
 * USB_STATUS_CHANGED 沿踢循环(KPOC 拔出不等 10s 慢轮)。
 * 职责来源: 原 mtk_charger kpoc_power_off_check 移交——MTK 充电框架
 * 已退场, 本框架是 KPOC 下唯一拔线关机责任者; MTK 侧残余的同类路径
 * (chrdet/mt6357-charger-type)均未随当前 config 编译, 无需屏蔽。
 * 落地清单(按优先级):
 * 1. ichg/fv/icl 等仲裁结果的投票落地(经 hm-charger 的 votable);
 * 2. PPS 直充会话(pps_demo.c 骨架: 请求对→PROTOCOL_SELECT→逐 tick 调节);
 * 3. dynamic CV 桥接(MTK 电池算法复用): 满充阶段周期写 MTK 电池 psy
 *    "mtk_battery" 的 POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE(mV)——
 *    其 set 口转发 MANAGER_DYNAMIC_CV, 用户态算法按老化状态回算动态
 *    CV 后应答(FG_KERNEL_CMD_GET_DYNAMIC_CV), 引擎把回算值落 fv
 *    votable, 取代固定 FV(电池健康特性: 老化电池降压满充)
 * 4. ~~KPOC 低电看护~~ soc 耗尽分支已由低电硬底看护接管
 *    (hm_cms_batt_floor, 两种 bootmode 常跑): 电池侧 shutdown
 *    cond 在 KPOC 被门控(mtk_battery_interface now_is_kpoc), 本看护
 *    即其替身; KPOC 满充且拔线 → 拔线路径已覆盖, 拔线即关 */

/* 快充算法步进: 把本轮 ctx 与放行位交给算法模块, 同步跑一拍.
 * 算法模块未注册(未编译/未 probe)时静默跳过: 快充当拍不工作,
 * 框架其余部分不受影响. SET 的返回值只做留痕——算法内部有自己的
 * 故障退出流程, 引擎不在这里替它做决定 */
static void hm_chg_engine_fchg_tick(struct hm_chg_engine_chip *chip)
{
	struct hm_fchg_step step = {
		.ctx = &chip->ctx,
		.enable = chip->fchg_enable,
		/* 会话协议: 引擎选定(策略归引擎)。缺省 PPS 与过渡桥
		 * (chg_type 推导 fast_cap) 对齐; 多协议检测落地后改为
		 * 按 fast_cap ∩ 产品偏好选, 值域 = enum hm_chg_proto */
		.proto = HM_CHG_PROTO_PPS,
	};
	union power_supply_propval val = {
		.strval = (const char *)&step,
	};
	int rc;

	if (hm_psy_get_by_name(&chip->fchg_psy, HM_PSY_FCHG_ALGO))
		return;		/* 算法模块未起: 每 tick 重试 */

	rc = HM_PSY_SET_PROP(chip->fchg_psy,
			HM_POWER_SUPPLY_PROP_FCHG_STEP, &val);
	if (rc && rc != -EINVAL)
		hm_dbg("fchg step fail: %d\n", rc);
}

/* ---- 快充治理一步: 门评估 + 算法节拍(每拍成对, 故合一) ----
 * 先评估放行门(在线判门/离线判关, 门沿留痕), 再发节拍——载荷
 * 必为本拍新值。IDLE 算法吃 enable=false 节拍是无害空转, 拔线沿
 * 的 disable 节拍是算法清理(停泵/撤挂起票/回 IDLE)的唯一时钟。
 * PPS 会话进出全由算法在节拍里自治, 引擎不点菜 */
static void hm_chg_engine_check_fchg(struct hm_chg_engine_chip *chip)
{
	hm_chg_engine_check_fchg_condition(chip);
	hm_chg_engine_fchg_tick(chip);
}

/* ---- ②b 输入协议治理(拍平形态: 两个域函数, loop 平铺调用) ----
 * 优先级 fchg(PPS) > HVDCP > 5V, 决策收在本引擎(2026-12 收拢,
 * hm-charger 只留执行机构 chg_protocol_select + 检测期内物理必要
 * 的轨切换):
 *   PPS   归快充算法自治(check_fchg 每拍评估放行门 + 喂节拍, 算法
 *         自己经 PROTOCOL_SELECT 进出, 引擎不点菜);
 *   HVDCP 归 check_hvdcp(条件 + 升降档; 策略条件留空待补, 拖尾
 *         回落暂移除见文件头);
 *   5V    缺省档无需治理(不在前两档上就在 5V 上)。
 * select 含 ~2s 阻塞握手, 失败一律置 stay_5v 终态防每拍重试把
 * 引擎节拍拖死; 拔线复位。 */
/* ---- 普充软件截止/重充(非快充路径的满充管理) ----
 * 软件截止判据(连续 HM_ENG_TERM_HITS 拍): vbat_cell ≥ fv-50mV 且
 * 实测 ibat ≤ iterm(cms 填充); 或硬件截止沿: 主充 CHG_STAT==EOC
 * (hm_chg_engine_hw_full 直读主充, 每 tick 轮询可见——EOC 对 1s
 * 延迟不敏感, 不为它单开事件), 同样过防抖。两路统一走本状态机,
 * 顺带消掉芯片原生 EOC↔auto-recharge 的 FULL↔CHARGING 状态抖动。
 * 截止动作(次序即依赖):
 *   1. chg_disable 投票(关 CE)——芯片原生 auto-recharge 一并被禁,
 *      重充从此归软件;
 *   2. 写 battery psy FULL_LATCH(status 覆盖报 FULL)——CE 关闭后
 *      芯片只报 NOT_CHARGING, 不覆盖的话用户态看到"插着却不充"
 *      而非满电。
 * 重充判据: vbat_cell ≤ fv-150mV 连续 HM_ENG_RECHG_HITS 拍(滤重载
 * 瞬态) → 撤 latch 撤票。拔线: 撤票清 latch + 计数复位——票不清
 * 的话重插不充电(hm-charger 的插拔复位不含 chg_disable 域)。
 * 快充会话中跳过(chg_suspend 生效值即主充挂起事实, 见
 * main_chg_suspended——放行位会误饿死算法故障退出后的接管); 普充判断用
 * iterm>0 做门(cms 未起/无意见时不做软件截止, 硬件沿仍可达)。 */
static void hm_chg_engine_term_vote(struct hm_chg_engine_chip *chip, bool en)
{
	hm_vot_vote(HM_VOT_CHG_DISABLE, HM_VOTER_ENG_TERM, en, 0);
}

static void hm_chg_engine_term_latch(struct hm_chg_engine_chip *chip, bool en)
{
	if (hm_psy_get_by_name(&chip->bat_psy, HM_PSY_BATTERY))
		return;

	hm_psy_write_int(chip->bat_psy,
			HM_POWER_SUPPLY_PROP_FULL_LATCH, en);
}

/* 硬件截止沿: 直读主充 CHG_STAT。不能用 ctx.chg_status——那是
 * battery psy 过滤链(fixup/hold/full_latch)的输出: full_latch 会把
 * 我们自己写的 FULL 回灌成"硬件真满"(自反馈), hold 窗也会残留
 * 瞬态前的 FULL; 硬件判据必须取芯片原始视图 */
static bool hm_chg_engine_hw_full(struct hm_chg_engine_chip *chip)
{
	int v;

	if (hm_psy_get_by_name(&chip->primary_psy, HM_PSY_PRIMARY_CHG))
		return false;			/* 主充不可达: 本拍无硬件沿 */

	if (hm_psy_read_int(chip->primary_psy,
				HM_POWER_SUPPLY_PROP_CHG_STATUS, &v))
		return false;

	return v == POWER_SUPPLY_STATUS_FULL;
}

/* ---- cms 温区限流统一落地 ichg votable ----
 * cms 三路限流(FFC/tbat/tboard)经 ctx 交接, 在此投到 ichg votable。
 * 用独立 smart_chg 名(不用 DEFAULT_VOTER): 与 det_start 投的 DT 值
 * 各占各的 client 槽位, VOTE_MIN 取小——有意见时 cms 温区值生效,
 * 无意见(非正常开机/未起)时撤票回 DT 缺省:
 *   普充: votable 回调 → 主充 CHARGE_CURRENT_MA(自动生效)
 *   快充: fchg_algo pick_ichg 读生效值 → THERMAL/WATER 等票自动
 *         约束直充(此前只在普充生效) */
static void hm_chg_engine_chg_ichg_landing(struct hm_chg_engine_chip *chip)
{
	struct hm_chg_ctx *s = &chip->ctx;
	int ceiling;

	if (!s->usb.usb_online) {
		hm_vot_vote(HM_VOT_ICHG, HM_VOTER_ENG_SMART, false, 0);
		return;			/* 拔线: 撤票, 重插由 det_start 重建 */
	}

	/* 非正常开机: cms 三限流被模式门清 0(无意见), 投安全普充值兜底
	 * 而不是撤票——DT(DEFAULT 票)已是"电池最大电流"上限, 撤票会把
	 * 普充推到硬件上限(3780mA), 非正常开机(KPOC 关机充电)应温和 */
	if (s->cms.ichg_ffc_ma <= 0) {
		hm_vot_vote(HM_VOT_ICHG, HM_VOTER_ENG_SMART, true,
				HM_ENG_SAFE_ICHG_MA);
		return;
	}

	ceiling = min(min(s->cms.ichg_ffc_ma, s->cms.ichg_tbat_ma),
			s->cms.ichg_tboard_ma);
	if (ceiling <= 0) {
		hm_vot_vote(HM_VOT_ICHG, HM_VOTER_ENG_SMART, true,
				HM_ENG_SAFE_ICHG_MA);
		return;
	}

	hm_vot_vote(HM_VOT_ICHG, HM_VOTER_ENG_SMART, true, ceiling);
}

/* ---- 满充参数落地 fv/iterm votable ----
 * ctx->cms.fv_mv/iterm_ma 是唯一截止口径(cms 已按快充/普充场景选定,
 * 见 hm_cms_fill_term_params; FFC 表的 norm_cv/iterm 按温区/cycle
 * 定制, 如高温降压满充 4100mV), 这里每拍回投 votable 下发主充:
 * FV 为 VOTE_MIN(与 hm_chg DT 默认票取小), ITERM 为 VOTE_MAX;
 * 值无效(0=无意见)撤票, 拔线撤票回 DT 值 */
static void hm_chg_engine_chg_fv_iterm_landing(struct hm_chg_engine_chip *chip)
{
	struct hm_chg_ctx *s = &chip->ctx;

	if (!s->usb.usb_online) {
		hm_vot_vote(HM_VOT_FV, HM_VOTER_ENG_SMART, false, 0);
		hm_vot_vote(HM_VOT_ITERM, HM_VOTER_ENG_SMART, false, 0);
		return;
	}

	hm_vot_vote(HM_VOT_FV, HM_VOTER_ENG_SMART,
			s->cms.fv_mv > 0, s->cms.fv_mv);
	hm_vot_vote(HM_VOT_ITERM, HM_VOTER_ENG_SMART,
			s->cms.iterm_ma > 0, s->cms.iterm_ma);
}

static void hm_chg_engine_normal_chg_term(struct hm_chg_engine_chip *chip)
{
	struct hm_chg_ctx *s = &chip->ctx;
	bool sw_term, hw_term, rechg;

	if (!s->usb.usb_online) {
		/* 会话结束: 撤票清 latch(重插可充) + 计数复位 */
		chip->term_hits = 0;
		chip->rechg_hits = 0;
		if (chip->full_latched) {
			chip->full_latched = false;
			hm_chg_engine_term_latch(chip, false);
			hm_chg_engine_term_vote(chip, false);
		}
		return;
	}

	if (hm_chg_engine_main_chg_suspended(chip))
		return;		/* 主充被挂起(直充/OTG): 普充截止不适用 */

	sw_term = s->cms.fv_mv > 0 && s->cms.vbat_cell_mv > 0 && s->cms.iterm_ma > 0 &&
		s->cms.vbat_cell_mv >= s->cms.fv_mv - HM_ENG_TERM_VBAT_MARGIN_MV &&
		s->bat.ibat_ma <= s->cms.iterm_ma;
	hw_term = hm_chg_engine_hw_full(chip);
	rechg = s->cms.fv_mv > 0 && s->cms.vbat_cell_mv > 0 &&
		s->cms.vbat_cell_mv <= s->cms.fv_mv - HM_ENG_RECHG_FALL_MV;

	if (!chip->full_latched) {
		if (!sw_term && !hw_term) {
			chip->term_hits = 0;
			return;
		}
		if (++chip->term_hits < HM_ENG_TERM_HITS)
			return;

		chip->full_latched = true;
		chip->term_hits = 0;
		hm_chg_engine_term_vote(chip, true);
		hm_chg_engine_term_latch(chip, true);
		hm_info("normal chg terminated (sw=%d hw=%d cell=%dmV ibat=%dmA iterm=%dmA)\n",
				sw_term, hw_term, s->cms.vbat_cell_mv,
				s->bat.ibat_ma, s->cms.iterm_ma);
		return;
	}

	/* 截止态: 等重充跌落 */
	if (!rechg) {
		chip->rechg_hits = 0;
		return;
	}
	if (++chip->rechg_hits < HM_ENG_RECHG_HITS)
		return;

	chip->full_latched = false;
	chip->rechg_hits = 0;
	hm_chg_engine_term_latch(chip, false);
	hm_chg_engine_term_vote(chip, false);
	hm_info("normal chg recharge (cell=%dmV fv=%dmV)\n",
			s->cms.vbat_cell_mv, s->cms.fv_mv);
}

/* ---- 协议治理(拍平形态, 2026-12 定稿) ----
 *
 * 决策分两个域, 各一个函数, loop 平铺调用:
 *   快充域 check_fchg —— 门评估 + 算法节拍(见其注释);
 *   QC 域   check_hvdcp —— 条件 + 升降档(本函数)。
 *
 * PPS 是算法领地: 引擎只评估放行门并喂节拍(每拍), 会话的建立/
 * 退出/请求对/泵控制全部由 fchg_algo 自治——账本由算法自己翻,
 * 引擎不代办(外部点菜会和它的退出序列打架)。协议选择的执行
 * 机构始终是 hm-charger 的 chg_protocol_select(psy 写入口)。
 *
 * 5V 是缺省档无需治理: 不在 HVDCP/PPS 上就是在 5V 上, 账本由
 * 检测建立期(det_start)归位 */

/* select 失败的公共处理(仅升档方向): 锁定 5V 防每拍重试(select 含
 * ~2s 阻塞握手); 拔线重插后重来。降档(禁高压弹 5V)失败不走本口
 * ——安全向动作须逐拍重试至成功, 且 banned 本身已拦重升, 锁是
 * 冗余的 */
static void hm_chg_engine_proto_select_fail(
		struct hm_chg_engine_chip *chip, int tier, int rc)
{
	chip->hv_stay_5v = true;
	hm_dbg("proto select %d fail: %d\n", tier, rc);
}

/* HVDCP 治理: 拔线复位 → 禁高压降档 → 条件过则确保在 9V 轨。
 * 条件只留事实前提(QC 头/高压未禁/select 失败锁——后两者是安全
 * 与执行可靠性, 非策略); 策略条件留空待补: 近满余量(vbat_cell
 * 距 fv, 原 HEADROOM 200mV 门)/温控/SOC, 增补点在 hvdcp_ok 一行 */
static void hm_chg_engine_check_hvdcp(struct hm_chg_engine_chip *chip)
{
	struct hm_chg_ctx *s = &chip->ctx;
	int rc;

	/* 拔线: 失败锁解界(det_stop 已把账本归 5V), 重插可重试 */
	if (!s->usb.usb_online) {
		chip->hv_stay_5v = false;
		return;
	}

	/* 禁高压(KPOC+进水)且实际挂在 9V 轨: 降档。判据看实测轨而非
	 * 仅账本——进水沿可能落在 QC 扫描进行中: 轨已被检测抬上 9V
	 * 而账本还是 5V(det_start 归零, engine 首拍的升档又被 banned
	 * 拦), 只查账本会把"9V 轨 + 进水"永久卡住(原 confirm 收尾的
	 * 无条件 select(5V) 兜底随收尾点菜移除, 本处承接)。
	 * 失败只留痕, 逐拍重试至成功(安全向动作, 不锁不弃); 重升由
	 * hvdcp_ok 的 !hv_banned 拦, 无需 stay_5v 参与 */
	if (s->usb.chg_type == HM_POWER_SUPPLY_TYPE_USB_HVDCP && s->usb.hv_banned &&
			(s->usb.sel_proto == HM_CHG_PROTO_HVDCP ||
			 s->usb.vbus_mv >= HM_ENG_HVDCP_RAIL_MV)) {
		rc = hm_psy_write_int(chip->usb_psy,
				HM_POWER_SUPPLY_PROP_PROTOCOL_SELECT,
				HM_CHG_PROTO_5V);
		if (rc)
			hm_dbg("hv banned demote fail: %d, retry\n", rc);
		else
			hm_info("proto gov -> 5v (hv banned)\n");
		return;
	}

	if (s->usb.chg_type != HM_POWER_SUPPLY_TYPE_USB_HVDCP ||
			s->usb.hv_banned || chip->hv_stay_5v)
		return;				/* 非 QC 头/禁高压/失败锁 */

	if (s->usb.sel_proto == HM_CHG_PROTO_HVDCP)
		return;				/* 已在轨: 持有 */

	if (hm_psy_get_by_name(&chip->usb_psy, HM_PSY_USB))
		return;

	rc = hm_psy_write_int(chip->usb_psy,
			HM_POWER_SUPPLY_PROP_PROTOCOL_SELECT,
			HM_CHG_PROTO_HVDCP);
	if (rc) {
		hm_chg_engine_proto_select_fail(chip, HM_CHG_PROTO_HVDCP, rc);
		return;
	}
	/* 已知留边: 入场失败且 QC 扫描把轨留在 9V 时, 账本 5V/轨 9V
	 * 的错位保持到重插(原轨对齐逻辑随拍平移除)——按扫描已验证的
	 * ICL 继续充, 物理安全, 仅账本滞后 */
}

/* ---- 轮询周期决策: 快充会话 1s / 普充 5s / 不在位 10s ----
 * 快充会话(PPS 在线/放行门开)1s 快轮: 算法步进/闭环调压/截止判据
 * 的节拍基准; 普充 5s: ichg/fv/iterm 与温区限流都是分钟级慢
 * 变量, 5s 足够, 省功耗与日志量(软件截止判据最坏慢 4s, 硬件 EOC
 * 不受影响); 不在位 10s 慢轮只做感知兜底。
 * 必须在 loop 尾用本拍刷新后的状态调用(usb/type 来自 collect,
 * fchg_enable 来自本拍 check_fchg 评估)——放在 collect 之前会让插入
 * 踢的那拍按旧状态排 10s 慢轮, 快速响应被吞一拍; 插拔/类型沿
 * 事件(evt_notify)会 mod_delayed_work(0) 立即踢轮, 慢轮不拖慢
 * 充电检测与快充进场 */
static unsigned int hm_chg_engine_loop_period(struct hm_chg_engine_chip *chip)
{
	if (!chip->ctx.usb_online)
		return HM_ENG_PERIOD_ABSENT_MS;

	if (chip->fchg_enable || hm_fast_cap_any(&chip->ctx.fast_cap))
		return HM_ENG_PERIOD_FAST_MS;

	return HM_ENG_PERIOD_CHG_MS;
}

/* ---- 主循环(常跑): 在位跑完整四阶段快轮; 不在位慢轮(感知 + 查询) ---- */
static void hm_chg_engine_loop(struct work_struct *ws)
{
	struct hm_chg_engine_chip *chip = container_of(to_delayed_work(ws),
			struct hm_chg_engine_chip, loop_work);

	/*collect data*/
	hm_chg_engine_collect(chip);

	/*query data from cms*/
	hm_chg_engine_poll_cms(chip);

	/* cms 温区限流统一落地(普充 votable 生效 + 快充算法读) */
	hm_chg_engine_chg_ichg_landing(chip);

	/* FFC 满充参数落地(fv/iterm votable, 主充实际生效) */
	hm_chg_engine_chg_fv_iterm_landing(chip);

	/*普充截止/重充(全类型含 DCP/SDP, 自带离线复位与挂起门)*/
	hm_chg_engine_normal_chg_term(chip);

	/* 快充治理: 门评估 + 算法节拍(PPS 域, 算法自治进出) */
	hm_chg_engine_check_fchg(chip);

	/* 协议治理(QC 域: 条件 + 升降档; 5V 缺省无需治理) */
	hm_chg_engine_check_hvdcp(chip);

	queue_delayed_work(chip->wq, &chip->loop_work,
			msecs_to_jiffies(hm_chg_engine_loop_period(chip)));
}

static int hm_chg_engine_evt_notify(struct notifier_block *nb,
		unsigned long event, void *data)
{
	struct hm_chg_engine_chip *chip = container_of(nb,
			struct hm_chg_engine_chip, nb);

	switch (event) {
		case HM_EVT_PWR_USB_STATUS_CHANGED:
		case HM_EVT_PWR_CHG_TYPE_CHANGED:
		/* 进水沿翻 HV_BANNED(协议仲裁前提): 立即踢拍免等普充 5s
		 * 慢轮——高压弹轨时效靠这里, 等效原 wd_work 即时 select
		 * (回调只踢 work, 符合总线纪律) */
		case HM_EVT_TCPC_WD_STATUS:
		/* 泵故障沿(cp 驱动 reconcile 发布): 立即踢拍, fchg 安全
		 * 门的软件反应从最坏一个周期拍(快充 1s)压到事件级——
		 * 保护硬件自治在先, 这里是善后时效; 回调只踢 work
		 * (总线纪律) */
		case HM_EVT_CP_FAULT:
			mod_delayed_work(chip->wq, &chip->loop_work, 0);
			break;
		default:
			break;
	}

	return NOTIFY_OK;
}

static int hm_chg_engine_probe(struct platform_device *pdev)
{
	struct hm_chg_engine_chip *chip;

	hm_info("probe enter\n");

	chip = devm_kzalloc(&pdev->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;
	chip->dev = &pdev->dev;

	/* 专属工作队列: 单实例串行, 不占 system_wq */
	chip->wq = alloc_workqueue("hm_chg_engine", WQ_UNBOUND, 1);
	if (!chip->wq)
		return -ENOMEM;

	INIT_DELAYED_WORK(&chip->loop_work, hm_chg_engine_loop);
	chip->nb.notifier_call = hm_chg_engine_evt_notify;
	hm_event_register_notifier(&chip->nb);

	platform_set_drvdata(pdev, chip);

	/* 驱动起来直接开跑(常驻循环, 在位/离线自动调速) */
	queue_delayed_work(chip->wq, &chip->loop_work, 0);
	hm_info("probe ok\n");
	return 0;
}

static int hm_chg_engine_remove(struct platform_device *pdev)
{
	struct hm_chg_engine_chip *chip = platform_get_drvdata(pdev);

	/* 先摘通知链再收 work: 反过来的话, 在 cancel 返回后、unregister
	 * 返回前仍可能有事件回调把 loop_work 重新排上, 之后
	 * destroy_workqueue() 面对的是一条仍 pending 的延时 work,
	 * 定时器到期会在已销毁的队列上入队(UAF)。blocking notifier
	 * unregister 内部同步等待在跑的回调, 返回即无新事件 */
	hm_event_unregister_notifier(&chip->nb);
	cancel_delayed_work_sync(&chip->loop_work);
	destroy_workqueue(chip->wq);
	return 0;
}

static const struct of_device_id hm_chg_engine_of_match[] = {
	{ .compatible = "hm,chg-engine", },
	{ },
};
MODULE_DEVICE_TABLE(of, hm_chg_engine_of_match);

static struct platform_driver hm_chg_engine_driver = {
	.driver = {
		.name = "hm-chg-engine",
		.of_match_table = hm_chg_engine_of_match,
	},
	.probe = hm_chg_engine_probe,
	.remove = hm_chg_engine_remove,
};

module_platform_driver(hm_chg_engine_driver);
MODULE_AUTHOR("ranxuefeng2022");
MODULE_DESCRIPTION("HM charging engine (sense-query-calc-execute loop)");
MODULE_LICENSE("GPL");
