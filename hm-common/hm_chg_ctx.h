/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2026 ranxuefeng2022
 *
 * hm_chg_ctx.h - 引擎/cms/fchg 三方的数据契约域
 *
 * 本头是 hm_psy.h 按域拆分出的"引擎上下文域": struct hm_chg_ctx
 * (Blackboard, 测量段/参数段分属不同写者)与 hm_fchg_step 载荷。
 * 只被引擎(hm-chg-engine)/cms/fchg_algo 三个模块消费, 加字段只
 * 重编这三方。模块代码照常 include hm_psy.h(伞形)。
 */
#ifndef __HM_CHG_CTX_H__
#define __HM_CHG_CTX_H__

/* 宿主单测门(tests/): 契约域头两端可编译——内核侧 types.h,
 * 宿主侧 stdint/stdbool(本头只消费标量, 无内核类型) */
#ifdef __KERNEL__
#include <linux/types.h>
#else
#include <stdbool.h>
#include <stdint.h>
typedef uint32_t u32;
#endif

/* 快充直充能力: 每协议一个 bool, 直接读不用解码 */
struct hm_fast_cap {
	bool	pps;
	bool	pe;
	bool	ufcs;
	bool	scp;
};

/* 任一能力在身(引擎快充门/快轮判据用) */
static inline bool hm_fast_cap_any(const struct hm_fast_cap *c)
{
	return c->pps || c->pe || c->ufcs || c->scp;
}

/*
 * 充电引擎上下文(贯穿引擎四阶段的共享数据载体, 引擎持有):
 *   测量段   —— 引擎①感知写入(usb/battery psy 采集);
 *   参数结果段 —— 引擎②查询(GET cms_psy 的 CTX_PTR, 携带 ctx 指针)
 *              时由 cms 的 GET case 同步填充。
 * 引擎与 cms 双方内建, 指针终身有效, 经由 cms_psy 的
 * HM_POWER_SUPPLY_PROP_CTX_PTR 写口交接(指针走 strval 成员,
 * 64 位安全)。命名带单位: 电压 _mv / 电流 _ma / 温度 0.1°C。
 * 字段按数据源嵌套分组(usb/bat/cms 匿名子结构): 归属从注释
 * 约定升级为语法事实, 访问形如 ctx->usb.vbus_mv / ctx->cms.fv_mv;
 * meas_ms 归 bat(它是电池侧读链的新鲜度锚, 旧版误放 usb 段)。
 */
struct hm_chg_ctx {
	/* ===== 测量段: usb psy(输入侧, 引擎①感知写入) ===== */
	struct {
	int									vbus_mv;	/* 实时输入电压(VOLTAGE_NOW) */
	int									ibus_ma;	/* 实时输入电流(CURRENT_NOW; hub 按电流路径选源: PPS 自报 > 泵 ADC(双泵板逐泵求和) > 主充 ADC) */
	int									adapter_vbus_mv; /* 充电头端实时 vbus(ADAPTER_VBUS_MV 实时拉取), 0=未在 PPS/无数据 */
	int									cp_vbus_mv;	/* 快充 IC(泵)输入 vbus(CP_VBUS_MV), 直充链路观测;
					 * 泵未就绪/读失败保持旧值 */
	int									chg_type;	/* 输入类型(CHG_TYPE), enum hm_power_supply_type */
	int									sel_proto;	/* 当前生效协议(PROTOCOL_NOW), enum hm_chg_proto:
				 * 检测能力(chg_type)与实际在轨(sel_proto)是两个维度——
				 * PPS 头可跑 5V(未进直充), HVDCP 头会在 9V/5V 间切换 */
	struct hm_fast_cap			fast_cap;
	int									hv_banned;	/* 高压快充被禁(HV_BANNED): KPOC+进水, 协议仲裁的
				 * HVDCP 档前提; 沿经 WD 事件踢拍, 时效同旧 wd_work */
	bool									usb_online;	/* 在位(ONLINE) */
	int									tboard;		/* 主板温度(TBOARD_DC), 0.1°C, 未接入保持旧值 */
	} usb;

	/* ===== 测量段: battery psy(电池侧, 引擎①感知写入) ===== */
	struct {
	int								vbat_mv;	/* 电池电压(VOLTAGE_NOW), +充电 -放电语义同 psy */
	int								ibat_ma;	/* 电池电流(CURRENT_NOW) */
	int								batt_r_mohm;	/* 电池回路总阻抗(BATT_R_MOHM), mΩ; cms 电压补偿
					 * 与 fchg IR 前馈共用的唯一口径, 读失败保持旧值 */
	int								tbat;		/* 电池温度(TEMP), 0.1°C */
	int								soc;		/* 原始电量(RAW_SOC), % */
	int								ui_soc;		/* 显示电量(CAPACITY), % */
	bool								screen_on;	/* 屏幕亮/灭(battery psy SCREEN_ON 透传;
					 * 缺省 true=亮屏保守, 见属性注释) */
	int								chg_limit_soc;	/* 电量上限百分比(battery psy 的
					 * CHARGE_CONTROL_LIMIT 透传; 0=未
					 * 启用)。执行: cms 的 smart_chg 投
					 * chg_disable + 引擎快充门同判据关 */
	int								bat_cycle;	/* 循环次数(CYCLE_COUNT) */
	int								bat_id;		/* 电池 ID(BAT_ID) */
	int								series_cells;	/* 串联电芯数(静态方案属性, battery psy
							 * 透传): 1=单电芯 2=串联双电芯(2S)——
							 * vbat 为堆叠电压, 消费方(fchg)据此
							 * 换算电压语义 */
	int								chg_status;	/* 充电状态(STATUS), POWER_SUPPLY_STATUS_* */
	unsigned long					meas_ms;	/* 电池侧采集成功时刻(jiffies 毫秒域,
					 * 引擎仅在 battery psy 读链成功时刷新;
					 * 消费方(fchg)以此为新鲜度判据——冻结的
					 * vbat 会让 CV 永不触发, 陈旧即退场 */
	} bat;

	/* ===== 参数结果段(cms 查询填充, 引擎②GET 时同步写入);
	 * ichg_* 限流字段的公共语义: 0 = 无意见(该维不限制, 消费方
	 * 取 min 时忽略此维)——cms 非正常开机的门控态即清 0, 见
	 * hm_cms_smart_chg ===== */
	struct {
	int						ichg_ffc_ma;	/* FFC 阶梯电流(tbat/vbat 查表) */
	int						ichg_tbat_ma;	/* 电池温度限制电流 */
	int						ichg_tboard_ma;	/* 主板温度限制电流 */
	bool					tbat_chg_prohibit;	/* tbat 实测温查普充表落在
						 * 0 区/表外 = 禁充(与开机
						 * 模式无关, temp_guard 投
						 * chg_disable 用) */
	bool					tboard_chg_prohibit;	/* 同上, 主板温度 */
	int						vbat_cell_mv;	/* 电池本体电压估计(阻抗补偿): vbat_mv − ibat_ma×R/1000;
					 * R 为回路总阻抗, 唯一口径 battery psy 的
					 * BATT_R_MOHM(DT hm,batt-r-mohm); ibat_ma 带
					 * (+充/−放)号, 公式充放两向自洽; mV */
	int						iterm_ma;	/* 截止电流: 唯一口径——cms 按场景选定
			 * (快充会话=FFC 表末步/普充=全局仲裁), 引擎
			 * 每拍回投 ITERM votable 下发主充 */
	int						fv_mv;	/* 截止电压: 同上(FV votable 下发主充) */
	int						ffc_fv_mv;	/* FFC 表末步截止电压(mV): fill_term
				 * 快充场景选用; 0 = 无表数据 */
	int						ffc_iterm_ma;	/* FFC 表末步截止电流(mA):
				 * 0 = 无表数据/沿用全局 */
	int						ffc_fault_cv_mv;	/* FFC 防呆截止电压(mV): vbat 超过此值
						 * 仍在充 = 异常(cms abnormal_check 用);
						 * 0 = 无 FFC 数据(不判) */
	int						ffc_fault_iterm_ma;	/* FFC 防呆截止电流(mA): ibat 低于此值
						 * 但不在最后一步 = 异常;
						 * 0 = 无 FFC 数据(不判) */
	int						norm_cv_mv;	/* 普通充电截止电压(mV, FFC 表第 6 列):
				 * 非 FFC 路径的 FV(如高温降压满充);
				 * 0 = 无 FFC 数据(沿用全局 fv votable) */
	} cms;
};

/*
 * 电池电压(IR 补偿后)的统一取数口径: cms 算的 vbat_cell_mv 优先,
 * 未算出(0, R 未标定或 cms 未跑)时回退端子电压 vbat_mv。
 * 串联双电芯(2S)约定: vbat_mv 即堆叠电压(两颗电芯串联的端子
 * 实测), vbat_cell_mv/fv_mv/R 均按堆叠口径标定——全程不乘除
 * 电芯数, 单电芯公式原样适用。
 * 策略层(CV 进入/SOC 拐点/低电硬底)统一走本口径; 保护判据(OVP/
 * FFC 防呆/端子硬顶)仍用原始 vbat_mv——保护必须看实测, 不能看
 * 模型估计值。
 */
static inline int hm_ctx_vbat_cell(const struct hm_chg_ctx *ctx)
{
	return ctx->cms.vbat_cell_mv > 0 ?
		ctx->cms.vbat_cell_mv : ctx->bat.vbat_mv;
}


/*
 * 快充算法步进载荷(hm_chg_engine -> fchg_algo_psy, 每拍一写)
 *
 * 引擎在③计算阶段用本轮 ctx(测量段+参数结果段)判定"是否允许快充",
 * ④执行阶段 SET fchg_algo_psy 的 HM_POWER_SUPPLY_PROP_FCHG_STEP,
 * strval 携带本结构指针; 算法模块在该 SET 的 case 里同步跑一拍状态
 * 机(与 cms 的 CTX_PTR 同款: 单线程、无并发、无自有工作队列)。
 *
 * enable 语义:
 *   true  —— 引擎放行: 算法可进入快充/继续闭环;
 *   false —— 引擎收回放行(拔线/cms 参数门控/到达 CV 点等): 算法
 *            按状态机有序退出(停泵 -> 弹回 5V -> 解挂主充), 不会
 *            在下一个 tick 被硬拉回 IDLE。
 * ctx 指向引擎内建上下文, 终身有效; 算法只读不写。
 */
struct hm_fchg_step {
	const struct hm_chg_ctx	*ctx;
	bool			enable;
	int			proto;	/* 会话协议(enum hm_chg_proto 值):
				 * 引擎选定(协议选择是策略, 归引擎; 当前
				 * 缺省 PPS, 多协议检测落地后按 fast_cap/
				 * 产品偏好选)。快充核据此绑定会话, 会话
				 * 中途变更触发有序退场后按新协议重开 */
};

#endif /* __HM_CHG_CTX_H__ */
