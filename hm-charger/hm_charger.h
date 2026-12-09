/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2026 ranxuefeng2022
 *
 * hm_charger.h - hm-charger 模块的内部接缝(四编译单元共享)
 *
 * 模块按职责拆四个 .c(同一 hm_charger.ko, 见本目录 Makefile):
 *   hm_charger_hub.c     中心枢纽: usb psy / votable 属主 / 在位防抖 /
 *                        事件订阅 / extcon-uevent 出口 / probe-remove
 *   hm_charger_detect.c  检测管线(BC12→功率扫描→QC 探测)与协议选择
 *   hm_charger_meas.c    测量源封装(vbus/tboard/头端 vbus/ibus 四族)
 *   hm_charger_otg.c     OTG 供电会话(让路/恢复/假插入门禁)
 *
 * 本头只放跨文件共享物: chip 结构、检测状态机枚举、共享常量、
 * 跨文件函数声明。对外契约不变: 仍然只有 psy 属性(hm_psy.h) +
 * votable(voter.h) + 事件(hm_event.h)——模块外无人 include 本头,
 * 拆分对框架其余部分零可见(纯编译单元重组, 非 API 变更)。
 */
#ifndef __HM_CHARGER_H__
#define __HM_CHARGER_H__

#include <linux/completion.h>
#include <linux/device.h>
#include <linux/extcon.h>
#include <linux/iio/consumer.h>
#include <linux/input.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/workqueue.h>

#include "hm_psy.h"

/* ---- 检测/扫描共享参数(hub 的 DT 解析与 detect 的管线共用) ---- */
#define DET_POLL_MS		100	/* 检测轮询间隔 */
#define BC12_RETRY_MAX		6	/* BC1.2 结果无效时的主动重做上限 */
#define PWR_DET_START_MA	200	/* 首档, 同时是安全下限 */
#define PWR_DET_STEP_SETTLE_DFLT_MS	200
#define PWR_DET_STEP_SETTLE_MIN_MS	50
#define PWR_DET_CAP_CDP_MA	1500	/* 按类型的扫描上限 */
#define PWR_DET_CAP_DCP_MA	2000
#define PWR_DET_CAP_HVDCP_MA	1300	/* QC(HVDCP 9V) 模式扫描/ICL 上限:
					 * 独立于 DCP 的 5V 上限, 项目默认
					 * 1.3A(适配器能力/热保守)。hub 的
					 * DT clamp 也要用(起点必须 ≤ 扫描
					 * 上限, 否则循环零执行塌 200 地板),
					 * 故住中央头(曾就近借 CAP_DCP 借错) */
#define PWR_DET_VINDPM_HEADROOM_MV	300	/* buck 变换余量 */
#define PWR_DET_VINDPM_MIN_MV	4500	/* 5V 相位布防下限: vbat+300 低电量时
						 * 低到 ~3.9V, 适配器 sag 到 4.3V 也
						 * 够不着折返, 档位虚过 */
#define PWR_DET_QC_VINDPM_DFLT_MV	7000	/* QC 相位(9V 轨)布防缺省 */
#define PWR_DET_QC_VINDPM_MAX_MV	8500	/* 布防上限: 留线损与规格容差 */
#define PWR_DET_STEP_MA		100	/* 扫描步进 */
#define PWR_DET_START_DFLT_MA	500	/* 各类型 DT 缺省起点 */

/* 输入侧 VBUS 测量源(DT vbus-source 选择):
 *   PRIMARY - 主充 VBUS ADC 读透(缺省, 原行为)
 *   AUXADC  - PMIC auxadc VCDT 通道(IIO "pmic_vbus"): 独立于充电 IC,
 *             充电 IC 挂掉/HIZ 场景仍可读; 不可达自动回退 primary */
enum chg_vbus_src {
	CHG_VBUS_PRIMARY,
	CHG_VBUS_AUXADC,
};

/* 充电检测状态机(hm_charger_detect.c; 迁移唯一应用点见
 * chg_det_set_state)。DET_KEEP 是 handler 返回值哨兵, 不入 det_st */
enum chg_det_st {
	DET_IDLE,		/* 无适配器 */
	DET_BC12,		/* BC1.2 D+/D- 检测中 */
	DET_PWR,		/* 5V 功率扫描 (BC12 后) */
	DET_HVDCP,		/* QC 探测 (5V 扫描后, 仅 DCP) */
	DET_PWR_QC,		/* QC 模式功率扫描 (探测命中) */
	DET_DONE,		/* 收尾, chg_type/能力值有效 */

	DET_KEEP = -1,		/* handler 哨兵: 本轮不迁移 */
};

struct chg_chip {
	struct device		*dev;

	struct mutex		lock;
	bool			usb_present;

	/* OTG 供电会话: 主充驱动在 BOOST_EN 前后同步通知(见
	 * chg_otg_session_set), 期间持有 HM_VOTER_OTG 关充电+撤挂起;
	 * VBUS 本体由 tcpc/extcon 原生链开关, 本框架不使能。
	 * 同时是 VBUS 采样门禁: 置位期间本机是源角色, 采样到的
	 * "VBUS 在位"是自己的 boost 输出, 压制假插入检测
	 * (见 chg_vbus_irq_cb) */
	bool			otg_active;

	/* tcpc 进水检测状态(hm_mtk_tcpc WD 事件沿维护, 见 chg_tcpc_wd_cb):
	 * 任意模式下压 ICL/ichg; KPOC 下另禁高压协议(chg_hv_banned) */
	bool			water_detected;
	struct delayed_work	wd_work;	/* 进水重活(投票/协议切换), 事件回调踢 */
	struct work_struct	rst_work;	/* CHG_RST 重活(全部 votable rerun,
							 * 经回调回写主充 I2C), 事件回调
							 * 踢; 见 chg_chg_rst_work */
	bool			rst_wd_timeout;	/* 回调快照: 复位原因(日志留痕) */

	/* 防抖: usb_present 是确认后的状态, usb_raw 是检测器推入的
	 * 最新采样, 确认窗口到期才提交 */
	struct delayed_work	debounce_work;
	bool			usb_raw;
	/* 拆机标志: remove 早期置位, usb psy set_prop 入口拒收——
	 * 否则注销窗口内检测器仍可推 USB_DETECT/OTG_SESSION, 重新
	 * armed 已 cancel 的 debounce_work, remove 返回后触发已
	 * 释放的 chip */
	bool			dead;
	unsigned int		debounce_online_ms;
	unsigned int		debounce_offline_ms;

	/* 掉线采样立即唤醒正在 settle 的功率扫描 */
	struct completion	sweep_drop;

	struct extcon_dev	*extcon;	/* USB 域通知(SDP/CDP 数据能力), 可选 */
	struct power_supply	*usb_psy;
	struct power_supply	*primary_chg_psy;
	struct power_supply	*bat_psy;
	struct power_supply	*hm_tcpc_psy;	/* 平台胶水 "hm_tcpc", 惰性句柄 */
	struct power_supply	*fc_main_psy;	/* 电荷泵 "fc_main_psy", 惰性句柄 */
	struct power_supply	*fc_slave_psy;	/* 从泵(双泵板), 惰性句柄; 未配
						 * cp2_psy_name 恒 NULL */
	const char		*cp2_psy_name;	/* 从泵 psy 名(DT hm,cp2-psy-name,
						 * 未配 = 单泵板)。同一字符串在
						 * 三个 DT 节点各一份: sc854x 从泵
						 * 节点的 sc854x,charger_name /
						 * fchg 节点的 hm,fchg-cp2-psy-name /
						 * 本节点的 hm,cp2-psy-name——
						 * 改名三处同改, 措辞见
						 * chg_get_adapter_ibus_ma */

	/* PMIC auxadc VCDT 通道(IIO "pmic_vbus"): 独立 VBUS 源,
	 * 源选择/分压换算见 chg_get_vbus_mv 与 DT vbus-* 配置 */
	struct iio_channel	*vbus_chan;
	enum chg_vbus_src	vbus_src;	/* VBUS 源(DT), 缺省主充 */
	unsigned int		vbus_div_r1;	/* 板级分压上阻 kΩ, 缺省 330 */
	unsigned int		vbus_div_r2;	/* 下阻 kΩ, 缺省 39 */

	/* tboard 读数低通状态(见 chg_get_tboard_dc): 结温随负载快变,
	 * 策略层要的是"等效板温" */
	int			tboard_flt_dc;	/* 滤波值, 0.1°C */
	bool			tboard_flt_init;

	struct notifier_block	chg_nb;
	struct notifier_block	restart_nb;	/* 重启通知(安全态兜底) */

	/* 事件总线回调只做快照 + 踢 work: blocking notifier 的读锁下
	 * 不能 cancel_work_sync / 嵌套 publish / 跑长 I2C 握手, 否则
	 * 会和并发注册者的写锁互等死锁(见 chg_evt_notify) */
	struct work_struct	cable_work;	/* 插拔沿 → chg_response_cable_cb */
	bool			cable_usb_online;
	struct work_struct	type_work;	/* PD 迟到沿 → chg_type_confirm */

	/* chg_type_confirm 串行化: det_work(管线收尾)与 type_work(PD
	 * 迟到沿)会并发进来, 读-比较-写 chg_type 的 TOCTOU 必须挡住 */
	struct mutex		type_lock;

	/* 协议切换(chg_protocol_select)串行化: 四个入口——
	 * chg_type_confirm(持 type_lock 而来, 收尾安全缺省)、引擎
	 * proto_gov(psy 直写 PROTOCOL_SELECT)、wd_work(KPOC 进水弹回
	 * 5V)、hm-sysfs force_protocol。det_st==DET_DONE 门不能互斥
	 * (confirm 自己就跑在 DET_DONE 下), 无锁时 sel_protocol/
	 * adapter_max_ICL 票的读-改-写序列会交错: 两次 select 各切
	 * 一半, 账本(协议)与轨(硬件)错位。锁序 type_lock ->
	 * proto_lock(confirm 唯一嵌套路径, 反向不存在); select 含
	 * ~2s 阻塞握手, 排队方等它属预期(不排队才是 bug) */
	struct mutex		proto_lock;

	/* 检测管线的专属工作队列(原跑 system_wq): 管线含 ~1s BC12 /
	 * ~2s QC 握手 / 秒级功率扫描的阻塞段, 占用共享 system_wq
	 * 不体面(engine 专属 wq 同款先例); 单实例串行(WQ_UNBOUND, 1)。
	 * 分配失败降级 system_wq(remove 时判 != system_wq 才销毁) */
	struct workqueue_struct	*det_wq;

	/* 在位唤醒锁(插线期间禁止系统深睡)的独立唤醒源: 不能复用
	 * chip->dev 自带的源(chg_det_work 成对 pm_stay_awake/pm_relax
	 * 用的就是它, 而 wakeup_source 的 active 是布尔量、非引用计数,
	 * 一起用会被检测线程的 relax 提前清掉) */
	struct wakeup_source	*online_ws;

	/* 插充亮屏(DT hm,chg-wake-on-plug): 防抖确认插入沿时上报
	 * KEY_WAKEUP(143)→Android KEYCODE_WAKEUP(仅唤醒, 已亮不动作,
	 * 与电源键不同不会反向关屏)。缺省不建(特性关闭) */
	struct input_dev	*wakeup_input;

	/* 电池侧默认充电参数(DT, 插入即投): 见 chg_response_cable_cb。
	 * 无 chg_ichg_ma——ichg 目标由 engine smart_chg 票每拍投, 不设
	 * DEFAULT(见 det_start 注释) */
	unsigned int		chg_fv_mv;
	unsigned int		chg_iterm_ma;

	/* META(1)/ADVMETA(5) 开机插入 ICL 压 200mA 的 DT 开关(缺省开,
	 * 对齐 MTK enable_meta_current_limit), 见 chg_det_start */
	bool			meta_ilim_en;

	int			chg_type;	/* 收尾的检测类型, enum hm_power_supply_type */
	int			chg_type_usb;	/* USB 域可见类型(extcon/USB_TYPE 读): BC1.2
					 定论即前置发布(枚举不等功率扫描), 收尾与
					 PPS 迟到重分类覆盖, 拔出清零; 策略侧仍读
					 chg_type(管线收尾的权威值) */

	/* 充电检测状态机 (见 hm_charger_detect.c) */
	enum chg_det_st		det_st;
	struct delayed_work	det_work;
	unsigned long		det_jiffies;	/* 起始时刻, 时长日志用 */
	bool			pwr_5v_done;	/* 5V 扫描已完成(等防抖重进时免重扫) */
	int			bc12_result;	/* enum hm_power_supply_type(HM_POWER_SUPPLY_TYPE_*), 直接透传不映射 */
	int			bc12_attempts;	/* BC1.2 主动重做次数(≤BC12_RETRY_MAX) */
	int			hvdcp_probe_rc; /* QC 探测 set 返回码(start 暂存, poll 取走) */
	bool			hvdcp_ok;	/* 收尾后的适配器能力 */
	bool			pd_pps_head;	/* PD PPS(APDO) 头锁存: PD_STATE 事件
							 * 置位, 仅 det_stop(会话拆除)清——硬
							 * 复位重谈的 PD 瞬断不清; 置位则本会话
							 * 跳过 QC 探测/功率扫描(见各入口门) */
	unsigned int		adapter_max_mv;	/* 选定模式的最高电压 */
	unsigned int		adapter_max_ma;	/* 选定模式的 ICL */
	unsigned int		pps_req_mv;	/* 最近透传的 PPS 请求对(PPS 记账/齐对判据) */
	unsigned int		pps_req_ma;
	/* 功率扫描结果, 按输入模式一份: HVDCP 适配器充电中会在
	 * 9V <-> 5V(DCP 模式)之间切换(taper/温降), 每次切换按该模式
	 * 实测的 ICL 重投 */
	unsigned int		icl_5v_ma;	/* 5V(DCP 模式) 实测 ICL */
	unsigned int		icl_hvdcp_ma;	/* QC 模式实测 ICL, 0 = 无 */
	/* 各类型扫描起点; 可 DT 配, 解析时钳到类型规范上限 */
	unsigned int		pwr_start_cdp_ma;
	unsigned int		pwr_start_dcp_ma;
	unsigned int		pwr_start_hvdcp_ma;
	unsigned int		pwr_step_settle_ms;	/* 每档 settle, 可 DT 调 */
	unsigned int		pwr_qc_vindpm_mv;	/* QC 相位布防门限, 可 DT 调 */
	int			sel_protocol;	/* 选定的输入协议, enum hm_chg_proto */

	/* votable 不再自持指针: 集中缓存在 voter.c 的 hm_vots[], 经
	 * hm_vot()/hm_vot_vote()/hm_vot_effective() 按 index 访问(见
	 * voter.h); 本模块是属主, probe/remove 走 hm_vot_create/
	 * hm_vot_destroy */
};

/* ---- hub(hm_charger_hub.c) ---- */
struct power_supply *chg_primary_psy(struct chg_chip *chip);
void chg_response_cable_cb(struct chg_chip *chip, bool online);
void chg_type_confirm(struct chg_chip *chip);
void chg_extcon_report(struct chg_chip *chip);

/* ---- 检测管线 + 协议选择(hm_charger_detect.c) ---- */
void chg_det_work(struct work_struct *ws);	/* det_work 执行体(hub 的
						 * probe INIT 引用; 拆分时
						 * 漏了去 static + 声明,
						 * 语法门抓的) */
void chg_det_start(struct chg_chip *chip);
void chg_det_stop(struct chg_chip *chip);
int chg_protocol_select(struct chg_chip *chip, int proto);
bool chg_hv_banned(struct chg_chip *chip);

/* ---- 测量源(hm_charger_meas.c): 换数据源只改这组函数体 ---- */
int chg_get_vbus_mv(struct chg_chip *chip, int *vbus_mv);
int chg_get_tboard_dc(struct chg_chip *chip, int *tboard_dc);
int chg_get_adapter_vbus_mv(struct chg_chip *chip, int *adapter_mv);
int chg_get_adapter_ibus_ma(struct chg_chip *chip, int *adapter_ma);

/* ---- OTG 供电会话(hm_charger_otg.c) ---- */
bool chg_otg_output_on(struct chg_chip *chip);
int chg_otg_session_set(struct chg_chip *chip, bool on);

#endif /* __HM_CHARGER_H__ */
