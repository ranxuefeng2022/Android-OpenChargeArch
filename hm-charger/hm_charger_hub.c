// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2026 ranxuefeng2022
 */
/*
 * hm_charger_hub.c - hm-charger 中心枢纽
 *
 * 原 hm_charger.c 按域拆分后的主文件(四编译单元说明见 hm_charger.h):
 * 本文件保留枢纽职责——usb psy 宿主 / votable 属主 / 在位防抖 /
 * 事件总线订阅 / extcon-uevent 出口 / DT 解析 / probe-remove。
 * 检测管线在 hm_charger_detect.c, 测量源在 hm_charger_meas.c,
 * OTG 会话在 hm_charger_otg.c(接缝 = hm_charger.h)。
 */
#include <linux/err.h>
#include <linux/extcon-provider.h>
#include <linux/input.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/reboot.h>

/* 日志按模块过滤的固定 tag; 必须在第一个本地 include 之前定义
 * (voter.h 等本地头会传递引入 hm_log.h)。
 * 四个编译单元共用本 tag(同一模块, 既有 dmesg 过滤习惯不变;
 * 细分定位靠日志里的函数名) */
#define HM_LOG_TAG "HMCHG_USB:"

#include "hm_bootmode.h"
#include "hm_charger.h"
#include "hm_event.h"
#include "hm_log.h"
#include "voter.h"

#define USB_ONLINE_DEBOUNCE_DFLT_MS	100	/* 上升沿: 吸收接触抖动 */
#define USB_OFFLINE_DEBOUNCE_DFLT_MS	500	/* 下降沿: 吸收 vbus 毛刺 */
/* PD 硬复位重谈的 VBUS 掉电屏蔽窗(ms): 适配器按规范撤 VBUS
 * (tPSHardReset ≤35ms + tSrcRecover 0.66~1s + tSrcTurnOn ≤275ms),
 * 掉电窗口比离线防抖缺省长。屏蔽在确认点自查自续(chg_debounce_
 * work 到期时查瞬态龄), 采样沿/事件沿无需任何配合。瞬态起点由
 * 事件总线中枢记账(hm_transient_*); 同一瞬态的另两处消费——cms
 * 的 KPOC 拔线屏蔽(HM_KPOC_HRESET_SHIELD_MS)与 battery 的状态
 * 保持窗(HM_BATT_HRESET_HOLD_MS)——按各自表象的恢复速度
 * 定窗长, 本处只管 vbus 重建这一段 */
#define USB_HRESET_SHIELD_MS		2000
/* 电池侧默认充电参数(DT "chg-fv-mv"/"chg-iterm-ma" 可覆盖): 插入即
 * 投给 fv/iterm votable(ichg 由 engine smart_chg 投, 不设 DEFAULT);
 * 与芯片 POR 缺省一致, 不配 DT 时行为不变 */
#define CHG_FV_DFLT_MV		4480
#define CHG_ITERM_DFLT_MA	200
/* 进水压制的 ICL/ichg, mA(MTK 用 usb_charger_current, DT 配 500mA) */
#define CHG_WATER_ILIM_MA	500

/* extcon 电缆集: EXTCON_USB 表"可枚举数据"(仅 SDP/CDP), EXTCON_CHG_*
 * 表充电能力档(HVDCP/PPS 归 FAST)。mtu3 的角色口(EXTCON_USB_HOST /
 * role-switch)不在此——角色归 typec 侧, 枚举(softconnect)由用户态
 * USB HAL 看到 usb psy 的 USB_TYPE uevent 后经 configfs 发起 */
static const unsigned int chg_extcon_cables[] = {
	EXTCON_USB,
	EXTCON_CHG_USB_SDP,
	EXTCON_CHG_USB_CDP,
	EXTCON_CHG_USB_DCP,
	EXTCON_CHG_USB_FAST,
	EXTCON_NONE,
};

static char *chg_supplied_to[] = {
	HM_PSY_BATTERY,		/* usb -> battery: 插拔沿踢 battery 刷新 */
	HM_PSY_CMS,
	HM_PSY_FG,		/* usb -> mtk_battery: 插拔/满充沿直达
				 * MTK 电池算法栈(实片.dtsi
				 * &battery_manager 的既定设计:
				 * "插拔/满充沿改由 supplied_to 级联
				 * 驱动"); SOC 沿另由 battery 侧级联 */
};

static void chg_reset_voters(struct chg_chip *chip)
{
	hm_vot_vote(HM_VOT_VINDPM, HM_VOTER_DEFAULT, false, 0);
	hm_vot_vote(HM_VOT_VINDPM, HM_VOTER_POWER_DETECT, false, 0);

	hm_vot_vote(HM_VOT_ICL, HM_VOTER_POWER_DETECT, false, 0);
	hm_vot_vote(HM_VOT_ICL, HM_VOTER_BOOTMODE, false, 0);
	hm_vot_vote(HM_VOT_ICL, HM_VOTER_THERMAL, false, 0);
	hm_vot_vote(HM_VOT_ICL, HM_VOTER_WATER, false, 0);

	hm_vot_vote(HM_VOT_ICHG, HM_VOTER_WATER, false, 0);
	hm_vot_vote(HM_VOT_ICHG, HM_VOTER_THERMAL, false, 0);

	hm_vot_vote(HM_VOT_FV, HM_VOTER_DEFAULT, false, 0);

	hm_vot_vote(HM_VOT_ITERM, HM_VOTER_DEFAULT, false, 0);
}

/* 主充 psy 惰性解析(work 上下文用; 不可达返回 NULL) */
struct power_supply *chg_primary_psy(struct chg_chip *chip)
{
	if (hm_psy_get_by_name(&chip->primary_chg_psy,
				HM_PSY_PRIMARY_CHG))
		return NULL;
	return chip->primary_chg_psy;
}

/* hm 类型 → 标准世界(TYPE/USB_TYPE ABI)与 extcon: 统一查中央
 * 映射表 hm_type_rows(hm_psy.h, 单一事实源; 加新类型只加一行)。
 * 消费方语义:
 *   - TYPE(extcon-mtk-usb usb_is_online 的枚举门禁, 仅 USB/CDP 才
 *     切 device 角色): row->std;
 *   - USB_TYPE("usb_type" uevent, Android USB HAL 枚举依据): row->usb;
 *   - extcon: grade→充电能力 cable + data→EXTCON_USB。
 * HVDCP 无标准档按 DCP(数据视角等效), PPS→PD_PPS, 检测未收尾/
 * 表外类型回 UNKNOWN——与旧三重 switch 逐值同行为 */
void chg_extcon_report(struct chg_chip *chip)
{
	const struct hm_type_row *row;

	if (!chip->extcon)
		return;

	row = hm_type_row_lookup(chip->chg_type_usb);

	/* 数据能力(EXTCON_USB)与充电能力(EXTCON_CHG_*)分开表达;
	 * NONE 档四个充电 cable 全 false, 即拔出清零 */
	extcon_set_state_sync(chip->extcon, EXTCON_USB, row->data);
	extcon_set_state_sync(chip->extcon, EXTCON_CHG_USB_SDP,
			row->grade == HM_GRADE_SDP);
	extcon_set_state_sync(chip->extcon, EXTCON_CHG_USB_CDP,
			row->grade == HM_GRADE_CDP);
	extcon_set_state_sync(chip->extcon, EXTCON_CHG_USB_DCP,
			row->grade == HM_GRADE_DCP);
	extcon_set_state_sync(chip->extcon, EXTCON_CHG_USB_FAST,
			row->grade == HM_GRADE_FAST);
}

void chg_type_confirm(struct chg_chip *chip)
{
	struct hm_notify n;
	int t;

	/*
	 * det_work(收尾)与 type_work(PD 迟到沿)会并发进来, 全程持
	 * type_lock: 否则两条路径能同时通过下面"结论没变"的读-比较,
	 * 各切一次协议、各发一次事件, 最后写入的可能是混合状态(H5).
	 */
	mutex_lock(&chip->type_lock);

	/* 管线没收尾没有可分类的; 锁内重查, 等锁期间可能已拔出/停机 */
	if (chip->det_st != DET_DONE || !chip->usb_present)
		goto out;

	if (READ_ONCE(chip->pd_pps_head)) {
		/* PD PPS 头: 类型按 APDO 能力报; 档位菜单(固定/PPS 窗口)
		 * 由策略层经 TCPC_INFO_PTR 自取, 本事件载荷只带 5V 兜底
		 * 能力(下方 else 分支) */
		t = HM_POWER_SUPPLY_TYPE_USB_PPS;
	} else if (chip->bc12_result == HM_POWER_SUPPLY_TYPE_USB_DCP && chip->hvdcp_ok) {
		t = HM_POWER_SUPPLY_TYPE_USB_HVDCP;
	} else if (chip->bc12_result == HM_POWER_SUPPLY_TYPE_USB_DCP) {
		t = HM_POWER_SUPPLY_TYPE_USB_DCP;
	} else if (chip->bc12_result == HM_POWER_SUPPLY_TYPE_USB_CDP) {
		t = HM_POWER_SUPPLY_TYPE_USB_CDP;
	} else {
		t = HM_POWER_SUPPLY_TYPE_USB;	/* SDP / 未知 */
	}

	if (t == chip->chg_type)
		goto out;			/* 幂等: 结论没变不重复收尾 */

	chip->chg_type = t;
	hm_info("chg type=%d\n", t);

	/* 协议缺省不在此点菜(2026-12 收拢到引擎): 收尾只定类型/
	 * 发事件, 梯队仲裁(PPS > HVDCP > 5V)在引擎收到
	 * CHG_TYPE_CHANGED 的下一拍执行(事件 0 延时踢拍, 窗口 ms 级)。
	 * QC 扫描后轨可能停在 9V 而账本 5V——窗口内按扫描已验证的
	 * ICL 充电, 物理安全; 引擎仲裁的 HVDCP 档经 select 的 9V 轨
	 * 采纳快径免握手(原在此点菜免空折返的理由由快径承接), 近满
	 * 场景由仲裁的 5V 轨对齐动作降轨(见 proto_gov 的 align) */

	/* 类型变化事件: 订阅方(hm-policy 协议选择器等)据此触发,
	 * 载荷带适配器能力(点菜依据) */
	if (chip->hvdcp_ok) {
		n.chg_type.max_mv = 0;		/* QC 电压档在选择时定 */
		n.chg_type.max_ma = chip->icl_hvdcp_ma;
	} else {
		n.chg_type.max_mv = 5000;
		n.chg_type.max_ma = chip->icl_5v_ma ? : 500;
	}
	n.chg_type.chg_type = chip->chg_type;
	hm_event_publish(HM_EVT_PWR_CHG_TYPE_CHANGED, &n);

	/* 通知 USB 域: extcon(数据能力/充电档) + uevent(USB_TYPE)
	 * ——SDP/CDP 才可枚举, 用户态 USB HAL 据此拉起 gadget;
	 * 显式发一次, 覆盖 select(5V) 被跳过/失败的路径(BC1.2 已
	 * 前置发布的, 此处同值重发无害; PPS 迟到重分类在此覆盖) */
	chip->chg_type_usb = t;
	{
		const struct hm_type_row *row =
				hm_type_row_lookup(chip->chg_type_usb);

		/* 上机核对: 两个标准枚举的出口值。type 是 extcon-mtk-usb
		 * 的枚举门禁(USB/USB_CDP 才拉起 gadget), usb_type 是
		 * Android USB HAL 的可见档位。udev/uevent 之外再留一条
		 * 内核日志便于排查"已识别但未枚举" */
		hm_info("usb std: type=%d usb_type=%d\n", row->std, row->usb);
	}
	chg_extcon_report(chip);
	power_supply_changed(chip->usb_psy);

out:
	mutex_unlock(&chip->type_lock);
}

/* PD 迟到沿的 confirm 执行体: chg_tcpc_pd_cb() 跑在 notifier 回调里
 * (发布者的读锁下), 只能锁存 + 踢 work——回调内直接 publish 属于
 * 读锁嵌套, 与并发注册者的写锁形成死锁(H1) */
static void chg_type_work(struct work_struct *ws)
{
	struct chg_chip *chip = container_of(ws, struct chg_chip, type_work);

	chg_type_confirm(chip);
}

/* PD 状态沿(hm_mtk_tcpc 发布): 识别到 PPS(APDO) 能力即锁存, 本会话
 * 跳过 QC 探测与功率扫描——PD 头的 D+/D- 空闲, QC 空探 ~2s 无意义,
 * 5V 能力以 PD 协商为准(chg_pd_icl_ma)。
 * 锁存只在 det_stop(拔出/源角色拆机)清, PD 瞬断(硬复位重谈)不清:
 * 间隙里把 QC 探测/扫描放出去反而危险 */
static void chg_tcpc_pd_cb(struct chg_chip *chip,
		const struct hm_evt_tcpc_pd *evt)
{
	if (evt->pd_state != HM_PD_CONNECT_PE_READY_SNK_APDO ||
			READ_ONCE(chip->pd_pps_head))
		return;				/* 非 APDO 沿 / 已锁存 */

	WRITE_ONCE(chip->pd_pps_head, true);
	hm_info("pps adapter detected, skip qc probe & power sweep\n");

	/* 已收尾的会话(迟到沿): 重分类为 PPS(QC 已选中的由安全缺省
	 * 弹回 5V); 检测中的会话: 各阶段入口与扫描轮询的门自行短路。
	 * confirm 自带 det_st/幂等守卫, 任意时刻调用安全。
	 * 不能在本回调里直接调: confirm 会 publish, 属于 blocking
	 * notifier 读锁嵌套(与并发注册者的写锁死锁)且含 ~2s 协议
	 * 握手, 只能踢给 type_work(H1) */
	schedule_work(&chip->type_work);
}

/* 主充寄存器整体复位(看门狗超时; 驱动已重放 init 配置=安全缺省,
 * 500mA/500mA): votable 缓存的仲裁值没变就不会自发重发, 芯片实际
 * 值与框架从此错位——重选一次, 把全部仲裁结果重新落进芯片。
 * 无票的 votable rerun 拿到 -EINVAL, 下发口按 result<0 跳过, 安全 */
static void chg_chg_rst_cb(struct chg_chip *chip,
		const struct hm_evt_chg_rst *evt)
{
	/* 回调只快照+踢 work: rerun 链经 votable 回调回写主充 I2C,
	 * ms 级, 属总线纪律的重活——此前直接在发布者上下文跑, 是全
	 * 框架唯一的自留例外(事件看门狗 10ms 阈值即为它校准), 收编 */
	chip->rst_wd_timeout = evt ? evt->wd_timeout : false;
	schedule_work(&chip->rst_work);
}

static void chg_chg_rst_work(struct work_struct *ws)
{
	struct chg_chip *chip = container_of(ws, struct chg_chip, rst_work);
	int i;

	hm_info("primary chg reset (wd_timeout=%d), rerun elections\n",
			chip->rst_wd_timeout);

	/* 全量重选: hm_vot(i) 未创建/已死回 NULL, rerun_election()
	 * 自带 -EINVAL 防御, 循环无需排除; 加新 votable 后此处零改动 */
	for (i = 0; i < HM_VOT_NUM; i++)
		rerun_election(hm_vot(i));
}

/* tcpc 进水检测沿(hm_mtk_tcpc 发布): 只快照+踢 work——notifier 回调
 * 同步跑在发布者(hm_mtk_tcpc 的 evt_work)上下文, 下面的重活(投票下发写主充 I2C/
 * 协议切换含 ~2s 阻塞的 QC 握手)不能在回调里做 */
static void chg_tcpc_wd_cb(struct chg_chip *chip,
		const struct hm_evt_tcpc_wd *evt)
{
	if (evt->water == chip->water_detected)
		return;				/* 幂等 */

	chip->water_detected = evt->water;
	mod_delayed_work(system_wq, &chip->wd_work, 0);
}

/* 进水处理(对齐 mtk_charger notify_adapter_event 的 MTK_TYPEC_WD_
 * STATUS case): 任意模式压 ICL/ichg 到 500mA(MTK 用 usb_charger_
 * current, 本平台 DT 配 500mA); 仅 KPOC 另禁高压——已在 HVDCP/PPS
 * 轨上的会话弹回 5V(enable_hv_charging 语义, 协议选择口的门由
 * chg_hv_banned 拦后续点菜); uevent 只在 KPOC 发(MTK report_psy,
 * 非 KPOC 的进水通知走 mtk_chgstat_notify, 由 battery/用户态域接) */
static void chg_tcpc_wd_work(struct work_struct *ws)
{
	struct chg_chip *chip =
		container_of(ws, struct chg_chip, wd_work.work);

	if (chip->water_detected) {
		hm_vot_vote(HM_VOT_ICL, HM_VOTER_WATER, true,
				CHG_WATER_ILIM_MA);
		hm_vot_vote(HM_VOT_ICHG, HM_VOTER_WATER, true,
				CHG_WATER_ILIM_MA);
	} else {
		hm_vot_vote(HM_VOT_ICL, HM_VOTER_WATER, false, 0);
		hm_vot_vote(HM_VOT_ICHG, HM_VOTER_WATER, false, 0);
	}

	/* 高压弹轨不在此做(2026-12 收拢到引擎): 仲裁读 HV_BANNED
	 * (ctx.hv_banned), 时效由引擎订阅 WD 事件踢拍保证(ms 级,
	 * 等效原即时弹轨); 本 work 只管限流投票与 uevent */

	if (hm_boot_is_kpoc())
		power_supply_changed(chip->usb_psy);

	hm_info("water detected: %d\n", chip->water_detected);
}

static int chg_evt_notify(struct notifier_block *nb, unsigned long event,
		void *ptr)
{
	/* payload 统一为 struct hm_notify(tagged union, 见 hm_event.h):
	 * 头部一次转型, 各 case 按事件 ID 选成员, 落地 helper 的仍是
	 * 窄类型载荷指针(见下 &notif->xxx) */
	const struct hm_notify *notif = ptr;
	struct chg_chip *chip =
		container_of(nb, struct chg_chip, chg_nb);

	switch (event) {
		case HM_EVT_PWR_USB_STATUS_CHANGED:
			/* 本函数跑在 blocking notifier 的读锁下: 只快照
			 * + 踢 work, 重活在 cable_work 里做(见其注释) */
			WRITE_ONCE(chip->cable_usb_online,
					notif->pwr.usb_online);
			schedule_work(&chip->cable_work);
			break;
		case HM_EVT_CHG_RST:
			chg_chg_rst_cb(chip, &notif->rst);
			break;
		case HM_EVT_TCPC_PD_STATE:
			chg_tcpc_pd_cb(chip, &notif->pd);
			break;
		case HM_EVT_TCPC_WD_STATUS:
			chg_tcpc_wd_cb(chip, &notif->wd);
			break;
		default:
			break;
	}

	return NOTIFY_DONE;
}

void chg_response_cable_cb(struct chg_chip *chip, bool online)
{
	chg_reset_voters(chip);

	if (online) {
		chg_det_start(chip);
	} else {
		chg_det_stop(chip);
	}
}

/* 插拔事件执行体: notifier 回调只快照 + 踢本 work. 离线路径的
 * chg_det_stop() 要 cancel_delayed_work_sync(det_work), 而 det_work
 * 自己会 publish(取 notifier 读锁)——若此时有注册者(写锁)在等,
 * 读锁排队 + 写锁等回调的读锁, 两句互相等就是死锁(H1).
 * 快照只保留最后一次值: 插拔已由防抖串行化成稀疏沿, 状态机按
 * 最新状态收敛即可 */
static void chg_cable_work(struct work_struct *ws)
{
	struct chg_chip *chip = container_of(ws, struct chg_chip, cable_work);

	chg_response_cable_cb(chip, READ_ONCE(chip->cable_usb_online));
}

/*
 * 在位确认的统一出口(仅 chg_debounce_work 提交后调用): uevent +
 * 事件广播 + 在位唤醒锁。调用时 usb_present 必有翻转(其入口的
 * raw==present 早退保证), 无需再做边沿检测——原 usb_last_present
 * 守卫恒真, 已删
 */
static void chg_psy_changed(struct chg_chip *chip)
{
	struct hm_notify n = {
		.pwr.usb_online = chip->usb_present,
	};

	power_supply_changed(chip->usb_psy);
	/* 调试: usb psy 的 ONLINE/uevent 已发出, extcon-mtk-usb
	 * 的 notifier 收到后立刻扫 online/type 切角色; 本行到
	 * extcon 的 "online=x, type=y" 之间的差就是 extcon 侧耗时 */
	hm_info("usb psy online=%d, changed event sent\n",
			chip->usb_present);
	hm_event_publish(HM_EVT_PWR_USB_STATUS_CHANGED, &n);

	/* 在位唤醒锁: 插入确认即持——插线期间系统不得深睡。
	 * aw35615/PD 引擎没有 suspend 保活(SPM 深睡后 ~60ms
	 * 适配器即视为拔出, VBUS 整口掉电), 且检测管线/引擎拍/
	 * fchg 的 PPS 请求都经不起冻结, 插线待机时反复入睡
	 * 会把快充打进"入睡→掉线→重枚举"死循环。
	 * KPOC 例外: 拔线后 200s 优雅关机窗里引擎还要跑 deadline
	 * 检查, 拔出不释放, 持到关机/驱动卸载。
	 * TODO(power): 量产形态应收敛——aw35615 侧保活 PD, 这里
	 * 只在协议关键窗口(检测/fchg 会话)持锁; 全在位持锁是
	 * TCPC 保活修好前的兜底, 代价是插线期间深睡全禁 */
	if (chip->online_ws) {
		if (chip->usb_present)
			__pm_stay_awake(chip->online_ws);
		else if (!hm_boot_is_kpoc())
			__pm_relax(chip->online_ws);
	}
}

/* 插充亮屏: 防抖确认插入沿时上报 KEY_WAKEUP(143)。经 input 子系统
 * → Android generic.kl 映射 KEYCODE_WAKEUP → PhoneWindowManager
 * 仅唤醒(已亮无动作, 不像电源键会反向关屏)。KPOC(关机充电)无用户
 * 态界面, 不上报; 特性关闭(wakeup_input 未建)自然短路 */
static void chg_wakeup_on_plug(struct chg_chip *chip)
{
	if (!chip->wakeup_input || hm_boot_is_kpoc())
		return;

	input_report_key(chip->wakeup_input, KEY_WAKEUP, 1);
	input_sync(chip->wakeup_input);
	input_report_key(chip->wakeup_input, KEY_WAKEUP, 0);
	input_sync(chip->wakeup_input);
}

/* 插充亮屏的输入设备(DT hm,chg-wake-on-plug, 可选): probe 建好,
 * 上面 chg_wakeup_on_plug 在确认插入沿上报。失败只降级不阻 probe */
static void chg_wakeup_input_init(struct chg_chip *chip)
{
	struct input_dev *idev;

	chip->wakeup_input = NULL;
	if (!of_property_read_bool(chip->dev->of_node, "hm,chg-wake-on-plug"))
		return;

	idev = input_allocate_device();
	if (!idev) {
		hm_warn("wake-on-plug: input alloc fail\n");
		return;
	}

	idev->name = "hm_charger_wakeup";
	set_bit(EV_KEY, idev->evbit);
	set_bit(KEY_WAKEUP, idev->keybit);
	if (input_register_device(idev)) {
		hm_warn("wake-on-plug: input register fail\n");
		input_free_device(idev);
		return;
	}

	chip->wakeup_input = idev;
}

static void chg_debounce_work(struct work_struct *ws)
{
	struct chg_chip *chip =
		container_of(ws, struct chg_chip, debounce_work.work);
	bool wake_plug, dead;

	mutex_lock(&chip->lock);
	if (chip->usb_raw == chip->usb_present) {
		/* 窗口内恢复了, 不提交 */
		mutex_unlock(&chip->lock);
		return;
	}

	/* PD 硬复位重谈屏蔽: 离线确认前在确认点查瞬态龄, 落在重谈期
	 * (适配器撤 VBUS tSrcRecover 0.66~1s + 回线)内就按剩余量自续
	 * 窗。屏蔽逻辑全部收口在本处——采样沿(irq_cb)与事件沿(tcpc
	 * 栈两跳)到达顺序不再重要, 任何顺序下确认都发生在
	 * max(离线防抖, 屏蔽窗) 到期。代价: 真拔线撞上重谈, 确认最坏
	 * 晚一个屏蔽窗; OTG 强制离线窗(sink_posture_drop 的 0ms 窗)
	 * 同样会被推迟——但拆机是它同步做掉的, 晚的只是 uevent */
	if (!chip->usb_raw) {
		unsigned long age_ms =
			hm_transient_age_ms(HM_TRANSIENT_PD_HRESET);

		if (age_ms < USB_HRESET_SHIELD_MS) {
			mod_delayed_work(system_wq, &chip->debounce_work,
					msecs_to_jiffies(USB_HRESET_SHIELD_MS -
						age_ms));
			mutex_unlock(&chip->lock);
			return;
		}
	}

	hm_info("vbus %s confirmed\n", chip->usb_raw ? "online" : "offline");
	wake_plug = chip->usb_raw;	/* 仅插入沿(raw=1)上报, 拔出不上 */
	chip->usb_present = chip->usb_raw;
	dead = READ_ONCE(chip->dead);
	mutex_unlock(&chip->lock);

	if (dead)
		return;			/* 拆机收尾: 状态收敛, 但不再 publish */

	if (wake_plug)
		chg_wakeup_on_plug(chip);

	/* 提交: uevent + 事件总线广播给所有模块 */
	chg_psy_changed(chip);
}

static void chg_vbus_irq_cb(struct chg_chip *chip, bool raw)
{
	unsigned int db_ms;

	/* OTG 会话门禁(锁外: chg_otg_session_set 经 sink_posture_drop
	 * 要拿 chip->lock, 持锁调会自锁)。通知通道(psy 写)不可全信
	 * ——写会失败、框架会重绑丢状态——采样沿是标志与物理事实
	 * 对账的节拍, 三条各堵一个具体场景:
	 *   会话中 rising: VBUS 是自己的 boost 输出, 假插入, 丢弃——
	 *     快径(权威判定在状态表临界区开头, 锁下);
	 *   无会话但 boost 实开(OTG_OUT_ON): 通知丢失/框架重绑的
	 *     兜底, 就地补建——没有它, 重绑后下一拍 rising 被当成
	 *     适配器插入, 检测管线在自己输出的 5V 上跑起来;
	 *   会话中 falling: 拔配件/关 boost 的沿, 兜底收会话(正常
	 *     路径是驱动显式通知 OTG_SESSION=0)。没有它标志永不清
	 *     ——OTG 的 chg_disable 票不释放, 充电永久被禁, 后续
	 *     插入全被锁下判定丢弃; 掉线采样本身照常放行 */
	if (raw && chip->otg_active)
		return;
	if (raw && chg_otg_output_on(chip)) {
		chg_otg_session_set(chip, true);
		return;
	}
	if (!raw && chip->otg_active)
		chg_otg_session_set(chip, false);

	/* 物理掉线立即唤醒正在 settle 的功率扫描 */
	if (!raw)
		complete(&chip->sweep_drop);

	mutex_lock(&chip->lock);
	/* 假插入的权威判定(锁下): 会话标志由 chg_otg_session_set
	 * 无锁先置、强制离线窗(sink_posture_drop)持锁后布, 本处持锁
	 * 读, 两种交错都收敛正确:
	 *   会话已布完窗——本次加锁与其布窗锁可序, 必读到标志, 丢弃
	 *     采样(强制离线窗得以存活);
	 *   标志已置但窗未布(会话还在投票让路)——可能读到旧值 false,
	 *     采样按旧状态处理, 随后布下的 0ms 强制离线窗覆盖之。
	 * 故状态表内不再需要任何 OTG 特例 */
	if (raw && chip->otg_active) {
		mutex_unlock(&chip->lock);
		return;
	}

	/* 三分支即 (usb_present, usb_raw, 采样) 布尔状态表的全部有效
	 * 行为, 每支不可再省:
	 *   采样 == present: 已确认态的回采。与 raw 不同则取消在跑的
	 *     确认窗(毛刺吸收)
	 *   采样 == raw: 该值的确认窗已在跑, 保持(重触发不重排窗,
	 *     否则抖动源可无限拖延确认)
	 *   其余: 新沿, 记采样并起窗 */
	if (raw == chip->usb_present) {
		if (raw != chip->usb_raw) {
			cancel_delayed_work(&chip->debounce_work);
			chip->usb_raw = raw;
			hm_dbg("glitch absorbed, staying %sline\n",
					raw ? "on" : "off");
		}
		mutex_unlock(&chip->lock);
		return;
	}

	if (raw == chip->usb_raw) {
		mutex_unlock(&chip->lock);
		return;
	}

	chip->usb_raw = raw;
	db_ms = raw ? chip->debounce_online_ms : chip->debounce_offline_ms;
	/* 屏蔽展宽不在起窗处做(此处不知道事后才开始的瞬态), 统一由
	 * debounce_work 到期时自查自续, 见其注释 */
	mod_delayed_work(system_wq, &chip->debounce_work,
			msecs_to_jiffies(db_ms));
	mutex_unlock(&chip->lock);

	/* 检测器推来原始采样(即插拔检测的最前端)。与后面
	 * "vbus online confirmed" / "usb psy online=" 两行连起来看,
	 * 就能量出框架自身(防抖+确认)贡献了多少延迟 */
	hm_info("usb_detect raw %s, debounce %ums\n",
			raw ? "online" : "offline", db_ms);
}

static void chg_parse_dt(struct chg_chip *chip)
{
	const char *src = NULL;

	of_property_read_u32(chip->dev->of_node, "debounce-online-ms",
			&chip->debounce_online_ms);
	if (!chip->debounce_online_ms)
		chip->debounce_online_ms = USB_ONLINE_DEBOUNCE_DFLT_MS;

	of_property_read_u32(chip->dev->of_node, "debounce-offline-ms",
			&chip->debounce_offline_ms);
	if (!chip->debounce_offline_ms)
		chip->debounce_offline_ms = USB_OFFLINE_DEBOUNCE_DFLT_MS;
	/* 扫描每档 settle: 缺省保守, 板级上机台后调
	 * (见 PWR_DET_STEP_SETTLE_DFLT_MS) */
	of_property_read_u32(chip->dev->of_node, "pwr-det-step-settle-ms",
			&chip->pwr_step_settle_ms);
	if (!chip->pwr_step_settle_ms)
		chip->pwr_step_settle_ms = PWR_DET_STEP_SETTLE_DFLT_MS;
	chip->pwr_step_settle_ms = max(chip->pwr_step_settle_ms,
			PWR_DET_STEP_SETTLE_MIN_MS);

	/* 保住功率扫描的营救窗: settle + 适配器恢复必须装进离线防抖 */
	if (chip->debounce_offline_ms < 2 * chip->pwr_step_settle_ms) {
		hm_warn("debounce-offline-ms too small, raised to %u\n",
				2 * chip->pwr_step_settle_ms);
		chip->debounce_offline_ms = 2 * chip->pwr_step_settle_ms;
	}

	/* QC 相位(9V 轨)扫描布防: 见 chg_pwr_sweep_phase, 上机台按
	 * 适配器/线损情况调 */
	of_property_read_u32(chip->dev->of_node, "pwr-det-qc-vindpm-mv",
			&chip->pwr_qc_vindpm_mv);
	if (!chip->pwr_qc_vindpm_mv)
		chip->pwr_qc_vindpm_mv = PWR_DET_QC_VINDPM_DFLT_MV;
	chip->pwr_qc_vindpm_mv = clamp_val(chip->pwr_qc_vindpm_mv,
			PWR_DET_VINDPM_MIN_MV, PWR_DET_QC_VINDPM_MAX_MV);

	/* 各类型扫描起点: 可 DT 配, 但不低于插入安全底线, 不高于该
	 * 类型规范上限 */
	of_property_read_u32(chip->dev->of_node, "pwr-det-start-cdp-ma",
			&chip->pwr_start_cdp_ma);
	if (!chip->pwr_start_cdp_ma)
		chip->pwr_start_cdp_ma = PWR_DET_START_DFLT_MA;
	chip->pwr_start_cdp_ma = clamp_val(chip->pwr_start_cdp_ma,
			PWR_DET_START_MA, PWR_DET_CAP_CDP_MA);
	chip->pwr_start_cdp_ma = rounddown(chip->pwr_start_cdp_ma, PWR_DET_STEP_MA);

	of_property_read_u32(chip->dev->of_node, "pwr-det-start-dcp-ma",
			&chip->pwr_start_dcp_ma);
	if (!chip->pwr_start_dcp_ma)
		chip->pwr_start_dcp_ma = PWR_DET_START_DFLT_MA;
	chip->pwr_start_dcp_ma = clamp_val(chip->pwr_start_dcp_ma,
			PWR_DET_START_MA, PWR_DET_CAP_DCP_MA);
	chip->pwr_start_dcp_ma = rounddown(chip->pwr_start_dcp_ma, PWR_DET_STEP_MA);

	of_property_read_u32(chip->dev->of_node, "pwr-det-start-hvdcp-ma",
			&chip->pwr_start_hvdcp_ma);
	if (!chip->pwr_start_hvdcp_ma)
		chip->pwr_start_hvdcp_ma = PWR_DET_START_DFLT_MA;
	chip->pwr_start_hvdcp_ma = clamp_val(chip->pwr_start_hvdcp_ma,
			PWR_DET_START_MA, PWR_DET_CAP_HVDCP_MA);
	chip->pwr_start_hvdcp_ma = rounddown(chip->pwr_start_hvdcp_ma, PWR_DET_STEP_MA);

	/* 电池侧默认充电参数: 插入即投 fv/iterm votable(ichg 由 engine
	 * smart_chg 投, 不设 DT)。缺省与芯片 POR 一致; 越界由主充驱动
	 * val2reg 钳位, 这里只兜"没配/配 0" */
	of_property_read_u32(chip->dev->of_node, "chg-fv-mv",
			&chip->chg_fv_mv);
	if (!chip->chg_fv_mv)
		chip->chg_fv_mv = CHG_FV_DFLT_MV;

	of_property_read_u32(chip->dev->of_node, "chg-iterm-ma",
			&chip->chg_iterm_ma);
	if (!chip->chg_iterm_ma)
		chip->chg_iterm_ma = CHG_ITERM_DFLT_MA;

	/* VBUS 测量源: "primary"(缺省, 主充 ADC)/"auxadc"(PMIC VCDT,
	 * 经 io-channels("pmic_vbus")取通道, 充电 IC 之外独立可读);
	 * auxadc 不可达时 getter 内自动回退 primary */
	if (!of_property_read_string(chip->dev->of_node,
			"vbus-source", &src) && !strcmp(src, "auxadc"))
		chip->vbus_src = CHG_VBUS_AUXADC;

	/* META(1)/ADVMETA(5) 开机 ICL 限流开关(对齐 MTK
	 * enable_meta_current_limit): u32 正向开关, 1=开(缺省, 不配
	 * 或配 0 以外的值都算开) 0=关, 见 chg_det_start */
	{
		u32 en = 1;

		of_property_read_u32(chip->dev->of_node, "meta-ilim-en", &en);
		chip->meta_ilim_en = !!en;
	}

	/* auxadc 板级分压(上/下阻, kΩ): 缺省 330:39 同 MTK 原实现 */
	of_property_read_u32(chip->dev->of_node, "vbus-divider-r1-kohm",
			&chip->vbus_div_r1);
	if (!chip->vbus_div_r1)
		chip->vbus_div_r1 = 330;
	of_property_read_u32(chip->dev->of_node, "vbus-divider-r2-kohm",
			&chip->vbus_div_r2);
	if (!chip->vbus_div_r2)
		chip->vbus_div_r2 = 39;

	/* 双泵板的从泵 psy 名(可选): 与 sc854x 从泵节点的
	 * sc854x,charger_name、fchg 节点的 hm,fchg-cp2-psy-name
	 * 是同一字符串, 改名三处同改; 未配置 = 单泵板, ibus 的
	 * 逐泵求和路径不参与(见 chg_get_adapter_ibus_ma) */
	of_property_read_string(chip->dev->of_node, "hm,cp2-psy-name",
			&chip->cp2_psy_name);

	hm_info("dt parsed\n");
}

/* ------------------------------------------------------------------ */
/* power_supply 接口 (用户空间)                                        */
/* ------------------------------------------------------------------ */

static int chg_usb_get_prop(struct power_supply *psy,
		enum power_supply_property psp,
		union power_supply_propval *val)
{
	struct chg_chip *chip = power_supply_get_drvdata(psy);
	int rc = 0;
	int ma_mv;		/* 中间量: mV 或 mA, 视属性而定 */

	/* psy ABI 电压/电流用 uV/uA, 内部单位 mV/mA, 在此边界换算 */
	switch ((int)psp) {
		case POWER_SUPPLY_PROP_ONLINE:
			val->intval = chip->usb_present;
			break;
		case POWER_SUPPLY_PROP_TYPE:
			/* 标准类型枚举: extcon-mtk-usb usb_is_online() 的
			 * 枚举判定依据(仅 SDP/CDP 可枚举), 映射见
			 * hm_type_row_lookup(); 必须在 chg_usb_props[] 里,
			 * 否则核心按属性表过滤, 消费方拿到 -EINVAL(枚举
			 * 门禁失效) */
			val->intval = hm_type_row_lookup(chip->chg_type_usb)->std;
			break;
		case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
			/* 浮充电压设定值: fv votable 仲裁结果(未投票回
			 * DT 缺省 chg-fv-mv)。消费方 mtk-battery-manager
			 * bs_psy GET 按 phandle 透传给 FG 算法(daemon 的
			 * 满充点基准, 见其 bs_psy_get_property CV case)。
			 * psy ABI 单位 µV, 内部 mV 在此 ×1000。注: vendor
			 * psy 此属性回 VBAT 实测(ADC), 这里返回真设定值,
			 * 语义更稳定(满充判定不受实测回落干扰), 数值在
			 * 充电中两者接近。必须进 chg_usb_props[]: 消费方
			 * 走核心 API, 属性表外会被过滤成 -EINVAL, manager
			 * 只能落 4350 缺省, 动态 CV 静默失效 */
			ma_mv = hm_vot_effective(HM_VOT_FV);
			if (ma_mv <= 0)
				ma_mv = chip->chg_fv_mv;
			val->intval = ma_mv * 1000;
			break;
		case POWER_SUPPLY_PROP_VOLTAGE_NOW:
			/* 输入侧实时 vbus(测量源见 chg_get_vbus_mv 封装);
			 * 源未就绪时优雅回 0, 不向 uevent 消费者报错 */
			if (!chg_get_vbus_mv(chip, &ma_mv))
				val->intval = ma_mv * 1000;
			else
				val->intval = 0;
			break;
		case POWER_SUPPLY_PROP_CURRENT_NOW:
			/* 输入电流按电流路径选源(直充=泵 ADC/普充=主充
			 * ADC, 封装见 chg_get_adapter_ibus_ma) */
			if (!chg_get_adapter_ibus_ma(chip, &ma_mv))
				val->intval = ma_mv * 1000;
			else
				val->intval = 0;
			break;
		case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
			/* 框架侧真值: icl votable 的仲裁结果(未投票 = 0);
			 * 与硬件寄存器读回的差别是它反映"我们命令了什么" */
			ma_mv = hm_vot_effective(HM_VOT_ICL);
			val->intval = (ma_mv > 0 ? ma_mv : 0) * 1000;
			break;
		case POWER_SUPPLY_PROP_CURRENT_MAX:
			val->intval = chip->adapter_max_ma * 1000;
			break;
		case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
			/* AP thermal 写入的限充值(ichg votable 里 thermal
			 * 票的当前值); 无 thermal 限制时读 0 */
			{
				struct votable *ichg = hm_vot(HM_VOT_ICHG);
				int v = get_client_vote(ichg,
						HM_VOTER_THERMAL);

				val->intval = (is_client_vote_enabled(ichg,
						HM_VOTER_THERMAL) && v > 0)
						? v * 1000 : -1;
			}
			break;
		case POWER_SUPPLY_PROP_VOLTAGE_MAX:
			val->intval = chip->adapter_max_mv * 1000;
			break;
		case HM_POWER_SUPPLY_PROP_ADAPTER_VBUS_MV:
			/* 充电头端电压(实时拉取, 源封装见 chg_get_adapter_vbus_mv;
			 * 未在 PPS 得 0, 拉取失败回错误由消费方保持旧值) */
			rc = chg_get_adapter_vbus_mv(chip, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_TBOARD_DC:
			rc = chg_get_tboard_dc(chip, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_CP_VBUS_MV:
			/* 快充 IC(电荷泵)输入 VBUS: 直充链路观测口(对照
			 * adapter/主充 VBUS 看线缆压降与前馈模型)。
			 * 泵 psy 未就绪/ADC 读失败透传错误, 消费方保持旧值 */
			rc = hm_psy_get_by_name(&chip->fc_main_psy,
					HM_PSY_CP_MAIN);
			if (!rc)
				rc = hm_psy_read_int(chip->fc_main_psy,
						HM_POWER_SUPPLY_PROP_VBUS_MV,
						&val->intval);
			break;
		case POWER_SUPPLY_PROP_USB_TYPE:
			/* 标准 USB_TYPE(枚举时 uevent/sysfs 可见): Android
			 * USB HAL 的枚举依据; hm 自定义档已映射/钳位到
			 * 标准枚举段(见 hm_type_row_lookup) */
			val->intval = hm_type_row_lookup(chip->chg_type_usb)->usb;
			break;
		case HM_POWER_SUPPLY_PROP_CHG_TYPE:
			val->intval = chip->chg_type;
			break;
		case HM_POWER_SUPPLY_PROP_PROTOCOL_NOW:
			/* 当前生效协议(账本值, 非检测能力): 引擎/日志/调试用
			 * 它区分"什么适配器"(CHG_TYPE)与"现在跑什么轨"(本属性) */
			val->intval = chip->sel_protocol;
			break;
		case HM_POWER_SUPPLY_PROP_HV_BANNED:
			/* 高压禁令(KPOC+进水): 引擎协议仲裁的前提之一 */
			val->intval = chg_hv_banned(chip);
			break;
		default:
			rc = -EINVAL;
			break;
	}

	return rc;
}

static int chg_usb_set_prop(struct power_supply *psy,
		enum power_supply_property psp,
		const union power_supply_propval *val)
{
	struct chg_chip *chip = power_supply_get_drvdata(psy);
	int rc = 0;

	/* 拆机中拒收: 检测器推 USB_DETECT/OTG_SESSION 会重新 armed
	 * 已 cancel 的 debounce_work, remove 返回后触发已释放内存 */
	if (READ_ONCE(chip->dead))
		return -ENODEV;

	switch ((int)psp) {
			/* ---- 内核专用协议, 无 sysfs 文件 ---- */
		case HM_POWER_SUPPLY_PROP_USB_DETECT:
			/* 检测器推入 vbus 原始采样: 0/1 */
			chg_vbus_irq_cb(chip, !!val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_OTG_SESSION:
			/* 主充驱动在 BOOST_EN 下发前/撤销后同步推 OTG
			 * 会话 0/1: 先把充电侧让开再出 5V, 收回后再恢复。
			 * 与 VBUS 采样异步, 不能等采样沿才动作; 失败
			 * 会上抛, 驱动据此拒绝拉 boost */
			rc = chg_otg_session_set(chip, !!val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_PROTOCOL_SELECT:
			/* 策略层点输入协议, enum hm_chg_proto */
			rc = chg_protocol_select(chip, val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_VBUS_REQ_MV:
		case HM_POWER_SUPPLY_PROP_IBUS_REQ_MA:
			/* PPS 请求对透传到平台胶水: 引擎只认本 psy;
			 * pair 语义(写齐才发起)/区间钳位归胶水; 本地
			 * 暂存一份供 PROTOCOL_SELECT(PPS) 记账 */
			if (psp == HM_POWER_SUPPLY_PROP_VBUS_REQ_MV)
				chip->pps_req_mv = val->intval;
			else
				chip->pps_req_ma = val->intval;
			if (hm_psy_get_by_name(&chip->hm_tcpc_psy,
					HM_PSY_TCPC))
				rc = -ENODEV;	/* 无 PD 平台层项目 */
			else
				rc = hm_psy_write_int(chip->hm_tcpc_psy,
						psp, val->intval);
			break;
			/* ---- AP thermal 框架限充口(标准属性, sysfs 可写) ----
			 * 值域: 正值 = 限流(uA, psy ABI); -1 = 无限制(撤票)。
			 * 写入方: thermal 框架的 cooler(如 mtk_cooler_bcct,
			 * 按 psy 名查找——对接方式见 chg_usb_desc.name 注释);
			 * 用户态热管控工具也可直接写 sysfs 调试 */
		case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
			/* AP 热限 ICL: 投 icl votable(VOTE_MIN 取小) */
			if (val->intval < 0)
				hm_vot_vote(HM_VOT_ICL, HM_VOTER_THERMAL,
						false, 0);
			else
				hm_vot_vote(HM_VOT_ICL, HM_VOTER_THERMAL,
						true, val->intval / 1000);
			hm_info("thermal icl: %dmA\n",
					val->intval < 0 ? -1
						: val->intval / 1000);
			break;
		case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
			/* AP 热限 ichg: 投 ichg votable(VOTE_MIN 取小);
			 * 0 = 禁充(thermal cooler 关充的极端表达) */
			if (val->intval < 0)
				hm_vot_vote(HM_VOT_ICHG, HM_VOTER_THERMAL,
						false, 0);
			else
				hm_vot_vote(HM_VOT_ICHG, HM_VOTER_THERMAL,
						true, val->intval / 1000);
			hm_info("thermal ichg: %dmA\n",
					val->intval < 0 ? -1
						: val->intval / 1000);
			break;
		case POWER_SUPPLY_PROP_VOLTAGE_MAX:
			/* MTK thermal cooler 在 ichg=0/恢复时写 0/1(5V/9V
			 * 开关, MTK 私有语义)。hm 框架下 ichg=0 → 关充 →
			 * 协议治理自动回落 5V, 不需要额外动作; 容忍写入
			 * 避免 cooler 打 error log */
			hm_dbg("thermal vbus_max: %d (no-op, protocol gov handles)\n",
					val->intval);
			break;
		default:
			rc = -EINVAL;
			break;
	}

	return rc;
}

static int chg_usb_prop_is_writeable(struct power_supply *psy,
		enum power_supply_property psp)
{
	switch ((int)psp) {
		case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
			return 1;
		default:
			return 0;
	}
}

static enum power_supply_property chg_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	/* TYPE/CV 的消费方(extcon-mtk-usb、mtk-battery-manager)走核心
	 * API, 而核心先按本表过滤: 不列 = 一律 -EINVAL。二者都在
	 * get_prop 里实现, 语义见各自 case 注释 */
	POWER_SUPPLY_PROP_TYPE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,	/* AP thermal 可写 */
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
};

/* usb_type sysfs/uevent 的可选值表(6.6 数组式 ABI: usb_types +
 * num_usb_types)。只列本 psy 可能上报的标准值, 与 hm_psy.h
 * hm_type_rows 的 usb 列一致(去重): USB->SDP, USB_CDP->CDP,
 * USB_DCP/USB_HVDCP->DCP, USB_PPS->PD_PPS——加新类型时两处同步。
 * UNKNOWN 必须在列——未插线/未识别时上报它; 缺本表时 usb_type
 * 节点不生成, Android USB HAL 拿不到枚举决策 */
static const enum power_supply_usb_type chg_usb_types[] = {
	POWER_SUPPLY_USB_TYPE_UNKNOWN,
	POWER_SUPPLY_USB_TYPE_SDP,
	POWER_SUPPLY_USB_TYPE_CDP,
	POWER_SUPPLY_USB_TYPE_DCP,
	POWER_SUPPLY_USB_TYPE_PD_PPS,
};

static const struct power_supply_desc chg_usb_desc = {
	/* psy 名是外部世界的对接锚点: AP thermal 的 cooler(如
	 * mtk_cooler_bcct)与用户态热控工具按名 "usb" 找到本 psy 写
	 * 限充口(见 set_prop 的 thermal case); 改名 = 断开全部外部
	 * 对接, 不是本框架内部事务 */
	.name			= HM_PSY_USB,
	.type			= POWER_SUPPLY_TYPE_USB,
	.properties		= chg_usb_props,
	.num_properties		= ARRAY_SIZE(chg_usb_props),
	.usb_types		= chg_usb_types,
	.num_usb_types		= ARRAY_SIZE(chg_usb_types),
	.get_property		= chg_usb_get_prop,
	.set_property		= chg_usb_set_prop,
	.property_is_writeable	= chg_usb_prop_is_writeable,
};

/* ------------------------------------------------------------------ */
/* votable (充电策略仲裁)                                              */
/* ------------------------------------------------------------------ */
static int chg_set_prop_to_primary_chg(struct chg_chip *chip,
		const char *tag, enum hm_power_supply_property psp,
		int result)
{
	int rc;

	if (result < 0)
		return 0;

	rc = hm_psy_get_by_name(&chip->primary_chg_psy,
			HM_PSY_PRIMARY_CHG);
	if (rc) {
		/* 不能吞成 0: 吞了会导致投票框架以为已下发, 同值重投
		 * 被 similar_vote 短路, 硬件与仲裁值永久错位(M1).
		 * 返回错误让 voter 记 pending, 下一票/rerun 重试 */
		hm_warn("%s: primary charger not ready, %d not applied\n",
				tag, result);
		return -ENODEV;
	}

	rc = hm_psy_write_int(chip->primary_chg_psy, psp, result);
	if (rc)
		hm_err("%s: program %d failed: %d\n",
				tag, result, rc);

	return rc;
}

/* votable 回调刻意一 votable 一个函数, 不合并成表驱动的通用体:
 * 各 votable 的下发逻辑预期会单独演化(某项要附带动作/特殊错误
 * 处理时, 独立函数是独立修改单元; 合并体里只能开特例分支)。
 * 当前七份体只差 tag/属性 ID/chg_disable 取反, 这份样板是被接受
 * 的代价。新增 votable: 抄一份回调 + create/destroy 各加一行
 * (同样显式, 不建注册表——同构约束会挡住单独特化的演化) */
static int chg_icl_callback(struct votable *votable, void *data,
		int result, const char *client)
{
	hm_info("voter=%s vote=%s val=%d\n",
			client ? client : "none",
			is_client_vote_enabled_locked(votable, client) ?
			"true" : "false",
			result);

	return chg_set_prop_to_primary_chg(data, "icl",
			HM_POWER_SUPPLY_PROP_INPUT_CURRENT_MA, result);
}

static int chg_ichg_callback(struct votable *votable, void *data,
		int result, const char *client)
{
	hm_info("voter=%s vote=%s val=%d\n",
			client ? client : "none",
			is_client_vote_enabled_locked(votable, client) ?
			"true" : "false",
			result);

	return chg_set_prop_to_primary_chg(data, "ichg",
			HM_POWER_SUPPLY_PROP_CHARGE_CURRENT_MA, result);
}

static int chg_fv_callback(struct votable *votable, void *data,
		int result, const char *client)
{
	hm_info("voter=%s vote=%s val=%d\n",
			client ? client : "none",
			is_client_vote_enabled_locked(votable, client) ?
			"true" : "false",
			result);

	return chg_set_prop_to_primary_chg(data, "fv",
			HM_POWER_SUPPLY_PROP_CHARGE_VOLTAGE_MV, result);
}

static int chg_iterm_callback(struct votable *votable, void *data,
		int result, const char *client)
{
	hm_info("voter=%s vote=%s val=%d\n",
			client ? client : "none",
			is_client_vote_enabled_locked(votable, client) ?
			"true" : "false",
			result);

	return chg_set_prop_to_primary_chg(data, "iterm",
			HM_POWER_SUPPLY_PROP_ITERM_MA, result);
}

static int chg_vindpm_callback(struct votable *votable, void *data,
		int result, const char *client)
{
	hm_info("voter=%s vote=%s val=%d\n",
			client ? client : "none",
			is_client_vote_enabled_locked(votable, client) ?
			"true" : "false",
			result);

	return chg_set_prop_to_primary_chg(data, "vindpm",
			HM_POWER_SUPPLY_PROP_VINDPM_MV, result);
}

static int chg_disable_callback(struct votable *votable, void *data,
		int result, const char *client)
{
	hm_info("voter=%s vote=%s val=%d\n",
			client ? client : "none",
			is_client_vote_enabled_locked(votable, client) ?
			"true" : "false",
			result);

	return chg_set_prop_to_primary_chg(data, "chg_disable",
			HM_POWER_SUPPLY_PROP_CHARGING_ENABLED, !result);
}

static int chg_suspend_callback(struct votable *votable, void *data,
		int result, const char *client)
{
	hm_info("voter=%s vote=%s val=%d\n",
			client ? client : "none",
			is_client_vote_enabled_locked(votable, client) ?
			"true" : "false",
			result);

	return chg_set_prop_to_primary_chg(data, "chg_suspend",
			HM_POWER_SUPPLY_PROP_INPUT_SUSPEND, result);
}

static void chg_destroy_votables(struct chg_chip *chip)
{
	/* 逐个显式销毁(创建的逆序, 惯例; 无相互依赖, 顺序不敏感)。
	 * 未创建过的 id 空转安全: 创建半途失败的出口整体调用本函数 */
	hm_vot_destroy(HM_VOT_CHG_SUSPEND);
	hm_vot_destroy(HM_VOT_CHG_DISABLE);
	hm_vot_destroy(HM_VOT_VINDPM);
	hm_vot_destroy(HM_VOT_ITERM);
	hm_vot_destroy(HM_VOT_FV);
	hm_vot_destroy(HM_VOT_ICHG);
	hm_vot_destroy(HM_VOT_ICL);
}

static int chg_create_votables(struct chg_chip *chip)
{
	int rc;

	/* 显式逐个创建, 与回调各自成函数同款哲学: 每个 votable 是独立
	 * 可演化单元——某项将来要换 data 指针/加创建条件时只改自己那
	 * 行, 不受表结构的同构约束(故不建 chg_votables 注册表)。
	 * 失败走统一出口: destroy 幂等, 无需逐级回滚 */
	rc = hm_vot_create(HM_VOT_ICL, VOTE_MIN, chg_icl_callback, chip);
	if (rc)
		goto err;
	rc = hm_vot_create(HM_VOT_ICHG, VOTE_MIN, chg_ichg_callback, chip);
	if (rc)
		goto err;
	rc = hm_vot_create(HM_VOT_FV, VOTE_MIN, chg_fv_callback, chip);
	if (rc)
		goto err;
	rc = hm_vot_create(HM_VOT_ITERM, VOTE_MAX, chg_iterm_callback, chip);
	if (rc)
		goto err;
	rc = hm_vot_create(HM_VOT_VINDPM, VOTE_MAX, chg_vindpm_callback, chip);
	if (rc)
		goto err;
	rc = hm_vot_create(HM_VOT_CHG_DISABLE, VOTE_SET_ANY,
			chg_disable_callback, chip);
	if (rc)
		goto err;
	rc = hm_vot_create(HM_VOT_CHG_SUSPEND, VOTE_SET_ANY,
			chg_suspend_callback, chip);
	if (rc)
		goto err;

	return 0;

err:
	hm_err("create votables fail(%d)\n", rc);
	chg_destroy_votables(chip);
	return rc;
}

static int __maybe_unused chg_suspend(struct device *dev)
{
	struct chg_chip *chip = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&chip->debounce_work);
	cancel_delayed_work_sync(&chip->det_work);

	/* 丢弃还在等确认窗口的采样: 没有窗口它就没有意义, 而残留的
	 * usb_raw 会让下一个相同采样走"窗口已在跑"分支, 但窗口其实
	 * 不存在 -- 状态切换会卡死 */
	mutex_lock(&chip->lock);
	chip->usb_raw = chip->usb_present;
	mutex_unlock(&chip->lock);

	hm_dbg("suspended\n");
	return 0;
}

static int __maybe_unused chg_resume(struct device *dev)
{
	struct chg_chip *chip = dev_get_drvdata(dev);
	struct power_supply *psy;
	int v;

	/* suspend 丢弃了防抖窗内的采样, 醒来向主充自采一次 vbus 在位
	 * 重推防抖: 否则插入即睡且检测器不重推的话, 在位状态永久丢 */
	psy = chg_primary_psy(chip);
	if (psy && !hm_psy_read_int(psy,
				HM_POWER_SUPPLY_PROP_VBUS_PRESENT, &v))
		chg_vbus_irq_cb(chip, !!v);

	/* 恢复被打断的检测管线 */
	if (chip->usb_present && chip->det_st != DET_IDLE &&
			chip->det_st != DET_DONE)
		mod_delayed_work(chip->det_wq, &chip->det_work, 0);

	hm_dbg("resumed\n");
	return 0;
}

static SIMPLE_DEV_PM_OPS(chg_pm_ops, chg_suspend, chg_resume);

/* ---- 重启通知: 重启前充电安全态兜底 ----
 * 场景: 快充中用户长按电源重启 → kernel_restart() 跳过 orderly
 * 路径(remove/shutdown 可能不跑)→ 适配器还挂在 9V, 主充被挂起,
 * 泵开着 → 重启瞬间 SoC 断电重新上电, 外设处于未定义状态。
 * 两个有效动作(顺序即安全性):
 *   ① 弹回 5V: HVDCP_ENABLE=0, 适配器退出高压档, 消除 9V 过冲
 *   ② 强制解挂: override 生效值=0 → 回调写 INPUT_SUSPEND=0
 * 各模块投的票(icl/ichg/chg_disable)不在此清——它们属于各模块
 * 的生命周期, 重启后全新会话自然重建; 且逐模块撤票要走事件
 * 总线+work, 重启路径不能等。中途 I2C 失败不重试(卡住比
 * 重启更危险) */
static int chg_restart_notify(struct notifier_block *nb,
		unsigned long action, void *data)
{
	struct chg_chip *chip = container_of(nb, struct chg_chip,
			restart_nb);
	struct power_supply *psy;

	hm_info("restart: charger safe state\n");

	/* ① 弹回 5V(DP/DM 释放, 适配器回 5V; 拔线空跑无害) */
	psy = chg_primary_psy(chip);
	if (psy)
		hm_psy_write_int(psy,
				HM_POWER_SUPPLY_PROP_HVDCP_ENABLE, 0);

	/* ② 强制解挂(override 生效值=0 覆盖全部挂起票) */
	if (hm_vot(HM_VOT_CHG_SUSPEND))
		vote_override(hm_vot(HM_VOT_CHG_SUSPEND),
				HM_VOTER_RESTART, true, 0);

	return NOTIFY_DONE;
}

static int chg_probe(struct platform_device *pdev)
{
	struct chg_chip *chip;
	struct power_supply_config usb_cfg = { };
	int rc;

	hm_info("probe enter\n");

	chip = devm_kzalloc(&pdev->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = &pdev->dev;
	mutex_init(&chip->lock);

	/* otg_active 缺省 false(受电姿态): 无胶水(hm_tcpc 不存在)或
	 * 非 tcpc 项目收不到 OTG 会话通知, 采样门禁恒开, 行为与之前
	 * 完全一致 */

	chg_parse_dt(chip);

	/* 注册 psy 前先建 votables: 其它模块一看到 psy 就可能经
	 * hm_vot() 投票(创建即入集中缓存, 顺序颠倒也不致死) */
	rc = chg_create_votables(chip);
	if (rc) {
		hm_err("create votables fail(%d)\n", rc);
		return rc;
	}

	/* extcon(USB 域通知, 可选): 注册失败只降级不阻 probe
	 * (SDP/CDP 数据能力/充电档; 枚举主通道仍是 usb psy uevent) */
	chip->extcon = devm_extcon_dev_allocate(chip->dev, chg_extcon_cables);
	if (IS_ERR(chip->extcon)) {
		hm_warn("extcon allocate fail, usb notify degraded\n");
		chip->extcon = NULL;
	} else if (devm_extcon_dev_register(chip->dev, chip->extcon)) {
		hm_warn("extcon register fail, usb notify degraded\n");
		chip->extcon = NULL;
	}

	/* 检测管线专属 wq(管线含秒级阻塞段, 见 chg_chip.det_wq 注释):
	 * 分配失败降级 system_wq(原行为, remove 侧有 != system_wq 守卫) */
	chip->det_wq = alloc_workqueue("hm_charger_det", WQ_UNBOUND, 1);
	if (!chip->det_wq) {
		hm_warn("det wq alloc fail, pipeline on system_wq\n");
		chip->det_wq = system_wq;
	}

	/* works 先行: 下面的订阅是外部事件(并发模块的 probe 在总线上
	 * 发布)能进入 chg_evt_notify -> chg_det_start ->
	 * mod_delayed_work 的第一个入口, work 到那时必须已初始化 */
	INIT_DELAYED_WORK(&chip->debounce_work, chg_debounce_work);
	INIT_DELAYED_WORK(&chip->det_work, chg_det_work);
	INIT_DELAYED_WORK(&chip->wd_work, chg_tcpc_wd_work);
	INIT_WORK(&chip->cable_work, chg_cable_work);
	INIT_WORK(&chip->type_work, chg_type_work);
	INIT_WORK(&chip->rst_work, chg_chg_rst_work);
	mutex_init(&chip->type_lock);
	mutex_init(&chip->proto_lock);
	init_completion(&chip->sweep_drop);

	usb_cfg.drv_data = chip;
	usb_cfg.of_node = chip->dev->of_node;
	usb_cfg.supplied_to = chg_supplied_to;	/* usb -> 其它 psy 的供电关系 */
	usb_cfg.num_supplicants = ARRAY_SIZE(chg_supplied_to);

	/* 在位唤醒锁的唤醒源必须先于 psy 注册建好: psy 一注册, 主充
	 * 侧就可能推 USB_DETECT, 防抖确认后的在线沿要能直接持锁。
	 * 失败只降级(最坏是掉线检测/引擎拍可能被 suspend 拖延), 不阻
	 * probe */
	chip->online_ws = wakeup_source_register(chip->dev, "hm_charger_online");
	if (!chip->online_ws)
		hm_warn("online wakelock register fail, suspend guard degraded\n");

	chip->usb_psy = power_supply_register(chip->dev, &chg_usb_desc, &usb_cfg);
	if (IS_ERR(chip->usb_psy)) {
		rc = PTR_ERR(chip->usb_psy);
		hm_err("register usb psy fail(%d)\n", rc);
		goto err_votables;
	}

	/* 事件总线最后订阅: 完整构造之前外部到达不了本驱动, 此后也
	 * 不存在会泄漏 notifier 的失败路径 */
	chip->chg_nb.notifier_call = chg_evt_notify;
	rc = hm_event_register_notifier(&chip->chg_nb);
	if (rc) {
		hm_err("register event notifier fail(%d)\n", rc);
		power_supply_unregister(chip->usb_psy);
		goto err_votables;
	}

	device_init_wakeup(chip->dev, true);
	platform_set_drvdata(pdev, chip);

	/* 插充亮屏(可选, 失败只降级): 输入设备构建见
	 * chg_wakeup_input_init, 插入沿上报见 chg_wakeup_on_plug */
	chg_wakeup_input_init(chip);

	/* 重启通知: 重启前把充电置于安全态(弹 5V/解挂/撤限)。
	 * 优先级 128(较早执行, 晚于关键系统组件, 早于一般驱动);
	 * 正常关机走 remove/shutdown 回调不走这里, 这里兜底
	 * kernel_restart(直接重启跳过 orderly 路径)的场景 */
	chip->restart_nb.notifier_call = chg_restart_notify;
	chip->restart_nb.priority = 128;
	register_restart_handler(&chip->restart_nb);

	hm_info("probe ok\n");
	return 0;

err_votables:
	if (chip->det_wq != system_wq)
		destroy_workqueue(chip->det_wq);
	if (chip->online_ws) {
		/* psy 已注册, 在线沿可能持过锁: 先归还再注销 */
		__pm_relax(chip->online_ws);
		wakeup_source_unregister(chip->online_ws);
	}
	chg_destroy_votables(chip);
	return rc;
}

static int chg_remove(struct platform_device *pdev)
{
	struct chg_chip *chip = platform_get_drvdata(pdev);

	unregister_restart_handler(&chip->restart_nb);
	hm_event_unregister_notifier(&chip->chg_nb);
	/* 先关门: 检测器经 set_prop 推 USB_DETECT/OTG_SESSION 会在
	 * 下面的 cancel 之后重新 armed debounce_work, remove 返回后
	 * 触发已释放的 chip */
	WRITE_ONCE(chip->dead, true);
	/* 注销后不会再有新 work; 收掉回调踢出的执行体, 它们会碰
	 * votables, 必须早于下面的销毁 */
	cancel_work_sync(&chip->cable_work);
	cancel_work_sync(&chip->type_work);
	cancel_work_sync(&chip->rst_work);
	cancel_delayed_work_sync(&chip->debounce_work);
	cancel_delayed_work_sync(&chip->det_work);
	cancel_delayed_work_sync(&chip->wd_work);
	/* det_wq 的销毁必须晚于 det_work 的 cancel(队列上没有
	 * pending 的工作才能销毁); 降级路径(system_wq)不销毁 */
	if (chip->det_wq != system_wq)
		destroy_workqueue(chip->det_wq);
	if (chip->online_ws) {
		__pm_relax(chip->online_ws);
		wakeup_source_unregister(chip->online_ws);
	}
	if (chip->wakeup_input)
		input_unregister_device(chip->wakeup_input);
	device_init_wakeup(chip->dev, false);
	power_supply_unregister(chip->usb_psy);
	/* 兜住"读过 dead=false 后才置位"的窗口内挤进来的最后一次
	 * armed(dead 检查是检-行非原子); 此时 work 只会空转(debounce
	 * 尾部同样有 dead 门), 这里确保它不再存活到 remove 之后 */
	cancel_delayed_work_sync(&chip->debounce_work);
	chg_destroy_votables(chip);
	return 0;
}

static const struct of_device_id chg_of_match[] = {
	{ .compatible = "hm,charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, chg_of_match);

static struct platform_driver chg_info_driver = {
	.driver = {
		.name		= "hm-charger",
		.of_match_table	= chg_of_match,
		.pm		= &chg_pm_ops,
	},
	.probe	= chg_probe,
	.remove	= chg_remove,
};

module_platform_driver(chg_info_driver);

MODULE_AUTHOR("ranxuefeng2022");
MODULE_DESCRIPTION("HM charging shared info hub (poll work + notifier + usb psy)");
MODULE_LICENSE("GPL");
