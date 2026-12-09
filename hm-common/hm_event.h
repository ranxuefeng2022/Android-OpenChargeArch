/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2026 ranxuefeng2022
 *
 * hm_event.h - 模块间通信的公共事件总线
 *
 * 单一 blocking notifier chain + 集中分配的事件 ID: 任意模块可在
 * 任意可睡眠上下文经 hm_event_publish() 发布; 订阅者在自己的
 * notifier 回调里收到所有事件, 用 switch 过滤.
 *
 * 约定:
 *   - 事件 ID 集中在下方枚举分配, 按域分组前缀; 模块不得自定义
 *     ID(会撞号);
 *   - 事件是"边沿"(发生了什么)不是"状态"(现在如何); 当前状态问
 *     属主模块的 psy get property;
 *   - "已知瞬态"(硬复位重谈等)的屏蔽起点由总线在 publish 时统一
 *     记账, 消费方经 hm_transient_age_ms() 按各自窗长查询, 不再
 *     订阅事件自开窗口(见下方"瞬态屏蔽中枢");
 *   - 回调同步跑在发布者上下文: 保持简短, 重活丢自己的
 *     workqueue; 不得同步回调发布者(死锁)。总线侧有耗时看门狗
 *     (hm_event_publish 包链计时, >10ms 限频报错, 见 hm_event.c),
 *     违约回调会留下事件号+耗时的现场;
 *   - payload 一律是 struct hm_notify *(事件载荷的 tagged union,
 *     参照 tcpc 协议栈 struct tcp_notify 的做法): 发布方栈上构造
 *     整体传 &n, 订阅方回调头一次转型, 之后按 event 选成员读;
 *   - payload 指针仅回调期间有效, 要留着就拷贝.
 */
#ifndef __HM_EVENT_H__
#define __HM_EVENT_H__

#include <linux/notifier.h>

/* 事件类型(所有 hm 模块共享一个 ID 空间; 新模块域加在这里) */
enum hm_event {
	/* ---- 电源/充电域 (hm-charger 发布) ---- */
	HM_EVT_PWR_UPDATE = 0,		/* 周期轮询数据已刷新 */
	HM_EVT_PWR_USB_STATUS_CHANGED,	/* usb 翻转: 离线 <-> 在线 */
	HM_EVT_PWR_CHG_TYPE_CHANGED,	/* 充电类型/能力变化(检测收尾后) */

	/* ---- 主充芯片域 (hm-chgic/主充驱动发布) ---- */
	HM_EVT_CHG_RST,		/* 主充寄存器整体复位(WD 超时), 驱动已重放
					 * init 配置=安全缺省: 芯片实际参数与框架
					 * votable 仲裁值错位; 订阅方(hm-charger)
					 * 须对全部 votable rerun_election 重投 */
	/* ---- 电荷泵域 (hm-chgic/sc8548d 发布) ---- */
	HM_EVT_CP_FAULT,		/* 泵故障沿: reconcile 采到新锁存的故障
					 * 位图(硬件 FLAG 读清进 last_faults 的
					 * 同一批)。保护本身硬件自治(触发即清
					 * CHG_EN 停泵), 本事件是策略善后时效:
					 * 引擎订阅后踢拍, fchg 安全门的反应从
					 * 最坏一个周期拍(快充 1s)压到事件级;
					 * 累计状态仍问 cp psy 的 CP_FAULTS */

	/* ---- typec/PD 域 (hm-fchg/hm_mtk_tcpc 平台胶水发布) ---- */
	HM_EVT_TCPC_TYPEC_ATTACH,	/* typec 充电方向沿 (hm_mtk_tcpc
					 * 发布: 充电方向附件 online 翻转。
					 * SRC 附着——插 OTG 设备, 本机转
					 * 供电方——不改 online, 不发布;
					 * OTG 供电会话由主充驱动在
					 * BOOST_EN 前后直接同步通知
					 * hm-charger(OTG_SESSION), 不依赖
					 * 本事件) */
	HM_EVT_TCPC_PD_STATE,		/* PD 连接状态沿(载荷带最新协商结果) */
	HM_EVT_TCPC_HARD_RESET,		/* Hard Reset 本地发出/对端收到/结果 */
	HM_EVT_TCPC_WD_STATUS,		/* tcpc 进水检测状态翻转 */
};

/* HM_EVT_PWR_USB_STATUS_CHANGED 的 payload */
struct hm_evt_pwr_data {
	bool	usb_online;	/* 翻转后的新状态 */
};

/* HM_EVT_PWR_CHG_TYPE_CHANGED 的 payload */
struct hm_evt_chg_type_data {
	int		chg_type;	/* enum hm_power_supply_type(本次判定) */
	unsigned int	max_mv;	/* 适配器电压能力, 0=未知/QC 选择时定 */
	unsigned int	max_ma;	/* 适配器电流能力, 0=未知 */
};

/* HM_EVT_CHG_RST 的 payload */
struct hm_evt_chg_rst {
	bool	wd_timeout;	/* true=看门狗超时恢复(复位原因, 日志留痕用;
				 * 后续若有 psy 写口触发的 REG_RST 再扩字段) */
};

/* HM_EVT_CP_FAULT 的 payload */
struct hm_evt_cp_fault {
	unsigned int	faults;	/* 本次新锁存的事件位图(HM_CP_FAULT_*, hm_cp.h;
				 * 边沿快照——累计值问 cp psy 的 CP_FAULTS) */
	bool		slave;	/* 发布实例: true=从泵(双泵板), false=主泵/单泵 */
};

/* HM_EVT_TCPC_TYPEC_ATTACH 的 payload */
struct hm_evt_tcpc_typec {
	bool	online;		/* 翻转后: 充电方向(SNK)附件是否在位 */
	int	attach;		/* enum hm_tcpc_attach(hm_tcpc.h, 本次状态) */
	bool	polarity;	/* CC 极性: 0=CC1 1=CC2 */
};

/* HM_EVT_TCPC_PD_STATE 的 payload */
struct hm_evt_tcpc_pd {
	int	pd_state;	/* enum hm_pd_connect(hm_tcpc.h, 本次状态) */
	int	contract_mv;	/* 最新协商电压 mV, 未协商 0 */
	int	contract_ma;	/* 最新协商电流 mA, 未协商 0 */
};

/* HM_EVT_TCPC_HARD_RESET 的 payload */
struct hm_evt_tcpc_hreset {
	int	state;	/* 0=完成 1=失败(拔出/错误恢复) 2=本地发出 3=对端发出 */
};

/* HRESET 载荷的"发出"沿判据(仅 2=本地/3=对端): 1=失败多因拔线,
 * 不构成瞬态; 0=完成不提前关窗, 定宽简单。总线的瞬态记账
 * (hm_event.c)与仍需订阅该事件的模块(hm-charger 的防抖重排/
 * battery 的状态保持窗)共用本判据, "state == 2 || state == 3"
 * 不再各写一遍 */
static inline bool hm_hreset_issued(int state)
{
	return state == 2 || state == 3;
}

/* HM_EVT_TCPC_WD_STATUS 的 payload */
struct hm_evt_tcpc_wd {
	bool	water;	/* true=检测到进水 */
};

/* 事件载荷的统一包装(所有 hm_event_publish/publish 回调的 void *data
 * 实际类型), 参照 tcpc 协议栈 struct tcp_notify(tcpm.h) 的做法:
 * 各事件载荷收进一个匿名 union, event 即 tag——回调里一次转型
 * `struct hm_notify *notif = ptr;`, switch 各 case 直接读
 * notif->xxx.yyy, 不再散落 per-case 的裸转型(写错成员名立即编译
 * 可见, 写错结构体类型则无声通过)。
 *
 * 约定(新事件四处同步): 枚举加 ID + 定义 payload 结构体 + 本 union
 * 加同名成员 + hm_netlink 的 HM_NL_PAYLOAD 加一行 case。
 *
 * 成员用"命名 struct + 匿名 union"而非拍平字段: (1) 事件→载荷的
 * 映射在每次成员访问处自文档(notif->pd 读作"PD 域载荷");
 * (2) 跨成员读(如 WD case 里读 notif->rst)在源码层面显式暴露,
 * 不会伪装成合法字段访问; (3) 独立 payload 结构体保留——它是
 * 各事件自身的载荷契约, hm_netlink 按事件拷 sizeof(成员) 字节
 * (union 成员都起始于偏移 0, 从包装基址拷成员大小与裸传等价,
 * 线上 payload_len 逐事件不变, 用户态解法不动)。
 *
 * 读侧纪律: 只准访问与 event 匹配的成员——发布方只初始化该成员,
 * 其余是未初始化栈内存; union 不引入任何生命周期/锁语义变化,
 * 载荷仍是发布方栈上的同步快照(blocking notifier 读锁内回调,
 * 返回即失效), 发布方栈代价 = sizeof(union)(当前 12B, 最大成员
 * hm_evt_tcpc_pd/hm_evt_chg_type_data)。
 */
struct hm_notify {
	union {
		struct hm_evt_pwr_data				pwr;	/* HM_EVT_PWR_USB_STATUS_CHANGED */
		struct hm_evt_chg_type_data		chg_type;	/* HM_EVT_PWR_CHG_TYPE_CHANGED */
		struct hm_evt_chg_rst				rst;	/* HM_EVT_CHG_RST */
		struct hm_evt_cp_fault				cp_fault;	/* HM_EVT_CP_FAULT */
		struct hm_evt_tcpc_typec			typec;	/* HM_EVT_TCPC_TYPEC_ATTACH */
		struct hm_evt_tcpc_pd				pd;	/* HM_EVT_TCPC_PD_STATE */
		struct hm_evt_tcpc_hreset			hreset;/* HM_EVT_TCPC_HARD_RESET */
		struct hm_evt_tcpc_wd				wd;	/* HM_EVT_TCPC_WD_STATUS */
	};
};

/* ---- 瞬态屏蔽中枢(起点总线记账, 窗长消费方自定) ----
 * PD 硬复位重谈这类"已知瞬态"会在多个模块诱发同族误判: hm-charger
 * 的 vbus 规范性掉电被防抖确认成假拔线、cms 的 KPOC 拔线误判(误
 * 限时关机)、battery 的充电状态抖动(图标掉落)。此前三个模块各自
 * 订阅 HRESET 事件自开屏蔽窗, "发出"沿判据 + 截止时刻记账三份
 * 重复, 窗长常量也各配各的。
 * 现在总线在 publish 内置瞬态事件时记一个起点(载荷契约就在本头,
 * 解析不越层), 消费方按自己的窗长查询"瞬态是否还年轻":
 *   - 起点唯一: 同一沿所有查询方看到一致时刻, 也不再存在"窗忘了
 *     关"(查询是无状态判据, 没有"关窗"这个动作);
 *   - 窗长归消费方: 同一瞬态的不同表象恢复速度不同(vbus 重建
 *     ~1.3s, 充电路径全程 2~5s), 中枢只记事实, 不替策略定价;
 *   - 新瞬态: 枚举加 ID + hm_event.c 的 publish 记账 switch 加
 *     case(尚无"无事件瞬态"用例, 届时再议标记接口)。
 */
enum hm_transient_id {
	HM_TRANSIENT_PD_HRESET,		/* PD 硬复位重谈: 撤 VBUS(tSrcRecover
					 * 0.66~1s) + 重协商 + 充电路径恢复;
					 * 起点 = HRESET "发出"沿(2/3) */
	HM_TRANSIENT_NUM,
};

/* 距瞬态起点已过的毫秒数; 从未发生返回 ULONG_MAX(与任何窗长比较
 * 恒 false, 即"足够老", 不屏蔽任何判据)。单词读写(WRITE_ONCE/
 * READ_ONCE)无锁, 与记账沿的竞态最坏把龄多算一拍, 良性 */
unsigned long hm_transient_age_ms(enum hm_transient_id id);

int hm_event_register_notifier(struct notifier_block *nb);
void hm_event_unregister_notifier(struct notifier_block *nb);

/* 返回最后一个回调的返回值 (NOTIFY_DONE 等) */
int hm_event_publish(unsigned long event, void *data);

#endif /* __HM_EVENT_H__ */
