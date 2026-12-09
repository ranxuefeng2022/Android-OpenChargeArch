// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2026 ranxuefeng2022
 *
 * hm_mtk_tcpc.c - 平台胶水: MTK typec/tcpc 协议栈 <-> hm 充电框架
 *
 * 定位: PD/PPS 属平台 tcpc 侧逻辑(hm_psy.h hm_chg_proto 的既有边界),
 * 本驱动是协议栈在 hm 框架里的唯一接线点, 只做"翻译"不做策略——
 * 何时进 PPS/请求多少电压电流归引擎/策略层。
 *
 * 三条数据通路:
 *   1) 状态上行: 订阅 tcpc 通知链(register_tcp_dev_notifier, ALL),
 *      状态沿快照后踢专属 wq, 在 wq 上下文发布 hm 事件(PD/HRESET/
 *      WD 沿, HM_EVT_TCPC_*); typec 沿在受电姿态(SNK 充电方向)翻转
 *      时发布 TYPEC_ATTACH——hm-charger 据此压制源角色(PR_SWAP/OTG)
 *      下"自己输出的 VBUS 被主充误采为在位"的假插入检测。在位检测
 *      的权威仍是主充(scv89601p)的 VBUS 采样, 其余 typec 沿只打日志。
 *      充电头端电压不推流: 消费方经本 psy GET ADAPTER_VBUS_MV
 *      查 PPS Status(300ms 短缓存, 与 ADAPTER_IBUS_MA 共用一次
 *      查询; 未在 PPS 或适配器报 NOTSUPP 回 0), 无后台轮询。
 *   2) 信息上行: 注册 psy "hm_tcpc"(hm_psy.h 预留的平台胶水名),
 *      消费方 GET TCPC_INFO_PTR 同步拿 struct hm_tcpc_info 快照
 *      (功率包/协商结果/适配器身份/eMark/角色, 见 hm_psy.h 用法示例);
 *      标准属性 ONLINE/VOLTAGE_NOW/... 顺带可从 sysfs 调试。
 *   3) 控制下行: 同一 psy 的写口——
 *        VBUS_REQ_MV/IBUS_REQ_MA  PPS 调压调流(成对写齐才发起)
 *        TCPC_PPS_EN              进/出 PPS(APDO 充电策略)
 *        TCPC_HRESET              发 PD Hard Reset
 *        TCPC_ROLE/TCPC_RP_LEVEL  typec 角色(DRP)与 Rp 档
 *
 * 边界与约定:
 *   - chg_type 判定/BC1.2/QC 管线归 hm-charger, 本驱动不越权写
 *     CHG_TYPE/PROTOCOL_SELECT; PD 侧信息消费方是策略/引擎层;
 *   - 请求语义与 mtk_pd_adapter 对齐: 进 PPS = set_apdo_charging_
 *     policy(PPS), PPS 期间调压 = dpm_pd_request(策略锁 PPS 时自动
 *     落 APDO), 退 PPS = reset_pd_charging_policy(自动重选固定 PDO);
 *   - Hard Reset / 拔出会清协商结果: 驱动同步清 pps_en/请求缓存,
 *     引擎收 HM_EVT_TCPC_* 后须重新进 PPS, 不得复用旧请求。
 *
 * PD 头与检测管线的关系: PPS(APDO) 头的压制已由 hm-charger 实现
 * (订阅本层发布的 PD_STATE, 见其 pd_pps_head 锁存——跳过 QC 探测
 * 与功率扫描, ICL 取 PD 协商数据); 非 PPS 的 PD 头仍走全管线(其
 * BC1.2 可能误报 DCP, QC 空探 ~2s, 待 hm-policy 落地后再收紧),
 * 本层不掺和。
 */
#define HM_LOG_TAG "HMCHG_TCPC:"

#include "hm_log.h"
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/workqueue.h>

#include <tcpm.h>

#include "hm_event.h"
#include "hm_psy.h"

/* hm_psy.h 预留的平台胶水 psy 名(引擎按名取) */

#define TCPC_NAME_DFLT		"type_c_port0"	/* 与 mtk_chg_type_det 同名约定 */

/* 请求缓存的成对写状态: 两属性都写过才发起一次 Request,
 * 避免半新半旧的组合发出去 */
#define REQ_DIRTY_MV		BIT(0)
#define REQ_DIRTY_MA		BIT(1)
#define REQ_DIRTY_BOTH		(REQ_DIRTY_MV | REQ_DIRTY_MA)

/* PPS Status 短缓存: ADAPTER_VBUS_MV 与 ADAPTER_IBUS_MA 是同一条
 * PD 消息, 引擎一拍内紧挨着读两个属性; 300ms 内复用一次查询,
 * 把 PD 消息数减半(也避免对端不应答时连续两次 500ms 超时) */
#define PPS_STATUS_TTL_MS	300

/* 事件沿标志(通知回调置位, evt_work 消费后清零;
 * 多条通知合并成一次 evt_work 也不丢沿) */
enum hm_tcpc_evt_pending {
	TCPC_EVT_TYPEC		= BIT(0),
	TCPC_EVT_PD		= BIT(1),
	TCPC_EVT_HRESET		= BIT(2),
	TCPC_EVT_WD		= BIT(3),
};

struct hm_tcpc_chip {
	struct device		*dev;
	struct tcpc_device	*tcpc;

	struct mutex		lock;	/* 保护下方缓存 */

	/* -- 通知链快照(写: 通知回调; 读: evt_work/psy) -- */
	int			typec_attach;	/* enum typec_attach_type */
	bool			typec_online;	/* 充电方向附件在位(推导值) */
	bool			prev_online;	/* 上一拍 typec_online(沿发布判据;
					 * 仅 evt_work/probe 上下文访问) */
	bool			as_source;	/* PR_SWAP 后本机成源(非充电) */
	bool			polarity;
	int			pd_state;	/* enum pd_connect_result */
	int			hreset_state;	/* TCP_HRESET_* */
	bool			water;
	unsigned int		evt_pending;	/* enum hm_tcpc_evt_pending */

	/* -- 请求/使能缓存(写: psy set; 读: 执行/信息) -- */
	int			req_mv;
	int			req_ma;
	u8			req_dirty;
	bool			pps_en;

	/* -- PPS Status 短缓存(见 PPS_STATUS_TTL_MS) -- */
	struct pd_pps_status	pps_status;
	unsigned long		pps_status_jf;
	bool			pps_status_valid;
	bool			pps_vbus_nosupp;	/* 本 PPS 会话适配器已报不测
						 * 输出电压: 只在首次发现时打一条
						 * info, 引擎每拍都读, 不刷屏 */

	/* -- 适配器身份(PE_READY 沿刷新一次, 属慢缓存) -- */
	struct hm_pd_adapter_id	adp_id;
	bool			info_logged;	/* 本次插入已打过功率包/eMark
						 * 日志(协商解除时清; 仅
						 * evt_work 访问) */

	/* -- 基础设施 -- */
	struct notifier_block	nb;
	struct workqueue_struct	*wq;
	struct work_struct	evt_work;
	struct power_supply	*hm_tcpc_psy;

	/* -- DT -- */
	const char		*tcpc_name;
};

/* ------------------------------------------------------------------ */
/* 通用小工具                                                          */
/* ------------------------------------------------------------------ */

/* 该 typec 附着状态是否构成"充电附件"(拉流方向); 与 mtk_chg_type_det
 * 的判定集一致: 标准 SNK + 三种非标弱源(DBGACC/NORP/CUSTOM)。AUDIO
 * 不算(耳机转接, 充电与否由主充按 VBUS 自行判定) */
static bool hm_tcpc_attach_is_chg(int attach)
{
	switch (attach) {
	case TYPEC_ATTACHED_SNK:
	case TYPEC_ATTACHED_DBGACC_SNK:
	case TYPEC_ATTACHED_NORP_SRC:
	case TYPEC_ATTACHED_CUSTOM_SRC:
		return true;
	default:
		return false;
	}
}

/* tcpm/tcp_dpm 返回码 -> 标准 errno(psy 写口回给消费方) */
static int hm_tcpc_to_errno(int ret)
{
	switch (ret) {
	case TCPM_SUCCESS:
		return 0;
	case TCPM_ERROR_UNATTACHED:
	case TCPM_ERROR_NO_PD_CONNECTED:
		return -ENOTCONN;
	case TCPM_ERROR_PE_NOT_READY:
	case TCPM_ERROR_NO_EXPLICIT_CONTRACT:
	case TCPM_ERROR_DURING_ROLE_SWAP:
		return -EAGAIN;
	case TCPM_ERROR_PARAMETER:
		return -EINVAL;
	case TCPM_ERROR_NO_SUPPORT:
	case TCPM_ERROR_NO_IMPLEMENT:
		return -EOPNOTSUPP;
	default:
		return -EIO;
	}
}

#if IS_ENABLED(CONFIG_USB_POWER_DELIVERY)
/* 当前协商结果查询(未协商/失败时保持 0) */
static void hm_tcpc_read_contract(struct hm_tcpc_chip *chip,
		int *mv, int *ma)
{
	*mv = 0;
	*ma = 0;
	if (chip->tcpc)
		tcpm_inquire_pd_contract(chip->tcpc, mv, ma);
}
#endif

/* ------------------------------------------------------------------ */
/* tcpc 通知链: 只做快照 + 置沿标志 + 踢 evt_work(回调上下文要短)      */
/* ------------------------------------------------------------------ */
static int hm_tcpc_notify(struct notifier_block *nb, unsigned long event,
		void *data)
{
	struct hm_tcpc_chip *chip = container_of(nb, struct hm_tcpc_chip, nb);
	struct tcp_notify *noti = data;

	mutex_lock(&chip->lock);

	switch (event) {
	case TCP_NOTIFY_TYPEC_STATE: {
		int old = noti->typec_state.old_state;
		int new = noti->typec_state.new_state;

		/* 拔出清 PR_SWAP 标记(下次附着重新判定) */
		if (old != TYPEC_UNATTACHED && new == TYPEC_UNATTACHED)
			chip->as_source = false;

		chip->typec_attach = new;
		chip->polarity = !!noti->typec_state.polarity;
		chip->typec_online = hm_tcpc_attach_is_chg(new) &&
				!chip->as_source;
		chip->evt_pending |= TCPC_EVT_TYPEC;
		break;
	}

	case TCP_NOTIFY_PD_STATE:
		chip->pd_state = noti->pd_state.connected;
		chip->evt_pending |= TCPC_EVT_PD;
		break;

	case TCP_NOTIFY_HARD_RESET_STATE:
		chip->hreset_state = noti->hreset_state.state;
		chip->evt_pending |= TCPC_EVT_HRESET;
		break;

	case TCP_NOTIFY_WD_STATUS:
		chip->water = noti->wd_status.water_detected;
		chip->evt_pending |= TCPC_EVT_WD;
		break;

	case TCP_NOTIFY_PR_SWAP:
		/* 换成源角色=不再是充电附件(OTG/反向供电) */
		if (noti->swap_state.new_role == PD_ROLE_SOURCE) {
			chip->as_source = true;
			chip->typec_online = false;
		} else if (noti->swap_state.new_role == PD_ROLE_SINK) {
			chip->as_source = false;
			chip->typec_online =
					hm_tcpc_attach_is_chg(chip->typec_attach);
		}
		chip->evt_pending |= TCPC_EVT_TYPEC;
		break;

	case TCP_NOTIFY_SINK_VBUS:
		hm_dbg("sink vbus %dmV %dmA type 0x%x\n",
				noti->vbus_state.mv, noti->vbus_state.ma,
				noti->vbus_state.type);
		break;

	case TCP_NOTIFY_DR_SWAP:
		hm_dbg("dr swap -> %d\n", noti->swap_state.new_role);
		break;

	default:
		break;
	}

	mutex_unlock(&chip->lock);

	queue_work(chip->wq, &chip->evt_work);
	return NOTIFY_OK;
}

/* ------------------------------------------------------------------ */
/* evt_work: 通知链重活(状态日志 / 事件总线发布 / 身份缓存)            */
/* ------------------------------------------------------------------ */

#if IS_ENABLED(CONFIG_USB_POWER_DELIVERY) && CONFIG_USB_PD_REV30
/* 适配器身份缓存(Get_Source_Cap_Ext 一条 PD 消息, 只在 PE_READY 沿
 * 做一次): 策略只吃 vid/pid/pdp, fw/hw 版本留痕日志即可 */
static void hm_tcpc_fetch_adapter_id(struct hm_tcpc_chip *chip)
{
	struct pd_source_cap_ext ext;

	mutex_lock(&chip->lock);
	memset(&chip->adp_id, 0, sizeof(chip->adp_id));
	mutex_unlock(&chip->lock);

	if (tcpm_dpm_pd_get_source_cap_ext(chip->tcpc, NULL, &ext)) {
		hm_dbg("get source cap ext fail\n");
		return;
	}

	mutex_lock(&chip->lock);
	chip->adp_id.valid = true;
	chip->adp_id.vid = ext.vid;
	chip->adp_id.pid = ext.pid;
	chip->adp_id.pdp = ext.source_pdp;
	mutex_unlock(&chip->lock);

	hm_info("adapter: vid=0x%04x pid=0x%04x pdp=%dW epr=%dW fw=0x%x hw=0x%x\n",
			ext.vid, ext.pid, ext.source_pdp, ext.epr_source_pdp,
			ext.fw_ver, ext.hw_ver);
}
#endif

#if IS_ENABLED(CONFIG_USB_POWER_DELIVERY)
/* fill_info 定义在状态查询段(事件段之后), 这里先用 */
static void hm_tcpc_fill_info(struct hm_tcpc_chip *chip,
		struct hm_tcpc_info *info);

/* 适配器功率包(Source Cap)一次性打印: 固定档 + PPS 档. 与策略层
 * TCPC_INFO_PTR 走同一份解析(AW 栈经 aw_get_power_cap/
 * aw_get_source_apdo 读 chip->port.SrcCapsReceived, MTK 栈读
 * pe_data.remote_src_cap), 打出来的就是引擎选档时看到的内容.
 * 纯缓存读: 不发 PD 消息、不改策略/请求, 对后续 PPS 无影响. */
static void hm_tcpc_log_pdos(struct hm_tcpc_chip *chip)
{
	struct hm_tcpc_info info;
	int i;

	hm_tcpc_fill_info(chip, &info);

	hm_info("pd caps: fix=%d pps=%d\n",
			info.nr_fix_pdo, info.nr_apdo_pdo);
	for (i = 0; i < info.nr_fix_pdo; i++)
		hm_info("pd fix[%d]: %dmV %dmA\n", i,
				info.fix_pdo[i].max_mv, info.fix_pdo[i].ma);
	for (i = 0; i < info.nr_apdo_pdo; i++)
		hm_info("pd pps[%d]: %d~%dmV %dmA%s\n", i,
				info.apdo_pdo[i].min_mv,
				info.apdo_pdo[i].max_mv,
				info.apdo_pdo[i].ma,
				info.apdo_pdo[i].pwr_limit ?
					" (pwr_limit)" : "");
}

/* eMark(线缆电子标签)信息打印: 只读协议栈缓存, 不发 PD 消息、不改
 * 充电策略/请求, 对后续 PPS 协商与调压零影响; 每次插入最多一条.
 *
 * 数据来源是栈里的 cable_vdos(由 DPM 的 cable ID 上报回填)。本板跑
 * AW 整套 PD 栈(CONFIG_AW_USBPD=y): SOP'/SOP 身份由
 * aw35615/vdm/vdm.c 自己处理, 其回调 vdmInformIdentity() 是空实现,
 * 且 Attempts_DiscvId_SOP_P_First=NO、自动身份发现只在 DFP(源)角色
 * 执行——sink 充电姿态根本不发 SOP' Discover Identity。因此当前这里
 * 会打到 "emark: none"; 一旦栈侧开始回填, 本函数无需改动即可解出
 * VID/线缆电流能力等(这也是 hm_tcpc_info.cable_ma 恒为 0 的原因). */
static void hm_tcpc_log_emark(struct hm_tcpc_chip *chip)
{
	uint32_t vdos[VDO_MAX_NR] = { };
	uint32_t cur_ma = tcpm_inquire_cable_current(chip->tcpc);
	int rc = tcpm_inquire_cable_inform(chip->tcpc, vdos);
	uint32_t idh, cvdo;

	if (rc) {
		hm_info("emark: none (rc=%d cable_ma=%u)\n", rc, cur_ma);
		return;
	}

	idh = vdos[VDO_DISCOVER_ID_IDH];
	cvdo = vdos[VDO_DISCOVER_ID_CABLE];
	/* ID Header VDO: <15:0> 线缆 VID, <31:27> 产品类型
	 * (3=无源线 4=有源线); Cable VDO: <6:5> VBUS 电流能力
	 * (1=3A 2=5A), <4> VBUS 直通, <17> 插头/插座(0=plug 1=receptacle),
	 * <2:0> USB SS 支持档. 字段定义见协议栈 inc/pd_core.h(内部头,
	 * 胶水不引用, 这里按位自解) */
	hm_info("emark: vid=0x%04x type=%u cur_ma=%u cur_cap=%u vbus_thru=%u plug=%u ss=%u raw=%08x %08x %08x %08x\n",
			idh & 0xffff, (idh >> 27) & 0x7, cur_ma,
			(cvdo >> 5) & 0x3, (cvdo >> 4) & 0x1,
			(cvdo >> 17) & 0x1, cvdo & 0x7,
			vdos[0], vdos[1], vdos[2], vdos[3]);
}
#endif	/* CONFIG_USB_POWER_DELIVERY */

/* typec 沿: 打关键状态日志; 充电方向或附着状态变化时发布
 * TYPEC_ATTACH——hm-charger 据此压制源角色(PR_SWAP/OTG)下主充把
 * 自己输出的 VBUS 误采为在位的假插入检测, 并在 SRC 附着(插 OTG
 * 设备)时开关 OTG 会话的充电侧互斥。在位检测的权威仍是主充 VBUS
 * 采样; 当前状态随时可经 TCPC_INFO_PTR / ONLINE 查询 */
static void hm_tcpc_evt_typec(struct hm_tcpc_chip *chip)
{
	int attach;
	bool online, polarity;

	mutex_lock(&chip->lock);
	attach = chip->typec_attach;
	online = chip->typec_online;
	polarity = chip->polarity;
	mutex_unlock(&chip->lock);

	hm_info("typec: attach=%d online=%d polarity=%d\n",
			attach, online, polarity);

	/* 沿判据: 充电方向翻转才发布(SRC 附着=插 OTG 设备不改 online,
	 * OTG 会话由主充驱动直接同步通知框架, 不经这里) */
	if (online != chip->prev_online) {
		struct hm_notify n = {
			.typec = {
				.online = online,
				.attach = attach,
				.polarity = polarity,
			},
		};

		chip->prev_online = online;
		hm_event_publish(HM_EVT_TCPC_TYPEC_ATTACH, &n);
	}
}

/* PD 状态沿: 协商结果管理 + 身份缓存 + PPS 轮询点火/收线 + 发布事件 */
static void hm_tcpc_evt_pd(struct hm_tcpc_chip *chip)
{
	struct hm_notify n;
	int st;
	bool ready;

	mutex_lock(&chip->lock);
	st = chip->pd_state;
	mutex_unlock(&chip->lock);

	switch (st) {
	case PD_CONNECT_PE_READY_SNK:
	case PD_CONNECT_PE_READY_SNK_PD30:
	case PD_CONNECT_PE_READY_SNK_APDO:
		ready = true;
		break;
	case PD_CONNECT_NEW_SRC_CAP:
		/* 新功率包到达: 协商仍在, 但不重刷身份(避免每条消息都发
		 * Get_Source_Cap_Ext) */
		ready = true;
		break;
	default:
		ready = false;
		break;
	}

	if (ready) {
#if IS_ENABLED(CONFIG_USB_POWER_DELIVERY)
		hm_tcpc_read_contract(chip, &n.pd.contract_mv,
				&n.pd.contract_ma);
#else
		n.pd.contract_mv = 0;
		n.pd.contract_ma = 0;
#endif

		/* 首次协商建立: 拉一次适配器身份 */
#if IS_ENABLED(CONFIG_USB_POWER_DELIVERY) && CONFIG_USB_PD_REV30
		if (st == PD_CONNECT_PE_READY_SNK ||
				st == PD_CONNECT_PE_READY_SNK_PD30 ||
				st == PD_CONNECT_PE_READY_SNK_APDO)
			hm_tcpc_fetch_adapter_id(chip);
#endif
		/* 功率包 + eMark: 每次插入只读打一次(栈内缓存,
		 * 不发 PD 消息) */
#if IS_ENABLED(CONFIG_USB_POWER_DELIVERY)
		if (!chip->info_logged &&
				(st == PD_CONNECT_PE_READY_SNK ||
				 st == PD_CONNECT_PE_READY_SNK_PD30 ||
				 st == PD_CONNECT_PE_READY_SNK_APDO)) {
			chip->info_logged = true;
			hm_tcpc_log_pdos(chip);
			hm_tcpc_log_emark(chip);
		}
#endif
	} else {
		/* 协商解除(NONE/复位中/仅 typec): 清框架侧请求态(pps_en
		 * 一并清, 头端电压 GET 自然回 0) */
		mutex_lock(&chip->lock);
		chip->pps_en = false;
		chip->pps_status_valid = false;
		chip->req_dirty = 0;
		chip->req_mv = 0;
		chip->req_ma = 0;
		memset(&chip->adp_id, 0, sizeof(chip->adp_id));
		mutex_unlock(&chip->lock);
		chip->info_logged = false;	/* 下次插入重新打 */

		n.pd.contract_mv = 0;
		n.pd.contract_ma = 0;
	}

	n.pd.pd_state = st;
	hm_info("pd: state=%d contract=%dmV %dmA\n", st, n.pd.contract_mv,
			n.pd.contract_ma);
	hm_event_publish(HM_EVT_TCPC_PD_STATE, &n);
}

static void hm_tcpc_evt_work(struct work_struct *ws)
{
	struct hm_tcpc_chip *chip = container_of(ws, struct hm_tcpc_chip,
			evt_work);
	/* 事件载荷统一包装: pending 各 bit 顺序处理, 每个 if 块先把
	 * 自己的成员写满再发布, 复用同一个变量不跨事件读 */
	struct hm_notify n;
	unsigned int pending;
	int hreset;
	bool water;

	mutex_lock(&chip->lock);
	pending = chip->evt_pending;
	chip->evt_pending = 0;
	mutex_unlock(&chip->lock);

	if (pending & TCPC_EVT_TYPEC)
		hm_tcpc_evt_typec(chip);

	if (pending & TCPC_EVT_PD)
		hm_tcpc_evt_pd(chip);

	if (pending & TCPC_EVT_HRESET) {
		mutex_lock(&chip->lock);
		hreset = chip->hreset_state;
		/* Hard Reset 后协议栈已把策略弹回默认: 框架侧同步清,
		 * 引擎须重新进 PPS */
		chip->pps_en = false;
		chip->pps_status_valid = false;
		chip->req_dirty = 0;
		mutex_unlock(&chip->lock);

		n.hreset.state = hreset;
		hm_info("hard reset: state=%d\n", hreset);
		hm_event_publish(HM_EVT_TCPC_HARD_RESET, &n);
	}

	if (pending & TCPC_EVT_WD) {
		mutex_lock(&chip->lock);
		water = chip->water;
		mutex_unlock(&chip->lock);

		n.wd.water = water;
		hm_info("water detect: %d\n", water);
		hm_event_publish(HM_EVT_TCPC_WD_STATUS, &n);
	}
}

/* ------------------------------------------------------------------ */
/* 状态查询: struct hm_tcpc_info 同步填充(TCPC_INFO_PTR 的后端)        */
/* ------------------------------------------------------------------ */

/* 功率包: 固定类 PDO(tcpm_get_remote_power_cap 解析结果) */
#if IS_ENABLED(CONFIG_USB_POWER_DELIVERY)
static void hm_tcpc_fill_fix_pdo(struct hm_tcpc_chip *chip,
		struct hm_tcpc_info *info)
{
	struct tcpm_remote_power_cap cap;
	int i;

	/* AW 栈的 aw_get_power_cap() 是 ++nr 追加式填充, 不先清零会
	 * 拿栈上残留的 nr 当条数(越界读 + 打出不存在的档) */
	memset(&cap, 0, sizeof(cap));
	if (tcpm_get_remote_power_cap(chip->tcpc, &cap))
		return;

	for (i = 0; i < cap.nr && info->nr_fix_pdo < HM_PD_PDO_MAX; i++) {
		struct hm_pd_pdo *e = &info->fix_pdo[info->nr_fix_pdo];

		if (cap.type[i] == TCPM_POWER_CAP_VAL_TYPE_AUGMENT)
			continue;	/* APDO 走专项查询 */

		e->min_mv = cap.min_mv[i];
		e->max_mv = cap.max_mv[i];
		e->ma = cap.ma[i];
		info->nr_fix_pdo++;
	}
}

#if CONFIG_USB_PD_REV30 && CONFIG_USB_PD_REV30_PPS_SINK
/* 功率包: APDO(PPS) 档位(cap_i 为 游标, 循环到查无返回) */
static void hm_tcpc_fill_apdo(struct hm_tcpc_chip *chip,
		struct hm_tcpc_info *info)
{
	struct tcpm_power_cap_val v;
	uint8_t cap_i = 0;

	while (info->nr_apdo_pdo < HM_PD_PDO_MAX &&
			!tcpm_inquire_pd_source_apdo(chip->tcpc,
					TCPM_POWER_CAP_APDO_TYPE_PPS,
					&cap_i, &v)) {
		struct hm_pd_pdo *e = &info->apdo_pdo[info->nr_apdo_pdo];

		e->pwr_limit = !!v.pwr_limit;
		e->min_mv = v.min_mv;
		e->max_mv = v.max_mv;
		e->ma = v.ma;
		info->nr_apdo_pdo++;
	}
}
#endif	/* PPS_SINK */
#endif	/* CONFIG_USB_POWER_DELIVERY */

static void hm_tcpc_fill_info(struct hm_tcpc_chip *chip,
		struct hm_tcpc_info *info)
{
	memset(info, 0, sizeof(*info));

	if (!chip->tcpc)
		return;

	/* ---- typec 段 ---- */
	mutex_lock(&chip->lock);
	info->attach = chip->typec_attach;	/* 枚举同序, 直接透传 */
	info->online = chip->typec_online;
	info->polarity = chip->polarity;
	info->pd_state = chip->pd_state;
	info->pps_en = chip->pps_en;
	info->req_mv = chip->req_mv;
	info->req_ma = chip->req_ma;
	info->adapter_id = chip->adp_id;
	mutex_unlock(&chip->lock);

	info->rp_curr_ma = tcpm_inquire_typec_remote_rp_curr(chip->tcpc);

#if IS_ENABLED(CONFIG_USB_POWER_DELIVERY)
	/* ---- PD 段 ---- */
	if (tcpm_inquire_pd_connected(chip->tcpc)) {
		int mv, ma;

		info->pd_connected = true;

		if (!tcpm_inquire_pd_contract(chip->tcpc, &mv, &ma)) {
			info->contract_mv = mv;
			info->contract_ma = ma;
		}
	}

	/* ---- 功率包 + eMark(仅 PD 有意义, 非 PD 返回空) ---- */
	hm_tcpc_fill_fix_pdo(chip, info);
#if CONFIG_USB_PD_REV30 && CONFIG_USB_PD_REV30_PPS_SINK
	hm_tcpc_fill_apdo(chip, info);
#endif
	info->cable_ma = tcpm_inquire_cable_current(chip->tcpc);
#endif	/* CONFIG_USB_POWER_DELIVERY */
}

/* ------------------------------------------------------------------ */
/* 控制执行: PPS 进出 / 请求 / Hard Reset / 角色与 Rp                  */
/* ------------------------------------------------------------------ */

#if IS_ENABLED(CONFIG_USB_POWER_DELIVERY) && CONFIG_USB_PD_REV30 && \
		CONFIG_USB_PD_REV30_PPS_SINK
/* 请求钳位: 把请求值收进适配器 PPS 可调窗口 + PD 消息粒度
 * (20mV/50mA)向下取整 —— 策略细节收敛在本层, 上层(hub/引擎)直接
 * 写目标值, 越界不再靠栈拒错. 返回 false=查不到 APDO 窗口(请求值
 * 原样透传, 由栈按固定 PDO 语义处理) */
static bool hm_tcpc_clamp_request(struct hm_tcpc_chip *chip,
		int *mv, int *ma)
{
	struct tcpm_power_cap_val v, best;
	uint8_t cap_i = 0;
	bool has = false;

	/* 选窗: 优先含目标电压的档; 没有则取上界最高的档(截高位) */
	while (!tcpm_inquire_pd_source_apdo(chip->tcpc,
			TCPM_POWER_CAP_APDO_TYPE_PPS, &cap_i, &v)) {
		if (*mv >= v.min_mv && *mv <= v.max_mv) {
			best = v;
			has = true;
			break;
		}
		if (!has || v.max_mv > best.max_mv) {
			best = v;
			has = true;
		}
	}
	if (!has)
		return false;

	*mv = clamp(*mv, best.min_mv, best.max_mv);
	*ma = min(*ma, best.ma);
	/* 限功率头(膝点): pwr_limit 置位时窗电流不可信, 按 pdp 折算 */
	if (best.pwr_limit) {
		int pdp;

		mutex_lock(&chip->lock);
		pdp = chip->adp_id.valid ? chip->adp_id.pdp : 0;
		mutex_unlock(&chip->lock);
		if (pdp > 0)
			*ma = min(*ma, pdp * 1000 / *mv);
	}

	/* PD 粒度向下取整: 永不超出请求值 */
	*mv = *mv / 20 * 20;
	*ma = *ma / 50 * 50;
	return true;
}
#endif	/* PPS_SINK */

/* 发起一次电压/电流请求: PPS 使能时策略锁在 APDO(dpm 自动落 PPS 档),
 * 未使能时按固定 PDO 选择(语义与 mtk_pd_adapter pd_set_cap 一致);
 * 调用方已保证 req_dirty 双置位(值成对新鲜) */
static int hm_tcpc_apply_request(struct hm_tcpc_chip *chip)
{
#if IS_ENABLED(CONFIG_USB_POWER_DELIVERY)
	int mv, ma, rc;
	bool pps;

	mutex_lock(&chip->lock);
	mv = chip->req_mv;
	ma = chip->req_ma;
	pps = chip->pps_en;
	mutex_unlock(&chip->lock);

#if CONFIG_USB_PD_REV30 && CONFIG_USB_PD_REV30_PPS_SINK
	/* 收进 PPS 窗口+粒度取整; 查无窗口原样透传(走固定 PDO 选择) */
	hm_tcpc_clamp_request(chip, &mv, &ma);
#endif

	rc = tcpm_dpm_pd_request(chip->tcpc, mv, ma, NULL);
	if (!rc) {
		/* 新合同生效, 缓存的头端测量作废 */
		mutex_lock(&chip->lock);
		chip->pps_status_valid = false;
		mutex_unlock(&chip->lock);
		hm_info("request %dmV %dmA ok\n", mv, ma);
	} else if (!pps) {
		/* 进 PPS 前的过渡请求: 上层惯例是先把请求对写齐(把轨
		 * 拉到目标附近), 再经 TCPC_PPS_EN 正式进 PPS。此时策略
		 * 还没切到 APDO, 这笔走的是固定 PDO 选择; AW 栈
		 * (aw_request_pdo)要求电压与某个固定档严格相等, PPS 目标
		 * 电压(如 8960mV)必然落空, 返回 TCPM_ERROR_UNKNOWN。
		 * 这只是"没拉过去", 不是 PPS 失败, 不能阻断进入流程——
		 * 真正的首笔 PPS 请求由 TCPC_PPS_EN -> set_pps_en(true)
		 * -> tcpm_set_apdo_charging_policy() 下发(带缓存的对值)。
		 * PPS 生效后(pps=true)的调压请求失败才向上报。 */
		hm_info("request %dmV %dmA skip (pre-pps transitional): %d\n",
				mv, ma, rc);
		return 0;
	} else {
		hm_warn("request %dmV %dmA fail: %d\n", mv, ma, rc);
	}

	return hm_tcpc_to_errno(rc);
#else
	return -EOPNOTSUPP;
#endif
}

/* 进/出 PPS: 进 = APDO 充电策略(带首笔请求), 退 = 弹回默认策略
 * 并显式回到 5V 固定档 */
static int hm_tcpc_set_pps_en(struct hm_tcpc_chip *chip, bool en)
{
#if IS_ENABLED(CONFIG_USB_POWER_DELIVERY) && CONFIG_USB_PD_REV30 && \
		CONFIG_USB_PD_REV30_PPS_SINK
	int rc;

	if (en) {
		int mv, ma;

		mutex_lock(&chip->lock);
		mv = chip->req_mv;
		ma = chip->req_ma;
		mutex_unlock(&chip->lock);

		/* 首笔请求为空(0/0)直接拒绝: 0 值进栈会(即便最终请求失败)
		 * 把栈侧策略切成 PPS 并缓存 0/0 目标, 污染后续自动重谈 */
		if (!mv || !ma)
			return -EAGAIN;

		/* 菜单门+钳位: 查不到 APDO 窗口=适配器无 PPS 能力(或
		 * 协商未就绪), 不必进栈; 查到则收进窗口+粒度取整 */
		if (!hm_tcpc_clamp_request(chip, &mv, &ma))
			return -EINVAL;

		rc = tcpm_set_apdo_charging_policy(chip->tcpc,
				DPM_CHARGING_POLICY_PPS, mv, ma, NULL);
		if (!rc) {
			mutex_lock(&chip->lock);
			chip->pps_en = true;
			chip->pps_status_valid = false;	/* 新会话重新查 */
			chip->pps_vbus_nosupp = false;
			chip->req_dirty = 0;
			mutex_unlock(&chip->lock);
		} else {
			/* AW 栈的 tcpm_set_apdo_charging_policy() 在
			 * request_apdo 返回 1(落窗失败)时也会把策略变量置成
			 * PPS, 这里复位回默认策略, 免得胶水以为还在固定档、
			 * 栈却按 PPS 语义发后续请求(定点复位在 AW 上只赋值
			 * 不发 PD 消息, 无副作用) */
			tcpm_reset_pd_charging_policy(chip->tcpc, NULL);
		}
	} else {
		rc = tcpm_reset_pd_charging_policy(chip->tcpc, NULL);
		mutex_lock(&chip->lock);
		chip->pps_en = false;
		chip->pps_status_valid = false;
		chip->req_dirty = 0;
		mutex_unlock(&chip->lock);

		/* 退出 PPS 必须把适配器拉回固定档 5V: AW 栈的
		 * tcpm_reset_pd_charging_policy() 只把策略变量复位, 不发
		 * 任何 PD 消息(不同于 MTK 栈的 REQUEST_AGAIN 重谈), 适配
		 * 器会停在最后一笔 PPS 电压上——切回 QC/暂停/退出直充时
		 * 主充输入被顶到 7~11V, 既超 QC 通路预期也浪费。先复位
		 * 策略(保证这笔走固定 PDO 选择), 再显式要 5V/500mA;
		 * 失败仅记录, 不影响退出结果(MTK 栈上这笔与重谈去重)。 */
		if (!rc) {
			int r2 = tcpm_dpm_pd_request(chip->tcpc, 5000, 500, NULL);

			if (r2)
				hm_dbg("pps exit: back to 5V fail: %d\n", r2);
		}
	}

	if (rc)
		hm_warn("pps %s fail: %d\n", en ? "enter" : "exit", rc);
	else
		hm_info("pps %s ok\n", en ? "enter" : "exit");

	return hm_tcpc_to_errno(rc);
#else
	return -EOPNOTSUPP;
#endif
}

/* ------------------------------------------------------------------ */
/* hm_tcpc psy                                                          */
/* ------------------------------------------------------------------ */

#if IS_ENABLED(CONFIG_USB_POWER_DELIVERY)
/* VOUT/ITA 共用一次 Get_PPS_Status: 300ms 内第二个读者直接复用 */
static int hm_tcpc_get_pps_status(struct hm_tcpc_chip *chip,
		struct pd_pps_status *st)
{
	int rc;

	mutex_lock(&chip->lock);
	if (chip->pps_en && chip->pps_status_valid &&
			time_before(jiffies, chip->pps_status_jf +
				msecs_to_jiffies(PPS_STATUS_TTL_MS))) {
		*st = chip->pps_status;
		mutex_unlock(&chip->lock);
		return 0;
	}
	mutex_unlock(&chip->lock);

	rc = tcpm_dpm_pd_get_pps_status(chip->tcpc, NULL, st);
	if (rc)
		return rc;

	mutex_lock(&chip->lock);
	chip->pps_status = *st;
	chip->pps_status_jf = jiffies;
	chip->pps_status_valid = true;
	mutex_unlock(&chip->lock);

	return 0;
}
#endif

static int hm_tcpc_psy_get_prop(struct power_supply *psy,
		enum power_supply_property psp,
		union power_supply_propval *val)
{
	struct hm_tcpc_chip *chip = power_supply_get_drvdata(psy);

	/* psy ABI 电压/电流 uV/uA, 内部 mV/mA, 在此边界换算 */
	switch ((int)psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		mutex_lock(&chip->lock);
		val->intval = chip->typec_online;
		mutex_unlock(&chip->lock);
		break;

	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
	case POWER_SUPPLY_PROP_CURRENT_NOW: {
		int mv = 0, ma = 0;

#if IS_ENABLED(CONFIG_USB_POWER_DELIVERY)
		hm_tcpc_read_contract(chip, &mv, &ma);
#endif
		val->intval = (psp == POWER_SUPPLY_PROP_VOLTAGE_NOW) ?
				mv * 1000 : ma * 1000;
		break;
	}

	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		/* 当前选中对象的档位上限(选中的 PDO/APDO 能力) */
		val->intval = 0;
#if IS_ENABLED(CONFIG_USB_POWER_DELIVERY)
		{
			struct tcpm_power_cap_val cv;

			if (!tcpm_inquire_select_source_cap(chip->tcpc, &cv))
				val->intval = (psp ==
					POWER_SUPPLY_PROP_VOLTAGE_MAX) ?
					cv.max_mv * 1000 : cv.ma * 1000;
		}
#endif
		break;

	case HM_POWER_SUPPLY_PROP_ADAPTER_VBUS_MV:
		/* 充电头端电压(适配器自报): 查 PPS Status(300ms 缓存),
		 * 阻塞到对端应答/超时; 未在 PPS 不发消息, 回 0。
		 * output_mv == -1 是 TCPM/MTK 对 PPS Status 0xFFFF 的
		 * NOTSUPP 标记, 表示适配器不报这项测量, 不是查询失败:
		 * 归一成 0, 消费方按"无数据"回退设备侧 VBUS */
#if IS_ENABLED(CONFIG_USB_POWER_DELIVERY)
	{
		struct pd_pps_status st;
		bool pps;

		mutex_lock(&chip->lock);
		pps = chip->pps_en;
		mutex_unlock(&chip->lock);

		if (!pps) {
			val->intval = 0;
			break;
		}

		if (hm_tcpc_get_pps_status(chip, &st)) {
			hm_dbg("pps status fail\n");
			return -ENODATA;	/* 瞬态失败: 消费方保持旧值 */
		}

		/* 适配器报 0xFFFF(不测输出电压)是常态, 不是错误: 引擎
		 * 每拍都读, 只在本会话首次发现时打一条, 后续静默 */
		if (st.output_mv > 0) {
			hm_dbg("pps adp vbus=%dmV flags=0x%x\n",
					st.output_mv, st.real_time_flags);
		} else if (!chip->pps_vbus_nosupp) {
			chip->pps_vbus_nosupp = true;
			hm_info("pps adp vbus not reported (flags=0x%x), use device vbus\n",
					st.real_time_flags);
		}
		val->intval = st.output_mv > 0 ? st.output_mv : 0;
		break;
	}
#else
		return -EOPNOTSUPP;
#endif

	case HM_POWER_SUPPLY_PROP_ADAPTER_IBUS_MA:
		/* 充电头端电流(适配器自报): PPS Status 的 output_ma,
		 * 与 ADAPTER_VBUS_MV 同源(共享 300ms 缓存)。未在 PPS 或
		 * 适配器报 0xFF(NOTSUPP)都归一成 0, 消费方落回其它源 */
#if IS_ENABLED(CONFIG_USB_POWER_DELIVERY)
	{
		struct pd_pps_status st;
		bool pps;

		mutex_lock(&chip->lock);
		pps = chip->pps_en;
		mutex_unlock(&chip->lock);

		if (!pps) {
			val->intval = 0;
			break;
		}

		if (hm_tcpc_get_pps_status(chip, &st)) {
			hm_dbg("pps status fail\n");
			return -ENODATA;	/* 瞬态失败: 消费方保持旧值 */
		}

		val->intval = st.output_ma > 0 ? st.output_ma : 0;
		break;
	}
#else
		return -EOPNOTSUPP;
#endif

	case HM_POWER_SUPPLY_PROP_TCPC_INFO_PTR:
		if (!val->strval)
			return -EINVAL;
		hm_tcpc_fill_info(chip,
				(struct hm_tcpc_info *)val->strval);
		break;

	case HM_POWER_SUPPLY_PROP_TCPC_PPS_EN:
		mutex_lock(&chip->lock);
		val->intval = chip->pps_en;
		mutex_unlock(&chip->lock);
		break;

	case HM_POWER_SUPPLY_PROP_TCPC_ROLE:
		val->intval = tcpm_inquire_typec_role(chip->tcpc);
		break;

	default:
		return -EINVAL;
	}

	return 0;
}

static int hm_tcpc_psy_set_prop(struct power_supply *psy,
		enum power_supply_property psp,
		const union power_supply_propval *val)
{
	struct hm_tcpc_chip *chip = power_supply_get_drvdata(psy);
	int rc = 0;

	switch ((int)psp) {
	case HM_POWER_SUPPLY_PROP_VBUS_REQ_MV:
	case HM_POWER_SUPPLY_PROP_IBUS_REQ_MA:
		/* 成对写齐才发起: 单写只暂存, 避免半新半旧组合发出去 */
		mutex_lock(&chip->lock);
		if (psp == HM_POWER_SUPPLY_PROP_VBUS_REQ_MV) {
			chip->req_mv = val->intval;
			chip->req_dirty |= REQ_DIRTY_MV;
		} else {
			chip->req_ma = val->intval;
			chip->req_dirty |= REQ_DIRTY_MA;
		}
		if (chip->req_dirty != REQ_DIRTY_BOTH) {
			mutex_unlock(&chip->lock);
			return 0;	/* 另一半还没写, 等齐 */
		}
		chip->req_dirty = 0;
		mutex_unlock(&chip->lock);

		rc = hm_tcpc_apply_request(chip);
		break;

	case HM_POWER_SUPPLY_PROP_TCPC_PPS_EN:
		rc = hm_tcpc_set_pps_en(chip, !!val->intval);
		break;

	case HM_POWER_SUPPLY_PROP_TCPC_HRESET:
#if IS_ENABLED(CONFIG_USB_POWER_DELIVERY)
		if (val->intval) {
			int trc = tcpm_dpm_pd_hard_reset(chip->tcpc, NULL);

			/* 结果沿(TCP_NOTIFY_HARD_RESET_STATE)随后到;
			 * 这里只回发送受理结果 */
			rc = hm_tcpc_to_errno(trc);
			if (rc)
				hm_warn("hard reset send fail: %d\n", trc);
		}
#else
		rc = -EOPNOTSUPP;
#endif
		break;

	case HM_POWER_SUPPLY_PROP_TCPC_ROLE:
		/* 枚举同序锚定, 越界拒绝(切角色会引发重附着) */
		if (val->intval < HM_TCPC_ROLE_UNKNOWN ||
				val->intval > HM_TCPC_ROLE_TRY_SNK)
			return -EINVAL;
		rc = hm_tcpc_to_errno(tcpm_typec_change_role(chip->tcpc,
				(uint8_t)val->intval));
		break;

	case HM_POWER_SUPPLY_PROP_TCPC_RP_LEVEL:
		if (val->intval < HM_TCPC_RP_DFT ||
				val->intval > HM_TCPC_RP_3_0)
			return -EINVAL;
		rc = hm_tcpc_to_errno(tcpm_typec_set_rp_level(chip->tcpc,
				(uint8_t)val->intval));
		break;

	default:
		rc = -EINVAL;
		break;
	}

	return rc;
}

/* 标准属性可从 sysfs 读(调试用); 自定义属性不在表内, 仅内核可达 */
static enum power_supply_property hm_tcpc_psy_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static const struct power_supply_desc hm_tcpc_psy_desc = {
	.name			= HM_PSY_TCPC,
	.type			= POWER_SUPPLY_TYPE_USB_PD,
	.properties		= hm_tcpc_psy_props,
	.num_properties		= ARRAY_SIZE(hm_tcpc_psy_props),
	.get_property		= hm_tcpc_psy_get_prop,
	.set_property		= hm_tcpc_psy_set_prop,
};

/* ------------------------------------------------------------------ */
/* platform driver                                                      */
/* ------------------------------------------------------------------ */
static void hm_tcpc_parse_dt(struct hm_tcpc_chip *chip)
{
	struct device_node *np = chip->dev->of_node;

	if (of_property_read_string(np, "tcpc-name", &chip->tcpc_name))
		chip->tcpc_name = TCPC_NAME_DFLT;
}

static int hm_tcpc_probe(struct platform_device *pdev)
{
	struct hm_tcpc_chip *chip;
	struct power_supply_config psy_cfg = { };
	int rc;

	hm_info("probe enter\n");

	chip = devm_kzalloc(&pdev->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;
	chip->dev = &pdev->dev;
	mutex_init(&chip->lock);

	hm_tcpc_parse_dt(chip);

	/* 协议栈未起/板子无 typec: 本节点本就不该出现在这类 DT 里,
	 * 静默让位(probe 失败, 不阻后续) */
	chip->tcpc = tcpc_dev_get_by_name(chip->tcpc_name);
	if (!chip->tcpc) {
		hm_info("tcpc \"%s\" not found, probe deferred\n",
				chip->tcpc_name);
		return -ENODEV;
	}
	hm_info("got tcpc \"%s\"\n", chip->tcpc_name);

	/* 专属工作队列(单实例串行): 通知链重活专用, 不占 system_wq */
	chip->wq = alloc_workqueue("hm_mtk_tcpc", WQ_UNBOUND, 1);
	if (!chip->wq)
		return -ENOMEM;

	INIT_WORK(&chip->evt_work, hm_tcpc_evt_work);

	/* psy 先行: 通知链一接上, 消费方就可能经事件来 GET/SET */
	psy_cfg.drv_data = chip;
	psy_cfg.of_node = chip->dev->of_node;
	chip->hm_tcpc_psy = devm_power_supply_register(chip->dev,
			&hm_tcpc_psy_desc, &psy_cfg);
	if (IS_ERR(chip->hm_tcpc_psy)) {
		rc = PTR_ERR(chip->hm_tcpc_psy);
		hm_err("register hm_tcpc psy fail(%d)\n", rc);
		goto err_wq;
	}

	/* 通知链最后接: 完整构造之前外部到达不了本驱动 */
	chip->nb.notifier_call = hm_tcpc_notify;
	rc = register_tcp_dev_notifier(chip->tcpc, &chip->nb,
			TCP_NOTIFY_TYPE_ALL);
	if (rc < 0) {
		hm_err("register notifier fail: %d\n", rc);
		goto err_wq;
	}

	platform_set_drvdata(pdev, chip);

	/* 补始态: probe 晚于插拔(开机带线)时通知已丢, 用 inquire 自采
	 * 一份初值并按沿走一遍 evt_work(打状态/发事件, 与真实沿同路) */
	mutex_lock(&chip->lock);
	chip->typec_attach = tcpm_inquire_typec_attach_state(chip->tcpc);
	chip->typec_online = hm_tcpc_attach_is_chg(chip->typec_attach);
	chip->prev_online = chip->typec_online;	/* 首拍不发布沿 */
	chip->pd_state = tcpm_inquire_pd_connected(chip->tcpc) ?
			PD_CONNECT_PE_READY_SNK : PD_CONNECT_NONE;
	chip->evt_pending |= TCPC_EVT_TYPEC | TCPC_EVT_PD;
	mutex_unlock(&chip->lock);
	queue_work(chip->wq, &chip->evt_work);

	hm_info("probe ok: tcpc=%s\n", chip->tcpc_name);
	return 0;

err_wq:
	destroy_workqueue(chip->wq);
	return rc;
}

static int hm_tcpc_remove(struct platform_device *pdev)
{
	struct hm_tcpc_chip *chip = platform_get_drvdata(pdev);

	/* 通知链先拆(不再有新事件), 再排空在跑的重活, 最后拆队列 */
	unregister_tcp_dev_notifier(chip->tcpc, &chip->nb,
			TCP_NOTIFY_TYPE_ALL);
	cancel_work_sync(&chip->evt_work);
	destroy_workqueue(chip->wq);
	return 0;
}

static const struct of_device_id hm_tcpc_of_match[] = {
	{ .compatible = "hm,mtk-tcpc", },
	{ },
};
MODULE_DEVICE_TABLE(of, hm_tcpc_of_match);

static struct platform_driver hm_tcpc_driver = {
	.driver = {
		.name = "hm-mtk-tcpc",
		.of_match_table = hm_tcpc_of_match,
	},
	.probe = hm_tcpc_probe,
	.remove = hm_tcpc_remove,
};

module_platform_driver(hm_tcpc_driver);
MODULE_AUTHOR("hm fchg");
MODULE_DESCRIPTION("HM platform glue to MTK typec/tcpc stack (psy hm_tcpc + HM_EVT_TCPC_* events)");
MODULE_LICENSE("GPL");
