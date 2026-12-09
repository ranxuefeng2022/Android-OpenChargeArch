/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2026 ranxuefeng2022
 *
 * hm_tcpc.h - typec/PD 域契约(psy "hm_tcpc", 生产者 hm-fchg/hm_mtk_tcpc)
 *
 * 本头只放域载荷类型(镜像枚举 + 快照结构体); 承载它们的属性 ID
 * (TCPC_INFO_PTR / TCPC_PPS_EN / ...)留在 hm_psy.h 的中央属性枚举
 * (单一 ID 空间防撞号), 并经 hm_psy.h 包含进所有模块。
 *
 * 消费方用法(hm_tcpc_info 的同步填充, 同 CTX_PTR 模式):
 *
 *	struct hm_tcpc_info ti;
 *	union power_supply_propval val = { .strval = (const char *)&ti };
 *
 *	rc = hm_psy_get_by_name(&chip->hm_tcpc_psy, "hm_tcpc");
 *	if (rc) ...			// 胶水还没起来, 旧值/重试
 *	rc = HM_PSY_GET_PROP(chip->hm_tcpc_psy,
 *			HM_POWER_SUPPLY_PROP_TCPC_INFO_PTR, &val);
 *	if (!rc) ...			// ti 已就绪(协议沿查询, 快照语义)
 *
 * 填充是对协议栈 inquire 接口的实时快照(不缓存功率包), 无单调用者
 * 限制; 但其中"适配器身份/eMark"段只在 PD 就绪沿刷新一次, 属缓存。
 * 下方镜像枚举全部与 tcpm.h 的原枚举"同序锚定"(显式起点、不重排、
 * 只在尾部追加), 胶水侧直接强转透传, 消费方无需引协议栈头。
 */
#ifndef __HM_TCPC_H__
#define __HM_TCPC_H__

#include <linux/types.h>

#define HM_PD_PDO_MAX		7	/* 对齐 PDO_MAX_NR(PD 消息单包最大对象数) */

/* typec 附着状态: 镜像 tcpm.h 的 enum typec_attach_type */
enum hm_tcpc_attach {
	HM_TCPC_UNATTACHED = 0,
	HM_TCPC_ATTACHED_SNK,
	HM_TCPC_ATTACHED_SRC,
	HM_TCPC_ATTACHED_AUDIO,
	HM_TCPC_ATTACHED_DEBUG,		/* Rd, Rd */
	HM_TCPC_ATTACHED_DBGACC_SNK,	/* Rp, Rp */
	HM_TCPC_ATTACHED_CUSTOM_SRC,	/* 同 Rp */
	HM_TCPC_ATTACHED_NORP_SRC,	/* 无 Rp */
	HM_TCPC_PROTECTION,
};

/* typec 端口角色: 镜像 tcpm.h 的 enum typec_role_defination */
enum hm_tcpc_role {
	HM_TCPC_ROLE_UNKNOWN = 0,
	HM_TCPC_ROLE_SNK,
	HM_TCPC_ROLE_SRC,
	HM_TCPC_ROLE_DRP,
	HM_TCPC_ROLE_TRY_SRC,
	HM_TCPC_ROLE_TRY_SNK,
};

/* 本地 Rp 广播档(SRC 方向电流能力): 镜像 enum tcpc_rp_lvl */
enum hm_tcpc_rp {
	HM_TCPC_RP_DFT = 0,	/* 500mA(USB 缺省) */
	HM_TCPC_RP_1_5,		/* 1.5A */
	HM_TCPC_RP_3_0,		/* 3.0A */
};

/* PD 连接状态: 镜像 tcpm.h 的 enum pd_connect_result(仅前 12 个,
 * DBGACC 变体项目不用不镜像) */
enum hm_pd_connect {
	HM_PD_CONNECT_NONE = 0,
	HM_PD_CONNECT_TYPEC_ONLY_SNK_DFT,
	HM_PD_CONNECT_TYPEC_ONLY_SNK,
	HM_PD_CONNECT_TYPEC_ONLY_SRC,
	HM_PD_CONNECT_PE_READY_SNK,
	HM_PD_CONNECT_PE_READY_SRC,
	HM_PD_CONNECT_PE_READY_SNK_PD30,
	HM_PD_CONNECT_PE_READY_SRC_PD30,
	HM_PD_CONNECT_PE_READY_SNK_APDO,	/* 含 APDO(PPS) 能力 */
	HM_PD_CONNECT_HARD_RESET,
	HM_PD_CONNECT_SOFT_RESET,
	HM_PD_CONNECT_NEW_SRC_CAP,
};

/* 单条功率对象(fix_pdo[]=固定档, apdo_pdo[]=PPS 档; 所在数组即类型) */
struct hm_pd_pdo {
	u8	pwr_limit;	/* PPS 限功率 0/1: 置位时 ma 不可信, 需按 pdp*1000/max_mv 折算 */
	int	min_mv;		/* 电压下限 mV: 固定档=max_mv; PPS 档=可调下界, 低于被 Reject */
	int	max_mv;		/* 电压上限 mV: 固定档=该档标称电压; PPS 档=可调上界(请求钳位) */
	int	ma;		/* 最大电流 mA: 实际输入限流取 min(本值, cable_ma, rp_curr_ma) */
};

/* 适配器身份(Get_Source_Cap_Ext, PE_READY 沿缓存一次;
 * fw/hw 版本只在拉取时打日志, 不进快照) */
struct hm_pd_adapter_id {
	bool	valid;		/* 拉取成功 0/1: 置位后下列字段才有意义, 否则全 0 */
	int	vid;		/* 厂商 VID(USB-IF 分配): 兼容表检索键之一 */
	int	pid;		/* 产品 PID: 与 vid 组合定位充电头型号, 生产黑名单/特殊策略用 */
	int	pdp;		/* 额定功率 W: pwr_limit 置位时折算 PPS 电流上限 */
};

/* typec/PD 状态快照(TCPC_INFO_PTR 的填充目标): 只留充电策略
 * 会用到的字段, 协议调试细节查协议栈原始接口 */
struct hm_tcpc_info {
	/* ---- typec 段(实时) ---- */
	int			attach;		/* 附着状态 enum hm_tcpc_attach: 0=未接 1=SNK充电姿态
				 * 2=SRC供电姿态(OTG) 3=音频配件 4/5=调试模式
				 * 6/7=非标Rp源 8=异常保护 */
	bool			online;		/* 充电方向附件在位 0/1: 1=正以 SNK 姿态接着可充电
				 * 的线(attach==1 的便捷布尔), 0=拔出或 OTG 供电 */
	bool			polarity;	/* CC 线极性: 0=CC1 1=CC2(正反插均正常);
				 * 排查插反/单边磨损用, 策略不读 */
	int			rp_curr_ma;	/* 对端 Rp 广播电流能力 mA: 500/1500/3000, 0=未接;
				 * 仅无 PD 协商时(纯 typec)作限流依据 */

	/* ---- PD 段(实时) ---- */
	bool			pd_connected;	/* PD 供电协商已建立 0/1: 1=有显式协商(固定档/PPS
				 * 均算), 0=纯 typec 5V 或已拔出 */
	int			pd_state;	/* PD 状态 enum hm_pd_connect: 0=无PD 1/2=纯typec受电
				 * (1=缺省5V) 3=纯typec供电 4~8=协商就绪受电
				 * (6=PD30, 8=支持APDO/PPS) 9/10=硬/软复位中
				 * 11=适配器能力重谈(新Source Cap) */
	bool			pps_en;		/* 框架 PPS 使能镜像 0/1: 1=已进 PPS 调压模式,
				 * 0=固定档(新插拔/硬复位被胶水清零, 引擎须
				 * 重走 PPS 进入流程) */
	int			req_mv;		/* 最近 VBUS 请求缓存 mV: 0=已清(新插拔/硬复位),
				 * 非 0=与 req_ma 成对写齐后发出的最近请求值 */
	int			req_ma;		/* 最近 IBUS 限流请求缓存 mA: 语义同 req_mv */
	int			contract_mv;	/* 协商生效电压 mV: 0=未协商(纯 typec 时实际 5V),
				 * 非 0=适配器承诺值(可能小于请求值) */
	int			contract_ma;	/* 协商生效电流 mA: 0=未协商, 非 0=适配器承诺值 */

	/* ---- 功率包(实时, 解析自适配器 Source Cap) ---- */
	int			nr_fix_pdo;			/* fix_pdo[] 有效条数: 常见 2~4(5V/9V/12V...),
					 * 0=非 PD 或解析失败 */
	struct	hm_pd_pdo fix_pdo[HM_PD_PDO_MAX];	/* 固定档明细: 高压直充的
						 * 选档菜单(max_mv=标称电压) */
	int			nr_apdo_pdo;		/* apdo_pdo[] 有效条数: 常见 1~2, 0=适配器
					 * 不支持 PPS */
	struct	hm_pd_pdo apdo_pdo[HM_PD_PDO_MAX];	/* PPS 档明细: 直充调压
						 * 工作区间(min~max 可调) */

	/* ---- 身份/线缆(PE_READY 沿缓存) ---- */
	struct	hm_pd_adapter_id	adapter_id;	/* 适配器身份: valid=0 时
						 * 整段无效(非 PD30 头常见) */
	int			cable_ma;	/* eMark 线缆电流上限 mA: 5000=eMark 5A 线, 3000=
			 * eMark 3A 线, 0=无 eMark/未发现完/非 PD(按 3000 用) */
};

#endif /* __HM_TCPC_H__ */
