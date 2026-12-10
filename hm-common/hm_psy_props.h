/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2026 ranxuefeng2022
 *
 * hm_psy_props.h - psy 属性 ID / 类型 / 协议的契约域(全框架单一 ID 空间)
 *
 * 本头是 hm_psy.h 按域拆分出的"属性契约域": 框架里变动最频繁的部分
 * (每加一个属性只重编依赖本域的目标)。模块代码照常 include hm_psy.h
 * (伞形, 见该头); 新模块如果只需要属性枚举不要读写 API, 可单独引本头。
 *
 * 语义与规则(原 hm_psy.h 全文保留):
 *   - 自定义属性从最大标准值(POWER_SUPPLY_PROP_SERIAL_NUMBER)加
 *     HM_POWER_SUPPLY_PROP_OFFSET 起编, 留足与未来标准增量的距离;
 *   - 自定义属性只在内核空间存在: 不进 desc->properties(按标准枚举
 *     索引 power_supply_attrs[] 建 sysfs, 越界读; 5.1 起核心又按属性
 *     表过滤)——读写一律走 hm_psy.h 的 HM_PSY_GET/SET_PROP();
 *   - 属性注释即契约(生产者/值域/单位/内核专用与否), 新属性四处
 *     同步: 本枚举 + 生产者 get/set case + 消费方读点 + (标准区)
 *     properties[] 表。
 */
#ifndef __HM_PSY_PROPS_H__
#define __HM_PSY_PROPS_H__

#include <linux/power_supply.h>
#include <linux/types.h>

/* 自定义属性区相对最大标准值的偏移 */
#define HM_POWER_SUPPLY_PROP_OFFSET	64

enum hm_power_supply_property {
	/* 编号起点哨兵, 仅作标记, 不得当属性用 */
	HM_POWER_SUPPLY_PROP_BASE = POWER_SUPPLY_PROP_SERIAL_NUMBER +
				     HM_POWER_SUPPLY_PROP_OFFSET,

	HM_POWER_SUPPLY_PROP_CHARGING_ENABLED,	/* int: 充电使能 0/1 */
	HM_POWER_SUPPLY_PROP_INPUT_CURRENT_MA,	/* int: 输入限流, mA */
	HM_POWER_SUPPLY_PROP_CHARGE_CURRENT_MA,	/* int: 充电电流, mA */
	HM_POWER_SUPPLY_PROP_CHARGE_VOLTAGE_MV,	/* int: 浮充电压, mV */
	HM_POWER_SUPPLY_PROP_ITERM_MA,		/* int: 终止电流, mA */
	HM_POWER_SUPPLY_PROP_VINDPM_MV,		/* int: 输入压降门限, mV */
	HM_POWER_SUPPLY_PROP_CHARGE_DONE,	/* int: 充电完成 0/1 (battery psy; 只读, 主充 CHG_STAT==FULL 导出, 重开启充电回落 0; 软件满充锁存时恒 1) */
	HM_POWER_SUPPLY_PROP_FULL_LATCH,	/* 写: 软件满充锁存 0/1 (battery psy; 引擎普充软件截止时置 1——status 覆盖报 FULL, 与 chg_disable 投票成对; 重充/拔线清 0 恢复计算值) */
	HM_POWER_SUPPLY_PROP_SCREEN_ON,	/* 写: 屏幕亮/灭 0/1 (battery psy; 显示栈在外置模块树, 内核侧无事件源——由外置树显示 glue 或 HAL 推入; 存储兼 GET。缺省 1(亮屏, 保守向): 接缝未接通时温区表只走亮屏档(电流更低), 灭屏加速档不激活) */
	HM_POWER_SUPPLY_PROP_SOH,	/* int: 电池健康度 %, = FCC(学习)/设计容量 (battery psy; 只读, 本地算, FG 未学习时恒 100) */
	HM_POWER_SUPPLY_PROP_BATT_R_PTIM,	/* int: 电池内阻 PTIM 实测原值 (battery psy; 只读, mtk_battery 提供: gauge auxadc "pmic_ptim_r"; 单位按 fgr_construct_vboot 公式推断 0.1mΩ, 上机核定; 无 PTIM 硬件回错误) */
	HM_POWER_SUPPLY_PROP_BATT_R_MOHM,	/* int: 电池回路总阻抗(DCIR+板级走线), mΩ (battery psy; GET=当前标定值, SET=在线校准, 钳位 20~200; cms 的 vbat_cell 补偿与 fchg 的 IR 前馈共用此唯一口径) */
	HM_POWER_SUPPLY_PROP_USB_DETECT,	/* 写: 推入 vbus 原始采样 0/1 */
	HM_POWER_SUPPLY_PROP_CHG_TYPE,		/* int: 检测类型, enum hm_power_supply_type */
	HM_POWER_SUPPLY_PROP_PROTOCOL_SELECT,	/* 写: 输入协议, enum hm_chg_proto */
	HM_POWER_SUPPLY_PROP_PROTOCOL_NOW,	/* int: 当前生效的输入协议, enum hm_chg_proto (usb psy 读; 透传
						 * hm-charger 的 sel_protocol 账本, 只读。策略层/日志用它对
						 * "现在在什么轨"留痕, 与 CHG_TYPE(检测到的能力)是两个概念) */
	HM_POWER_SUPPLY_PROP_HV_BANNED,	/* int: 高压快充被禁 0/1 (usb psy 读; = KPOC && 进水, 见
					 * chg_hv_banned。引擎协议仲裁的 HVDCP/PPS 档前提之一; 读沿
					 * 由 HM_EVT_TCPC_WD_STATUS 事件踢引擎拍保证时效) */
	HM_POWER_SUPPLY_PROP_INPUT_SUSPEND,	/* int: 输入挂起 0/1 (停止从适配器取电) */
	HM_POWER_SUPPLY_PROP_OTG_SESSION,	/* int: OTG 供电会话 0/1 (写: 主充驱动在 BOOST_EN 下发前/撤销后同步通知 usb psy。框架收到 1 立即关充电+撤挂起+压制 VBUS 假插入, 收到 0 撤票恢复; 与 VBUS 采样异步, 保证 5V 出来之前主充已处于安全态。OTG 开关本身只有 "usb-otg-vbus" regulator 一个入口(extcon HOST), 本属性只做会话同步) */
	HM_POWER_SUPPLY_PROP_OTG_OUT_ON,	/* int: OTG 输出当前是否开着 0/1 (读: 主充 psy, = BOOST_EN 已下发成功且未被回滚, 纯内存快照不读寄存器; hm-charger 在 VBUS 采样路径做兜底判源, 主充驱动未通知到框架时用) */
	HM_POWER_SUPPLY_PROP_RAW_SOC,
	HM_POWER_SUPPLY_PROP_BAT_ID,	/* int: 电池 ID(battery psy, ID 通道接入前恒 0), 无单位 */
	HM_POWER_SUPPLY_PROP_SERIES_CELLS,	/* int: 串联电芯数(battery psy, 只读: 1=单电芯 2=串联双电芯;
						 * 静态方案属性, DT 提供——快充算法据此区分端子电压语义:
						 * 2S 下 vbat 为堆叠电压, 窗口/前馈按电芯数换算), 无单位 */	/* int: 原始 soc 百分比 (battery psy; 写: 算法模块推入) */
	HM_POWER_SUPPLY_PROP_JEITA_ZONE,	/* int: JEITA 分区, enum hm_jeita_zone(定义见本头; battery 侧
						 * 预留未实现——读之 -EINVAL, 温度分区当前经主充 psy 的
						 * TSBAT_ZONE 取; 若 battery 侧做算法分区再实现本口) */
	HM_POWER_SUPPLY_PROP_VBUS_MV,	/* int: VBUS 实测电压, mV (主充 psy, 读透缓存) */
	HM_POWER_SUPPLY_PROP_IBUS_MA,	/* int: 输入电流实测, mA (主充 psy, 读透缓存) */
	HM_POWER_SUPPLY_PROP_VBAT_MV,	/* int: 电池电压实测, mV (主充 psy, 读透缓存) */
	HM_POWER_SUPPLY_PROP_IBAT_MA,	/* int: 电池电流实测, mA (主充 psy, 读透缓存) */

	/* ---- 主充 IC psy(scv89601p 等 chgic) 私有状态/配置口:
	 * chgic psy 全 HM 化后不暴露标准属性(sysfs 无文件), 仅内核可达 ---- */
	HM_POWER_SUPPLY_PROP_CHG_STATUS,	/* int: 充电状态, 值沿用 POWER_SUPPLY_STATUS_* 枚举, 无单位 */
	HM_POWER_SUPPLY_PROP_VBUS_PRESENT,	/* int: VBUS 在位 0/1, 无单位 */
	HM_POWER_SUPPLY_PROP_VBUS_TYPE,	/* int: 输入源类型, enum hm_power_supply_type(可表达 HVDCP), 无单位 */
	HM_POWER_SUPPLY_PROP_TSBAT_ZONE,	/* int: 电池 NTC 热分区, enum hm_jeita_zone, 无单位 */
	HM_POWER_SUPPLY_PROP_PRECHG_MA,	/* int: 预充电流, mA */
	HM_POWER_SUPPLY_PROP_BC12_START,	/* 写: 触发一次同步 BC1.2 检测(主充 run_bc12_detect: 触发→等完成, 阻塞~1s); intval=超时ms(0=自动); 结果随后读 VBUS_TYPE */
	HM_POWER_SUPPLY_PROP_HVDCP_ENABLE,	/* 写: 1=QC2.0 握手(主充 set_hvdcp, 阻塞~2s, 返回码即成败) 0=释放DP/DM回5V; 无单位 */
	HM_POWER_SUPPLY_PROP_VINDPM_HIT,	/* int: 输入压降折返状态 0/1(主充 VINDPM_STAT 实时位, 功率扫描判档用), 无单位 */
	HM_POWER_SUPPLY_PROP_TDIE_DC,	/* int: 主充结温, 0.1°C(主充 psy, ADC 读透缓存) */
	HM_POWER_SUPPLY_PROP_TSBAT_TEMP_DC,/* int: 电池 NTC 温度, 0.1°C(主充 psy, TSBAT ADC+NTC 查表换算) */
	HM_POWER_SUPPLY_PROP_ADAPTER_VBUS_MV, /* int: 充电头端(适配器输出)实时电压, mV; 生产者=平台胶水 psy "hm_tcpc"(GET 查 PPS Status, 与 IBUS 共用 300ms 短缓存; 适配器报 0xFFFF/NOTSUPP 或未在 PPS 回 0, 瞬态失败回 -ENODATA); usb psy 侧读透转发(hm-charger 封装), 内核专用 */
	HM_POWER_SUPPLY_PROP_ADAPTER_IBUS_MA, /* int: 充电头端(适配器输出)实时电流, mA; 生产者=平台胶水 psy "hm_tcpc"(同一次 PPS Status 的 output_ma, 300ms 短缓存); 适配器报 0xFF/NOTSUPP 或未在 PPS 回 0, 瞬态失败回 -ENODATA; hm-charger 内部直读本属性做输入电流选源, 经 usb psy CURRENT_NOW 对外暴露; 内核专用 */
	HM_POWER_SUPPLY_PROP_TBOARD_DC,	/* int: 主板温度, 0.1°C(usb psy 读; 数据源封装在 hm-charger, 未接入返回失败) */
	HM_POWER_SUPPLY_PROP_CP_VBUS_MV,	/* int: 快充 IC(电荷泵)输入 VBUS 实测, mV(usb psy 读; 生产者=泵 psy 的 VBUS_MV, hm-charger 转发; 泵未就绪/ADC 读失败回错误, 消费方保持旧值); 内核专用 */
	HM_POWER_SUPPLY_PROP_CTX_PTR,	/* GET: 引擎②查询携带 hm_chg_ctx 指针(strval 成员, 64 位安全); cms 的 case 同步填充参数段后返回; 仅限引擎每 tick 调用一次(其它消费方经引擎取数, 勿直接 GET); 内核专用 */
	HM_POWER_SUPPLY_PROP_VBUS_REQ_MV,	/* 写: 请求 VBUS(PPS 调节; 引擎写 usb psy, hm-charger 透传→平台胶水 "hm_tcpc"), mV; 与 IBUS_REQ_MA 成对写齐才发起请求 */
	HM_POWER_SUPPLY_PROP_IBUS_REQ_MA,	/* 写: 请求 IBUS 限流(PPS 调节; 写入路径同上), mA; 与 VBUS_REQ_MV 成对写齐才发起请求 */

	/* ---- 电荷泵 psy(sc8548d 等 cp 驱动) 私有测量/状态/配置口:
	 * cp psy 同样全 HM 化(不上 sysfs), 只能经 HM_PSY_GET/SET_PROP
	 * 读写; 驱动只表达硬件, 策略(何时开泵/切变比/设阈值)归框架 ---- */
	HM_POWER_SUPPLY_PROP_CP_VAC_MV,	/* int: VAC(旁路管外侧)实测电压, mV (cp psy, ADC 读透缓存) */
	HM_POWER_SUPPLY_PROP_CP_VOUT_MV,	/* int: VOUT(泵输出侧)实测电压, mV (cp psy, ADC 读透缓存) */
	HM_POWER_SUPPLY_PROP_CP_SWITCHING,	/* int: 开关工作中 0/1(CP_SWITCHING_STAT 实时位; 使能成功的实测判据, 与 CHARGING_ENABLED(命令位)区分), 无单位 */
	HM_POWER_SUPPLY_PROP_CP_FAULTS,	/* int: 故障标志位图, 见 hm_cp.h 的 HM_CP_FAULT_* (cp psy; 锁存标志现状, 芯片无 W1C, REG_RST 清), 无单位 */
	HM_POWER_SUPPLY_PROP_CP_MODE,	/* int: 泵变比, enum hm_cp_mode(hm_cp.h); 切换前必须停泵(使能中/开关中驱动拒绝 -EBUSY); 写入同时按目标模式自动重配输入侧 OVP/OCP(每模式一组 DT 标定, 1:1 实际阈值减半的寄存器补偿在驱动内消化——手册 9.4 "MODE→按模式重配阈值"), 无单位 */
	HM_POWER_SUPPLY_PROP_CP_BYPASS_EN,	/* int: 旁路管使能 0/1(OVPGATE 正/反向双开, VBUS<->VAC 直通, 配件供电等场景), 无单位 */
	HM_POWER_SUPPLY_PROP_CP_VBAT_OVP_MV,	/* int: 电池侧 OVP 阈值, mV, 3500~5075/25mV 向下取档 */
	HM_POWER_SUPPLY_PROP_CP_IBAT_OCP_MA,	/* int: 电池侧 OCP 阈值, mA, 2000~8300/100mA 向下取档 */
	HM_POWER_SUPPLY_PROP_CP_VBUS_OVP_MV,	/* int: 输入侧 OVP 阈值, mV, 6000~12350/50mV 向下取档(当前模式寄存器值; 模式写入时会被按模式重配覆盖, 手工写仅供调机) */
	HM_POWER_SUPPLY_PROP_CP_IBUS_OCP_MA,	/* int: 输入侧 OCP 阈值, mA, 1200~5700/300mA 向上取档(保护优先; 模式写入时会被按模式重配覆盖, 手工写仅供调机) */
	HM_POWER_SUPPLY_PROP_CP_VAC_OVP_MV,	/* int: VAC 侧 OVP 阈值, mV, 11000~17000/1000mV; 特例 6500; 越界钳位 */
	HM_POWER_SUPPLY_PROP_REG_RST,	/* 写: 软复位(1=触发; cp 驱动复位后自动重放 init 配置与解锁序列, 复位期间硬件按 POR 保护值工作), 无单位 */
	HM_POWER_SUPPLY_PROP_CP_EFF_PCT,	/* int: 2:1 折算效率%(80~100, 100=理想), 芯片特性随泵 DT 标定, fchg 折算消费; 只读, 无单位 */
	HM_POWER_SUPPLY_PROP_CP_FAST_EXIT,	/* 写: 快充退场硬件初始化(1=触发: CHG_EN=0 + 变比/输入侧阈值回 DT 2:1 标定——收掉 1:1 会话留下的旁路口径, fchg 退场/拔线路径调用; 停泵未完成返回 -EBUSY, 幂等可重试), 无单位 */
	HM_POWER_SUPPLY_PROP_SRC_CAPS_PTR,	/* GET: 协议适配器源能力查询(strval 携带 struct fchg_src_caps 指针, 适配器同步填充后返回; 各协议适配器 psy(ufcs/scp/pe)实现——PPS 走 tcpc 的 TCPC_INFO_PTR 不经本属性; 值域同 fchg io 域的 struct fchg_src_pdo; 内核专用) */	/* 写: 快充退场硬件初始化(1=触发: CHG_EN=0 + 变比/输入侧阈值回 DT 2:1 标定——收掉 1:1 会话留下的旁路口径, fchg 退场/拔线路径调用; 停泵未完成返回 -EBUSY, 幂等可重试), 无单位 */

	/* ---- typec/PD 域接口 (平台胶水 psy "hm_tcpc", hm-fchg/hm_mtk_tcpc) ----
	 * PD/PPS 的执行在平台 tcpc 侧(见 hm_chg_proto 说明), 该 psy 是协议栈
	 * 在 hm 框架的唯一接线点; 协议状态沿经 HM_EVT_TCPC_* 事件广播;
	 * 属性 ID 留中央枚举(单一 ID 空间), 载荷类型见 hm_tcpc.h */
	HM_POWER_SUPPLY_PROP_TCPC_INFO_PTR,	/* GET: 全量状态查询(strval 携带 struct hm_tcpc_info 指针, 驱动同步填充后返回; 仅内核空间) */
	HM_POWER_SUPPLY_PROP_TCPC_PPS_EN,	/* int: PPS(APDO) 使能 0/1; 写 1=按最近请求值进 PPS, 写 0=退回固定 PDO */
	HM_POWER_SUPPLY_PROP_TCPC_HRESET,	/* 写: 1=发 PD Hard Reset, 无单位 */
	HM_POWER_SUPPLY_PROP_TCPC_ROLE,	/* int: typec 角色, enum hm_tcpc_role(hm_tcpc.h); 写=切换角色(SNK/SRC/DRP/TRY_*), 读=当前角色 */
	HM_POWER_SUPPLY_PROP_TCPC_RP_LEVEL,	/* int: 本地 Rp 广播档, enum hm_tcpc_rp(hm_tcpc.h); 写=设置(SRC 方向电流能力), 无单位 */

	/* ---- 快充算法模块(fchg_algo_psy, hm-fchg/hm_fchg_algo) ----
	 * 引擎每 tick 主动 SET 一拍(同步执行, 与 cms 的 CTX_PTR 同款
	 * 单线程服务模型), 载荷见 hm_chg_ctx.h 的 struct hm_fchg_step */
	HM_POWER_SUPPLY_PROP_FCHG_STEP,	/* 写: 快充算法步进(引擎 -> 算法模块): strval 携带 struct hm_fchg_step 指针; 引擎每拍一写(门评估先行, 拔线/门收回的 disable 节拍驱动算法有序退出与清理); 内核专用 */

	/* 新自定义属性加在这行上面; 区间哨兵必须保持最后 */
	HM_POWER_SUPPLY_PROP_MAX,
};

/*
 * hm 框架的充电类型检测结果.
 *
 * 标准段按内核 enum power_supply_type 锚定(同序, 显式起点):
 * 标准段的值可直接强转 enum power_supply_type 给标准世界用
 * (power_supply_desc.type, uevent TYPE=), 无需映射表.
 *
 * 规则:
 *   - 标准段内不得重排/插入, 上面的强转兼容依赖它;
 *   - hm 专用类型只允许在尾部追加;
 *   - 喂给标准 type ABI(sysfs "type" / POWER_SUPPLY_PROP_TYPE)
 *     前先钳到标准区间: 内核按值索引名字数组, 越界的自定义值
 *     会读越界.
 */
enum hm_power_supply_type {
	/* ---- 标准段: 与 power_supply.h 保持同步 ---- */
	HM_POWER_SUPPLY_TYPE_UNKNOWN = 0,
	HM_POWER_SUPPLY_TYPE_BATTERY,
	HM_POWER_SUPPLY_TYPE_UPS,
	HM_POWER_SUPPLY_TYPE_MAINS,
	HM_POWER_SUPPLY_TYPE_USB,			/* Standard Downstream Port */
	HM_POWER_SUPPLY_TYPE_USB_DCP,		/* Dedicated Charging Port */
	HM_POWER_SUPPLY_TYPE_USB_CDP,		/* Charging Downstream Port */
	HM_POWER_SUPPLY_TYPE_USB_ACA,		/* Accessory Charger Adapters */
	HM_POWER_SUPPLY_TYPE_USB_TYPE_C,	/* Type C Port */
	HM_POWER_SUPPLY_TYPE_USB_PD,		/* Power Delivery Port */
	HM_POWER_SUPPLY_TYPE_USB_PD_DRP,	/* PD Dual Role Port */
	HM_POWER_SUPPLY_TYPE_APPLE_BRICK_ID,	/* Apple Charging Method */
	HM_POWER_SUPPLY_TYPE_WIRELESS,		/* Wireless */

	/* ---- hm 自定义段: 只在下方追加, 不得加在上方 ---- */
	HM_POWER_SUPPLY_TYPE_USB_HVDCP,		/* Qualcomm QC 2.0/3.0 */
	HM_POWER_SUPPLY_TYPE_USB_PPS,		/* PD PPS (programmable APDO) */
};
/* 快充直充协议不再扩 type 维度: type 是互斥的"检测档位"语义,
 * 多协议头无法表达。直充协议能力改走 ctx->fast_cap 位图
 * (见 hm_chg_ctx.h), 位值 = 下方 enum hm_chg_proto */

/*
 * 充电能力档: extcon CHG_* 电缆语义的框架中立版(hm-charger 侧翻
 * 译成 EXTCON_CHG_USB_*, 本头不引 extcon)。HVDCP/PPS 归 FAST。
 */
enum hm_chg_grade {
	HM_GRADE_NONE = 0,	/* 未识别/拔出: 充电能力位全零 */
	HM_GRADE_SDP,
	HM_GRADE_CDP,
	HM_GRADE_DCP,
	HM_GRADE_FAST,
};

/*
 * hm 检测类型 → 标准世界映射表(单一事实源): 加新类型只在这里加
 * 一行, 消费方查表——此前 hm-charger 的 TYPE/USB_TYPE/extcon 三重
 * switch 与 hm-sysfs 的 /proc 名各自手抄同一映射, 加类型要动四处。
 * 列语义:
 *   std   - POWER_SUPPLY_PROP_TYPE(extcon-mtk-usb usb_is_online 的
 *           枚举门禁: 仅 USB/USB_CDP 切 device 角色);
 *   usb   - POWER_SUPPLY_USB_TYPE_*("usb_type" uevent, Android USB
 *           HAL 的枚举依据);
 *   grade - extcon 充电能力档(翻译收在 hm-charger);
 *   data  - 可枚举数据源(SDP/CDP): EXTCON_USB 位;
 *   name  - 人读名(/proc/Charge/charge_type)。
 * 表外类型(含 UNKNOWN/PD/TYPE_C)统一回落首行全零——与旧 switch
 * default 分支逐值同行为。usb_type 的 sysfs 可选值表(chg_usb_types,
 * 需去重)是本表 usb 列的派生物, 加类型时两处同步。
 */
struct hm_type_row {
	int			hm;	/* enum hm_power_supply_type */
	int			std;	/* enum power_supply_type */
	int			usb;	/* enum power_supply_usb_type */
	enum hm_chg_grade	grade;
	bool			data;
	const char		*name;
};

/* 按 hm 类型查映射行; 未收录类型回落 UNKNOWN 行 */
static inline const struct hm_type_row *hm_type_row_lookup(int hm_type)
{
	static const struct hm_type_row rows[] = {
		{ HM_POWER_SUPPLY_TYPE_UNKNOWN,	POWER_SUPPLY_TYPE_UNKNOWN,
		  POWER_SUPPLY_USB_TYPE_UNKNOWN,	HM_GRADE_NONE, false,
		  "UNKNOWN" },
		{ HM_POWER_SUPPLY_TYPE_USB,	POWER_SUPPLY_TYPE_USB,
		  POWER_SUPPLY_USB_TYPE_SDP,	HM_GRADE_SDP, true,
		  "SDP" },
		{ HM_POWER_SUPPLY_TYPE_USB_CDP,	POWER_SUPPLY_TYPE_USB_CDP,
		  POWER_SUPPLY_USB_TYPE_CDP,	HM_GRADE_CDP, true,
		  "CDP" },
		{ HM_POWER_SUPPLY_TYPE_USB_DCP,	POWER_SUPPLY_TYPE_USB_DCP,
		  POWER_SUPPLY_USB_TYPE_DCP,	HM_GRADE_DCP, false,
		  "DCP" },
		{ HM_POWER_SUPPLY_TYPE_USB_HVDCP,	POWER_SUPPLY_TYPE_USB_DCP,
		  POWER_SUPPLY_USB_TYPE_DCP,	HM_GRADE_FAST, false,
		  "HVDCP" },
		{ HM_POWER_SUPPLY_TYPE_USB_PPS,	POWER_SUPPLY_TYPE_USB_PD,
		  POWER_SUPPLY_USB_TYPE_PD_PPS,	HM_GRADE_FAST, false,
		  "PD_PPS" },
		{ HM_POWER_SUPPLY_TYPE_USB_PD,	POWER_SUPPLY_TYPE_UNKNOWN,
		  POWER_SUPPLY_USB_TYPE_UNKNOWN,	HM_GRADE_NONE, false,
		  "PD" },
	};
	int i;

	for (i = 0; i < (int)(sizeof(rows) / sizeof(rows[0])); i++)
		if (rows[i].hm == hm_type)
			return &rows[i];

	return &rows[0];
}

/*
 * 策略层可选的输入协议, 写到 chg_psy 的 PROTOCOL_SELECT 属性.
 * 检测结果是菜单, 这是点菜. 5V/HVDCP 经主充 QC 命令口执行;
 * PPS 经 usb psy 透传到平台胶水(hm_tcpc)执行 —— 入口前先把请求
 * 对(VBUS_REQ_MV/IBUS_REQ_MA)写齐, 空(0/0)对选 PPS 被拒 -EAGAIN;
 * 请求值的区间钳位与 PD 粒度取整也由胶水代劳, 引擎直接写目标值.
 */
enum hm_chg_proto {
	HM_CHG_PROTO_5V = 0,	/* 纯 5V (BC1.2 缺省 / QC 空闲) */
	HM_CHG_PROTO_HVDCP,	/* QC 高压 */
	HM_CHG_PROTO_PPS,	/* PD PPS (直充调压, 请求对先行) */
	HM_CHG_PROTO_PE,	/* MTK Pump Express */
	HM_CHG_PROTO_UFCS,	/* UFCS 融合快充 */
	HM_CHG_PROTO_SCP,	/* 华为 SCP/VFCP */
};

/*
 * JEITA 温度分区(HM_POWER_SUPPLY_PROP_TSBAT_ZONE 的值契约; 原定义在
 * 主充驱动 .c 里, 消费方按属性注释索取时无处可 include——契约类型
 * 必须与属性 ID 同住中央域头, hm_cp_mode 同款教训)。
 * 分区→电流/电压的动作归策略层(cms 温区表), 这里只定义分区编号;
 * 各区的边界温度由 NTC 换算表/主充状态位决定, 不在枚举里绑数值。
 */
enum hm_jeita_zone {
	JEITA_COLD,		/* 停充 */
	JEITA_COOL,		/* 降压浮充 */
	JEITA_NORMAL,
	JEITA_WARM,		/* 降压浮充 */
	JEITA_HOT,		/* 停充 */
};

#endif /* __HM_PSY_PROPS_H__ */
