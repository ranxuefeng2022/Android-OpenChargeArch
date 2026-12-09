// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2026 ranxuefeng2022
 *
 * 本驱动按 SC8548D 数据手册寄存器手册从零实现(psy 契约/双泵并联/
 * bypass 模式切换均为 hm 框架的原生设计); 芯片商名称仅用于标识
 * 硬件对象。
 */
/*
 * sc8548d.c - 南芯 SC8548D 8A 开关电容直充驱动(hm 框架形态)
 *
 * ============================================================================
 * 芯片概述(完整寄存器级文档见 docs/temp/ 下 SC8548D datasheet)
 * ============================================================================
 * SC8548D: 2:1 / 1:1 开关电容直充(内置全部功率 FET, 线缆电流为电池
 * 电流一半), 8A, CSP36, I2C 地址 0x6A(400kHz)。
 * 供电: VAC/VBUS/VOUT 任一路过 UVLO 即上电, 全寄存器回 POR。
 * 2:1(MODE=0, 默认): VOUT≈VBUS/2, IBUS≈IBAT/2; 1:1 旁路(MODE=1):
 * QB+Q1/Q2+Q5/Q6 常通——MODE 仅在 CHG_EN=0 时可写, 且 1:1 下 VBUS_OVP
 * 实际阈值为设定值一半, 切模式须重配阈值。
 * 保护: 系统级 8 路(VAC_OVP/VBUS_OVP/IBUS_OCP/IBUS_UCP/VOUT_OVP/
 * VBAT_OVP/IBAT_OCP/TSHUT) + 电荷泵级 6 路(开关前 VBUS_ERRORHI/LO 窗口、
 * FLY/BST 电容短路引脚自检、开关中 PMID2OUT_OVP/UVP)。除 VAC_OVP 只关
 * 外挂 OVPFET 外, 其余触发都硬件清 CHG_EN 停泵(不自恢复, 重开走时序)。
 * ADC: 8 通道 12bit(TDIE 9bit), IBUS 1.875mA/VBUS 3.75mV/VAC 5mV/
 * VOUT·VBAT 1.25mV/IBAT 3.125mA(@5m 检流)/TDIE 0.5 度/DM 0.44mV。
 * /INT: 开漏低有效 256us 窄脉冲, 事件锁存于 FLAG(读清)。
 * DP/DM: TFCP(传音)私有协议 I2C 旁路 + UFCS PHY(单线半双工)——本板
 * 协议栈外置, 泵内 PHY 不启用(寄存器定义保留, 见预留段)。
 *
 * ============================================================================
 * 框架衔接(psy 契约, 替代原 sc854x 驱动)
 * ============================================================================
 * 定位: 快充主 IC(直充主路径)。纯硬件接口层——何时开泵/切变比/设阈值
 * 归策略层(hm-chg-engine / fchg 算法), 本驱动不投票不决策。
 * psy 全 HM 协议化(不暴露标准属性, sysfs 无文件):
 *   测量(r): VBUS_MV/IBUS_MA/VBAT_MV/IBAT_MA/TDIE_DC/CP_VAC_MV/CP_VOUT_MV
 *   状态(r): CHARGING_ENABLED(命令位) CP_SWITCHING(实测位) CP_FAULTS(位图)
 *   配置(rw): CP_MODE(2:1/1:1, 工作中拒绝; 写入同时按目标模式自动
 *             重配输入侧 OVP/OCP——每组一套 DT 标定, 1:1 实际阈值
 *             减半的寄存器补偿在驱动内消化) CP_BYPASS_EN(OVPGATE 旁路)
 *             CP_VBAT_OVP_MV/CP_IBAT_OCP_MA/CP_VBUS_OVP_MV/
 *             CP_IBUS_OCP_MA/CP_VAC_OVP_MV(保护阈值, 档位换算;
 *             输入侧两路会被下一次模式写入按 DT 重配覆盖, 手工写
 *             仅供调机)
 *   命令(w):  F_REG_RST(复位后自动重放 init)
 *             CP_FAST_EXIT(快充退场: 停泵 + 变比/阈值回 DT 2:1)
 *
 * ============================================================================
 * 双泵并联(master/slave, 同一驱动两实例)
 * ============================================================================
 * 板级两颗 SC8548D 并排接同一 VBUS(各自 i2c 地址), 驱动零全局状态,
 * 两次 probe 各自成立。DT sc854x,role 区分:
 *   standalone(缺省) - 单泵独扛
 *   master           - 主泵: psy 名缺省 HM_PSY_CP_MAIN("fc_main_psy")
 *   slave            - 从泵: psy 名必须经 sc854x,charger-name 给出
 *                      (如 "fc_slave_psy"), fchg 胶水 DT 的
 *                      hm,fchg-cp2-psy-name 指向同名。
 * 从泵硬件差异(init 内处理): 两泵并排各自看到的 VBUS 因走线压降有细微
 * 差别, 从泵若自己判输入窗口(VBUS2OUT_MIN/MAX)会误报 ERRORLO/HI——
 * 从泵禁用自己的窗口检查(VBUS_IN_RANGE_DIS=1), 判窗统一归主泵/主控;
 * 变比配置由 fchg 胶水在开泵前对两颗同步下发(见 hm_fchg_psy.c)。
 * 加减从泵的调度(迟滞/失衡/降级)归 fchg 算法决策核, 本驱动只执行。
 *
 * ============================================================================
 * 工程要点(继承 sc854x 硅验证结论, 实片 2026-11 核定)
 * ============================================================================
 * - 休眠/关机拒访 I2C(is_suspended/is_shutdown 原子门卫, 基础读写口
 *   直接 -ESHUTDOWN, 不挂总线);
 * - ADC 单通道序列: ADC_EN=1 -> 等 10ms(DONE 在实片上恒不置位,
 *   datasheet 的 ADC_DONE_STAT 握手不可依赖, 定时照读) -> 双字节大端
 *   读 -> ADC_EN=0; 整段 adc_lock 串行化(硬件只有一套转换状态);
 * - 故障标志读清(cleared upon read): read_faults 单读者模型, 事件 OR
 *   锁存进 last_faults(REG_RST 清), CP_FAULTS 返回锁存快照;
 * - 使能由粗等改为轮询 F_CP_SWITCHING_STAT(20ms/上限 300ms), 失败
 *   dump 寄存器并防御性回清 CHG_EN;
 * - 看门狗(WD_TIMEOUT)保持禁用: 使能后主机须周期读写寄存器喂狗,
 *   超时硬件复位 CHG_EN/ADC_EN/CTRL4 手动位及 DPDM/UFCS 寄存器组,
 *   喂狗职责归谁未在框架内定义前不启用( datasheet 9.5);
 * - IBUS_UCP_FALL 去毛刺缺省 5ms(档 1): UCP 阈值只有 10~100mA, POR 的
 *   10us 档会把 PPS 调压瞬态凹陷当拔出事件停泵。
 * - 并发模型(三层): 单次 regmap 传输原子(内部锁, 不挂总线不撕裂);
 *   RMW 一律走 regmap_update_bits(锁内完成, 禁手写 read-modify-write
 *   三段式); 跨多次传输的复合序列(使能/模式切换/复位重放/对账)持
 *   chip->lock 串行化, 锁序 irq_complete -> lock -> adc_lock ->
 *   regmap 内部锁。紧急停泵与阈值写是单次原子 RMW, 刻意不持锁。
 * - regmap 不使用寄存器缓存(显式 REGCACHE_NONE, 论证见
 *   sc8548d_regmap_config 注释: 读清标志/硬件侧批量复位/混合寄存器)。
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

/* 日志统一走框架接口(hm_log.h); tag 必须在第一个本地 include 之前 */
#define HM_LOG_TAG "HMCHG_SC8548D:"

#include "hm_log.h"

#include "hm_psy.h"
#include "hm_event.h"

#define SC8548D_DRV_VERSION		"1.0.0"

/* ---- 实例日志包装: 双泵板区分主/从 ----
 * 双泵板同一驱动两实例共用编译期 tag, 运行期前缀区分是谁在说话。
 * 纯转发 hm_*(前缀作首个变参注入, pr 链与格式约定单点收在
 * hm_log.h, 此处零复制——那边改前缀/加字段这里自动跟随)。
 * log_pfx 为 "master: "/"slave: "/""(standalone, 单泵板日志与
 * 历史零差异); 输出形如 "HMCHG_SC8548D: <func> master: <msg>" */
#define sc_err(sc, fmt, ...) \
	hm_err("%s" fmt, (sc)->log_pfx, ##__VA_ARGS__)
#define sc_warn(sc, fmt, ...) \
	hm_warn("%s" fmt, (sc)->log_pfx, ##__VA_ARGS__)
#define sc_info(sc, fmt, ...) \
	hm_info("%s" fmt, (sc)->log_pfx, ##__VA_ARGS__)
#define sc_dbg(sc, fmt, ...) \
	hm_dbg("%s" fmt, (sc)->log_pfx, ##__VA_ARGS__)
#define sc_err_ratelimited(sc, fmt, ...) \
	hm_err_ratelimited("%s" fmt, (sc)->log_pfx, ##__VA_ARGS__)

/* 使能切换验证: 轮询 F_CP_SWITCHING_STAT, 20ms 间隔, 上限 300ms */
#define SC8548D_EN_SETTLE_MS		20
#define SC8548D_EN_TIMEOUT_MS		300

/* 周期对账轮询(INT 兜底): DT sc854x,poll-period-ms 可配 */
#define SC8548D_POLL_DFLT_MS		5000
#define SC8548D_POLL_IDLE_MS		30000

/* ADC 单通道转换等待(实片硅验证值, 见文件头"工程要点") */
#define SC8548D_ADC_CONV_MS		10

/* SC8548 家族共用寄存器布局, 仅 DEVICE_ID(0x36)区分; 本项目=SC8548D */
#define SC8548D_DEVICE_ID		0x49

/************************************************************************
 * 寄存器地址(寄存器地图 datasheet 9.14; def=POR 复位值)
 * 0x03/0x0A/0x0B/0x25~0x35/0x37~0x39/0x42 为地址空洞(SC8548 老架构的
 * 环路调节/VDROP 寄存器在 D 版不存在, 勿引用)
 ************************************************************************/
#define SC8548D_REG_VBAT_OVP		0x00	/* def 0x22 = 4.35V */
#define SC8548D_REG_IBAT_OCP		0x01	/* def 0x1E = 5A    */
#define SC8548D_REG_AC_PROT		0x02	/* def 0x07 = 6.5V  */
#define SC8548D_REG_VBUS_OVP		0x04	/* def 0x3A = 8.9V  */
#define SC8548D_REG_IBUS_OCP_UCP	0x05	/* def 0x06 = 3A    */
#define SC8548D_REG_CONVT_STAT		0x06	/* 只读             */
#define SC8548D_REG_CTRL1		0x07	/* def 0x07         */
#define SC8548D_REG_CTRL2		0x08	/* def 0xE0         */
#define SC8548D_REG_CTRL3		0x09	/* def 0x00         */
#define SC8548D_REG_CTRL4		0x0C	/* def 0x00         */
#define SC8548D_REG_PMIID2OUT_OVP_UVP	0x0D	/* def 0x50         */
#define SC8548D_REG_INT_STAT		0x0E	/* 只读             */
#define SC8548D_REG_INT_FLAG		0x0F	/* 只读, 读清除     */
#define SC8548D_REG_INT_MASK		0x10	/* def 0x00         */
#define SC8548D_REG_ADC_CTRL		0x11	/* def 0x00         */
#define SC8548D_REG_ADC_FN_DIS		0x12	/* def 0x00         */
#define SC8548D_REG_IBUS_ADC1		0x13	/* 只读, [3:0]=ADC[11:8] */
#define SC8548D_REG_IBUS_ADC0		0x14
#define SC8548D_REG_VBUS_ADC1		0x15
#define SC8548D_REG_VBUS_ADC0		0x16
#define SC8548D_REG_VAC_ADC1		0x17
#define SC8548D_REG_VAC_ADC0		0x18
#define SC8548D_REG_VOUT_ADC1		0x19
#define SC8548D_REG_VOUT_ADC0		0x1A
#define SC8548D_REG_VBAT_ADC1		0x1B
#define SC8548D_REG_VBAT_ADC0		0x1C
#define SC8548D_REG_IBAT_ADC1		0x1D
#define SC8548D_REG_IBAT_ADC0		0x1E
#define SC8548D_REG_TDIE_ADC1		0x1F	/* [0]=ADC[8], 9-bit */
#define SC8548D_REG_TDIE_ADC0		0x20
#define SC8548D_REG_DPDM_CTRL1		0x21	/* def 0x00, WDT 复位 */
#define SC8548D_REG_DPDM_CTRL2		0x22	/* def 0x00, WDT 复位 */
#define SC8548D_REG_DPDM_STAT		0x23	/* 只读             */
#define SC8548D_REG_DPDM_FLAG_MASK	0x24	/* def 0x50, WDT 复位 */
#define SC8548D_REG_DEVICE_ID		0x36	/* 只读, 固定 0x49   */
#define SC8548D_REG_CTRL5		0x3A	/* def 0xC0          */
#define SC8548D_REG_OTG_EN		0x3B	/* def 0x00          */
#define SC8548D_REG_DP_DM_DATA		0x3C	/* def 0x20, WDT 复位 */
#define SC8548D_REG_TFCP		0x3D	/* def 0x00, WDT 复位 */
#define SC8548D_REG_DM_ADC1		0x3E	/* 只读              */
#define SC8548D_REG_DM_ADC0		0x3F
#define SC8548D_REG_UFCS_CTRL1		0x40	/* def 0x00, WDT 复位 */
#define SC8548D_REG_UFCS_CTRL2		0x41	/* def 0x00, WDT 复位 */
#define SC8548D_REG_UFCS_INT_FLAG1	0x43	/* 只读              */
#define SC8548D_REG_UFCS_INT_FLAG2	0x44	/* 只读              */
#define SC8548D_REG_UFCS_INT_FLAG3	0x45	/* 只读              */
#define SC8548D_REG_UFCS_INT_MASK1	0x46	/* def 0x00, WDT 复位 */
#define SC8548D_REG_UFCS_INT_MASK2	0x47	/* def 0x00, WDT 复位 */
#define SC8548D_REG_UFCS_INT_MASK3	0x48	/* def 0x00, WDT 复位 */
#define SC8548D_REG_TX_LENGTH		0x49	/* def 0x00, WDT 复位 */
#define SC8548D_REG_TX_BUFFER0		0x4A	/* 0x4A~0x89, 64 字节 */
#define SC8548D_REG_RX_LENGTH		0x8A	/* 只读              */
#define SC8548D_REG_RX_BUFFER0		0x8B	/* 0x8B~0xCA, 64 字节 */
#define SC8548D_REG_RX_BUFFER63		0xCA

/************************************************************************
 * 位域定义(与 datasheet Table1~55 一一对应; R=只读 W1C=写1清 W/C=写触发)
 ************************************************************************/
/* 0x00 VBAT_OVP: [5:0] 3.5V+25mV/LSB; bit7 DIS */
#define SC8548D_VBAT_OVP_DIS		BIT(7)
#define SC8548D_VBAT_OVP_SET_MASK	GENMASK(5, 0)
/* 0x01 IBAT_OCP: [5:0] 2A+100mA/LSB(@5m 检流); bit7 DIS */
#define SC8548D_IBAT_OCP_DIS		BIT(7)
#define SC8548D_IBAT_OCP_SET_MASK	GENMASK(5, 0)
/* 0x02 AC_PROT: VAC_OVP=11V+[2:0]*1V, 全 1=6.5V 特例(POR);
 * VAC_OVP_FLAG 读清; OVPGATE_DIS 关外挂 OVP FET 栅驱 */
#define SC8548D_VAC_OVP_DIS		BIT(7)
#define SC8548D_OVPGATE_DIS		BIT(6)
#define SC8548D_VAC_OVP_STAT		BIT(5)
#define SC8548D_VAC_OVP_FLAG		BIT(4)
#define SC8548D_VAC_OVP_MSK		BIT(3)
#define SC8548D_VAC_OVP_SET_MASK	GENMASK(2, 0)
#define SC8548D_VAC_OVP_6P5V_CODE	0x07
#define SC8548D_VAC_OVP_6P5V_MV		6500
/* 0x04 VBUS_OVP: [6:0] 6V+50mV/LSB; 1:1 模式实际阈值减半 */
#define SC8548D_VBUS_OVP_DIS		BIT(7)
#define SC8548D_VBUS_OVP_SET_MASK	GENMASK(6, 0)
/* 0x05 IBUS_OCP_UCP: [3:0] 1.2A+300mA/LSB; [5:4] UCP_FALL 去毛刺
 * 00:10us(POR) 01:5ms 10:50ms 11:500ms */
#define SC8548D_IBUS_UCP_DIS		BIT(7)
#define SC8548D_IBUS_OCP_DIS		BIT(6)
#define SC8548D_IBUS_UCP_DEGLITCH_MASK	GENMASK(5, 4)
#define SC8548D_IBUS_OCP_SET_MASK	GENMASK(3, 0)
/* 0x06 CONVT_STAT: b7/b3/b0 读清且不可屏蔽; b5/b4 开关前窗口实时位 */
#define SC8548D_TSHUT_FLAG		BIT(7)
#define SC8548D_TSHUT_STAT		BIT(6)
#define SC8548D_VBUS_ERRORLO_STAT	BIT(5)
#define SC8548D_VBUS_ERRORHI_STAT	BIT(4)
#define SC8548D_SS_TIMEOUT_FLAG		BIT(3)
#define SC8548D_CP_SWITCHING_STAT	BIT(2)
#define SC8548D_VBUS_TH_CHG_EN_STAT	BIT(1)
#define SC8548D_PIN_DIAG_FAIL_FLAG	BIT(0)
/* 0x07 CTRL1: FSW 000~111 = 500~1200kHz(POR=111) */
#define SC8548D_CHG_EN			BIT(7)
#define SC8548D_REG_RST			BIT(6)
#define SC8548D_FSW_SET_MASK		GENMASK(2, 0)
/* 0x08 CTRL2: SS_TIMEOUT 窗口 000:禁用/001:40ms/010:80ms/011:320ms/
 * 100:1.28s/101:5.12s/110:20.48s/111:81.92s(POR); FREQ_200K=1/4 FSW;
 * SNS_RES: 0=5m(POR) 1=2m; VBUS_PD=1k 放电(同时关 OVPFET);
 * VAC_PD=100 放电 400ms */
#define SC8548D_SS_TIMEOUT_MASK		GENMASK(7, 5)
#define SC8548D_FREQ_200K		BIT(4)
#define SC8548D_VOUT_OVP_DIS		BIT(3)
#define SC8548D_IBAT_SNS_RES_2MOHM	BIT(2)
#define SC8548D_VBUS_PD_EN		BIT(1)
#define SC8548D_VAC_PD_EN		BIT(0)
/* 0x09 CTRL3: MODE 0=2:1(POR) 1=1:1, 仅 CHG_EN=0 可写;
 * WD 000:禁用(POR)/001:0.2s/010:0.5s/011:1s/100:5s/101:30s(110-111 保留);
 * b6/b5/b3 读清, b3 不可屏蔽 */
#define SC8548D_MODE_BYPASS		BIT(7)
#define SC8548D_POR_FLAG		BIT(6)
#define SC8548D_IBUS_UCP_RISE_FLAG	BIT(5)
#define SC8548D_IBUS_UCP_RISE_MSK	BIT(4)
#define SC8548D_WD_TIMEOUT_FLAG		BIT(3)
#define SC8548D_WD_TIMEOUT_MASK		GENMASK(2, 0)
/* 0x0C CTRL4: MANUAL/OVPGATE_EN/REV_OVPGATE 均受 WDT 复位;
 * REV=0 VAC->VBUS / 1 VBUS->VAC(OTG 反向); FORCE_VAC_OK 为原拼写 */
#define SC8548D_MANUAL_EN		BIT(7)
#define SC8548D_OVPGATE_EN		BIT(6)
#define SC8548D_REV_OVPGATE_EN		BIT(5)
#define SC8548D_VBUS_UVLO_FALL_MSK	BIT(3)
#define SC8548D_VBUS_UVLO_FALL_FLAG	BIT(2)
#define SC8548D_FORCE_VAC_OK		BIT(1)
#define SC8548D_REG_EN_IBATSNS		BIT(0)
/* 0x0D PMID2OUT_OVP_UVP: UVP -50/-100(POR)/-150/-200mV(输入短路);
 * OVP 300/400(POR)/500/600mV(输出短路); 2:1 模式比较 PMID/2-VOUT */
#define SC8548D_PMIID2OUT_UVP_MASK	GENMASK(7, 6)
#define SC8548D_PMIID2OUT_OVP_MASK	GENMASK(5, 4)
#define SC8548D_PMIID2OUT_UVP_FLAG	BIT(3)
#define SC8548D_PMIID2OUT_OVP_FLAG	BIT(2)
#define SC8548D_PMIID2OUT_UVP_STAT	BIT(1)
#define SC8548D_PMIID2OUT_OVP_STAT	BIT(0)
/* 0x0E/0x0F/0x10: 8 路事件三件套(STAT 实时 / FLAG 读清 / MASK 只屏蔽
 * /INT 引脚); b2 IBUS_UCP_FALL 的 FLAG 不可屏蔽; b1/b0 插入沿非故障 */
#define SC8548D_INT_VOUT_OVP		BIT(7)
#define SC8548D_INT_VBAT_OVP		BIT(6)
#define SC8548D_INT_IBAT_OCP		BIT(5)
#define SC8548D_INT_VBUS_OVP		BIT(4)
#define SC8548D_INT_IBUS_OCP		BIT(3)
#define SC8548D_INT_IBUS_UCP_FALL	BIT(2)
#define SC8548D_INT_ADAPTER_INSERT	BIT(1)
#define SC8548D_INT_VBAT_INSERT		BIT(0)
/* 0x11 ADC_CTRL: RATE 0=连续 1=单次; DONE_STAT/FLAG 仅单次有效
 * (实片恒不置位, 见文件头); WDT 超时硬件清 ADC_EN */
#define SC8548D_ADC_EN			BIT(7)
#define SC8548D_ADC_RATE_ONESHOT		BIT(6)
#define SC8548D_ADC_FREEZE		BIT(5)
#define SC8548D_ADC_DONE_STAT		BIT(2)
#define SC8548D_ADC_DONE_FLAG		BIT(1)
#define SC8548D_ADC_DONE_MSK		BIT(0)
/* 0x12 ADC_FN_DIS: DM_ADC_EN 为 1 使能(与其余通道极性相反) */
#define SC8548D_DM_ADC_EN		BIT(7)
#define SC8548D_VBUS_ADC_DIS		BIT(6)
#define SC8548D_VAC_ADC_DIS		BIT(5)
#define SC8548D_VOUT_ADC_DIS		BIT(4)
#define SC8548D_VBAT_ADC_DIS		BIT(3)
#define SC8548D_IBAT_ADC_DIS		BIT(2)
#define SC8548D_IBUS_ADC_DIS		BIT(1)
#define SC8548D_TDIE_ADC_DIS		BIT(0)
/* 0x21 DPDM_CTRL1 / 0x22 DPDM_CTRL2 / 0x23 DPDM_STAT / 0x24 FLAG_MASK:
 * 协议域(TFCP/UFCS/BC 类), 本板协议栈外置不用, 定义留档 */
#define SC8548D_DPDM_EN			BIT(0)
/* 0x3C DP_DM_DATA: b6 VBUS_IN_RANGE_DIS(双泵从泵用, 见 init) */
#define SC8548D_VBUS_IN_RANGE_DIS	BIT(6)

/************************************************************************
 * 量程换算 / 角色与配置
 ************************************************************************/
/* 换算量程(psy 配置口唯一后端):
 * IBUS_OCP 向上取整(round_up): 保护门限宁可偏高一档, 不可偏低;
 * 其余向下取整; 越界一律钳到边界档(psy 契约注释的取档方向) */
enum sc8548d_reg_range {
	SC8548D_R_VBAT_OVP,
	SC8548D_R_IBAT_OCP,
	SC8548D_R_VBUS_OVP,
	SC8548D_R_IBUS_OCP,
};

struct sc8548d_rng {
	u32	min;
	u32	max;
	u32	step;
	u32	offset;
	bool	round_up;
};

static const struct sc8548d_rng sc8548d_ranges[] = {
	[SC8548D_R_VBAT_OVP] = { .min = 3500, .max = 5075,
				 .step = 25,   .offset = 3500, .round_up = false },
	[SC8548D_R_IBAT_OCP] = { .min = 2000, .max = 8300,
				 .step = 100,  .offset = 2000, .round_up = false },
	[SC8548D_R_VBUS_OVP] = { .min = 6000, .max = 12350,
				 .step = 50,   .offset = 6000, .round_up = false },
	[SC8548D_R_IBUS_OCP] = { .min = 1200, .max = 5700,
				 .step = 300,  .offset = 1200, .round_up = true },
};

static u8 sc8548d_val2reg(enum sc8548d_reg_range id, u32 val)
{
	const struct sc8548d_rng *r = &sc8548d_ranges[id];

	if (val <= r->min)
		return 0;
	if (val >= r->max)
		return (r->max - r->offset) / r->step;
	if (r->round_up)
		return (val - r->offset + r->step - 1) / r->step;
	return (val - r->offset) / r->step;
}

static u32 sc8548d_reg2val(enum sc8548d_reg_range id, u8 reg)
{
	const struct sc8548d_rng *r = &sc8548d_ranges[id];

	return r->offset + r->step * reg;
}

/* VAC_OVP(3bit) 特殊编码: 0~6 = 11V+1V 步进, 7 = 6.5V 特例;
 * 非 6.5V 的越界值钳到边界档 */
static u8 sc8548d_vac_ovp_val2reg(int mv)
{
	if (mv == SC8548D_VAC_OVP_6P5V_MV)
		return SC8548D_VAC_OVP_6P5V_CODE;
	if (mv < 11000)
		return 0;
	if (mv > 17000)
		return (17000 - 11000) / 1000;
	return (mv - 11000) / 1000;
}

static int sc8548d_vac_ovp_reg2val(u8 reg)
{
	if (reg == SC8548D_VAC_OVP_6P5V_CODE)
		return SC8548D_VAC_OVP_6P5V_MV;
	return 11000 + 1000 * reg;
}

/* 并联角色(板级硬件形态, DT 配置; 缺省 standalone 单泵):
 *   STANDALONE - 单颗泵独扛全部直充电流(最常见)
 *   MASTER     - 双泵并联的主泵(受 fchg 主控直接调度)
 *   SLAVE      - 双泵并联的从泵(跟随主泵; 硬件要求禁用自己的
 *                VBUS 输入窗口检查, 见 init_device) */
enum sc8548d_role {
	SC8548D_ROLE_STANDALONE = 0,
	SC8548D_ROLE_MASTER,
	SC8548D_ROLE_SLAVE,
};

static const char * const sc8548d_role_name[] = {
	"standalone", "master", "slave",
};

struct sc8548d_cfg {
	/* 保护阈值(mV/mA, 经 val2reg 换算写入) */
	u32	bat_ovp_th;
	u32	bat_ocp_th;
	u32	ac_ovp_th;
	u32	bus_ovp_th;
	u32	bus_ocp_th;
	/* 1:1 直通(bypass)档的输入侧阈值: 模式写入时按目标模式自动
	 * 重配这两路(set_mode)。bypass_bus_ovp_th 是 1:1 的"实际"
	 * 阈值(写入时驱动翻倍补偿——1:1 下 VBUS_OVP 实际=设定/2);
	 * bypass_bus_ocp_th 因 1:1 下 IBUS=IBAT 用独立档 */
	u32	bypass_bus_ovp_th;
	u32	bypass_bus_ocp_th;

	/* 保护禁用位(缺省全 false = 全部使能; 量产 DT 不应出现) */
	bool	bat_ovp_disable;
	bool	bat_ocp_disable;
	bool	ac_ovp_disable;
	bool	bus_ovp_disable;
	bool	bus_ucp_disable;
	bool	bus_ocp_disable;
	bool	vout_ovp_disable;

	/* IBAT 采样电阻档: 0=外部 5m(POR)/1=外部 2m, 影响 IBAT
	 * OCP/ADC 量纲, 必须与板级实际电阻一致 */
	u32	sense_r;

	/* 2:1 折算效率%(100=理想): 芯片特性(datasheet 典型 ~97%,
	 * 联调按实测标定), 驱动自身不消费——经 psy CP_EFF_PCT 供
	 * fchg 的 ichg->ibus 折算读取 */
	u32	eff_pct;

	/* IBUS UCP_FALL 去毛刺档(0x05[5:4]): 缺省 1(5ms) 挡 PPS
	 * 调压瞬态(见文件头"工程要点") */
	u32	ibus_ucp_deglitch;

	/* 软启动超时档(0x08[7:5]): 0xFF=未配置不写(保持 POR=81.92s) */
	u32	ss_timeout;

	/* 并联角色: enum sc8548d_role, 缺省 standalone */
	u32	role;

	/* 工作模式: 0=2:1 直充(POR) 1=1:1 直通(enum hm_cp_mode) */
	u32	work_mode;

	/* 开关频率档 0~7 = 500~1200kHz; 0xFF=未配置不写(POR=1200kHz)。
	 * 注意 0 是合法档(500kHz), 不能兼任"不写"哨兵 */
	u32	fsw_set;

	/* 强制 VAC_OK(0x0C b1): 无源配件直通时判窗不过, 置 1 强制
	 * 开门条件成立(绕过安全准入, 仅调试/特殊板用) */
	bool	force_vac_ok;
};

static const struct sc8548d_cfg sc8548d_default_cfg = {
	.role = SC8548D_ROLE_STANDALONE,
	.ss_timeout = 0xFF,
	.fsw_set = 0xFF,
	/* 阈值缺省取向: 上电即有保护、又不误触发快充工作点;
	 * 策略层开泵前经 psy 精确重设。VAC/VBUS OVP 取量程顶格:
	 * 缺省不拦快充输入(VAC_OVP 的 POR=6.5V 会直接关 OVPGATE
	 * 拦掉 9~11V 快充输入, 必须在 init 顶格重写), 真实上限交策略 */
	.bat_ovp_th = 4650,
	.bat_ocp_th = 6500,
	.ac_ovp_th = 17000,
	.bus_ovp_th = 12350,
	.bus_ocp_th = 5700,
	/* 1:1 实际输入 OVP: 高于电池工作点(4.4~4.5V)+IR 余量, 不误触
	 * 正常直充; 2 倍值(10000)落在 VBUS_OVP 量程内。OCP 按直通
	 * 电流能力(3A 级)留一档余量 */
	.bypass_bus_ovp_th = 5000,
	.bypass_bus_ocp_th = 3300,
	.work_mode = HM_CP_MODE_2_TO_1,
	.ibus_ucp_deglitch = 1,		/* 5ms */
	.eff_pct = 100,			/* 理想档起步, 联调按实测收紧 */
};

/* ADC 通道表: 结果 = raw * m / l(硅验证值);
 * IBUS 1.875mA / VBUS 3.75mV / VAC 5mV / VOUT 1.25mV / VBAT 1.25mV /
 * IBAT 3.125mA(@5m 检流) / TDIE 0.5 度(9bit 特判) */
enum sc8548d_adc {
	ADC_IBUS,
	ADC_VBUS,
	ADC_VAC,
	ADC_VOUT,
	ADC_VBAT,
	ADC_IBAT,
	ADC_TDIE,
	ADC_MAX_NUM,
};

static const char * const sc8548d_adc_name[] = {
	"IBUS", "VBUS", "VAC", "VOUT", "VBAT", "IBAT", "TDIE",
};

static const int sc8548d_adc_m[] = { 1875, 375, 5, 125, 125, 3125, 5 };
static const int sc8548d_adc_l[] = { 1000, 100, 1, 100, 100, 1000, 10 };

/* ADC 结果寄存器基地址(0x13 起每通道两字节, 高字节在低地址) */
#define SC8548D_ADC_BASE_REG		SC8548D_REG_IBUS_ADC1

/* HM_CP_FAULT_* 位图的可读名字(对账日志用; 位义见 hm_cp.h) */
static const char * const sc8548d_fault_names[] = {
	"VBAT_OVP", "IBAT_OCP", "VBUS_OVP", "IBUS_OCP",
	"IBUS_UCP", "VOUT_OVP", "VAC_OVP", "VDROP_OVP",
	"TSHUT", "SS_TIMEOUT", "REG_TIMEOUT", "PIN_DIAG_FAIL",
	"WD_TIMEOUT", "VBUS_UVLO", "PMID2OUT_UVP", "PMID2OUT_OVP",
};

struct sc8548d {
	struct device		*dev;
	struct i2c_client	*client;
	struct regmap		*regmap;
	struct sc8548d_cfg	*cfg;

	struct power_supply	*fc_psy;

	int			irq_gpio;
	int			irq;
	struct delayed_work	poll_work;	/* 周期对账(INT 兜底) */
	unsigned int		poll_period_ms;

	/* 复合操作互斥锁: 使能/模式切换/复位重放/对账等"跨多次 i2c
	 * 访问"的序列必须持本锁——单次 regmap 传输自身原子(regmap
	 * 内部锁), 但序列中间被插入并发访问会基于被修改过的中间态
	 * 继续决策(典型: 使能轮询期间对账消费了标志位)。
	 * 锁序(严禁反向嵌套):
	 *   irq_complete -> lock -> adc_lock -> regmap 内部锁
	 * 关泵(CHG_EN=0)与阈值写是单次原子 RMW, 刻意不持本锁——
	 * 紧急停泵不应被 300ms 使能序列阻塞, 硬件按最后命令收敛 */
	struct mutex		lock;

	/* suspend 期间中断到达的推迟处理: irq_complete 串行化中断线程
	 * 与 suspend/resume; irq_waiting 标记"挂起窗口内来过事件"
	 * (suspend_noirq 据此放弃休眠); resume 无条件补跑一次对账 */
	struct mutex		irq_complete;
	bool			irq_waiting;
	bool			resume_completed;
	bool			irq_wake_armed;	/* enable_irq_wake 本循环武装成功: 失败时
				 * genirq 的 wake_depth 仍为 0, resume 若
				 * 无条件 disable_irq_wake 会打 unbalanced
				 * WARN——只对武装过的做解除 */

	/* ADC 单次转换序列硬件只有一套状态: 整段转换用本锁串行化
	 * (锁序: 调用方任何锁 -> adc_lock, 这里不再取其它锁) */
	struct mutex		adc_lock;

	/* 休眠/关机拒访 I2C: 任一置位时所有 i2c 读写直接 -ESHUTDOWN */
	atomic_t is_shutdown;
	atomic_t is_suspended;

	/* 实例日志前缀: 双泵板两实例共用编译期 tag, 运行期用
	 * "master: "/"slave: " 区分是谁在说话; standalone 为空串
	 * (单泵板日志与历史零差异, 不破坏既有 dmesg 解析) */
	const char *log_pfx;

	/* 中断沿检测缓存(仅变化才日志/上报; 初值 -1: 首轮上报现状) */
	int			prev_switching;
	int			prev_chg_en;
	int			prev_vbus_err;	/* bit0=lo bit1=hi */
	int			prev_por;
	u32			last_faults;	/* 读清事件 OR 锁存(REG_RST 清), 即
				 * psy CP_FAULTS 的后端 */
};

/* 前向声明: 下方功能层与对账层互相引用, 统一在此声明
 * (enable 预检读 ADC / 失败 dump / REG_RST 重放 init) */
static int sc8548d_get_adc_data(struct sc8548d *sc, int channel, int *result);
static void sc8548d_dump_regs(struct sc8548d *sc);
static int sc8548d_init_device(struct sc8548d *sc);

/************************************************************************
 * I2C/寄存器访问层(带 3 次重试 + 休眠/关机拒访门卫)
 ************************************************************************/
static bool sc8548d_i2c_rejected(struct sc8548d *sc, bool is_write, u32 reg)
{
	if (!atomic_read(&sc->is_shutdown) && !atomic_read(&sc->is_suspended))
		return false;

	sc_err(sc, "in shutdown/suspend, reject i2c %s reg 0x%02x\n",
			is_write ? "write" : "read", reg);
	return true;
}

static int sc8548d_read_byte(struct sc8548d *sc, u32 reg, u8 *val)
{
	unsigned int v;
	int ret, cnt = 0;

	if (sc8548d_i2c_rejected(sc, false, reg))
		return -ESHUTDOWN;

	do {
		if (cnt > 0)
			msleep(5);
		ret = regmap_read(sc->regmap, reg, &v);
		if (ret < 0)
			sc_err(sc, "read 0x%02x fail: %d\n", reg, ret);
		cnt++;
		if (cnt >= 3)
			break;
	} while (ret < 0);

	if (ret == 0)
		*val = (u8)v;
	return ret;
}

/* 整字节直写已无调用者: 全部写路径都走 update_bits(配置位修改,
 * 原子 RMW)——SC8548D 没有"整字节覆盖"的安全写场景(配置与读清
 * 标志混居), 直写会连带覆盖同寄存器的标志位, 不提供该接口 */

/* 读-改-写: 必须走 regmap_update_bits——它在 regmap 内部锁内完成
 * 整个 RMW, 中断对账/轮询无法插进读与写之间。此前手写
 * "read_byte -> 改 -> write_byte" 三段式: 两次传输各自拿放
 * regmap 锁, 中间存在窗口——对 0x09/0x0C/0x0D 等"配置位+读清
 * 标志"混居寄存器, 插入的并发读会消费标志位, 而随后把含旧
 * 标志位的快照整体写回, 读清语义被破坏。代价是放弃"值相同
 * 跳过写"的小优化: 原子性优先于省一次写(SC8548D 写标志位
 * 无 W1C 语义, 重写相同配置值无害)。 */
static int sc8548d_update_bits(struct sc8548d *sc, u32 reg, u8 mask, u8 val)
{
	int ret, cnt = 0;

	if (sc8548d_i2c_rejected(sc, true, reg))
		return -ESHUTDOWN;

	do {
		if (cnt > 0)
			msleep(5);
		ret = regmap_update_bits(sc->regmap, reg, mask, val);
		if (ret < 0)
			sc_err(sc, "update 0x%02x fail: %d\n", reg, ret);
		cnt++;
		if (cnt >= 3)
			break;
	} while (ret < 0);

	return ret;
}

static int sc8548d_read_block(struct sc8548d *sc, u32 reg, u8 *val, size_t len)
{
	int ret;

	if (sc8548d_i2c_rejected(sc, false, reg))
		return -ESHUTDOWN;

	ret = regmap_bulk_read(sc->regmap, reg, val, len);
	if (ret < 0)
		sc_err(sc, "read 0x%02x block failed %d\n", reg, ret);

	return ret;
}

/************************************************************************
 * 纯硬件接口(psy 配置口的唯一后端)
 ************************************************************************/
static int sc8548d_set_vbat_ovp(struct sc8548d *sc, int mv)
{
	return sc8548d_update_bits(sc, SC8548D_REG_VBAT_OVP,
			SC8548D_VBAT_OVP_SET_MASK,
			FIELD_PREP(SC8548D_VBAT_OVP_SET_MASK,
			sc8548d_val2reg(SC8548D_R_VBAT_OVP, mv)));
}

static int sc8548d_get_vbat_ovp(struct sc8548d *sc, int *mv)
{
	u8 v;
	int ret;

	ret = sc8548d_read_byte(sc, SC8548D_REG_VBAT_OVP, &v);
	if (!ret)
		*mv = sc8548d_reg2val(SC8548D_R_VBAT_OVP,
				FIELD_GET(SC8548D_VBAT_OVP_SET_MASK, v));
	return ret;
}

static int sc8548d_set_ibat_ocp(struct sc8548d *sc, int ma)
{
	return sc8548d_update_bits(sc, SC8548D_REG_IBAT_OCP,
			SC8548D_IBAT_OCP_SET_MASK,
			FIELD_PREP(SC8548D_IBAT_OCP_SET_MASK,
			sc8548d_val2reg(SC8548D_R_IBAT_OCP, ma)));
}

static int sc8548d_get_ibat_ocp(struct sc8548d *sc, int *ma)
{
	u8 v;
	int ret;

	ret = sc8548d_read_byte(sc, SC8548D_REG_IBAT_OCP, &v);
	if (!ret)
		*ma = sc8548d_reg2val(SC8548D_R_IBAT_OCP,
				FIELD_GET(SC8548D_IBAT_OCP_SET_MASK, v));
	return ret;
}

static int sc8548d_set_vbus_ovp(struct sc8548d *sc, int mv)
{
	return sc8548d_update_bits(sc, SC8548D_REG_VBUS_OVP,
			SC8548D_VBUS_OVP_SET_MASK,
			FIELD_PREP(SC8548D_VBUS_OVP_SET_MASK,
			sc8548d_val2reg(SC8548D_R_VBUS_OVP, mv)));
}

static int sc8548d_get_vbus_ovp(struct sc8548d *sc, int *mv)
{
	u8 v;
	int ret;

	ret = sc8548d_read_byte(sc, SC8548D_REG_VBUS_OVP, &v);
	if (!ret)
		*mv = sc8548d_reg2val(SC8548D_R_VBUS_OVP,
				FIELD_GET(SC8548D_VBUS_OVP_SET_MASK, v));
	return ret;
}

static int sc8548d_set_ibus_ocp(struct sc8548d *sc, int ma)
{
	return sc8548d_update_bits(sc, SC8548D_REG_IBUS_OCP_UCP,
			SC8548D_IBUS_OCP_SET_MASK,
			FIELD_PREP(SC8548D_IBUS_OCP_SET_MASK,
			sc8548d_val2reg(SC8548D_R_IBUS_OCP, ma)));
}

static int sc8548d_get_ibus_ocp(struct sc8548d *sc, int *ma)
{
	u8 v;
	int ret;

	ret = sc8548d_read_byte(sc, SC8548D_REG_IBUS_OCP_UCP, &v);
	if (!ret)
		*ma = sc8548d_reg2val(SC8548D_R_IBUS_OCP,
				FIELD_GET(SC8548D_IBUS_OCP_SET_MASK, v));
	return ret;
}

/* VAC_OVP 走特殊编码(6.5V 特例) */
static int sc8548d_set_vac_ovp(struct sc8548d *sc, int mv)
{
	return sc8548d_update_bits(sc, SC8548D_REG_AC_PROT,
			SC8548D_VAC_OVP_SET_MASK,
			FIELD_PREP(SC8548D_VAC_OVP_SET_MASK,
			sc8548d_vac_ovp_val2reg(mv)));
}

static int sc8548d_get_vac_ovp(struct sc8548d *sc, int *mv)
{
	u8 v;
	int ret;

	ret = sc8548d_read_byte(sc, SC8548D_REG_AC_PROT, &v);
	if (!ret)
		*mv = sc8548d_vac_ovp_reg2val(
				FIELD_GET(SC8548D_VAC_OVP_SET_MASK, v));
	return ret;
}

/* ---- 工作变比 (0x09 bit7) 与按模式保护重配 ----
 * 0=2:1 / 1=1:1(enum hm_cp_mode)。切换前必须停泵: datasheet 9.3
 * "Mode 只在 CP_EN=0 时才能改"——CHG_EN 命令位置 1 而 switching 尚未
 * 起来的启动窗(~300ms)内, 芯片会静默忽略 MODE 写, 两位都查才拦得
 * 住; 返回 -EBUSY(先写 CHARGING_ENABLED=0)。
 * 写入 MODE 成功后按目标模式自动重配输入侧 OVP/OCP(手册 9.4 切换
 * 流程的第 3 步收进驱动): 1:1 下 VBUS_OVP 实际阈值 = 设定值/2, 写
 * 2 倍目标值补偿; IBUS=IBAT 用独立 OCP 档。两组值都来自本驱动 DT,
 * 策略层只写 CP_MODE 一个字, 不再感知阈值随模式的差异。
 * 双泵板: 主/从两颗的 MODE 由 fchg 胶水在开泵前同步配置(两颗均
 * 停泵时各写各的, 互不干扰), 本接口每实例独立执行。 */
static int sc8548d_mode_apply_locked(struct sc8548d *sc, int mode)
{
	u8 stat, ctrl1;
	int ret;

	if (mode != HM_CP_MODE_2_TO_1 && mode != HM_CP_MODE_1_TO_1)
		return -EINVAL;

	ret = sc8548d_read_byte(sc, SC8548D_REG_CTRL1, &ctrl1);
	if (ret)
		return ret;
	if (ctrl1 & SC8548D_CHG_EN) {
		sc_err(sc, "mode switch rejected: CHG_EN is set (startup window?)\n");
		return -EBUSY;
	}

	ret = sc8548d_read_byte(sc, SC8548D_REG_CONVT_STAT, &stat);
	if (ret)
		return ret;
	if (stat & SC8548D_CP_SWITCHING_STAT) {
		sc_err(sc, "mode switch rejected: pump is switching\n");
		return -EBUSY;
	}

	ret = sc8548d_update_bits(sc, SC8548D_REG_CTRL3,
			SC8548D_MODE_BYPASS,
			mode == HM_CP_MODE_1_TO_1 ? SC8548D_MODE_BYPASS : 0);
	if (ret)
		return ret;

	/* 按新模式重配输入侧阈值(幂等, 同值重写无害)。阈值写失败时
	 * MODE 已切走——如实报错, 调用方重写本接口自愈 */
	if (mode == HM_CP_MODE_1_TO_1) {
		ret = sc8548d_set_vbus_ovp(sc,
				2 * sc->cfg->bypass_bus_ovp_th);
		if (ret)
			return ret;
		return sc8548d_set_ibus_ocp(sc,
				sc->cfg->bypass_bus_ocp_th);
	}
	ret = sc8548d_set_vbus_ovp(sc, sc->cfg->bus_ovp_th);
	if (ret)
		return ret;
	return sc8548d_set_ibus_ocp(sc, sc->cfg->bus_ocp_th);
}

/* 两步检查(命令位+实测位)与写 MODE 之间必须无并发使能插入,
 * 否则门禁判定失效——持锁串行化(见 struct lock 注释) */
static int sc8548d_set_mode(struct sc8548d *sc, int mode)
{
	int ret;

	mutex_lock(&sc->lock);
	ret = sc8548d_mode_apply_locked(sc, mode);
	mutex_unlock(&sc->lock);
	return ret;
}

/* ---- 快充退场硬件初始化(psy CP_FAST_EXIT) ----
 * 停泵 + 变比/输入侧阈值回 DT 2:1 标定: 把 1:1 会话留下的旁路
 * 口径收干净, 退场后任何模块(主充接管/工厂工具)看到的都是
 * 文档化的缺省态。幂等, -EBUSY(停泵未完成)下拍重试。 */
static int sc8548d_fast_exit(struct sc8548d *sc)
{
	int ret;

	mutex_lock(&sc->lock);

	ret = sc8548d_update_bits(sc, SC8548D_REG_CTRL1,
			SC8548D_CHG_EN, 0);
	if (ret)
		goto out;

	ret = sc8548d_mode_apply_locked(sc, HM_CP_MODE_2_TO_1);
out:
	mutex_unlock(&sc->lock);
	return ret;
}

static int sc8548d_get_mode(struct sc8548d *sc, int *mode)
{
	u8 v;
	int ret;

	ret = sc8548d_read_byte(sc, SC8548D_REG_CTRL3, &v);
	if (!ret)
		*mode = (v & SC8548D_MODE_BYPASS) ?
			HM_CP_MODE_1_TO_1 : HM_CP_MODE_2_TO_1;
	return ret;
}

/* ---- 旁路管 (0x0C bit6/bit5) ----
 * OVPGATE 是 VAC<->VBUS 之间外挂 OVP FET 的栅驱(芯片只给驱动,
 * 管子在板上)。方向语义: REV=0 允许 VAC->VBUS(适配器正向, 常态),
 * REV=1 允许 VBUS->VAC(反向: 配件供电/OTG 出电)。
 * 接口语义: 1=双位同开(VBUS<->VAC 直通), 0=双关。
 * 看门狗超时会复位这两个位(本驱动 WDT 保持禁用, 见文件头)。 */
static int sc8548d_set_bypass(struct sc8548d *sc, bool enable)
{
	u8 val = enable ? (SC8548D_OVPGATE_EN | SC8548D_REV_OVPGATE_EN) : 0;

	return sc8548d_update_bits(sc, SC8548D_REG_CTRL4,
			SC8548D_OVPGATE_EN | SC8548D_REV_OVPGATE_EN, val);
}

static int sc8548d_get_bypass(struct sc8548d *sc, bool *enable)
{
	u8 v;
	int ret;

	ret = sc8548d_read_byte(sc, SC8548D_REG_CTRL4, &v);
	if (!ret)
		*enable = !!(v & SC8548D_OVPGATE_EN);
	return ret;
}

/* ---- 泵开关工作状态 (0x06 bit2 实测位) ----
 * F_CHG_EN 是"命令了什么", 本位是"硬件在不在开关"(使能成功判据) */
static int sc8548d_get_switching(struct sc8548d *sc, int *switching)
{
	u8 v;
	int ret;

	ret = sc8548d_read_byte(sc, SC8548D_REG_CONVT_STAT, &v);
	if (!ret)
		*switching = !!(v & SC8548D_CP_SWITCHING_STAT);
	return ret;
}

/* ---- 泵使能 (0x07 bit7): psy CHARGING_ENABLED 唯一入口 ----
 * 关: 直接写 0。
 * 开: 预检留痕(变比/输入健康度, 不门禁——是否允许带错开泵是策略)
 * -> 写 1 -> 轮询 CP_SWITCHING_STAT 确认真正建立:
 *   成功 -> 0; 超时 -> -ETIMEDOUT(附 dump, 回清 CHG_EN);
 *   PIN_DIAG_FAIL 置位 -> -EIO(引脚自检失败, 同上回清)。
 * 开泵前置条件(VBUS 在窗内等)由 fchg 算法保证, 本接口只执行+验证。 */
static int sc8548d_enable_charge(struct sc8548d *sc, bool en)
{
	u8 stat, ctrl3;
	int vbus_mv = 0, vout_mv = 0, tries, ret;

	if (!en)
		return sc8548d_update_bits(sc, SC8548D_REG_CTRL1,
				SC8548D_CHG_EN, 0);

	/*
	 * 使能是跨多次访问的复合序列(ADC 预检 -> 写 CHG_EN -> 轮询
	 * 开关状态 -> 失败 dump): 与中断对账(消费读清标志)/模式切换
	 * 并发时不持锁, 会使能判定建立在被并发修改过的中间态上。
	 * 持锁最长 ~300ms(起振轮询), IRQ 线程最多排队等待——事件已
	 * 锁存在 FLAG 寄存器, 不丢, 只是上报晚一拍。
	 */
	mutex_lock(&sc->lock);

	/* 预检留痕: 变比与输入电压健康度 */
	sc8548d_get_adc_data(sc, ADC_VBUS, &vbus_mv);
	sc8548d_get_adc_data(sc, ADC_VOUT, &vout_mv);
	sc8548d_read_byte(sc, SC8548D_REG_CTRL3, &ctrl3);
	sc8548d_read_byte(sc, SC8548D_REG_CONVT_STAT, &stat);
	sc_info(sc, "enable: mode=%s vbus=%dmV vout=%dmV ratio=%d err_lo=%d err_hi=%d\n",
			(ctrl3 & SC8548D_MODE_BYPASS) ? "1:1" : "2:1",
			vbus_mv, vout_mv,
			vout_mv ? vbus_mv * 100 / vout_mv : 0,
			!!(stat & SC8548D_VBUS_ERRORLO_STAT),
			!!(stat & SC8548D_VBUS_ERRORHI_STAT));

	ret = sc8548d_update_bits(sc, SC8548D_REG_CTRL1,
			SC8548D_CHG_EN, SC8548D_CHG_EN);
	if (ret)
		goto out;

	for (tries = 0; tries < SC8548D_EN_TIMEOUT_MS / SC8548D_EN_SETTLE_MS;
			tries++) {
		msleep(SC8548D_EN_SETTLE_MS);
		ret = sc8548d_read_byte(sc, SC8548D_REG_CONVT_STAT, &stat);
		if (ret)
			goto out;
		if (stat & SC8548D_CP_SWITCHING_STAT)
			break;
	}

	if (!(stat & SC8548D_CP_SWITCHING_STAT)) {
		/* 超时未起: PIN_DIAG_FAIL 区分失败原因(FLY/BST 电容
		 * 短路或引脚开短路, 开关前自检) */
		int pin_diag = !!(stat & SC8548D_PIN_DIAG_FAIL_FLAG);

		sc_err(sc, "enable fail: not switching after %dms (pin_diag=%d)\n",
				SC8548D_EN_TIMEOUT_MS, pin_diag);
		sc8548d_dump_regs(sc);

		/* 防御性回清命令位: 多数失败路径硬件会自清 CHG_EN
		 * (datasheet 9.9), 但若命令位滞留 1 而 switching=0,
		 * set_mode 的 CHG_EN 门禁会一直 -EBUSY——失败路径统一
		 * 收回开泵命令, 让芯片回到"命令停机"的确定状态 */
		sc8548d_update_bits(sc, SC8548D_REG_CTRL1, SC8548D_CHG_EN, 0);

		ret = pin_diag ? -EIO : -ETIMEDOUT;
		goto out;
	}

	sc_info(sc, "enable success\n");
	ret = 0;
out:
	mutex_unlock(&sc->lock);
	return ret;
}

/* ---- 寄存器复位 (0x07 bit6 写 1) ----
 * 全部寄存器回 POR(会清掉 init 写入的保护配置, 含 VAC_OVP 的
 * 6.5V POR——见 default_cfg 注释), 因此复位后自动重放 init_device,
 * 保持"驱动配置契约"不变; 重放失败如实返回错误码(此时芯片停留
 * POR 阈值: 4.35V/5A/8.9V/3A/6.5V——安全但非本项目标定)。
 * REG_RST 也清全部硬件故障锁存: 软件快照 last_faults 同步清零
 * (CP_FAULTS 契约: 事件累计, REG_RST 清)。 */
static int sc8548d_reg_reset_and_replay(struct sc8548d *sc)
{
	int ret;

	/* 复位 -> 10ms 等待 -> 重放 init 是长序列, 且复位瞬间全部
	 * 寄存器回 POR——期间任何并发读写都基于中间态, 必须持锁 */
	mutex_lock(&sc->lock);

	ret = sc8548d_update_bits(sc, SC8548D_REG_CTRL1,
			SC8548D_REG_RST, SC8548D_REG_RST);
	if (ret)
		goto out;
	msleep(10);

	ret = sc8548d_init_device(sc);

	/* 清零必须无条件(复位确实发生了, 快照必须跟硬件一致) */
	sc->last_faults = 0;

	if (ret)
		sc_err(sc, "replay init after REG_RST fail(%d), chip at POR defaults\n",
				ret);
out:
	mutex_unlock(&sc->lock);
	return ret;
}

/************************************************************************
 * ADC 读取(单通道序列)与寄存器 dump
 ************************************************************************/

/*
 * sc8548d_get_adc_data - 单通道 ADC 现读
 *
 * 序列: ADC_EN=1 -> 定长等 SC8548D_ADC_CONV_MS -> 读结果寄存器对
 * (高字节在低地址) -> 关 ADC_EN。定长读, 不轮询 DONE:
 * ★ DONE 在这颗芯片上不可依赖——datasheet 称单次模式下指示转换
 *   完成, 实测(实片, 2026-11)从不置位(0x11 地图注 "Only reset
 *   ADC_EN bit" 暗示单次转换完成后寄存器整体回 0)。而单次/连续
 *   两种模式下 "使能 -> 等满一个转换周期 -> 读结果" 都成立(单次
 *   锁存/连续刷新), 定长读对两个分支都正确。曾经的两个教训:
 *   把 DONE 超时当 -ETIMEDOUT → 输入电流读恒 0/错, 电流环盲态
 *   (上机 log 413~430s); 拿 DONE 做"提前退出" → 使能后立即命中
 *   上一轮遗留的 DONE=1, 读到旧结果寄存器(闭环拿过期数据)。
 *   故既不判失败也不抢跑, 等满再读。
 * 结果宽度: 常规通道 12bit(高寄存器 [3:0] 是 bit[11:8]); TDIE 9bit
 * (高寄存器 b0 是 bit8), DIE 温度 = raw x 0.5 度(无偏移)。
 * 只能在进程上下文调用(内部 msleep)。整段 adc_lock 原子化。
 */
static int sc8548d_adc_read_locked(struct sc8548d *sc, int channel,
		int *result)
{
	u8 val[2] = { 0 };
	int ret;

	ret = sc8548d_update_bits(sc, SC8548D_REG_ADC_CTRL,
			SC8548D_ADC_EN, SC8548D_ADC_EN);
	if (ret)
		return ret;

	/* 等满一个转换周期: DONE 在这颗芯片上不可依赖(见头注),
	 * 定长读是两个硅验证教训的共同答案 */
	msleep(SC8548D_ADC_CONV_MS);

	ret = sc8548d_read_block(sc, SC8548D_ADC_BASE_REG + (channel << 1),
			val, 2);
	if (ret)
		goto out;

	if (channel == ADC_TDIE) {
		int raw = ((val[0] & 0x01) << 8) | val[1];

		*result = raw * 5 / 10;		/* 0.5 度/LSB, 单位度 */
	} else {
		int raw = ((val[0] & 0x0F) << 8) | val[1];

		*result = raw * sc8548d_adc_m[channel] /
				sc8548d_adc_l[channel];
	}
	sc_dbg(sc, "adc %s: %d\n", sc8548d_adc_name[channel], *result);
	ret = 0;

out:
	/* 完成后硬件自清零; 防御性再关一次, 全路径生效 */
	sc8548d_update_bits(sc, SC8548D_REG_ADC_CTRL, SC8548D_ADC_EN, 0);
	return ret;
}

static int sc8548d_get_adc_data(struct sc8548d *sc, int channel, int *result)
{
	int ret;

	if (channel >= ADC_MAX_NUM)
		return -EINVAL;

	/* 关机后不再碰硬件: psy 由 devm 注销晚于 remove 返回,
	 * 这个窗口里仍有 get_property 打进来 */
	if (atomic_read(&sc->is_shutdown))
		return -ESHUTDOWN;

	mutex_lock(&sc->adc_lock);
	ret = sc8548d_adc_read_locked(sc, channel, result);
	mutex_unlock(&sc->adc_lock);

	return ret;
}

/* ---- 故障事件采集(对账/dump 专用, 单读者模型) ----
 * SC8548D 的故障标志读清: 0x0F 整字节读清, 0x02/0x06/0x09/0x0C/0x0D
 * 的各家标志位同样读清。本函数只允许对账(reconcile)与 dump(先归档
 * 再读字节)调用——每次调用消费一次事件; 事件 OR 进 last_faults
 * 锁存(REG_RST 清), psy 的 CP_FAULTS 返回锁存值而非实时硬件位。
 * 返回值 = 自上次采集以来的新事件位图(HM_CP_FAULT_*)。 */
static int sc8548d_read_faults(struct sc8548d *sc, u32 *faults)
{
	u32 f = 0;
	u8 raw = 0;
	int ret;

	/* 0x0F INT_FLAG(读清): b7 VOUT_OVP b6 VBAT_OVP b5 IBAT_OCP
	 * b4 VBUS_OVP b3 IBUS_OCP b2 IBUS_UCP_FALL(不可屏蔽);
	 * b1 ADAPTER_INSERT/b0 VBAT_INSERT 为插入沿事件, 非故障不进位图 */
	ret = sc8548d_read_byte(sc, SC8548D_REG_INT_FLAG, &raw);
	if (ret)
		return ret;
	if (raw & SC8548D_INT_VOUT_OVP)
		f |= HM_CP_FAULT_VOUT_OVP;
	if (raw & SC8548D_INT_VBAT_OVP)
		f |= HM_CP_FAULT_VBAT_OVP;
	if (raw & SC8548D_INT_IBAT_OCP)
		f |= HM_CP_FAULT_IBAT_OCP;
	if (raw & SC8548D_INT_VBUS_OVP)
		f |= HM_CP_FAULT_VBUS_OVP;
	if (raw & SC8548D_INT_IBUS_OCP)
		f |= HM_CP_FAULT_IBUS_OCP;
	if (raw & SC8548D_INT_IBUS_UCP_FALL)
		f |= HM_CP_FAULT_IBUS_UCP;

	/* 0x02 b4 VAC_OVP_FLAG(读清): VAC 过压时硬件关外挂 OVP FET */
	ret = sc8548d_read_byte(sc, SC8548D_REG_AC_PROT, &raw);
	if (ret)
		return ret;
	if (raw & SC8548D_VAC_OVP_FLAG)
		f |= HM_CP_FAULT_VAC_OVP;

	/* 0x06: b7 TSHUT / b3 SS_TIMEOUT / b0 PIN_DIAG(读清不可屏蔽) */
	ret = sc8548d_read_byte(sc, SC8548D_REG_CONVT_STAT, &raw);
	if (ret)
		return ret;
	if (raw & SC8548D_TSHUT_FLAG)
		f |= HM_CP_FAULT_TSHUT;
	if (raw & SC8548D_SS_TIMEOUT_FLAG)
		f |= HM_CP_FAULT_SS_TIMEOUT;
	if (raw & SC8548D_PIN_DIAG_FAIL_FLAG)
		f |= HM_CP_FAULT_PIN_DIAG;

	/* 0x09: b3 WD_TIMEOUT_FLAG(读清); b5 IBUS_UCP_RISE_FLAG(读清)
	 * 是输入电流建立成功的沿事件(软启完成标志), 留痕不进位图 */
	ret = sc8548d_read_byte(sc, SC8548D_REG_CTRL3, &raw);
	if (ret)
		return ret;
	if (raw & SC8548D_WD_TIMEOUT_FLAG)
		f |= HM_CP_FAULT_WD_TIMEOUT;
	if (raw & SC8548D_IBUS_UCP_RISE_FLAG)
		sc_dbg(sc, "ibus ucp rise: input current established\n");

	/* 0x0D: b3 PMID2OUT_UVP / b2 OVP(读清, 触发清 CHG_EN) */
	ret = sc8548d_read_byte(sc, SC8548D_REG_PMIID2OUT_OVP_UVP, &raw);
	if (ret)
		return ret;
	if (raw & SC8548D_PMIID2OUT_UVP_FLAG)
		f |= HM_CP_FAULT_PMID2OUT_UVP;
	if (raw & SC8548D_PMIID2OUT_OVP_FLAG)
		f |= HM_CP_FAULT_PMID2OUT_OVP;

	/* 0x0C b2 VBUS_UVLO_FALL_FLAG(读清): 输入欠压下降沿 */
	ret = sc8548d_read_byte(sc, SC8548D_REG_CTRL4, &raw);
	if (ret)
		return ret;
	if (raw & SC8548D_VBUS_UVLO_FALL_FLAG)
		f |= HM_CP_FAULT_VBUS_UVLO;

	*faults = f;
	return 0;
}

/* ---- 寄存器 dump(调试接口) ----
 * 逐字节读失败打 "--" 不中断; 末尾关键状态摘要(使能失败路径自动
 * 触发)。区段含读清寄存器: 先经 read_faults 归档进 last_faults
 * (留痕 + CP_FAULTS 可见), 否则 dump 会把 reconcile 还没采到的
 * 故障沿白白吃掉。
 * 调用者须持 chip->lock(当前唯一调用方 enable_charge 失败路径
 * 已持锁): 内部 read_faults 由此与 reconcile 天然互斥, read_faults
 * 的"对账/dump 单读者模型"才真正成立 */
static void sc8548d_dump_regs(struct sc8548d *sc)
{
	/* dump 地址清单, 区段归属:
	 *   0x00~0x09/0x0C/0x0D 保护阈值与控制, 0x0F 综合故障标志,
	 *   0x11/0x12 ADC 控制, 0x36 器件 ID, 0x3C 双泵窗口控制。
	 * 地址不连续无法 burst, 逐个读 */
	static const u8 dump_addr[] = {
		0x00, 0x01, 0x02, 0x04, 0x05, 0x06, 0x07,
		0x08, 0x09, 0x0C, 0x0D, 0x0F, 0x11, 0x12,
		0x36, 0x3C,
	};
	u8 vals[ARRAY_SIZE(dump_addr)];
	u32 faults = 0;
	u8 id = 0, ctrl1 = 0;
	unsigned int i;
	int switching = 0, mode = 0;
	int vbat_ovp = 0, ibat_ocp = 0, vbus_ovp = 0, ibus_ocp = 0;

	if (!sc8548d_read_faults(sc, &faults))
		sc->last_faults |= faults;

	for (i = 0; i < ARRAY_SIZE(dump_addr); i++) {
		if (sc8548d_read_byte(sc, dump_addr[i], &vals[i]))
			vals[i] = 0xFF;	/* 读失败哨兵(正常值域不出现) */
	}

	/* 地址行与数值行上下对齐, 肉眼逐字节对照;
	 * %16ph = 16 字节空格分隔 hex(与 ADC 快照的 %14ph 同族) */
	sc_info(sc, "dump addr: %16ph\n", dump_addr);
	sc_info(sc, "dump val : %16ph\n", vals);

	sc8548d_read_byte(sc, SC8548D_REG_DEVICE_ID, &id);
	sc8548d_read_byte(sc, SC8548D_REG_CTRL1, &ctrl1);
	sc8548d_get_switching(sc, &switching);
	sc8548d_get_mode(sc, &mode);
	sc8548d_get_vbat_ovp(sc, &vbat_ovp);
	sc8548d_get_ibat_ocp(sc, &ibat_ocp);
	sc8548d_get_vbus_ovp(sc, &vbus_ovp);
	sc8548d_get_ibus_ocp(sc, &ibus_ocp);

	sc_info(sc, "SUMMARY: id=0x%02x chg_en=%d switching=%d mode=%s | VBAT_OVP=%dmV IBAT_OCP=%dmA VBUS_OVP=%dmV IBUS_OCP=%dmA\n",
			id, !!(ctrl1 & SC8548D_CHG_EN), switching,
			mode ? "1:1" : "2:1",
			vbat_ovp, ibat_ocp, vbus_ovp, ibus_ocp);
}

/************************************************************************
 * 硬件初始化(probe 与 REG_RST 重放共用)
 ************************************************************************/
#define WR_REG(reg, mask, val) do { \
	int r = sc8548d_update_bits(sc, reg, mask, val); \
	if (r) { \
		sc_err(sc, "init: write reg 0x%02x failed: %d\n", reg, r); \
		return r; \
	} \
} while (0)
/* 同上, 但包"带换算的 set 辅助函数"(阈值/变比): 失败立即报错返回 */
#define WR_FN(fn, ...) do { \
	int r = fn(sc, ##__VA_ARGS__); \
	if (r) { \
		sc_err(sc, "init: %s failed: %d\n", #fn, r); \
		return r; \
	} \
} while (0)

static int sc8548d_init_device(struct sc8548d *sc)
{
	struct sc8548d_cfg *cfg = sc->cfg;

	/*
	 * 1) 保护禁用位: 每路保护自带总开关(写 1=关闭该路)。缺省一个
	 *    都不写 = 全部开启(最安全); 只在 DT 显式配置才写, 量产 DT
	 *    不应出现这些属性。
	 */
	if (cfg->bat_ovp_disable)
		WR_REG(SC8548D_REG_VBAT_OVP, SC8548D_VBAT_OVP_DIS,
				SC8548D_VBAT_OVP_DIS);
	if (cfg->bat_ocp_disable)
		WR_REG(SC8548D_REG_IBAT_OCP, SC8548D_IBAT_OCP_DIS,
				SC8548D_IBAT_OCP_DIS);
	if (cfg->ac_ovp_disable)
		WR_REG(SC8548D_REG_AC_PROT, SC8548D_VAC_OVP_DIS,
				SC8548D_VAC_OVP_DIS);
	if (cfg->bus_ovp_disable)
		WR_REG(SC8548D_REG_VBUS_OVP, SC8548D_VBUS_OVP_DIS,
				SC8548D_VBUS_OVP_DIS);
	if (cfg->bus_ucp_disable)
		WR_REG(SC8548D_REG_IBUS_OCP_UCP, SC8548D_IBUS_UCP_DIS,
				SC8548D_IBUS_UCP_DIS);
	if (cfg->bus_ocp_disable)
		WR_REG(SC8548D_REG_IBUS_OCP_UCP, SC8548D_IBUS_OCP_DIS,
				SC8548D_IBUS_OCP_DIS);
	if (cfg->vout_ovp_disable)
		WR_REG(SC8548D_REG_CTRL2, SC8548D_VOUT_OVP_DIS,
				SC8548D_VOUT_OVP_DIS);

	/*
	 * 2) 五路保护阈值——芯片的跳闸线, 直充安全的最后防线:
	 *      VBAT_OVP  4650mV: 电池电压超过就停(挡在满充电压之上)
	 *      IBAT_OCP  6500mA: 电池侧电流超过就停(6A 项目留 500mA)
	 *      VAC_OVP   17000mV: 旁路口天花板(POR=6.5V 会拦掉 9~11V
	 *                          快充输入, 必须顶格重写), 策略层收紧
	 *      VBUS_OVP  12350mV: 输入过压顶格=先不拦正常快充
	 *      IBUS_OCP  5700mA: 输入过流量程顶档
	 *    写入经 val2reg 换算(越界钳到边界档; IBUS_OCP 向上取整,
	 *    宁可门限偏高也不偏低); 策略层开泵前经 psy 精调这组值。
	 */
	WR_FN(sc8548d_set_vbat_ovp, cfg->bat_ovp_th);
	WR_FN(sc8548d_set_ibat_ocp, cfg->bat_ocp_th);
	WR_FN(sc8548d_set_vac_ovp, cfg->ac_ovp_th);
	WR_FN(sc8548d_set_vbus_ovp, cfg->bus_ovp_th);
	WR_FN(sc8548d_set_ibus_ocp, cfg->bus_ocp_th);

	/*
	 * 2.5) IBUS 欠流下降沿去毛刺(必写): UCP_FALL 阈值只有 10~
	 *      100mA, POR 的 10us 档会把 PPS 调压/换档的输入电流瞬态
	 *      凹陷当欠流事件, 硬件直接清 CHG_EN 停泵; 缺省 5ms 挡住
	 *      瞬态, 真拔出仍按 ~5ms 级正常判出(datasheet 9.7)。
	 *      注意该去毛刺必须短于软启动超时, 否则 UCP 在软启段
	 *      不生效(datasheet 9.9.1)。
	 */
	WR_REG(SC8548D_REG_IBUS_OCP_UCP, SC8548D_IBUS_UCP_DEGLITCH_MASK,
			FIELD_PREP(SC8548D_IBUS_UCP_DEGLITCH_MASK,
			cfg->ibus_ucp_deglitch));

	/*
	 * 3) IBAT 采样电阻档(可选): 配错则 IBAT 读数与 IBAT_OCP 门限
	 *    的全部换算都会错(2m 检流时实际电流 = 读数 x 2.5)。
	 */
	if (cfg->sense_r <= 1)
		WR_REG(SC8548D_REG_CTRL2, SC8548D_IBAT_SNS_RES_2MOHM,
				cfg->sense_r ? SC8548D_IBAT_SNS_RES_2MOHM : 0);

	/*
	 * 4) 工作变比: 默认 2:1(POR 同值)。运行中禁止带载切(set_mode
	 *    有 -EBUSY 挡板), 策略层要切就先关泵再切; 1:1 下 VBUS_OVP
	 *    实际阈值减半, 切换后须重配阈值。
	 */
	WR_FN(sc8548d_set_mode, cfg->work_mode);

	/*
	 * 4.5) 双泵并联的从泵专用(standalone/master 不写): 两颗泵并排
	 *      接同一总线, 各自看到的 VBUS 因走线压降有细微差别, 从泵
	 *      若自己判输入窗口(VBUS2OUT_MIN/MAX)会因这点差别误报
	 *      VBUS_ERRORLO/HI——从泵禁用自己的窗口判断, 判窗统一归
	 *      主泵/fchg 算法(0x3C b6)。
	 */
	if (cfg->role == SC8548D_ROLE_SLAVE)
		WR_REG(SC8548D_REG_DP_DM_DATA, SC8548D_VBUS_IN_RANGE_DIS,
				SC8548D_VBUS_IN_RANGE_DIS);

	/*
	 * 5) 开关频率档(可选, 默认不写保持 POR=1200kHz):
	 *    0=500kHz ... 7=1200kHz; 另有 FREQ_200K 位可降至 1/4 档。
	 *    频率高: 外围电容小但损耗/EMI 大; 频率低: 效率好纹波大。
	 *    (0 是合法档, cfg 里用 0xFF 兼任"不写"哨兵)
	 */
	if (cfg->fsw_set <= 7)
		WR_REG(SC8548D_REG_CTRL1, SC8548D_FSW_SET_MASK,
				FIELD_PREP(SC8548D_FSW_SET_MASK, cfg->fsw_set));

	/*
	 * 5.5) 软启动超时档(可选): 使能后 IBUS 须在窗口内升到 UCP_RISE
	 *      阈值(200mA), 否则 SS_TIMEOUT(判适配器不存在)。
	 *      0xFF=未配置不写(保持 POR=81.92s)。
	 */
	if (cfg->ss_timeout <= 7)
		WR_REG(SC8548D_REG_CTRL2, SC8548D_SS_TIMEOUT_MASK,
				FIELD_PREP(SC8548D_SS_TIMEOUT_MASK,
				cfg->ss_timeout));

	/*
	 * 5.8) 强制 VAC_OK(可选, 默认不写): 给无源配件供电时 VAC 侧
	 *      没有电源, 旁路门判窗永远不过——此位强制判"通过"。
	 *      风险: 绕过安全准入检查, 只在 DT 显式配置才写。
	 */
	if (cfg->force_vac_ok)
		WR_REG(SC8548D_REG_CTRL4, SC8548D_FORCE_VAC_OK,
				SC8548D_FORCE_VAC_OK);

	/*
	 * 6) ADC 两个关键设置(必写, 都是驱动读数逻辑的硬前提):
	 *    RATE=1(单次模式): 驱动的读数流程(触发->等10ms->读->关)
	 *    按单次模式设计, 模式不一致读数语义就乱了;
	 *    DONE_MASK=1(屏蔽"转换完成"中断): 读数频繁(最高每 100ms
	 *    一次), 不屏蔽会成周期性无意义唤醒风暴——只屏蔽这一个
	 *    事件, 故障/状态类中断全部保留。
	 */
	WR_REG(SC8548D_REG_ADC_CTRL, SC8548D_ADC_RATE_ONESHOT,
			SC8548D_ADC_RATE_ONESHOT);
	WR_REG(SC8548D_REG_ADC_CTRL, SC8548D_ADC_DONE_MSK,
			SC8548D_ADC_DONE_MSK);

	/*
	 * 7) 看门狗保持禁用(WD_TIMEOUT=000 不写, POR 即禁用): 使能后
	 *    主机须周期读写寄存器喂狗, 超时硬件复位 CHG_EN/ADC_EN/
	 *    CTRL4 手动位及 DPDM/UFCS 寄存器组(喂狗职责归谁未在
	 *    框架内定义, 见文件头"工程要点")。
	 */

	/*
	 * 8) 安全底线: 明确命令泵停止(F_CHG_EN=0)。防的是复位后残留
	 *    的使能态——何时开泵永远是策略层经 psy 决定的事。
	 */
	WR_REG(SC8548D_REG_CTRL1, SC8548D_CHG_EN, 0);

#undef WR_REG
#undef WR_FN

	return 0;
}

/************************************************************************
 * power_supply(psy 契约层: 全 HM 协议, 无标准属性, sysfs 无文件)
 ************************************************************************/
static int sc8548d_get_property(struct power_supply *psy,
		enum power_supply_property psp,
		union power_supply_propval *val)
{
	struct sc8548d *sc = power_supply_get_drvdata(psy);
	bool bval;
	int ret = 0;

	switch ((int)psp) {
		/* ---- 测量类(只读, 单通道现读) ---- */
		case HM_POWER_SUPPLY_PROP_VBUS_MV:
			ret = sc8548d_get_adc_data(sc, ADC_VBUS, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_IBUS_MA:
			ret = sc8548d_get_adc_data(sc, ADC_IBUS, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_VBAT_MV:
			/* 电池侧电压(泵输出侧): fchg 前馈/窗口判定用 */
			ret = sc8548d_get_adc_data(sc, ADC_VBAT, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_IBAT_MA:
			/* 量纲与 F_SET_IBAT_SNS_RES 采样电阻档(DT)匹配 */
			ret = sc8548d_get_adc_data(sc, ADC_IBAT, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_TDIE_DC:
			/* 芯片结温: TDIE ADC 0.5 度/LSB, 原生度,
			 * 出口换 0.1 度(温度类约定) */
			ret = sc8548d_get_adc_data(sc, ADC_TDIE, &val->intval);
			if (ret >= 0)
				val->intval *= 10;
			break;
		case HM_POWER_SUPPLY_PROP_CP_VAC_MV:
			/* VAC(旁路管外侧)实测电压 */
			ret = sc8548d_get_adc_data(sc, ADC_VAC, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_CP_VOUT_MV:
			/* VOUT(泵输出)实测: vbus/vout 变比是泵健康度依据 */
			ret = sc8548d_get_adc_data(sc, ADC_VOUT, &val->intval);
			break;
		/* ---- 状态类(只读) ---- */
		case HM_POWER_SUPPLY_PROP_CHARGING_ENABLED:
			/* 泵使能命令位(0x07 b7): 1=命令开泵; "实际在不在
			 * 开关"读 CP_SWITCHING。保护触发硬件自清本位,
			 * fchg 以此检测"使能被保护自清" */
		{
			u8 v;

			ret = sc8548d_read_byte(sc, SC8548D_REG_CTRL1, &v);
			if (!ret)
				val->intval = !!(v & SC8548D_CHG_EN);
			break;
		}
		case HM_POWER_SUPPLY_PROP_CP_SWITCHING:
			ret = sc8548d_get_switching(sc, &val->intval);
			if (ret >= 0)
				val->intval = !!val->intval;
			break;
		case HM_POWER_SUPPLY_PROP_CP_FAULTS:
			/* 故障事件快照: 标志读清模型下硬件位被对账单读者
			 * 消费, 这里返回对账最近一次采到的事件 OR 锁存
			 * (不是实时硬件位; REG_RST 清) */
			val->intval = sc->last_faults;
			break;
		case HM_POWER_SUPPLY_PROP_CP_MODE:
			ret = sc8548d_get_mode(sc, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_CP_BYPASS_EN:
			ret = sc8548d_get_bypass(sc, &bval);
			if (ret >= 0)
				val->intval = bval ? 1 : 0;
			break;
		/* ---- 配置类回读(读寄存器配置值, 非实测) ---- */
		case HM_POWER_SUPPLY_PROP_CP_VBAT_OVP_MV:
			ret = sc8548d_get_vbat_ovp(sc, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_CP_IBAT_OCP_MA:
			ret = sc8548d_get_ibat_ocp(sc, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_CP_VBUS_OVP_MV:
			ret = sc8548d_get_vbus_ovp(sc, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_CP_IBUS_OCP_MA:
			ret = sc8548d_get_ibus_ocp(sc, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_CP_VAC_OVP_MV:
			ret = sc8548d_get_vac_ovp(sc, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_CP_EFF_PCT:
			/* 芯片特性(非寄存器): 驱动 DT 标定值直出 */
			val->intval = sc->cfg->eff_pct;
			break;
		default:
			ret = -EINVAL;
			break;
	}

	return ret;
}

static int sc8548d_set_property(struct power_supply *psy,
		enum power_supply_property psp,
		const union power_supply_propval *val)
{
	struct sc8548d *sc = power_supply_get_drvdata(psy);

	switch ((int)psp) {
		case HM_POWER_SUPPLY_PROP_CHARGING_ENABLED:
			/* 1=开(带切换验证, 失败回 -ETIMEDOUT/-EIO)
			 * 0=关; 开泵前置条件归 fchg 算法保证 */
			return sc8548d_enable_charge(sc, !!val->intval);
		case HM_POWER_SUPPLY_PROP_CP_MODE:
			/* enum hm_cp_mode; 开关工作中拒绝(-EBUSY), 先关泵
			 * 再切; 写入同时按目标模式自动重配输入侧 OVP/OCP
			 * (见 sc8548d_mode_apply_locked); 双泵板两颗的
			 * MODE 由 fchg 胶水开泵前对两颗同步下发 */
			return sc8548d_set_mode(sc, val->intval);
		case HM_POWER_SUPPLY_PROP_CP_FAST_EXIT:
			/* 1=触发: 快充退场硬件初始化(停泵 + 回 DT 2:1
			 * 标定), 幂等; fchg 退场/拔线路径调用 */
			return val->intval ? sc8548d_fast_exit(sc) : 0;
		case HM_POWER_SUPPLY_PROP_CP_BYPASS_EN:
			return sc8548d_set_bypass(sc, !!val->intval);
		case HM_POWER_SUPPLY_PROP_CP_VBAT_OVP_MV:
			/* mV, 3500~5075/25mV 向下取档 */
			return sc8548d_set_vbat_ovp(sc, val->intval);
		case HM_POWER_SUPPLY_PROP_CP_IBAT_OCP_MA:
			/* mA, 2000~8300/100mA 向下取档 */
			return sc8548d_set_ibat_ocp(sc, val->intval);
		case HM_POWER_SUPPLY_PROP_CP_VBUS_OVP_MV:
			/* mV, 6000~12350/50mV 向下取档
			 * (1:1 模式下硬件实际阈值减半) */
			return sc8548d_set_vbus_ovp(sc, val->intval);
		case HM_POWER_SUPPLY_PROP_CP_IBUS_OCP_MA:
			/* mA, 1200~5700/300mA 向上取档(保护优先) */
			return sc8548d_set_ibus_ocp(sc, val->intval);
		case HM_POWER_SUPPLY_PROP_CP_VAC_OVP_MV:
			/* mV, 11000~17000/1000mV + 6500 特例, 越界钳位 */
			return sc8548d_set_vac_ovp(sc, val->intval);
		case HM_POWER_SUPPLY_PROP_REG_RST:
			/* 1=触发: 全寄存器回 POR, 驱动自动重放 init 配置 */
			return sc8548d_reg_reset_and_replay(sc);
		default:
			return -EINVAL;
	}
}

/* .properties 只列 TYPE 占位: __power_supply_register() 要求属性表
 * 非空, 而核心对 TYPE 有特例(sysfs 取 desc->type 不回调驱动); 其余
 * 属性仍走 get/set_property 按枚举号访问(全 HM 化, 不上 sysfs)。
 * .name: master/standalone 缺省注册名 HM_PSY_CP_MAIN("fc_main_psy"),
 * DT sc854x,charger-name 可覆盖——双泵并联从泵必须经它挂
 * "fc_slave_psy" 一类的独立名(fchg 胶水的 hm,fchg-cp2-psy-name
 * 指向同名), 两颗同名注册会被 power_supply 核心拒绝 */
static const enum power_supply_property sc8548d_psy_props[] = {
	POWER_SUPPLY_PROP_TYPE,
};

static const struct power_supply_desc sc8548d_psy_desc = {
	.name = HM_PSY_CP_MAIN,
	.type = POWER_SUPPLY_TYPE_MAINS,
	.get_property = sc8548d_get_property,
	.set_property = sc8548d_set_property,
	.properties = sc8548d_psy_props,
	.num_properties = ARRAY_SIZE(sc8548d_psy_props),
};

static int sc8548d_psy_register(struct sc8548d *sc)
{
	struct power_supply_desc *psy_desc;
	struct power_supply_config psy_cfg = { };
	const char *name = NULL;

	psy_desc = devm_kzalloc(sc->dev, sizeof(*psy_desc), GFP_KERNEL);
	if (!psy_desc)
		return -ENOMEM;
	*psy_desc = sc8548d_psy_desc;

	of_property_read_string(sc->dev->of_node, "sc854x,charger_name",
			&name);
	if (!name && of_property_read_string(sc->dev->of_node,
			"sc8548d,charger-name", &name))
		name = NULL;

	/* 从泵必须显式命名(见 psy_desc 注释); 缺省名留给主泵/单泵 */
	if (sc->cfg->role == SC8548D_ROLE_SLAVE && !name) {
		sc_err(sc, "slave pump requires sc854x,charger_name in DT\n");
		return -EINVAL;
	}
	if (name)
		psy_desc->name = name;

	psy_cfg.drv_data = sc;
	psy_cfg.of_node = sc->dev->of_node;

	sc->fc_psy = devm_power_supply_register(sc->dev, psy_desc, &psy_cfg);
	if (IS_ERR(sc->fc_psy)) {
		sc_err(sc, "failed to register psy(%s): %ld\n", psy_desc->name,
				PTR_ERR(sc->fc_psy));
		return PTR_ERR(sc->fc_psy);
	}

	sc_info(sc, "psy registered: %s (role %s)\n", psy_desc->name,
			sc8548d_role_name[sc->cfg->role]);
	return 0;
}

/************************************************************************
 * 对账 / 中断 / 轮询(INT 事件为主, 周期轮询兜底)
 ************************************************************************/
/* ---- 全量对账(INT 线程与周期轮询共用, 只上报不决策) ----
 * 读故障位图/开关状态/使能位/输入电压健康度/POR 做沿检测, 有变化才
 * 日志+uevent; 故障处置(停泵/降额/复位)归策略层。
 * 双泵板: 每颗实例各自对账各自上报, 主从事件天然分道(fchg 决策核
 * 的主泵故障走 abort / 从泵故障走降级正是靠两颗 psy 独立可见)。 */
static void sc8548d_reconcile(struct sc8548d *sc)
{
	u32 faults = 0;
	u8 stat, ctrl1;
	int switching, chg_en, por;
	int err_lo = 0, err_hi = 0, vbus_err = 0;
	bool report = false;
	int ret;

	/* 挂起/关机中 I2C 已被拒访, 不白跑刷错误日志
	 * (resume 会补跑一次对账挂起期间的事件) */
	if (atomic_read(&sc->is_suspended) ||
			atomic_read(&sc->is_shutdown))
		return;

	/*
	 * 全段持锁: read_faults 的读清消费 + prev_* 沿检测缓存 +
	 * last_faults 的读-改-写锁存是一个不可分的对账事务——
	 * IRQ 线程与 poll work 并发对账时, 不持锁会互相吞掉对方的
	 * 新事件(两个 "|=" 读-改-写竞态丢一次 OR)且日志交错。
	 * 持锁与 enable_charge(最长 300ms)互斥, 对账最多晚一拍。
	 */
	mutex_lock(&sc->lock);

	/* ---- 故障事件(读清标志的单读者消费) ----
	 * 本轮采到位即为本轮新事件, 逐位留痕; last_faults 按 OR 锁存
	 * 累计(CP_FAULTS 契约), 只报新事件不重复报 */
	ret = sc8548d_read_faults(sc, &faults);
	if (!ret) {
		if (faults) {
			unsigned int i;

			for (i = 0; i < ARRAY_SIZE(sc8548d_fault_names); i++)
				if (faults & BIT(i))
					sc_info(sc, "fault %s: set\n",
							sc8548d_fault_names[i]);
			sc_warn(sc, "faults: 0x%04x\n", faults);
			report = true;
		}
		sc->last_faults |= faults;
	}

	/* ---- 泵开关状态(实测) ---- */
	ret = sc8548d_get_switching(sc, &switching);
	if (!ret && switching != sc->prev_switching) {
		sc_info(sc, "switching: %d -> %d\n", sc->prev_switching, switching);
		sc->prev_switching = switching;
		report = true;
	}

	/* ---- 使能命令位 ---- */
	ret = sc8548d_read_byte(sc, SC8548D_REG_CTRL1, &ctrl1);
	chg_en = !ret ? !!(ctrl1 & SC8548D_CHG_EN) : sc->prev_chg_en;
	if (!ret && chg_en != sc->prev_chg_en) {
		sc_info(sc, "chg_en: %d -> %d\n", sc->prev_chg_en, chg_en);
		sc->prev_chg_en = chg_en;
		report = true;
	}

	/* ---- 输入电压健康度(VBUS_ERRORLO/HI 实时位) ----
	 * lo=输入低于预期(泵吃不满) hi=高于预期; 瞬态抖动常见, 只告警
	 * 留痕供功率路径定位 */
	ret = sc8548d_read_byte(sc, SC8548D_REG_CONVT_STAT, &stat);
	if (!ret) {
		err_lo = !!(stat & SC8548D_VBUS_ERRORLO_STAT);
		err_hi = !!(stat & SC8548D_VBUS_ERRORHI_STAT);
		vbus_err = (err_lo ? BIT(0) : 0) | (err_hi ? BIT(1) : 0);
		if (vbus_err != sc->prev_vbus_err) {
			/* 首轮(prev=-1)只建基线不告警, 但计入上报 */
			if (sc->prev_vbus_err != -1)
				sc_warn(sc, "vbus err: lo=%d hi=%d (was lo=%d hi=%d)\n",
						err_lo, err_hi,
						!!(sc->prev_vbus_err & BIT(0)),
						!!(sc->prev_vbus_err & BIT(1)));
			sc->prev_vbus_err = vbus_err;
			report = true;
		}
	}

	/* ---- POR 标志(0x09 b6 读清: 芯片掉过电全部配置已丢) ---- */
	ret = sc8548d_read_byte(sc, SC8548D_REG_CTRL3, &stat);
	if (!ret) {
		por = !!(stat & SC8548D_POR_FLAG);
		if (por && !sc->prev_por) {
			sc_warn(sc, "POR flag set: chip lost power, config may be lost\n");
			report = true;
		}
		sc->prev_por = por;
	}

	mutex_unlock(&sc->lock);

	/* uevent 回调放锁外: power_supply_changed 会调度框架工作,
	 * 不让框架侧回调在持锁上下文里再打回本驱动(防锁序外溢) */
	if (report)
		power_supply_changed(sc->fc_psy);

	/* 故障沿上事件总线(同样锁外: 订阅方回调同步跑在发布上下文,
	 * 不给它进 sc->lock 再回打本驱动的机会)。引擎订阅本事件
	 * 踢拍, fchg 安全门的软件反应从最坏一个周期拍(快充 1s)压到
	 * 事件级——保护本身硬件自治, 这里只是善后时效 */
	if (faults) {
		struct hm_notify n = {
			.cp_fault = {
				.faults = faults,
				.slave = sc->cfg->role == SC8548D_ROLE_SLAVE,
			},
		};

		hm_event_publish(HM_EVT_CP_FAULT, &n);
	}
}

/* ---- 周期对账(INT 兜底保险, 永续运行/两档频率) ----
 * /INT 是 256us 事件脉冲, 系统繁忙时可能丢——事件驱动为主, 本轮询
 * 为辅。使能/开关中快轮跟动态, 空闲慢轮守下一次操作。
 * 只对账不决策; 周期性重放配置("set 保活")是框架的禁区。
 * 注意: 本函数绝不 cancel/start 自己(自身上下文同步取消=死锁);
 * 挂起/关机后不再自重排, 由 PM 回调 cancel、resume/probe 重新拉起 */
static void sc8548d_poll_work_handler(struct work_struct *work)
{
	struct sc8548d *sc = container_of(work, struct sc8548d,
			poll_work.work);
	unsigned int period;

	sc8548d_reconcile(sc);

	if (!sc->poll_period_ms)
		return;

	/* 休眠/关机门禁: 不加会在休眠竞态下残留 pending,
	 * 每 30s 空转唤醒一次系统 */
	if (atomic_read(&sc->is_suspended) ||
			atomic_read(&sc->is_shutdown))
		return;

	/* 快/慢档依据"命令开或实测开": 关泵命令后的启动窗内
	 * (chg_en=1 但 switching 还没起来)也应保持快轮盯紧结果 */
	period = (sc->prev_chg_en || sc->prev_switching) ?
		sc->poll_period_ms : SC8548D_POLL_IDLE_MS;
	schedule_delayed_work(&sc->poll_work, msecs_to_jiffies(period));
}

/* 拉起/重置对账轮询(mod 语义: 已 pending 则重置计时, 幂等) */
static void sc8548d_poll_start(struct sc8548d *sc)
{
	if (sc->poll_period_ms)
		mod_delayed_work(system_wq, &sc->poll_work,
				msecs_to_jiffies(sc->poll_period_ms));
}

static irqreturn_t sc8548d_charger_interrupt(int irq, void *dev_id)
{
	struct sc8548d *sc = dev_id;

	if (atomic_read(&sc->is_shutdown))
		return IRQ_HANDLED;

	mutex_lock(&sc->irq_complete);
	if (!sc->resume_completed) {
		/* 挂起窗口内来的事件: 只记标记, resume 无条件补跑对账。
		 * 不在此 disable_irq——suspend() 随后会 disable_irq,
		 * 此处再 nosync 关一次会多一层 disable 深度, resume 的
		 * 单次 enable_irq 配不平, 中断从此静默 */
		sc_dbg(sc, "IRQ triggered before device-resume\n");
		sc->irq_waiting = true;
		mutex_unlock(&sc->irq_complete);
		return IRQ_HANDLED;
	}
	sc->irq_waiting = false;

	sc8548d_reconcile(sc);

	mutex_unlock(&sc->irq_complete);

	return IRQ_HANDLED;
}

static int sc8548d_irq_register(struct sc8548d *sc)
{
	int ret;

	if (!gpio_is_valid(sc->irq_gpio)) {
		sc_warn(sc, "irq gpio not provided, event-less mode\n");
		return 0;
	}

	ret = devm_gpio_request(sc->dev, sc->irq_gpio, "sc8548d_irq");
	if (ret < 0) {
		sc_err(sc, "failed to request GPIO%d\n", sc->irq_gpio);
		return ret;
	}

	/* 必须先把中断脚置成输入: EINT 申请资源时 gpiolib 会按方向
	 * 寄存器校验, 方向为输出直接 -EIO; 本脚常被引导阶段/别的
	 * pinctrl 状态留成输出版本 */
	ret = gpio_direction_input(sc->irq_gpio);
	if (ret < 0) {
		sc_err(sc, "failed to set GPIO%d input, ret=%d\n",
				sc->irq_gpio, ret);
		return ret;
	}

	sc->irq = gpio_to_irq(sc->irq_gpio);
	if (sc->irq < 0) {
		sc_err(sc, "failed gpio_to_irq GPIO%d\n", sc->irq_gpio);
		return sc->irq;
	}

	ret = devm_request_threaded_irq(sc->dev, sc->irq, NULL,
			sc8548d_charger_interrupt,
			IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
			"sc8548d_irq", sc);
	if (ret < 0) {
		sc_err(sc, "request thread irq failed:%d\n", ret);
		return ret;
	}

	/* enable_irq_wake 由 suspend/resume 成对管理, 这里不开启 */
	return 0;
}

/************************************************************************
 * DT 解析(属性名沿用 sc854x, 前缀保证存量 DT 零改动)
 ************************************************************************/
static int sc8548d_parse_dt(struct sc8548d *sc)
{
	struct device_node *np = sc->dev->of_node;
	struct sc8548d_cfg *cfg = sc->cfg;
	u32 v;

	/* 全部属性可选, 缺省取 default_cfg 的文档化缺省 */

	sc->irq_gpio = of_get_named_gpio(np, "sc854x,irq-gpio", 0);
	if (sc->irq_gpio < 0)
		sc_warn(sc, "irq-gpio not available, event-less mode\n");

	of_property_read_u32(np, "sc854x,poll-period-ms",
			&sc->poll_period_ms);
	if (!sc->poll_period_ms)
		sc->poll_period_ms = SC8548D_POLL_DFLT_MS;

	if (!of_property_read_u32(np, "sc854x,bat-ovp-threshold", &v))
		cfg->bat_ovp_th = v;
	if (!of_property_read_u32(np, "sc854x,bat-ocp-threshold", &v))
		cfg->bat_ocp_th = v;
	if (!of_property_read_u32(np, "sc854x,ac-ovp-threshold", &v))
		cfg->ac_ovp_th = v;
	if (!of_property_read_u32(np, "sc854x,bus-ovp-threshold", &v))
		cfg->bus_ovp_th = v;
	if (!of_property_read_u32(np, "sc854x,bus-ocp-threshold", &v))
		cfg->bus_ocp_th = v;
	/* 1:1 直通档的输入侧阈值(模式写入时自动切换到这组; 见
	 * sc8548d_mode_apply_locked)。bypass-ovp 是 1:1 的"实际"阈值,
	 * 钳位保证翻倍补偿后仍落在 VBUS_OVP 量程(6000~12350)内 */
	if (!of_property_read_u32(np, "sc854x,bypass-bus-ovp-threshold", &v))
		cfg->bypass_bus_ovp_th = clamp_val(v, 3000, 6175);
	if (!of_property_read_u32(np, "sc854x,bypass-bus-ocp-threshold", &v))
		cfg->bypass_bus_ocp_th = clamp_val(v, 1200, 5700);

	cfg->bat_ovp_disable = of_property_read_bool(np,
			"sc854x,bat-ovp-disable");
	cfg->bat_ocp_disable = of_property_read_bool(np,
			"sc854x,bat-ocp-disable");
	cfg->ac_ovp_disable = of_property_read_bool(np,
			"sc854x,ac-ovp-disable");
	cfg->bus_ovp_disable = of_property_read_bool(np,
			"sc854x,bus-ovp-disable");
	cfg->bus_ucp_disable = of_property_read_bool(np,
			"sc854x,bus-ucp-disable");
	cfg->bus_ocp_disable = of_property_read_bool(np,
			"sc854x,bus-ocp-disable");
	cfg->vout_ovp_disable = of_property_read_bool(np,
			"sc854x,vout-ovp-disable");

	/* IBAT 采样电阻: 0=外部 5m(POR) 1=外部 2m */
	if (!of_property_read_u32(np, "sc854x,sense-resistor", &v))
		cfg->sense_r = clamp_val(v, 0, 1);

	/* 2:1 折算效率%(fchg 折算消费, 见 cfg 注释) */
	if (!of_property_read_u32(np, "sc854x,cp-eff-pct", &v))
		cfg->eff_pct = clamp_val(v, 80, 100);

	/* IBUS 欠流去毛刺档 0~3(0=10us/POR 1=5ms 2=50ms 3=500ms);
	 * 缺省 1(5ms), 配 0 显式回 POR 行为 */
	if (!of_property_read_u32(np, "sc854x,ibus-ucp-deglitch", &v))
		cfg->ibus_ucp_deglitch = clamp_val(v, 0, 3);

	/* 软启动超时档 0~7(见 init 注释; 缺省不写保持 POR) */
	if (!of_property_read_u32(np, "sc854x,ss-timeout", &v))
		cfg->ss_timeout = clamp_val(v, 0, 7);

	if (!of_property_read_u32(np, "sc854x,work-mode", &v))
		cfg->work_mode = (v == HM_CP_MODE_1_TO_1) ?
			HM_CP_MODE_1_TO_1 : HM_CP_MODE_2_TO_1;

	/* 并联角色: 缺省 standalone; 1=master 2=slave(双泵并联板才配)。
	 * 旧前缀 sc854x,role 与新前缀 sc8548d,role 都接受 */
	if (!of_property_read_u32(np, "sc854x,role", &v) ||
			!of_property_read_u32(np, "sc8548d,role", &v))
		cfg->role = clamp_val(v, SC8548D_ROLE_STANDALONE,
				SC8548D_ROLE_SLAVE);
	sc->log_pfx = (cfg->role == SC8548D_ROLE_MASTER) ? "master: " :
			(cfg->role == SC8548D_ROLE_SLAVE) ? "slave: " : "";
	sc_info(sc, "role: %s\n", sc8548d_role_name[cfg->role]);

	/* FSW 档 0~7=500~1200kHz, 越界钳位; 不配保持 0xFF=不写 */
	if (!of_property_read_u32(np, "sc854x,fsw-set", &v))
		cfg->fsw_set = clamp_val(v, 0, 7);

	cfg->force_vac_ok = of_property_read_bool(np, "sc854x,force-vac-ok");

	return 0;
}

/************************************************************************
 * probe / remove / PM
 ************************************************************************/
/* 寄存器可读范围: 0x03/0x0A/0x0B/0x25~0x35/0x37~0x39/0x42 为地址
 * 空洞(SC8548 老架构的环路调节/VDROP 寄存器在 D 版不存在),
 * rd 表把空洞外的文档化地址全部放行 */
static const struct regmap_range sc8548d_readable_ranges[] = {
	regmap_reg_range(0x00, 0x02),
	regmap_reg_range(0x04, 0x09),
	regmap_reg_range(0x0C, 0x24),
	regmap_reg_range(0x36, 0x36),
	regmap_reg_range(0x3A, 0x3F),
	regmap_reg_range(0x40, 0x41),
	regmap_reg_range(0x43, 0xCA),
};

/* 可写范围: 剔除只读区(0x06/0x0E/0x0F CONVT_STAT 与 INT_STAT/FLAG、
 * 0x13~0x20 ADC 结果、0x23 DPDM_STAT、0x36 DEVICE_ID、0x3E/0x3F
 * DM ADC、0x43~0x45 UFCS FLAG、0x8A~0xCA RX 侧)——access 表在
 * 无缓存下同样生效, 是对"驱动 bug 误写状态/结果寄存器"的硬防线
 * (硬件对写只读寄存器的行为未文档化) */
static const struct regmap_range sc8548d_writeable_ranges[] = {
	regmap_reg_range(0x00, 0x02),
	regmap_reg_range(0x04, 0x05),
	regmap_reg_range(0x07, 0x09),
	regmap_reg_range(0x0C, 0x0D),
	regmap_reg_range(0x10, 0x12),
	regmap_reg_range(0x21, 0x22),
	regmap_reg_range(0x24, 0x24),
	regmap_reg_range(0x3A, 0x3D),
	regmap_reg_range(0x40, 0x41),
	regmap_reg_range(0x46, 0x89),	/* UFCS MASK1~3 + TX 侧 */
};

static const struct regmap_access_table sc8548d_readable_table = {
	.yes_ranges = sc8548d_readable_ranges,
	.n_yes_ranges = ARRAY_SIZE(sc8548d_readable_ranges),
};

static const struct regmap_access_table sc8548d_writeable_table = {
	.yes_ranges = sc8548d_writeable_ranges,
	.n_yes_ranges = ARRAY_SIZE(sc8548d_writeable_ranges),
};

static const struct regmap_config sc8548d_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	/* datasheet 文档化最大地址(0x8B~0xCA 为 UFCS RX buffer;
	 * SC8548 老架构的 0xE9 上限/0xED 解锁序列不在 D 版文档内) */
	.max_register = SC8548D_REG_RX_BUFFER63,
	.rd_table = &sc8548d_readable_table,
	.wr_table = &sc8548d_writeable_table,
	/*
	 * 显式声明不使用寄存器缓存(缺省即 REGCACHE_NONE, 写明意图,
	 * 防止后续维护者"顺手优化"打开):
	 * 1) FLAG 类寄存器(0x02/0x06/0x09/0x0C/0x0D/0x0F/0x11/0x24/0x3D)
	 *    具备读清属性(cleared upon read)——缓存命中会直接返回旧
	 *    值且不产生真实 i2c 读, "对账消费标志"的整个故障上报模型
	 *    失效(事件永远采不到);
	 * 2) REG_RST/看门狗超时会在硬件侧批量复位寄存器(含 DPDM/
	 *    UFCS 组), 缓存无法感知, 必然失步;
	 * 3) "配置位+读清标志"混居的寄存器(0x09/0x0C/0x0D/0x11 等)
	 *    在 regmap 的寄存器粒度上无法拆分缓存策略——真正可缓存
	 *    的纯配置寄存器只剩 0x00/0x01/0x04/0x07/0x08/0x10/0x12,
	 *    收益覆盖不了风险;
	 * 4) 访问以 ADC 轮询为主, 结果寄存器(0x13~0x20)本就必须
	 *    实时读取, 缓存命中率天然低。
	 * 单次传输原子性由 regmap 内部锁保证(本驱动并发的跨传输
	 * 序列化见 struct lock 注释); bulk 读连续结果寄存器(0x13~
	 * 0x20)在无缓存下直达 i2c 自增读, 语义正确。
	 */
	.cache_type = REGCACHE_NONE,
};

static int sc8548d_charger_probe(struct i2c_client *client)
{
	struct sc8548d *sc;
	u8 id = 0;
	int ret;

	/* 分配前无实例可挂前缀: 纯 tag 日志(role 尚未可知, 本行
	 * 本就属于"总线上的这颗", pfx 语义不适用) */
	hm_info("probe enter: i2c-%d addr=0x%02x (%s)\n",
			client->adapter->nr, client->addr, SC8548D_DRV_VERSION);

	sc = devm_kzalloc(&client->dev, sizeof(struct sc8548d), GFP_KERNEL);
	if (!sc)
		return -ENOMEM;

	sc->dev = &client->dev;
	sc->client = client;
	sc->log_pfx = "";	/* parse_dt 按 role 精化(见下) */

	/* cfg 按实例拷贝: 双泵板两颗 i2c 设备各自 parse_dt, 共用一份
	 * static 模板会互相污染(第二颗继承/覆盖第一颗的 DT 配置) */
	sc->cfg = devm_kzalloc(&client->dev, sizeof(*sc->cfg), GFP_KERNEL);
	if (!sc->cfg)
		return -ENOMEM;
	*sc->cfg = sc8548d_default_cfg;

	sc->regmap = devm_regmap_init_i2c(client, &sc8548d_regmap_config);
	if (IS_ERR(sc->regmap)) {
		sc_err(sc, "Failed to initialize regmap\n");
		return PTR_ERR(sc->regmap);
	}

	mutex_init(&sc->lock);
	mutex_init(&sc->irq_complete);
	mutex_init(&sc->adc_lock);
	atomic_set(&sc->is_shutdown, 0);
	atomic_set(&sc->is_suspended, 0);
	sc->resume_completed = true;
	sc->irq_waiting = false;
	INIT_DELAYED_WORK(&sc->poll_work, sc8548d_poll_work_handler);
	/* 沿检测缓存: -1 使首次对账/中断上报一次现状 */
	sc->prev_switching = -1;
	sc->prev_chg_en = -1;
	sc->prev_vbus_err = -1;
	sc->prev_por = 0;
	sc->last_faults = 0;

	i2c_set_clientdata(client, sc);

	/* 器件识别: SC8548 家族共用寄存器, 仅 DEVICE_ID 区分;
	 * 本项目物料 SC8548D=0x49, 严格比对(放行全家族会让保护阈值
	 * 标定静默全错) */
	ret = sc8548d_read_byte(sc, SC8548D_REG_DEVICE_ID, &id);
	if (ret) {
		sc_err(sc, "read device id fail(%d)\n", ret);
		return ret;
	}
	if (id != SC8548D_DEVICE_ID) {
		sc_err(sc, "not sc8548d: id=0x%02x\n", id);
		return -ENODEV;
	}
	sc_info(sc, "device id 0x%02x\n", id);

	sc8548d_parse_dt(sc);

	/* 复位 -> init: 把芯片从"出厂未知态"带到"驱动配置契约"
	 * (REG_RST 会清 POR 后残留的任何状态; init 重放保护阈值) */
	ret = sc8548d_update_bits(sc, SC8548D_REG_CTRL1,
			SC8548D_REG_RST, SC8548D_REG_RST);
	if (ret) {
		sc_err(sc, "reg reset fail(%d)\n", ret);
		return ret;
	}
	msleep(10);

	ret = sc8548d_init_device(sc);
	if (ret) {
		sc_err(sc, "init device fail(%d)\n", ret);
		return ret;
	}

	sc_info(sc, "device init done, registering psy\n");
	ret = sc8548d_psy_register(sc);
	if (ret)
		return ret;

	ret = sc8548d_irq_register(sc);
	if (ret) {
		sc_err(sc, "register irq fail(%d)\n", ret);
		return ret;
	}

	device_init_wakeup(sc->dev, 1);

	/* 对账轮询无条件拉起: 事件为主/轮询为辅, 丢 INT 的兜底;
	 * prev 缓存 -1 使首轮上报一次现状 */
	sc8548d_poll_start(sc);

	sc_info(sc, "sc8548d probe successfully!\n");
	return 0;
}

#ifdef CONFIG_PM_SLEEP
static int sc8548d_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct sc8548d *sc = i2c_get_clientdata(client);

	/* 置位后所有 i2c 访问立即被拒绝(-ESHUTDOWN):
	 * 1) 避免 ADC 的 msleep 拖慢休眠;
	 * 2) 避免 i2c 控制器先于本设备 suspend 后访问挂总线 */
	atomic_set(&sc->is_suspended, 1);

	/* 收掉对账轮询, 否则休眠期间周期性唤醒系统;
	 * resume 会重新拉起 */
	cancel_delayed_work_sync(&sc->poll_work);

	mutex_lock(&sc->irq_complete);
	sc->resume_completed = false;
	mutex_unlock(&sc->irq_complete);

	sc->irq_wake_armed = false;
	if (sc->irq_gpio >= 0 && device_may_wakeup(dev)) {
		int rc = enable_irq_wake(sc->irq);

		if (rc) {
			/* 失败不阻断休眠: 挂起期充电会话早已退场(引擎
			 * 冻结, 泵自然停), 事件由 resume 无条件补跑兜底,
			 * 损失的只是"故障唤醒系统"能力——常见于该 GPIO
			 * 未在 pinctrl 侧配成 wake 源 */
			sc_warn(sc, "irq %d not wake-capable: %d\n",
					sc->irq, rc);
		} else {
			sc->irq_wake_armed = true;
		}
	}
	if (sc->irq_gpio >= 0)
		disable_irq(sc->irq);

	sc_dbg(sc, "suspended\n");
	return 0;
}

static int sc8548d_suspend_noirq(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct sc8548d *sc = i2c_get_clientdata(client);

	/* suspend 期间来过中断且尚未处理: 放弃休眠, resume 补跑 */
	if (sc->irq_waiting) {
		sc_err_ratelimited(sc, "Aborting suspend, an interrupt was detected while suspending\n");
		return -EBUSY;
	}
	return 0;
}

static int sc8548d_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct sc8548d *sc = i2c_get_clientdata(client);

	/* 单次 enable 配平 suspend 的单次 disable(深度平衡) */
	if (sc->irq_gpio >= 0)
		enable_irq(sc->irq);
	if (sc->irq_wake_armed) {
		disable_irq_wake(sc->irq);
		sc->irq_wake_armed = false;
	}

	/* 先恢复 i2c 访问, 再对账(顺序颠倒会被拒访拦成 -ESHUTDOWN) */
	atomic_set(&sc->is_suspended, 0);

	mutex_lock(&sc->irq_complete);
	sc->resume_completed = true;
	sc->irq_waiting = false;
	/* 无条件补跑一次对账: 覆盖挂起期间任何路径到达的事件——
	 * 挂起中中断线是关的, 非 wake 场景沿会直接丢, 也靠这里补齐。
	 * 持锁执行: 与中断线程的竞态由同把锁串行化 */
	sc8548d_reconcile(sc);
	mutex_unlock(&sc->irq_complete);

	/* 对账轮询同步复活(空闲也无条件: 休眠期间的事件若 INT 丢失,
	 * 慢轮是唯一发现者) */
	sc8548d_poll_start(sc);

	sc_dbg(sc, "resumed\n");
	return 0;
}

static const struct dev_pm_ops sc8548d_pm_ops = {
	.resume = sc8548d_resume,
	.suspend_noirq = sc8548d_suspend_noirq,
	.suspend = sc8548d_suspend,
};
#endif /* CONFIG_PM_SLEEP */

static void sc8548d_charger_remove(struct i2c_client *client)
{
	struct sc8548d *sc = i2c_get_clientdata(client);

	/* 顺序: 关中断(防新 INT) -> 收掉轮询 -> 停泵 + 复位寄存器 ->
	 * 置关机标志(之后残余访问被 -ESHUTDOWN 拦住) -> 销毁锁 */
	if (sc->irq_gpio >= 0)
		disable_irq(sc->irq);
	cancel_delayed_work_sync(&sc->poll_work);
	sc8548d_update_bits(sc, SC8548D_REG_CTRL1, SC8548D_CHG_EN, 0);
	sc8548d_update_bits(sc, SC8548D_REG_CTRL1, SC8548D_REG_RST,
			SC8548D_REG_RST);
	atomic_set(&sc->is_shutdown, 1);
	mutex_destroy(&sc->lock);
	mutex_destroy(&sc->irq_complete);
	mutex_destroy(&sc->adc_lock);
}

static void sc8548d_charger_shutdown(struct i2c_client *client)
{
	struct sc8548d *sc = i2c_get_clientdata(client);

	if (!sc)
		return;

	/* is_shutdown 最后置位(否则自己的收尾写会被拒); 置位后再
	 * cancel, 窗口期内残留的轮询会被对账的拒访门卫拦住早退 */
	if (sc->irq_gpio >= 0)
		disable_irq(sc->irq);
	sc8548d_update_bits(sc, SC8548D_REG_CTRL1, SC8548D_CHG_EN, 0);
	sc8548d_update_bits(sc, SC8548D_REG_CTRL1, SC8548D_REG_RST,
			SC8548D_REG_RST);
	atomic_set(&sc->is_shutdown, 1);
	cancel_delayed_work_sync(&sc->poll_work);
}

/* compatible 沿用 sc854x 全集: 存量 DT(含双泵 -master/-slave 板级
 * 别名)零改动; 统一 probe 后按 sc854x,role 属性分角色 */
static const struct of_device_id sc8548d_charger_match_table[] = {
	{ .compatible = "sc,sc8548d", },
	{ .compatible = "sc,sc854x-standalone", },
	{ .compatible = "sc,sc854x-master", },
	{ .compatible = "sc,sc854x-slave", },
	{ },
};
MODULE_DEVICE_TABLE(of, sc8548d_charger_match_table);

static struct i2c_driver sc8548d_charger_driver = {
	.driver = {
		.name = "sc8548d-charger",
		.of_match_table = sc8548d_charger_match_table,
#ifdef CONFIG_PM_SLEEP
		.pm = &sc8548d_pm_ops,
#endif /* CONFIG_PM_SLEEP */
	},
	.probe = sc8548d_charger_probe,
	.remove = sc8548d_charger_remove,
	.shutdown = sc8548d_charger_shutdown,
};

module_i2c_driver(sc8548d_charger_driver);

MODULE_DESCRIPTION("Southchip SC8548D 8A switched-cap direct charger (hm framework)");
MODULE_VERSION(SC8548D_DRV_VERSION);
MODULE_LICENSE("GPL");
MODULE_AUTHOR("ranxuefeng2022");

/*
 * ============================================================================
 * 设备树参考(单泵 / 双泵并联)
 * ============================================================================
 * 单泵(缺省):
 *	i2c@xxxx {
 *		sc8548d@6a {
 *			compatible = "sc,sc8548d";	// 或 "sc,sc854x-standalone"
 *			reg = <0x6a>;
 *			sc854x,irq-gpio = <&tlmm 42 0>;
 *			// 输入侧阈值每模式一组: CP_MODE 写入时自动重配
 *			sc854x,bus-ovp-threshold = <12350>;	// 2:1 档
 *			sc854x,bus-ocp-threshold = <5700>;
 *			sc854x,bypass-bus-ovp-threshold = <5000>;	// 1:1 实际
 *			sc854x,bypass-bus-ocp-threshold = <3300>;	// 1:1 档
 *			sc854x,cp-eff-pct = <97>;	// 2:1 折算效率(fchg 消费)
 *			// psy 名缺省 "fc_main_psy", fchg 算法缺省即找它
 *		};
 *	};
 *
 * 双泵并联(master + slave, 同一驱动两实例):
 *	i2c@xxxx {
 *		sc8548d@6a {				// 主泵
 *			compatible = "sc,sc854x-master";
 *			reg = <0x6a>;			// 两颗各占一个 i2c 地址
 *			sc854x,irq-gpio = <&tlmm 42 0>;
 *			sc854x,role = <1>;		// MASTER
 *			// psy 名缺省 "fc_main_psy"(fchg 的会话锚)
 *		};
 *		sc8548d@6b {				// 从泵
 *			compatible = "sc,sc854x-slave";
 *			reg = <0x6b>;
 *			sc854x,irq-gpio = <&tlmm 43 0>;
 *			sc854x,role = <2>;		// SLAVE: 驱动 init 自动禁
 *						// 自己的 VBUS 窗口判窗
 *			sc854x,charger_name = "fc_slave_psy";
 *						// 从泵必须显式命名(防与
 *						// 主泵重名注册失败)
 *		};
 *	};
 *	fchg 算法节点侧接线(从泵可达 + 迟滞加减泵阈值):
 *	fchg_algo {
 *		compatible = "hm,fchg-algo";
 *		hm,fchg-cp2-psy-name = "fc_slave_psy";	// 缺省无此属性=单泵
 *		hm,fchg-pump-add-ibus-ma = <...>;	// 实测 IBUS 达到开从泵
 *		hm,fchg-pump-shed-ibus-ma = <...>;	// 低于关从泵(带迟滞)
 *		hm,fchg-pump-imbal-ibus-ma = <...>;	// 主从电流差超此值 abort
 *	};
 *
 * 双泵行为契约(算法决策核已实现, 此处摘要):
 *   - 主先开: PUMP_EN 只使能主泵, 从泵按实测 IBUS 迟滞加/减
 *     (fchg_slave_add_shed);
 *   - 变比同步: 开泵前主/从两颗的 CP_MODE 由 fchg 胶水同步配置
 *     (见 hm_fchg_psy.c 的 FCHG_IO_CP_MODE);
 *   - 从泵故障走降级(shed+ban/热冷却), 不中止会话; 主泵故障走
 *     abort(fchg_slave_fault_ok 注释);
 *   - 双泵失衡(主从输入电流差持续超阈)整会话 abort;
 *   - 未确认从泵起振期间, 电池电流目标封到单泵容量
 *     (ichg_max/2, 见 hm_fchg_pick_ichg);
 *   - 1:1 直通会话从泵整体不参与(电流被 bypass 封顶, 单泵路径
 *     额定内), 模式切换时先收从泵;
 *   - 退出顺序与开泵对称: 先减从泵再停主泵(st_exit_stop)。
 */
