// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2026 ranxuefeng2022
 */
/*
 * hm_charger_meas.c - 输入侧测量源封装(四族)
 *
 * 从 hm_charger.c 按域拆出(见 hm_charger.h 的四编译单元说明)。
 * 框架对外的四个测量口径各是一个"换数据源只改函数体"的封装:
 *   vbus     - VOLTAGE_NOW: 主充 ADC(缺省) / PMIC auxadc VCDT(DT 选)
 *   tboard   - TBOARD_DC: 主充结温 + EMA 低通(模拟板子热容)
 *   头端 vbus - ADAPTER_VBUS_MV: 平台胶水 PPS Status / 回退设备侧
 *   ibus     - CURRENT_NOW: 按电流路径选源(PPS 自报 > 泵 ADC > 主充 ADC)
 * 有独立板温 NTC / 换 FG / 无 PD 平台层的项目改对应函数体即可,
 * usb psy 出口与引擎感知不受影响。
 */
#include <linux/err.h>
#include <linux/kernel.h>

#define HM_LOG_TAG "HMCHG_USB:"

#include "hm_log.h"
#include "hm_charger.h"

/* tboard(数据源=主充 IC 结温)读数低通: 负载阶跃 1 拍内结温窜
 * 10~20°C(实测 QC 9V/3.4A 普充 ~5°C/A), 逐拍直进 cms 温区阶梯会把
 * ichg 打成 6000↔600mA 乒乓(2026-11 QC 复现)。EMA 模拟板子热容,
 * 引擎 1Hz 拍下 τ≈8s; 阶跃响应慢但单调, 持续升温不漏。
 * CHG_TBOARD_HARD_DC 以上(真过热/异常)瞬时值直通, 不等滤波 */
#define CHG_TBOARD_FLT_SHIFT	3	/* EMA α = 1/8 */
#define CHG_TBOARD_HARD_DC	600	/* 0.1°C, 结温硬保护直通门 */
#define CHG_TBOARD_DFLT_DC	250	/* 0.1°C, 读不到时的缺省(25°C) */

/*
 * 主充测量值的 pull-through 入口: 快物理量现读主充 psy, ADC 读透
 * 缓存只在主充一份(见其驱动 sc89602d_adc_read), 本模块不留第二层
 * 缓存. 主充未就绪/读失败回错误, 调用方优雅降级.
 */
static int chg_pull_primary_adc(struct chg_chip *chip,
		enum hm_power_supply_property psp, int *ma_mv)
{
	if (hm_psy_get_by_name(&chip->primary_chg_psy,
			HM_PSY_PRIMARY_CHG))
		return -ENODEV;

	return hm_psy_read_int(chip->primary_chg_psy, (int)psp, ma_mv);
}

/* ---- PMIC auxadc(VCDT) VBUS 源封装: 换比例只改 DT ----
 * 通道经 DT io-channels/io-channel-names("pmic_vbus")获取(MTK 原生
 * charger 同款机制, 见 mtk_charger_intf get_pmic_vbus); 板上 VBUS
 * 经 R1:R2 分压后进 VCDT, 读数 x (R1+R2)/R2 折回真实 VBUS, 分压缺省
 * 330k:39k(与 MTK 原实现的硬编码一致), 出口统一 mV。
 *
 * processed 单位两种语义并存: 通用 IIO 约定是 µV, 但本树 MTK 的
 * 参考实现按 mV 处理(mtk_charger_intf.c:298 折完分压不再 /1000,
 * 且与 charger_dev_get_vbus()/1000 同分支返回; mtk_chg_det.c:110
 * 及其消费者 mtk_pd_hal/mtk_pe_hal 也按 mV)。VCDT 引脚电压量程
 * 0~1.3V, 折回 VBUS 后两种语义相差 1000 倍且不可能同时落在真实
 * 量程(本平台 <=12V)里, 故先按 mV 折算, 结果超过 25V 才判为 µV
 * 语义再 /1000——两边都能算对, 不依赖平台预定。
 * 上机首读仍要 sanity check: 5V 适配器应得 ~5000; 不符查分压比
 * 与 VCDT 通道接法, 不要去调换算因子。
 * auxadc 晚于本驱动 probe 时惰性重取(devm 管理, 失败不重泄) */
static int chg_get_vbus_auxadc_mv(struct chg_chip *chip, int *vbus_mv)
{
	int mv, raw;

	if (IS_ERR_OR_NULL(chip->vbus_chan)) {
		chip->vbus_chan = devm_iio_channel_get(chip->dev,
				"pmic_vbus");
		if (IS_ERR(chip->vbus_chan)) {
			chip->vbus_chan = NULL;
			return -ENODATA;
		}
	}

	if (iio_read_channel_processed(chip->vbus_chan, &raw))
		return -ENODATA;

	/* 分压折算, 先按 processed=mV 语义(顺序防溢出: 引脚电压
	 * <=1.3V 时 mV 语义中间量 <5000, µV 语义 <5e8) */
	mv = raw * (chip->vbus_div_r1 + chip->vbus_div_r2)
			/ chip->vbus_div_r2;
	if (mv > 25000)		/* 真实 VBUS 不可能这么高: µV 语义, 折回 */
		mv /= 1000;
	*vbus_mv = mv;
	return 0;
}

/* ---- 输入侧 VBUS 源封装: 换数据源只改这几个函数体 ----
 * 源经 DT vbus-source 选择(缺省 primary, 即原行为: 主充 ADC 读透
 * 缓存); auxadc 源独立于充电 IC(HIZ/芯片异常仍可读), 不可达自动
 * 回退 primary。psy 出口(VOLTAGE_NOW)与引擎感知不受影响 */
int chg_get_vbus_mv(struct chg_chip *chip, int *vbus_mv)
{
	if (chip->vbus_src == CHG_VBUS_AUXADC &&
			!chg_get_vbus_auxadc_mv(chip, vbus_mv))
		return 0;

	return chg_pull_primary_adc(chip,
			HM_POWER_SUPPLY_PROP_VBUS_MV, vbus_mv);
}

/* ---- 主板温度源封装: 换数据源只改这个函数体 ----
 * 当前来源(与 MTK 原生框架同源): 主充 IC 结温——mtk_charger 的
 * mtk_chg_get_tchg 即用 charger_dev_get_temperature 读充电 IC
 * 温度作温控输入(平台无独立板温 NTC); 经主充 psy TDIE_DC 读透
 * (ADC 读透缓存, 0.1°C)。有独立板温 NTC 的项目改这里
 * (thermal_zone_get_temp/auxadc)。
 * 读失败(fchg 直充期间主充 HIZ, ADC 读被拒/未就绪): 按
 * CHG_TBOARD_DFLT_DC(25°C 常温)上报并回 0——不把陈旧热值喂给
 * 温区表卡死限流; 代价是该窗口内 tboard 维无效, 泵/主充各自的
 * 过热保护仍在驱动层兜底。
 *
 * 结温≠板温: 负载阶跃 1 拍内结温可窜 10~20°C(~5°C/A), 而板温
 * 是 10s~分钟级慢变量。cms 温区阶梯按板温设计, 结温直进会把
 * 限流打成乒乓(ichg 6000↔600mA @1Hz, 电流/电压跟着每秒大幅
 * 摆)。故此处对策略层输出 EMA 低通(τ≈8s, 模拟板子热容): 阶跃
 * 被抹平, 持续单调升温照样跟(只迟钝不漏)。真过热(结温 ≥
 * CHG_TBOARD_HARD_DC)瞬时直通, 不等滤波 */
int chg_get_tboard_dc(struct chg_chip *chip, int *tboard_dc)
{
	int raw = CHG_TBOARD_DFLT_DC;
	int ret;

	if (!tboard_dc)
		return -EINVAL;

	ret = chg_pull_primary_adc(chip, HM_POWER_SUPPLY_PROP_TDIE_DC, &raw);
	if (!ret) {
		if (raw >= CHG_TBOARD_HARD_DC) {
			/* 真过热: 滤波器跳到实测值, 不等收敛 */
			chip->tboard_flt_init = true;
			chip->tboard_flt_dc = raw;
		} else if (!chip->tboard_flt_init) {
			chip->tboard_flt_init = true;
			chip->tboard_flt_dc = raw;
		} else {
			chip->tboard_flt_dc += (raw - chip->tboard_flt_dc)
					>> CHG_TBOARD_FLT_SHIFT;
		}
		*tboard_dc = chip->tboard_flt_dc;
	} else {
		/* 读失败(主充未就绪/直充 HIZ 期间 ADC 被拒): 上报 25°C
		 * 常温缺省——此前缺省覆盖写在 if 外, 滤波结果被无条件
		 * 冲掉, TBOARD_DC 恒 250, 温区表/直充硬门整体失明(温控
		 * 洞, 已修); 引擎②感知读到的是该缺省, 保持旧值语义由
		 * hm_psy_read_int 的"失败不动 out"承担 */
		*tboard_dc = CHG_TBOARD_DFLT_DC;
	}

	/* 观测口: 原始值 vs 滤波值(引擎每拍一次; 上机核对 EMA 标定
	 * 后降级/关动态调试, 见函数头注释的 bring-up 说明) */
	hm_dbg("tboard_dc: raw=%d flt=%d ret=%d\n",
			raw, chip->tboard_flt_dc, ret);

	return 0;
}

/* ---- 充电头端电压源封装: 换数据源只改这个函数体 ----
 * 当前来源: 平台胶水 psy "hm_tcpc" 的 ADAPTER_VBUS_MV GET
 * (hm_mtk_tcpc 实时查 PPS Status, 一条 PD 消息; 未在 PPS 回 0,
 * 查询瞬态失败回错误)。
 * 无 PD 平台层的项目改这里即可, usb psy 出口与引擎感知不受影响 */
int chg_get_adapter_vbus_mv(struct chg_chip *chip, int *adapter_mv)
{
	int v, rc;

	rc = hm_psy_get_by_name(&chip->hm_tcpc_psy, HM_PSY_TCPC);
	if (!rc)
		rc = hm_psy_read_int(chip->hm_tcpc_psy,
				HM_POWER_SUPPLY_PROP_ADAPTER_VBUS_MV, &v);

	/* PPS 期间取头端实测(PPS Status 消息); 非 PPS(5V/QC)返回 0
	 * 或查询失败——回退设备侧 vbus 作参考(线损差 ~100-200mV,
	 * 对齐 MTK get_vbus 的单一口径: 不区分头端/设备端) */
	if (!rc && v > 0) {
		*adapter_mv = v;
		return 0;
	}

	return chg_get_vbus_mv(chip, adapter_mv);
}

/* ---- 输入电流源封装(框架对外唯一 ibus 口径): 换数据源只改函数体 ----
 * 按电流实际路径选源: 直充中(泵开关工作)电流全走 VBUS→泵→电池,
 * 主充被旁路, 其 IBUS ADC 只测到自身(≈0)不可用, 必须读泵;
 * 普充电流走主充, 泵不工作读它无意义。PD 合同值(contract_ma)是
 * 协商上限非测量; 唯一实测的 PD 侧数据是 PPS Status 的 output_ma,
 * 适配器不报(0xFF/NOTSUPP)时回 0 落回泵/主充 ADC。
 * usb psy 的 CURRENT_NOW(引擎 ctx.ibus_ma)即走此封装。
 * 无泵项目/泵未工作自然回落主充, 出口不受影响。
 * 双泵板: PPS 自报(首选源)是适配器总输出, 天然即两泵之和;
 * 落到泵 ADC 时两颗并联各自只测自己那份, 逐泵求和(从泵尽力而为,
 * 读失败/未配 cp2 按单泵报主泵——与 fchg 胶水喂决策核的聚合
 * 口径一致)。已知不覆盖: 主充与泵同时取电的过渡态 */
int chg_get_adapter_ibus_ma(struct chg_chip *chip, int *adapter_ma)
{
	int rc, suspend;
	int v, v2;

	/* PPS 直充优先: PPS Status 的 output_ma 是适配器自报输出电流
	 * (与 MTK pd_get_output 同源), 不依赖泵 ADC——泵 IBUS 通道失效
	 * (读恒 0)时这是唯一真实口径。非 PPS/不报电流回 0 落回下面 */
	if (!hm_psy_get_by_name(&chip->hm_tcpc_psy, HM_PSY_TCPC) &&
			!hm_psy_read_int(chip->hm_tcpc_psy,
				HM_POWER_SUPPLY_PROP_ADAPTER_IBUS_MA, &v) &&
			v > 0) {
		*adapter_ma = v;
		return 0;
	}

	if (!hm_psy_get_by_name(&chip->fc_main_psy, HM_PSY_CP_MAIN)) {
		rc = hm_psy_read_int(chip->fc_main_psy,
				HM_POWER_SUPPLY_PROP_CP_SWITCHING, &v);
		if (!rc && v) {
			/* 泵在直充(但 PPS Status 不可达): 适配器输出
			 * 电流 ≈ 泵输入电流, 泵 ADC 兜底 */
			rc = hm_psy_read_int(chip->fc_main_psy,
					HM_POWER_SUPPLY_PROP_IBUS_MA, &v);
			if (rc)
				return rc;	/* 不回落: 泵在供数, 主充是错源 */
			/* 双泵求和: 从泵并联在同一 VBUS, 各测自己那份 */
			if (chip->cp2_psy_name &&
					!hm_psy_get_by_name(
						&chip->fc_slave_psy,
						chip->cp2_psy_name) &&
					!hm_psy_read_int(chip->fc_slave_psy,
						HM_POWER_SUPPLY_PROP_IBUS_MA,
						&v2) &&
					v2 > 0)
				v += v2;
			*adapter_ma = v;
			return 0;
		}
		if (rc) {
			/* 泵状态读不到时不能盲信主充: 直充中主充处于
			 * HIZ, 其 IBUS ADC 读到的隔离侧≈0, 换算失败还会
			 * 吐出挂起前的旧快照——都是错源。主充自己报的
			 * 挂起状态能判定这一点; 主充未挂起(普充/泵空闲)
			 * 才继续往下走 */
			if (!chg_pull_primary_adc(chip,
					HM_POWER_SUPPLY_PROP_INPUT_SUSPEND,
					&suspend) && suspend)
				return -ENODATA;
		}
	}

	return chg_pull_primary_adc(chip,
			HM_POWER_SUPPLY_PROP_IBUS_MA, adapter_ma);
}
