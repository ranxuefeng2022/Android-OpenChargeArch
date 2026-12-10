// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2026 ranxuefeng2022
 */
/*
 * hm_battery - hm 框架的电池侧 psy
 *
 * 约定: 内部单位 mV/mA, psy 边界 x1000; 温度两侧都是 0.1 摄氏度
 * (ABI 单位), 不换算.
 */
#include <linux/device.h>
#include <linux/err.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/workqueue.h>

#define HM_LOG_TAG "HMCHG_BATT:"

#include "hm_log.h"
#include "hm_event.h"
#include "hm_psy.h"

#define BAT_POLL_INTERVAL_DFLT_MS	1000
#define BAT_POLL_INTERVAL_MIN_MS		500

/* PD 硬重谈的电池状态保持窗(见 bat_evt_notify/bat_status_hold):
 * 硬复位后适配器撤 VBUS ~1.3s + PD 重协商 + 快充算法故障退出/
 * 主充恢复, 全程 ~2-5s 电池侧无充电路径——主充(HIZ/输入丢失)与
 * 电流对账(fixup, ibat≈0 不满足上调)都会如实报 NOT_CHARGING,
 * 表现为充电图标掉落; 低电下还会误解锁关机条件(status!=CHARGING)。
 * 5000ms 覆盖上述窗口后自然过期, 主充恢复充电后升向照常放行 */
#define HM_BATT_HRESET_HOLD_MS		5000

/* FG/电池算法数据源 psy 名: MTK 原生 battery manager 让出 "battery"
 * 名后保留(改名 mtk_battery), FG 电量/循环/学习容量仍由它算;
 * 换独立 FG/自研算法的项目改 bat_read_fg 封装即可 */

/* 电池侧电压/电流/温度数据源(DT vbat-source/ibat-source/tbat-source 选择):
 *   FG      - MTK 电池算法 psy("mtk_battery"): VBAT 走 PMIC auxadc
 *             BATADC(电池连接器侧、efuse 校准、128 次平均, 最接近
 *             电芯); 检流电阻在电池端, 含电荷泵等全部充放电路径
 *             (cms 阻抗补偿要求的总口径); 温度与 SOC/JEITA 算法
 *             同口径(NTC+IR 补偿+profile 表)
 *   PRIMARY - 主充 ADC: VBAT 为充电器 BAT 脚实测(8bit/24mV LSB,
 *             充电电流在路径电阻上的压降会算进去); 电流仅主充路径,
 *             温度为主充 TSBAT NTC
 * 缺省 FG; 选 FG 但 psy 不可达/读数越界时自动回退 PRIMARY */
enum bat_meas_src {
	BAT_MEAS_FG,
	BAT_MEAS_PRIMARY,
};

/* 供电关系级联(battery -> mtk_battery): 本 psy 的变化沿(SOC/STATUS/
 * 满充等 refresh 判定"有变"时)传给 MTK 电池算法栈, 其
 * external_power_changed 唤醒 daemon 重估——插拔沿另有 usb psy 的
 * supplied_to 直达(见 hm_charger.c), 两路互补不重复触发;
 * HM_PSY_FG 定义在 hm_psy.h(框架公共契约) */
static char *bat_supplied_to[] = {
	HM_PSY_FG,
};

/* FG 电压合理窗口(mV): 越界视为 psy 未就绪/gauge 关闭的占位值,
 * 回退主充 ADC(单电芯 0~5V; 取 2.5~5.0V 覆盖放电下限到满充) */
#define BAT_VBAT_MIN_MV			2500
#define BAT_VBAT_MAX_MV			5000

/* capacity_level 阈值 (%) */
#define BAT_CAP_CRITICAL		5
#define BAT_CAP_LOW			20
#define BAT_CAP_HIGH			95

/* STATUS 电流对账阈值(见 bat_status_fixup): 主充芯片状态与电池
 * 实测电流矛盾时, 以电流(物理事实)为准修正上报 */
#define BAT_ST_IBAT_CHG_MA	200	/* 主充报 NOT_CHARGING 但 ibat ≥ 此值:
					 * 电流走了电荷泵(直充, 主充 HIZ),
					 * 上调 CHARGING */
#define BAT_ST_IBAT_IDLE_MA	30	/* 主充报 CHARGING 但 ibat ≤ 此值连续
					 * BAT_ST_IDLE_CYCLES 个周期: 弱适配
					 * 器/故障空转, 降报 NOT_CHARGING */
#define BAT_ST_IDLE_CYCLES	60	/* 空转确认周期数(缺省 1s 轮询=60s) */

/* 电池回路总阻抗(DCIR + 板级走线)标定值: 本 psy 是唯一口径,
 * cms 的电芯电压补偿与 fchg 的 IR 前馈都经 BATT_R_MOHM 取;
 * 缺省 50mΩ 是占位值, 量产按双电流法标定后写 DT hm,batt-r-mohm
 * 或经 BATT_R_MOHM SET 在线更新 */
#define BAT_R_DFLT_MOHM		50
#define BAT_R_MIN_MOHM		20
#define BAT_R_MAX_MOHM		200

struct bat_chip {
	struct device		*dev;

	/* 无锁论证(此处原有一把 mutex_init 后从未使用的锁, 删除——
	 * 悬置的锁比没有锁更误导, 看似有保护实则没有):
	 *   - 刷新链(refresh_work)由 workqueue 单实例串行, 自重排 +
	 *     external_power_changed 的 mod 都不会并发第二个实例;
	 *   - 跨上下文写入口(引擎的 FULL_LATCH/SCREEN_ON、用户态的
	 *     CHARGE_CONTROL_LIMIT/BATT_R_MOHM)与刷新链共享的字段均为
	 *     单字 bool/int, 对齐单字读写无撕裂;
	 *   - 最坏交错是标志晚一拍并入刷新链(或 get_prop 直读到上拍
	 *     值), 1s 轮询自愈——按拍收敛的 psy 语义本就不承诺跨字段
	 *     原子快照(要原子读多字段是消费方引擎冻结 ctx 的职责) */

	struct delayed_work	refresh_work;
	int			poll_interval_ms;

	bool			present;
	int			vbat_mv;
	int			ibat_ma;	/* 带符号: + 充电, - 放电 */
	int			iavg_ma;	/* 平均电流(FG IAVG 硬件均值), 同符号约定 */
	int			temp_tenth;	/* 0.1 摄氏度 */
	enum bat_meas_src	vbat_src;	/* 电压源(DT), 缺省 FG */
	enum bat_meas_src	ibat_src;	/* 电流源(DT), 缺省 FG */
	enum bat_meas_src	tbat_src;	/* 温度源(DT), 缺省 FG */
	int			status;
	int			ui_soc;
	int			soc;		/* 原始电量: 暂由 bat_refresh 与 ui_soc 同值
				 * 填充(二次算法尚未开发); 算法模块就绪后经
				 * SOC 推入独立值 */
	bool			fg_valid;	/* FG 首次给出合法 CAPACITY 前为 false: 期间
			 * CAPACITY/RAW_SOC 报 -1、CAPACITY_LEVEL 报
			 * UNKNOWN(占位 50 不许出财报), 见 bat_get_ui_soc
			 * 置位处 */
	int			st_idle_cycles;	/* "CHARGING 但零电流"连续周期数(bat_status_fixup) */
	bool			full_latch;	/* 软件满充锁存(引擎普充截止时经 FULL_LATCH 写
				 * 1): 刷新链最末覆盖 status 为 FULL */
	bool			screen_on;	/* 屏幕亮/灭(经 SCREEN_ON 写入, 显示 glue/HAL
				 * 推入; 缺省 true 亮屏保守, 见 hm_psy.h 注释) */
	int			chg_limit_soc;	/* 电量上限(电池保护)百分比, 0=未启用: 存储
				 * 归本 psy(标准属性 CHARGE_CONTROL_LIMIT,
				 * sysfs 可写); 判决与执行在引擎——与普充截止
				 * 同款(chg_disable 投票 + FULL_LATCH), 见
				 * hm_chg_engine normal_chg_term */

	/* 瞬态状态保持窗(见 bat_status_hold): 截止时刻前 STATUS 不从
	 * CHARGING/FULL 降出; 当前开窗者只有 HRESET 事件(bat_evt_notify),
	 * 未来直充进出/协议切轨等瞬态在此扩展 */
	unsigned long		status_hold_until;
	struct notifier_block	nb;	/* 事件总线订阅(HRESET 开窗) */
	int			charge_full_mah;
	int			charge_full_design_mah;
	int			series_cells;	/* 串联电芯数(DT, 1=单电芯 2=串联双电芯):
						 * 静态方案属性, 不参与刷新链; 经 psy
						 * SERIES_CELLS 给引擎透传到快充
						 * 算法(端子电压语义随它变) */
	int			cycle_count;
	int			bat_id;
	int			technology;
	int			soh;			/* 健康度 %: FCC(学习)/设计容量 */
	int			batt_r_ptim;	/* 电池内阻 PTIM 实测原值(mtk_battery 提供,
				 * 单位待核定, 读失败保持旧值) */
	int			batt_r_mohm;	/* 电池回路总阻抗标定值, mΩ(DT/SET 更新;
				 * cms 电压补偿与 fchg 前馈共用) */

	/* 最近发布的快照, 变化检测用 */
	int			rep_status;
	int			rep_ui_soc;
	int			rep_temp_tenth;

	struct power_supply	*bat_psy;
	struct power_supply	*usb_psy;
	struct power_supply	*primary_psy;
	struct power_supply	*fg_psy;	/* FG/电池算法 psy(HM_PSY_FG),
					 * 惰性句柄 */
	struct power_supply	*cp_psy;	/* 泵 psy(HM_PSY_CP_MAIN),
					 * 惰性句柄; 观测口(读泵侧量走
					 * bat_read_cp, 非电池数据源) */

};

static int bat_capacity_level(int soc)
{
	if (soc >= 100)
		return POWER_SUPPLY_CAPACITY_LEVEL_FULL;
	if (soc >= BAT_CAP_HIGH)
		return POWER_SUPPLY_CAPACITY_LEVEL_HIGH;
	if (soc >= BAT_CAP_LOW)
		return POWER_SUPPLY_CAPACITY_LEVEL_NORMAL;
	if (soc >= BAT_CAP_CRITICAL)
		return POWER_SUPPLY_CAPACITY_LEVEL_LOW;
	return POWER_SUPPLY_CAPACITY_LEVEL_CRITICAL;
}

/* 主充 psy 直读: 与下方 bat_read_fg 同构——惰性解析 + 公共封装提取
 * + 错误统一归 -ENODATA(调用方只判成败并保持旧值), 细粒度 errno
 * 不外透。两源封装刻意保持同形, 换源/对读时一眼可比 */
static int bat_read_primary(struct bat_chip *chip,
		enum hm_power_supply_property psp, int *out)
{
	if (hm_psy_get_by_name(&chip->primary_psy, HM_PSY_PRIMARY_CHG))
		return -ENODATA;

	return hm_psy_read_int(chip->primary_psy, (int)psp, out) ? -ENODATA : 0;
}

/* ---- FG/电池算法数据源封装: 换 FG 只改这几个函数体 ----
 * 只引"电池算法量"(电量/循环/学习容量): 这些由 FG 硬件+MTK 电池
 * 算法算出, 与充电框架归属无关, 换了照样有效。状态类(STATUS/
 * 满充/在位)不引——MTK 侧的充电视图已不真实(充电被本框架接管),
 * 那些以主充为准。FG 不可达: 回退上次值/占位值, 出口不受影响 */
static int bat_read_fg(struct bat_chip *chip,
		enum power_supply_property psp, int *out)
{
	if (hm_psy_get_by_name(&chip->fg_psy, HM_PSY_FG))
		return -ENODATA;

	/* 同 bat_read_primary: 提取走公共封装, 错误统一归 -ENODATA */
	return hm_psy_read_int(chip->fg_psy, (int)psp, out) ? -ENODATA : 0;
}

/* 泵 psy 直读: 观测口, 不是电池数据源——电池量纲(vbat/ibat)的权威
 * 口径永远不走泵, 泵的控制归 fchg/hub meas; 本封装只承接"读泵侧
 * 观测量"(当前仅三路对照日志; 将来如 status fixup 引 CP_SWITCHING
 * 判直充也从这接)。与上两个读封装同形同错误货币 */
static int bat_read_cp(struct bat_chip *chip,
		enum hm_power_supply_property psp, int *out)
{
	if (hm_psy_get_by_name(&chip->cp_psy, HM_PSY_CP_MAIN))
		return -ENODATA;

	return hm_psy_read_int(chip->cp_psy, (int)psp, out) ? -ENODATA : 0;
}

/* 电池电压: FG 源(PMIC BATADC -> MTK 电池算法 psy, 电池连接器侧、
 * efuse 校准, 最接近电芯)优先, psy ABI uV -> mV; 读数越界(psy 未
 * 就绪/gauge 关闭的占位值)回退主充 ADC。主充 VBAT ADC 在 HIZ 下
 * 仍可用(数据手册: VBUS 或 VBAT 任一有效即可转换), 直充期间不会
 * 失效, 只是测量点在充电器 BAT 脚。都不可达保持上次值 */
static int bat_get_vbat(struct bat_chip *chip)
{
	int v;

	if (chip->vbat_src == BAT_MEAS_FG &&
			!bat_read_fg(chip, POWER_SUPPLY_PROP_VOLTAGE_NOW, &v)) {
		v /= 1000;	/* psy ABI µV -> mV */
		if (v >= BAT_VBAT_MIN_MV && v <= BAT_VBAT_MAX_MV)
			return v;
	}

	if (!bat_read_primary(chip, HM_POWER_SUPPLY_PROP_VBAT_MV, &v))
		return v;
	return chip->vbat_mv;		/* 都不可达: 保持上次值 */
}

/* 电池瞬时电流: FG 源(MTK gauge 检流电阻瞬时值, psy ABI uA -> mA)
 * 优先——检流电阻在电池端, 含电荷泵等全部充放电路径(cms 阻抗补偿
 * 要求的总口径, 直充时主充 IBAT 只测自身路径不可用); 回退主充
 * IBAT ADC(仅主充路径), 再回退缓存 */
static int bat_get_ibat(struct bat_chip *chip)
{
	int v;

	if (chip->ibat_src == BAT_MEAS_FG &&
			!bat_read_fg(chip, POWER_SUPPLY_PROP_CURRENT_NOW, &v))
		return v / 1000;

	if (!bat_read_primary(chip, HM_POWER_SUPPLY_PROP_IBAT_MA, &v))
		return v;
	return chip->ibat_ma;
}

/* 电池平均电流(FG 专有): MTK gauge 的 IAVG 硬件均值(psy ABI uA ->
 * mA), 放滤波后口径; 主充无此测量, FG 不可达保持上次值 */
static int bat_get_iavg(struct bat_chip *chip)
{
	int v;

	if (!bat_read_fg(chip, POWER_SUPPLY_PROP_CURRENT_AVG, &v))
		return v / 1000;
	return chip->iavg_ma;
}

/* 电池温度: FG 源(MTK 算法侧 NTC: IIO 采样 + 电流 IR 补偿 +
 * profile 表换算, 与 SOC/JEITA 算法同口径, 0.1°C 直传)优先;
 * 回退主充 TSBAT NTC(TSBAT_TEMP_DC, 换算表在主充驱动) */
static int bat_get_tbat(struct bat_chip *chip)
{
	int v;

	if (chip->tbat_src == BAT_MEAS_FG &&
			!bat_read_fg(chip, POWER_SUPPLY_PROP_TEMP, &v))
		return v;

	if (!bat_read_primary(chip, HM_POWER_SUPPLY_PROP_TSBAT_TEMP_DC, &v))
		return v;
	return chip->temp_tenth;
}

static int bat_get_chg_status(struct bat_chip *chip)
{
	int v;

	if (!bat_read_primary(chip, HM_POWER_SUPPLY_PROP_CHG_STATUS, &v))
		return v;
	return chip->status;
}

/* ---- STATUS 电流对账: 主充芯片状态与电池实测电流矛盾时修正 ----
 * 主充 CHG_STAT 只看得到自己的 buck 路径, 两个方向的谎都在这修:
 *   1. 直充(PPS+电荷泵)期间主充被挂起(HIZ), CHG_STAT=未充电, 而
 *      电池实际经泵大电流进电——不修的话低电下 Android 会"边大
 *      电流充电边判非充电"触发关机, 整个直充会话 UI 也显示未充;
 *   2. 弱适配器/输入环折返: 芯片状态机停在充电态但实际零电流,
 *      Android 的关机条件(status != CHARGING)永远不满足, 电池被
 *      拖到深放——按电流事实降报 NOT_CHARGING。
 * ibat 是 FG 总口径(检流电阻在电池端, 含泵路径), 唯一的物理事实
 * 来源; FG 失联时 ibat 冻结在旧值, 修正方向可能错, 但 FG 失联本身
 * 已是终端故障(引擎低电硬底看护另有防线)。只在状态变化时打日志 */
static void bat_status_fixup(struct bat_chip *chip)
{
	int st = chip->status;

	if (st == POWER_SUPPLY_STATUS_NOT_CHARGING &&
			chip->ibat_ma >= BAT_ST_IBAT_CHG_MA) {
		st = POWER_SUPPLY_STATUS_CHARGING;	/* 头注 1 */
		chip->st_idle_cycles = 0;
	} else if (st == POWER_SUPPLY_STATUS_CHARGING &&
			chip->ibat_ma <= BAT_ST_IBAT_IDLE_MA &&
			++chip->st_idle_cycles >= BAT_ST_IDLE_CYCLES) {
		st = POWER_SUPPLY_STATUS_NOT_CHARGING;	/* 头注 2 */
		chip->st_idle_cycles = 0;
	} else if (chip->ibat_ma > BAT_ST_IBAT_IDLE_MA) {
		/* 有实际电流(充电/放电): 清零空转计数, 状态不动 */
		chip->st_idle_cycles = 0;
		return;
	} else {
		/* CHARGING+零电流但计数未满: 保持计数, 状态不动 */
		return;
	}

	hm_info("status fixup: %d -> %d (ibat=%dmA)\n",
			chip->status, st, chip->ibat_ma);
	chip->status = st;
}

/* ---- 瞬态状态保持窗(开窗者见 status_hold_until 字段注释) ----
 * 开窗: 只延长不缩短 */
static void bat_status_hold_open(struct bat_chip *chip, unsigned int ms)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(ms);

	if (time_after(deadline, chip->status_hold_until))
		chip->status_hold_until = deadline;
}

/* 应用: 窗内把 CHARGING/FULL 的降向钳在上一拍已发布值(rep_status)
 * 上。升向(NOT_CHARGING→CHARGING、→FULL)与 DISCHARGING(OTG/真
 * 拔线的放电事实)不遮蔽——保持窗只掩护"已知瞬态", 不制造谎报 */
static void bat_status_hold(struct bat_chip *chip)
{
	if (time_before(jiffies, chip->status_hold_until) &&
			(chip->rep_status == POWER_SUPPLY_STATUS_CHARGING ||
			 chip->rep_status == POWER_SUPPLY_STATUS_FULL) &&
			(chip->status == POWER_SUPPLY_STATUS_NOT_CHARGING ||
			 chip->status == POWER_SUPPLY_STATUS_UNKNOWN)) {
		hm_info("status hold: %d kept over %d (%ums left)\n",
				chip->rep_status, chip->status,
				jiffies_to_msecs(chip->status_hold_until -
					jiffies));
		chip->status = chip->rep_status;
	}

	/* 软件满充锁存(引擎普充截止时写): 覆盖链的最后一环, 优先级
	 * 最高——CE 已被投票关闭, 芯片只会报 NOT_CHARGING, 不覆盖的
	 * 话用户态看到"插着却不充"而非满电 */
	if (chip->full_latch)
		chip->status = POWER_SUPPLY_STATUS_FULL;

}

/* 满充容量: FG 学得的实容量(FCC, psy ABI uAh); 未学得/FG 不可达
 * 回退设计容量(DT, 缺省 5000mAh)占位 */
static int bat_get_chg_full(struct bat_chip *chip)
{
	int v;

	if (!bat_read_fg(chip, POWER_SUPPLY_PROP_CHARGE_FULL, &v) &&
			v > 0)
		return v / 1000;		/* uAh -> mAh */
	return chip->charge_full_design_mah;
}

/* UI 电量: 电池算法(mtk_battery daemon)算出的显示电量;
 * FG 不可达保持上次值(初值 50)。
 * 注意 MTK 侧 CAPACITY 在算法初始化前是 -1(battery_update() 只在
 * init_flag==1 后才用 ui_soc 填 bat_capacity), 这不是有效电量,
 * 按越界处理, 不要把负值透给上层 UI */
static int bat_get_ui_soc(struct bat_chip *chip)
{
	int v;

	if (!bat_read_fg(chip, POWER_SUPPLY_PROP_CAPACITY, &v)) {
		if (v >= 0 && v <= 100) {
			chip->fg_valid = true;	/* 首个合法值后
						 * CAPACITY_LEVEL 才分类 */
			return v;
		}
		hm_dbg("fg ui_soc out of range: %d, keep %d\n",
				v, chip->ui_soc);
	}
	return chip->ui_soc;
}

/* 循环次数: FG 加权循环数(mtk_battery: sum(cycle*qmax)/sum(qmax));
 * FG 不可达保持上次值(初值 0) */
static int bat_get_cycle_count(struct bat_chip *chip)
{
	int v;

	if (!bat_read_fg(chip, POWER_SUPPLY_PROP_CYCLE_COUNT, &v))
		return v;
	return chip->cycle_count;
}

/* 电池内阻: PMIC PTIM 实测原值(经 mtk_battery psy, 单位待上机核定,
 * 推断 0.1mΩ); 不可达/无硬件保持上次值(初值 0) */
static int bat_get_batt_r_ptim(struct bat_chip *chip)
{
	int v;

	if (!bat_read_fg(chip,
			(enum power_supply_property)
			HM_POWER_SUPPLY_PROP_BATT_R_PTIM, &v))
		return v;
	return chip->batt_r_ptim;
}

/* 电池 ID: FG 域判定值(mtk_battery: auxadc "battery_id" 引脚电压按
 * g_battery_id_voltage[] 分档 → fg_profile 索引; 0=缺省电池/无通道);
 * 不可达保持上次值(初值 0) */
static int bat_get_bat_id(struct bat_chip *chip)
{
	int v;

	if (!bat_read_fg(chip,
			(enum power_supply_property)
			HM_POWER_SUPPLY_PROP_BAT_ID, &v))
		return v;
	return chip->bat_id;
}

/* ---- 三路 VBAT 对照(纯观测, 不参与策略): 只喂刷新链的汇总日志 ----
 * FG 连接器侧 / 主充 BAT 脚 / 泵输出侧, 读不到打 -1。FFC 大电流下
 * 三者的差值即各路走线/路径压降的直接观测。
 * 值不出本函数的调用点(不落 chip 字段): 日志专用数据不建持久
 * 状态, 免得后来者读到刷新间隙的陈旧值; 读数留在 bat_refresh 的
 * pm_stay_awake 护栏内(穿透 primary/cp psy 走 ADC, 不可外提)。
 * 预置 -1 成功才覆写, 与框架"读失败不动 out"惯例同向 */
static void bat_read_vbat_paths(struct bat_chip *chip,
		int *fg_mv, int *pri_mv, int *cp_mv)
{
	int v;

	*fg_mv = -1;
	*pri_mv = -1;
	*cp_mv = -1;

	if (!bat_read_fg(chip, POWER_SUPPLY_PROP_VOLTAGE_NOW, &v))
		*fg_mv = v / 1000;	/* psy ABI µV -> mV */
	if (!bat_read_primary(chip, HM_POWER_SUPPLY_PROP_VBAT_MV, &v))
		*pri_mv = v;
	if (!bat_read_cp(chip, HM_POWER_SUPPLY_PROP_VBAT_MV, &v))
		*cp_mv = v;
}

/*
 * 一个刷新周期: 轮询 FG, 变化才发布. 由周期 work 与
 * external_power_changed 踢驱动.
 */
static void bat_refresh(struct bat_chip *chip)
{
	bool changed;
	int fg_mv, pri_mv, cp_mv;

	pm_stay_awake(chip->dev);

	chip->vbat_mv = bat_get_vbat(chip);
	chip->ibat_ma = bat_get_ibat(chip);
	chip->iavg_ma = bat_get_iavg(chip);
	chip->temp_tenth = bat_get_tbat(chip);
	chip->status = bat_get_chg_status(chip);
	chip->charge_full_mah = bat_get_chg_full(chip);
	chip->cycle_count = bat_get_cycle_count(chip);
	chip->ui_soc = bat_get_ui_soc(chip);
	chip->soc = chip->ui_soc;	/* 暂同值: 二次算法就绪后经 SOC
					 * 写口推入独立值, 此行删除 */
	chip->bat_id = bat_get_bat_id(chip);
	chip->batt_r_ptim = bat_get_batt_r_ptim(chip);
	bat_status_fixup(chip);
	bat_status_hold(chip);

	/* SOH: 学习容量(FCC)/设计容量——老化主指标; FG 未学习时 FCC
	 * 回退设计值, SOH 恒 100(不误报) */
	if (chip->charge_full_design_mah > 0)
		chip->soh = chip->charge_full_mah * 100 /
			chip->charge_full_design_mah;

	changed = chip->status != chip->rep_status ||
		chip->ui_soc != chip->rep_ui_soc ||
		chip->temp_tenth != chip->rep_temp_tenth;
	chip->rep_status = chip->status;
	chip->rep_ui_soc = chip->ui_soc;
	chip->rep_temp_tenth = chip->temp_tenth;

	/* 三路 VBAT 对照(封装见 bat_read_vbat_paths): 纯观测只进日志 */
	bat_read_vbat_paths(chip, &fg_mv, &pri_mv, &cp_mv);

	/* 采集结果汇总: 1s 周期日志, 量产 hm_dbg(dynamic-debug 运行
	 * 时可开)。字段只保留 battery 独有口径——ibat/tbat/ui_soc/
	 * cycle/id/status 已由引擎②查询后的全量日志(usb/bat/cms 三段)
	 * 每拍打印, 此处不重复。单位: mA; soh 为 %; r_ptim 为 FG 原值 */
	hm_dbg("vbat fg=%dmV pri=%dmV cp=%dmV | iavg=%dmA soh=%d%% r_ptim=%d chg_full=%dmAh chg_full_design=%dmAh\n",
			fg_mv, pri_mv, cp_mv,
			chip->iavg_ma, chip->soh, chip->batt_r_ptim,
			chip->charge_full_mah, chip->charge_full_design_mah);

	if (changed) {
		power_supply_changed(chip->bat_psy);
	}

	pm_relax(chip->dev);
}

static void bat_refresh_work(struct work_struct *ws)
{
	struct bat_chip *chip =
		container_of(ws, struct bat_chip, refresh_work.work);

	bat_refresh(chip);

	schedule_delayed_work(&chip->refresh_work,
			msecs_to_jiffies(chip->poll_interval_ms));
}

static void bat_parse_dt(struct bat_chip *chip)
{
	const char *src = NULL;

	/* 两字段按 psy 口径用 int, of_property_read_u32() 形参是 u32 *,
	 * 用 int 字段地址直传会触发 -Wincompatible-pointer-types
	 * (本构建 -Werror), 显式转换 */
	of_property_read_u32(chip->dev->of_node, "poll-interval-ms",
			(u32 *)&chip->poll_interval_ms);
	if (chip->poll_interval_ms < BAT_POLL_INTERVAL_MIN_MS)
		chip->poll_interval_ms = BAT_POLL_INTERVAL_DFLT_MS;

	of_property_read_u32(chip->dev->of_node, "charge-full-design-mah",
			(u32 *)&chip->charge_full_design_mah);
	if (!chip->charge_full_design_mah)
		chip->charge_full_design_mah = 5000;

	/* 串联电芯方案: 1=单电芯(缺省) 2=串联双电芯(2S, 端子电压为
	 * 堆叠电压)。静态方案属性, 引擎透传给快充算法换算电压语义 */
	of_property_read_u32(chip->dev->of_node, "hm,series-cells",
			(u32 *)&chip->series_cells);
	if (chip->series_cells != 2)
		chip->series_cells = 1;

	/* 电压/电流/温度数据源: "fg"(缺省)/"primary", 见 enum
	 * bat_meas_src; 选 fg 但 psy 不可达/读数越界时 getter 内
	 * 自动回退 primary */
	if (!of_property_read_string(chip->dev->of_node,
			"vbat-source", &src) && !strcmp(src, "primary"))
		chip->vbat_src = BAT_MEAS_PRIMARY;
	if (!of_property_read_string(chip->dev->of_node,
			"ibat-source", &src) && !strcmp(src, "primary"))
		chip->ibat_src = BAT_MEAS_PRIMARY;
	if (!of_property_read_string(chip->dev->of_node,
			"tbat-source", &src) && !strcmp(src, "primary"))
		chip->tbat_src = BAT_MEAS_PRIMARY;
}

/* ------------------------------------------------------------------ */
/* power_supply 接口 (用户空间)                                        */
/* ------------------------------------------------------------------ */
static int bat_get_prop(struct power_supply *psy,
		enum power_supply_property psp,
		union power_supply_propval *val)
{
	struct bat_chip *chip = power_supply_get_drvdata(psy);
	int rc = 0;

	/* psy ABI 电压/电流用微单位, 内部 mV/mA, 在此边界换算 */
	switch ((int)psp) {
		case POWER_SUPPLY_PROP_STATUS:
			val->intval = chip->status;
			break;
		case POWER_SUPPLY_PROP_PRESENT:
			val->intval = chip->present;
			break;
		case POWER_SUPPLY_PROP_HEALTH:
			/* 纯信息层不做健康判决, 恒报 GOOD; 保护归策略层 */
			val->intval = POWER_SUPPLY_HEALTH_GOOD;
			break;
		case POWER_SUPPLY_PROP_TECHNOLOGY:
			val->intval = chip->technology;
			break;
		case POWER_SUPPLY_PROP_CAPACITY:
			/* FG 就绪前报 -1(无效电量, MTK 电池 psy 同语义,
			 * 平台用户态一直按此约定处理); 占位 50 会被
			 * recovery/工厂工具当真, 低电真机上有误操作风险 */
			val->intval = chip->fg_valid ? chip->ui_soc : -1;
			break;
		case POWER_SUPPLY_PROP_CAPACITY_LEVEL:
			/* FG 未就绪回 UNKNOWN: 初值 50 的占位 soc 分类成
			 * NORMAL 是虚假数据; UNKNOWN 是标准枚举, 消费方
			 * 自带处理 */
			if (!chip->fg_valid)
				val->intval = POWER_SUPPLY_CAPACITY_LEVEL_UNKNOWN;
			else
				val->intval = bat_capacity_level(chip->ui_soc);
			break;
		case POWER_SUPPLY_PROP_VOLTAGE_NOW:
			/* psy get 的统一政策: 供 1s 刷新链维护的缓存(TEMP/
			 * CAPACITY/IAVG 同口径), 一致性优于新鲜度; 活读链
			 * (FG→primary)只属 refresh_work 单一读者, get 因此
			 * 成为非睡眠的纯内存读(唯一例外: CHARGE_DONE 现读
			 * 主充, 见其 case)。
			 * 时效代价: 电池侧判据(CV/term/安全门)最坏多用 1s
			 * 旧数据——CC 闭环主控量 IBUS 走 usb psy 路径不经
			 * 此处, 不受影响; 温度判据本就同粒度(TEMP 先例)。
			 * 前提: mtk_battery 的 psy get 若回 daemon 轮询值,
			 * 本改动零损失; 若为按需 ADC(上机连读两次 VOLTAGE_
			 * NOW 有抖动即是), 相位延迟真实存在——控制品质
			 * (fchg cc/cv 日志收敛)退化时先降 poll-interval-ms
			 * 到 500(DT, 刷新下限), 再不行回退本 case 活读 */
			val->intval = chip->vbat_mv * 1000;
			break;
		case POWER_SUPPLY_PROP_CURRENT_NOW:
			val->intval = chip->ibat_ma * 1000;
			break;
		case POWER_SUPPLY_PROP_CURRENT_AVG:
			/* 平均电流(FG IAVG): 平滑口径, 满充判定/续航估算用;
			 * 瞬时值看 CURRENT_NOW */
			val->intval = chip->iavg_ma * 1000;
			break;
		case POWER_SUPPLY_PROP_TEMP:
			val->intval = chip->temp_tenth;
			break;
		case POWER_SUPPLY_PROP_CHARGE_FULL:
			val->intval = chip->charge_full_mah * 1000;
			break;
		case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
			val->intval = chip->charge_full_design_mah * 1000;
			break;
		case POWER_SUPPLY_PROP_CYCLE_COUNT:
			val->intval = chip->cycle_count;
			break;
			/*
			 * 内核专用属性: 不在 bat_props[] 里, 不上 sysfs, 只有 hm
			 * 模块经 psy API(HM_PSY_GET_PROP)可达
			 */
		case HM_POWER_SUPPLY_PROP_SOH:
			/* 电池健康度 %: FCC(学习)/设计容量, 刷新周期算
			 * (见 bat_refresh); 内核专用, 不上 sysfs */
			val->intval = chip->soh;
			break;
		case HM_POWER_SUPPLY_PROP_BATT_R_PTIM:
			/* 电池内阻 PTIM 实测原值(PMIC 点测阻抗, 经
			 * mtk_battery psy 读透); 内核专用, 不上 sysfs */
			val->intval = chip->batt_r_ptim;
			break;
		case HM_POWER_SUPPLY_PROP_BATT_R_MOHM:
			/* 回路总阻抗标定值(DCIR+板级走线): cms 的 vbat_cell
			 * 补偿与 fchg 的 IR 前馈共用; 内核专用, 不上 sysfs */
			val->intval = chip->batt_r_mohm;
			break;
		case HM_POWER_SUPPLY_PROP_CHARGE_DONE:
			/* 充电完成 0/1: 主充 CHG_STAT==CHARGE_DONE
			 * (POWER_SUPPLY_STATUS_FULL) 导出; 现读主充(主充
			 * 不可达回退缓存), 满→充回落由芯片 RECHG 阈值决定;
			 * 软件满充锁存(full_latch)期间恒 1(充电已被引擎
			 * 投票关闭, 芯片只会报未充电);
			 * 内核专用属性(不上 sysfs), 引擎满充处理用 */
			val->intval = chip->full_latch ||
					(bat_get_chg_status(chip) ==
					 POWER_SUPPLY_STATUS_FULL);
			break;
		case HM_POWER_SUPPLY_PROP_RAW_SOC:
			/* 同 CAPACITY 口径: FG 就绪前报 -1; 就绪后暂与
			 * ui_soc 同值(算法模块经 SOC 推入后独立) */
			val->intval = chip->fg_valid ? chip->soc : -1;
			break;
		case HM_POWER_SUPPLY_PROP_BAT_ID:
			val->intval = chip->bat_id;
			break;
		case HM_POWER_SUPPLY_PROP_SERIES_CELLS:
			/* 串联电芯数(DT 静态方案属性): 1=单电芯 2=2S */
			val->intval = chip->series_cells;
			break;
		case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT:
			/* 电量上限(电池保护): 0=未启用; 标准属性(sysfs
			 * charge_control_limit 可读写), 存储见 set case */
			val->intval = chip->chg_limit_soc;
			break;
		case HM_POWER_SUPPLY_PROP_SCREEN_ON:
			/* 屏幕亮/灭快照(经 SCREEN_ON 写入; cms 温区表
			 * 亮/灭屏档的选择依据), 见 hm_psy.h 属性注释 */
			val->intval = chip->screen_on;
			break;
		default:
			rc = -EINVAL;
			break;
	}

	return rc;
}

/*
 * 内核专用写入口(同 properties[] 技巧: 无 sysfs 文件, 用户空间
 * 够不到). 算法模块把算好的 raw soc 推进来.
 */
static int bat_set_prop(struct power_supply *psy,
		enum power_supply_property psp,
		const union power_supply_propval *val)
{
	struct bat_chip *chip = power_supply_get_drvdata(psy);
	int rc = 0;

	switch ((int)psp) {
		case HM_POWER_SUPPLY_PROP_RAW_SOC:
			chip->soc = val->intval;
			break;
		case HM_POWER_SUPPLY_PROP_FULL_LATCH:
			/* 引擎普充软件截止的满充锁存: 1=status 覆盖报
			 * FULL; 与充电使能投票成对出现(截止置位/重充清零) */
			chip->full_latch = !!val->intval;
			break;
		case HM_POWER_SUPPLY_PROP_BATT_R_MOHM:
			/* 在线标定/工厂校准写入: 越界拒绝(20~200mΩ);
			 * 纯标定值存储, 生效点是下一次引擎 tick 的 collect */
			if (val->intval < BAT_R_MIN_MOHM ||
					val->intval > BAT_R_MAX_MOHM)
				return -EINVAL;
			if (chip->batt_r_mohm != val->intval) {
				hm_info("batt r: %d -> %dmohm\n",
						chip->batt_r_mohm, val->intval);
				chip->batt_r_mohm = val->intval;
			}
			break;
		case HM_POWER_SUPPLY_PROP_SCREEN_ON:
			/* 屏幕亮/灭: 外置树显示 glue 或 HAL 推入(内核无
			 * 事件源); 与充电控制无耦合, 纯存储供策略查询 */
			if (chip->screen_on != !!val->intval) {
				chip->screen_on = !!val->intval;
				hm_info("screen %s\n",
						chip->screen_on ? "on" : "off");
			}
			break;
		case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT:
			/* 电量上限(电池保护): 0=关闭, 1-100=上限百分比。
			 * 本 psy 只做校验与存储, 越界拒绝; 生效判据
			 * (ui_soc 越限/回落在哪拍动作)与执行(关充/回充)
			 * 归引擎——与普充截止同一套机制, 见 normal_chg_term。
			 * sysfs 侧经 property_is_writeable 放开写入,
			 * 用户态 HAL/工厂工具直接落本节点 */
			if (val->intval < 0 || val->intval > 100)
				return -EINVAL;
			if (val->intval != chip->chg_limit_soc) {
				hm_info("chg limit soc: %d -> %d\n",
						chip->chg_limit_soc, val->intval);
				chip->chg_limit_soc = val->intval;
			}
			break;
		case POWER_SUPPLY_PROP_CAPACITY:
			/* 内核算法模块推入的显示电量是有效数据源 */
			chip->ui_soc = val->intval;
			chip->fg_valid = true;
			break;
		default:
			rc = -EINVAL;
			break;
	}

	return rc;
}

static void bat_external_power_changed(struct power_supply *psy)
{
	struct bat_chip *chip = power_supply_get_drvdata(psy);

	/* 供电方(usb psy)变化: 立即踢一次刷新 */
	mod_delayed_work(system_wq, &chip->refresh_work, 0);
}

/* ---- 事件总线订阅: PD 硬重谈沿开状态保持窗 ----
 * 回调只写 jiffies(快照级动作, 符合事件总线约定) */
static int bat_evt_notify(struct notifier_block *nb, unsigned long event,
		void *data)
{
	struct bat_chip *chip = container_of(nb, struct bat_chip, nb);

	switch (event) {
	case HM_EVT_TCPC_HARD_RESET:
	{
		const struct hm_notify *notif = data;

		/* 仅"发出"沿开窗(判据收口在 hm_hreset_issued, 不再
		 * 本地写 2||3)。窗口语义见 bat_status_hold: 只挡
		 * CHARGING/FULL 的降向, 真拔线(DISCHARGING/拔出事件)
		 * 与升向照常放行, 误保持上界 5s。保持窗是本模块自有的
		 * 多开窗者机制(未来直充进出/协议切轨沿在此扩展, "只
		 * 延长不缩短"), 与总线瞬态中枢的无状态"按龄查询"语义
		 * 不同, 不并入 */
		if (hm_hreset_issued(notif->hreset.state))
			bat_status_hold_open(chip, HM_BATT_HRESET_HOLD_MS);
		break;
	}
	default:
		break;
	}

	return NOTIFY_OK;
}

static enum power_supply_property bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CAPACITY_LEVEL,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT,	/* 电量上限(sysfs 可写) */
};

/* sysfs 写权限: 电量上限放开(用户态 HAL/工厂工具), 其余只读 */
static int bat_prop_is_writeable(struct power_supply *psy,
		enum power_supply_property psp)
{
	switch (psp) {
		case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT:
			return 1;
		default:
			return 0;
	}
}

static const struct power_supply_desc bat_psy_desc = {
	.name			= HM_PSY_BATTERY,	/* Android health HAL 按名查找 */
	.type			= POWER_SUPPLY_TYPE_BATTERY,
	.properties		= bat_props,
	.num_properties		= ARRAY_SIZE(bat_props),
	.get_property		= bat_get_prop,
	.set_property		= bat_set_prop,
	.property_is_writeable	= bat_prop_is_writeable,
	.external_power_changed	= bat_external_power_changed,
};

static int __maybe_unused bat_suspend(struct device *dev)
{
	struct bat_chip *chip = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&chip->refresh_work);
	return 0;
}

static int __maybe_unused bat_resume(struct device *dev)
{
	struct bat_chip *chip = dev_get_drvdata(dev);

	schedule_delayed_work(&chip->refresh_work, 0);
	return 0;
}

static SIMPLE_DEV_PM_OPS(bat_pm_ops, bat_suspend, bat_resume);

static void bat_param_init(struct bat_chip *chip)
{
	chip->present = true;
	chip->screen_on = true;	/* 亮屏保守缺省, 见 SCREEN_ON 属性注释 */
	chip->vbat_mv = 3700;
	chip->temp_tenth = 250;
	chip->ui_soc = 50;
	chip->soc = 50;
	chip->bat_id = 0;
	chip->cycle_count = 0;
	chip->soh = 100;
	chip->charge_full_mah = chip->charge_full_design_mah;
	chip->status = POWER_SUPPLY_STATUS_NOT_CHARGING;
	chip->technology = POWER_SUPPLY_TECHNOLOGY_LION;
}

static int bat_probe(struct platform_device *pdev)
{
	struct bat_chip *chip;
	struct power_supply_config cfg = { };
	int rc;

	hm_info("probe enter\n");

	chip = devm_kzalloc(&pdev->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = &pdev->dev;

	/* 顺序即依赖: param_init 的 charge_full_mah 初值引用 design 容量,
	 * 必须先 parse_dt 把它解析到位——反着写初值会落 0(kzalloc), 首拍
	 * SOH 按 0 分母算出异常值(refresh 一拍后自愈, 但日志脏) */
	bat_parse_dt(chip);	/* 先 DT: design 容量就位 */
	bat_param_init(chip);	/* 再初值: charge_full_mah = design(已就位) */

	/* works 先于 psy 注册: 注册后 external_power_changed 就能踢 */
	INIT_DELAYED_WORK(&chip->refresh_work, bat_refresh_work);

	cfg.drv_data = chip;
	cfg.of_node = chip->dev->of_node;
	/* 供电关系: battery 的变化沿级联到 MTK 电池算法栈
	 * (mtk_battery daemon 唤醒), 见 bat_supplied_to 注释 */
	cfg.supplied_to = bat_supplied_to;
	cfg.num_supplicants = ARRAY_SIZE(bat_supplied_to);

	hm_info("registering battery psy\n");
	chip->bat_psy = power_supply_register(chip->dev, &bat_psy_desc,
			&cfg);
	if (IS_ERR(chip->bat_psy)) {
		rc = PTR_ERR(chip->bat_psy);
		hm_err("register battery psy fail(%d)\n", rc);
		return rc;
	}

	device_init_wakeup(chip->dev, true);
	platform_set_drvdata(pdev, chip);

	/* 事件订阅最后挂(psy 已注册, 构造完整); 失败只降级
	 * (硬重谈保持窗失效), 不阻 probe */
	chip->nb.notifier_call = bat_evt_notify;
	rc = hm_event_register_notifier(&chip->nb);
	if (rc)
		hm_warn("event notifier register fail(%d), hreset hold degraded\n",
				rc);

	schedule_delayed_work(&chip->refresh_work, 0);
	hm_info("probe ok\n");
	return 0;
}

static int bat_remove(struct platform_device *pdev)
{
	struct bat_chip *chip = platform_get_drvdata(pdev);

	hm_event_unregister_notifier(&chip->nb);
	cancel_delayed_work_sync(&chip->refresh_work);
	device_init_wakeup(chip->dev, false);
	power_supply_unregister(chip->bat_psy);
	return 0;
}

static const struct of_device_id bat_of_match[] = {
	{ .compatible = "hm,battery" },
	{ }
};
MODULE_DEVICE_TABLE(of, bat_of_match);

static struct platform_driver hm_battery_driver = {
	.driver = {
		.name		= "hm-battery",
		.of_match_table	= bat_of_match,
		.pm		= &bat_pm_ops,
	},
	.probe	= bat_probe,
	.remove	= bat_remove,
};

module_platform_driver(hm_battery_driver);

MODULE_AUTHOR("ranxuefeng2022");
MODULE_DESCRIPTION("HM battery psy (FG read/expose)");
MODULE_LICENSE("GPL");
