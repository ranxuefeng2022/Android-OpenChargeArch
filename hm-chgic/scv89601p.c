// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2026 ranxuefeng2022
 *
 * scv89601p.c - 南芯 SC89602D 主充 buck 驱动(hm 框架形态)
 * 按数据手册寄存器手册从零实现, psy 契约为 hm 框架原生设计;
 * 芯片商名称仅用于标识硬件对象。
 */

#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/power_supply.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/slab.h>
#include <linux/kernel.h>
#include <linux/delay.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/err.h>
#include <linux/bitops.h>
#include <linux/phy/phy.h>

/* 日志统一走框架接口(hm_log.h), 全文直接调用 hm_err/hm_warn/
 * hm_info/hm_dbg*; 前缀 "HMCHG <tag> <func> ";
 * tag 定义放在第一个本地 include 之前(模块约定, 见 hm_log.h) */
#define HM_LOG_TAG "HMCHG_SC89602D:"

#include "hm_log.h"

#include "hm_event.h"
#include "hm_psy.h"

#define SC89602D_DRV_VERSION      "3.21"

/* ADC 读透缓存快照有效期(ms), DT scv89601p,adc-cache-ttl-ms 可调;
 * 调用方对需要保证新鲜度的路径(电压爬升确认/闭环)传 0 强制现读 */
#define SC89602D_ADC_TTL_DFLT_MS  100

/* 周期对账轮询缺省周期: INT 兜底用, 拔出自停; 0 无效取缺省 */
#define SC89602D_POLL_DFLT_MS   5000
#define SC89602D_POLL_IDLE_MS   30000	/* 离线慢轮询: 等插入丢 INT 的兜底 */

/* 插入沿补对账次数: 插入瞬间的 /INT 常早于 VBUS 有效(比较器先动,
 * 0x09 bit1 有去毛刺延迟, 实测早 200~300ms), 只对账一次会读到
 * present=0 把这次插入丢掉, 之后只能等 30s 离线慢轮。按
 * 100/200/400/800ms 递补 n 次, 覆盖 VBUS 建立窗口 */
#define SC89602D_IRQ_RETRY_CNT      4
#define SC89602D_PN_NUM           0x0C

/* usb2-phy 的 DPDM 通路模式(与 mt6360/sgm41516d 等 MTK 驱动一致):
 * SET 把 D+/D- 从 AP USB PHY 交给充电侧做 BC1.2/QC 电平驱动,
 * CLR 交还 AP 供枚举/OTG。这是 MTK 平台 Charger_Detect_Init()/
 * Charger_Detect_Release() 的底层实现 */
#define SC89602D_PHY_MODE_BC11_SET  1
#define SC89602D_PHY_MODE_BC11_CLR  2

/* 周期寄存器 dump 调试开关(poll 每轮全量 dump, ~12 行日志):
 * 缺省关; 调试需要时运行时打开:
 *   echo 1 > /sys/module/scv89601p/parameters/dump_regs */
static bool dump_regs;
module_param(dump_regs, bool, 0644);
MODULE_PARM_DESC(dump_regs, "periodic full register dump in poll work (default off)");

/* enum hm_jeita_zone(TSBAT_ZONE 的值契约)定义在 hm_psy.h 中央头:
 * 消费方要能 include 到, 契约类型与属性 ID 同住 */

enum sc89602d_reg_range {
	SC89602D_IINDPM,
	SC89602D_ICHG,
	SC89602D_IBOOST,
	SC89602D_VBOOST,
	SC89602D_VBAT_REG,
	SC89602D_VINDPM,
	SC89602D_ITERM,
	SC89602D_IPRECHG,
};

enum sc89602d_vbus_stat {
	VBUS_STAT_NO_INPUT = 0,
	VBUS_STAT_SDP,
	VBUS_STAT_CDP,
	VBUS_STAT_DCP,
	VBUS_STAT_HVDCP,
	VBUS_STAT_UNKOWN,
	VBUS_STAT_NONSTAND,
	VBUS_STAT_OTG,
};

enum sc89602d_chg_stat {
	CHG_STAT_NOT_CHARGE = 0,
	CHG_STAT_TRICKLE_CHARGE,
	CHG_STAT_PRE_CHARGE,
	CHG_STAT_FAST_CHARGE_CCMODE,
	CHG_STAT_FAST_CHARGE_CVMODE,
	CHG_STAT_CHARGE_DONE,
};

enum sc89602d_adc_channel {
	SC89602D_ADC_IBUS,
	SC89602D_ADC_VBUS,
	SC89602D_ADC_VBAT,
	SC89602D_ADC_IBAT,
	SC89602D_ADC_TSBAT,
	SC89602D_ADC_TDIE,
	SC89602D_ADC_MAX,
};

enum sc89602d_fields {
	/* house keeping register */
	F_VBUS_OVP,                                         /* reg04 */
	F_WD_TIMER_RST, F_WD_TIMEOUT,                       /* reg07 */
	F_REG_RST,                                          /* reg08 */
	F_VBUS_PRESENT_STAT,                                /* reg09 */
	F_PN,                                               /* reg0B */
	F_WD_TIMEOUT_STAT, F_TSHUT_STAT, F_VBUS_OVP_STAT,   /* reg0C */
	F_TSBAT_HOT_STAT, F_TSBAT_COLD_STAT,                /* reg0C */
	F_WD_TIMEOUT_MASK, F_VBUS_OVP_MASK,                 /* reg0E */
	F_TSBAT_HOT_MASK, F_TSBAT_COLD_MASK,                /* reg0E */
	F_ADC_EN, F_ADC_RATE,                               /* reg0F */
	F_IBUS_ADC,                                         /* reg12 */
	F_VBUS_ADC,                                         /* reg14 */
	F_VBAT_ADC,                                         /* reg1A */
	F_IBAT_ADC,                                         /* reg1C */
	F_TSBAT_ADC,                                        /* reg22 */
	F_TDIE_ADC,                                         /* reg24 */
	F_ADC_DONE_MASK, F_REGN_OK_MASK,                    /* reg5F */

	/* buck charger register */
	F_SYS_MIN,                                          /* reg30 */
	F_VBAT_REG,                                         /* reg31 */
	F_ICC,                                              /* reg32 */
	F_VINDPM_TRACK, F_VINDPM,                           /* reg33 */
	F_IINDPM_UPDATE_DIS, F_IINDPM,                      /* reg34 */
	F_VBAT_PRECHG_THRE, F_IPRECHG,                      /* reg36 */
	F_TERM_EN, F_ITERM,                                 /* reg37 */
	F_VRECHG,                                           /* reg38 */
	F_VBOOST, F_IBOOST_LIMIT,                           /* reg39 */
	F_VBOOST_HIGHEST_BIT, F_TSBAT_JEITA_EN,             /* reg3A */
	F_BATFET_DIS,                                       /* reg3B */
	F_HIZ_EN, F_BOOST_EN, F_CHG_EN,                     /* reg3C */
	F_CHG_TIMER_EN, F_CHG_TIMER,                        /* reg3F */
	F_PFM_DIS,
	F_VBAT_LOW_OTG,                                     /* reg40 */
	F_CHG_STAT,                                         /* reg42 */
	F_TDIE_REG_STAT,                                    /* reg43 */
	F_TSBAT_WARM_STAT, F_TSBAT_COOL_STAT,               /* reg43 */
	F_IINDPM_STAT, F_VINDPM_STAT,                       /* reg43 */
	F_TSBAT_WARM_MASK, F_TSBAT_COOL_MASK,               /* reg47/49 */
	F_TDIE_REG_MASK,                                    /* reg49 */
	F_IINDPM_MASK, F_VINDPM_MASK,                       /* reg49 */
	F_CHG_MASK,                                         /* reg48 */
	F_TRICKLE_CURRENT,                                  /* reg4E */
	F_CHG_TIMEOUT_MASK,                                 /* reg55 */
	F_TSHUT_MASK,                                       /* reg0E */
	F_CHG_TIMEOUT_STAT,                                 /* reg51 */
	F_BOOST_FAULT_STAT,                                 /* reg57 */

	/* DPDM register */
	F_FORCE_INDET_EN, F_AUTO_INDET_EN, F_HVDCP_EN,      /* reg90 */
	F_DP_DRIVE, F_DM_DRIVE,                             /* reg91 */
	F_VBUS_STAT,                                        /* reg94 */
	F_INPUT_DET_DONE_FLAG,                              /* reg94 bit2 */
	F_DM_IN5, F_DM_IN1,                                 /* reg99 比较器: 0.425V/1V */
	F_INPUT_DET_DONE_MASK,                              /* reg95 bit2 */

	F_MAX_FIELDS,
};

struct reg_range {
	uint32_t min;
	uint32_t max;
	uint32_t step;
	uint32_t offset;
	const uint32_t *table;
	uint16_t num_table;
	bool	round_up;
};

struct sc89602d_param_e {
	const char *chg_name;
	int	pfm_dis;
	int	vsys_min;
	int	vbat_low_otg;
	int	pre_chg_curr;
	int	itrickle;
	int	term_chg_curr;
	int	vbat_cv;
	int	vrechg_volt;
	int	hvdcp_en;
	int	wdt_timer;
	int	en_chg_saft_timer;
	int	charge_timer;
	int	vac_ovp;
	int	iboost;
	int	vboost;
	int	vindpm_track;
	int	vindpm_int_mask;
	int	iindpm_int_mask;
	int	auto_dpdm_en;
	int	iindpm_update_dis;
};

/* DTS 无配置时使用的默认值(值=真实单位, 换算见 init_device 的
 * 档位转换; 与芯片 POR 值一致) */
static struct sc89602d_param_e sc89602d_default_cfg = {
	/* psy 名是 hm 框架契约(中央常量, hm-charger 按此名查找);
	 * DT scv89601p,charger_name 可覆盖 */
	.chg_name = HM_PSY_PRIMARY_CHG,
	.pfm_dis = 0,
	.vsys_min = 3500,	/* mV, 档位 2600~3700 见换算表 */
	.vbat_low_otg = 2600,	/* mV, 2600/2800 */
	.pre_chg_curr = 120,	/* mA, 60~1920/60 向下取档 */
	.term_chg_curr = 120,	/* mA, 60~960/60 向下取档 */
	.vbat_cv = 4200,	/* mV, 3530~4800/10 向下取档, POR 同值 */
	.vrechg_volt = 100,	/* mV, 100~400/100 向下取档 */
	.hvdcp_en = 0,
	.wdt_timer = 0,		/* s, 0=关, 40/80/160 向上取档 */
	.en_chg_saft_timer = 1,
	.charge_timer = 5,	/* h, 5/8/12/24 向上取档 */
	/* 12000mV = 手册 0x04 的 POR 默认值(6000 会把 OVP 降到 6V,
	 * 9V 输入误触发); 项目实际取值见 dtsi 的 vac-ovp */
	.vac_ovp = 12000,	/* mV, 6000/11000/12000/14000 向上取档 */
	.iboost = 900,		/* mA, 查表 500/900/1300/1500/2100/2500/2900/3000 向下取档 */
	/* 5100mV: 与芯片 POR 同值; 项目实际取值见 dtsi 的 vboost,
	 * init 配一次后运行期不改(OTG 只由 usb-otg-vbus regulator 开关) */
	.vboost = 5100,		/* mV, 3900~9600/100 向下取档 */
	.vindpm_track = 0,
	.vindpm_int_mask = 1,
	.iindpm_int_mask = 1,
	.auto_dpdm_en = 0,
	.iindpm_update_dis = 0,
};

struct sc89602d_chip {
	struct device		*dev;
	struct i2c_client	*client;
	struct i2c_adapter	*adapter;

	struct power_supply	*psy;
	/* hm-charger 中枢(usb psy)句柄: 在位插拔时向它推
	 * HM_POWER_SUPPLY_PROP_USB_DETECT 点火框架检测管线;
	 * probe 期经 hm_psy_get_by_name 持久获取(不到则 defer) */
	struct power_supply	*hub_psy;
	struct sc89602d_param_e	*cfg;

	int			irq_gpio;
	int			irq;
	struct delayed_work	irq_work;
	struct delayed_work	poll_work;	/* 周期对账(INT 兜底), 永续运行: 在位快轮/离线慢轮 */

	bool			online;
	uint8_t dev_id;
	/* 中断下半部的状态缓存：仅变化时打印/上报，避免 uevent 与 log 风暴 */
	int			prev_vbus_stat;
	int			prev_chg_stat;
	uint8_t prev_fault;
	int			prev_wd_stat;
	int			prev_tsbat_zone;	/* enum hm_jeita_zone, 下半部沿检测缓存 */
	uint32_t i2c_rd_err_cnt;	/* 累计 I2C 读失败(原始接口计数, 不含 suspend 拒访) */
	uint32_t i2c_wr_err_cnt;	/* 累计 I2C 写失败(原始接口计数, 不含 suspend 拒访) */
	/* 同步 BC1.2 检测(run_bc12_detect)进行中置 1：
	 * det_done 标志(0x94 bit2)读清零，此期间下半部不得读它，
	 * 否则会把同步等待者要消费的完成事件偷走 */
	atomic_t bc12_sync_wait;
	/* 关机/休眠期间禁止访问 I2C：任一置位时所有 i2c 读写直接返回 -ESHUTDOWN */
	atomic_t is_shutdown;
	atomic_t is_suspended;
	struct mutex		field_op_lock;
	struct mutex		reconcile_lock;

	/* OTG 输出状态(见 sc89602d_otg_reg_set): 唯一开关入口是
	 * "usb-otg-vbus" regulator(extcon HOST 模式消费) */
	struct mutex		otg_lock;
	bool			otg_hw_on;		/* BOOST_EN 命令位当前值(下发成功才更新) */

	/* ADC 读透缓存(见 sc89602d_adc_read): 全框架唯一的测量缓存,
	 * 其它模块经 psy 拉取, 不允许再建第二层 */
	struct mutex		adc_lock;      /* 只串行化刷新与快照读取, 与
								 * field_op_lock 分离: 刷新的 ~22ms
								 * 窗口内不阻塞无关寄存器访问 */
	struct {
		int val[SC89602D_ADC_MAX];
		unsigned long	jiffies;  /* 整批一个时间戳: 同轮转换采样,
								 * P=V*I 不会拿到错位数据 */
		bool		valid;
	} adc_snap;
	unsigned int		adc_ttl_ms;    /* 快照有效期, DT 可调 */
	unsigned int		poll_period_ms;	/* 对账轮询周期 ms(DT 可配, 0=取缺省) */
	/* 插入沿补对账剩余次数(见 SC89602D_IRQ_RETRY_CNT), 仅 irq 下半部用 */
	int			irq_retry;

	/* DPDM 平台开关(DT phys/phy-names = "usb2-phy")。
	 * NULL = DT 未配(退化为不做切换), 见 sc89602d_dpdm_switch */
	struct phy		*usb_phy;
};

struct adc_reg_desc {
	uint8_t reg;
	uint8_t len;
};

struct adc_calc_param {
	uint32_t step;
	uint32_t ratio;
};

static const struct adc_reg_desc adc_reg_desc[SC89602D_ADC_MAX] = {
	[SC89602D_ADC_VBUS]  = {0x14, 1},
	[SC89602D_ADC_VBAT]  = {0x1A, 1},
	[SC89602D_ADC_IBUS]  = {0x12, 1},
	[SC89602D_ADC_IBAT]  = {0x1C, 1},
	[SC89602D_ADC_TSBAT] = {0x22, 1},
	[SC89602D_ADC_TDIE]  = {0x24, 1},
};

static const struct adc_calc_param adc_calc_param[SC89602D_ADC_MAX] = {
	/* LSB 参考数据手册 8.5 电气特性表：
	 * VBUS 60mV, VBAT 24mV(注:寄存器表写 18mV, 手册自相矛盾, 以电气特性表为准),
	 * IBUS 正向 11.4mA(OTG 方向为 12.6mA, 此处按正向),
	 * IBAT 15mA(V0.0.4 修订), TSBAT 0.392%, TDIE 3.5°C
	 */
	[SC89602D_ADC_VBUS]  = {60, 1},
	[SC89602D_ADC_VBAT]  = {24, 1},
	[SC89602D_ADC_IBUS]  = {114, 10},
	[SC89602D_ADC_IBAT]  = {15, 1},
	[SC89602D_ADC_TSBAT] = {392, 100},   /* val=REGN 千分比(0.1%单位,0~999),
					    * 若用 {392,1000} 整数% 会把 0.392%
					    * 原生分辨率截断成 1% 台阶 */
	[SC89602D_ADC_TDIE]  = {35, 10},
};

static const uint32_t sc89602d_iboost[] = {
	/* 0x39 IBOOST_LIM[2:0]: 000~100 有效, 101~111 保留 */
	500, 900, 1300, 1500, 2100
};

static const uint32_t sc89602d_vindpm[] = {
	4000, 4100, 4200, 4300, 4400, 4500, 4600, 4700,
	4800, 7600, 8200, 8400, 8600, 10000, 10500, 10700
};

#define SC89602D_CHG_RANGE(_min, _max, _step, _offset, _ru) \
{ \
	.min = _min, \
	.max = _max, \
	.step = _step, \
	.offset = _offset, \
	.round_up = _ru, \
}

#define SC89602D_CHG_RANGE_T(_table, _ru) \
{ .table = _table, .num_table = ARRAY_SIZE(_table), .round_up = _ru, }

static const struct reg_range sc89602d_reg_range_ary[] = {
	[SC89602D_IINDPM]    = SC89602D_CHG_RANGE(100, 3200, 100, 100, false),
	[SC89602D_ICHG]      = SC89602D_CHG_RANGE(0, 3780, 60, 0, false),
	[SC89602D_IBOOST]    = SC89602D_CHG_RANGE_T(sc89602d_iboost, false),
	[SC89602D_VBOOST]    = SC89602D_CHG_RANGE(3900, 9600, 100, 3900, false),
	[SC89602D_VBAT_REG]  = SC89602D_CHG_RANGE(3530, 4800, 10, 3530, false),
	[SC89602D_VINDPM]    = SC89602D_CHG_RANGE_T(sc89602d_vindpm, false),
	[SC89602D_ITERM]     = SC89602D_CHG_RANGE(60, 960, 60, 60, false),
	[SC89602D_IPRECHG]   = SC89602D_CHG_RANGE(60, 1920, 60, 60, false),
};

struct sc_reg_field {
	uint32_t reg;
	uint32_t lsb;
	uint32_t msb;
	bool	force_write;
};

#define SC_REG_FIELD(_reg, _lsb, _msb) { \
	.reg = _reg, .lsb = _lsb, .msb = _msb, \
}

#define SC_REG_FIELD_FORCE_WRITE(_reg, _lsb, _msb) { \
	.reg = _reg, .lsb = _lsb, .msb = _msb, .force_write = true, \
}

/* 寄存器位域定义（硬件描述，保留完整） */
static const struct sc_reg_field sc89602d_reg_fields[] = {
	/* house keeping register */
	[F_VBUS_OVP]            = SC_REG_FIELD(0x04, 0, 1),
	[F_WD_TIMER_RST]        = SC_REG_FIELD(0x07, 3, 3),
	[F_WD_TIMEOUT]          = SC_REG_FIELD(0x07, 0, 1),
	[F_REG_RST]             = SC_REG_FIELD(0x08, 7, 7),
	[F_VBUS_PRESENT_STAT]   = SC_REG_FIELD(0x09, 1, 1),
	[F_PN]                  = SC_REG_FIELD(0x0B, 3, 6),
	[F_WD_TIMEOUT_STAT]     = SC_REG_FIELD(0x0C, 6, 6),
	[F_TSHUT_STAT]          = SC_REG_FIELD(0x0C, 5, 5),
	[F_VBUS_OVP_STAT]       = SC_REG_FIELD(0x0C, 1, 1),
	[F_TSBAT_HOT_STAT]      = SC_REG_FIELD(0x0C, 4, 4),
	[F_TSBAT_COLD_STAT]     = SC_REG_FIELD(0x0C, 3, 3),
	[F_WD_TIMEOUT_MASK]     = SC_REG_FIELD(0x0E, 6, 6),
	[F_TSHUT_MASK]          = SC_REG_FIELD(0x0E, 5, 5),
	[F_VBUS_OVP_MASK]       = SC_REG_FIELD(0x0E, 1, 1),
	[F_TSBAT_HOT_MASK]      = SC_REG_FIELD(0x0E, 4, 4),
	[F_TSBAT_COLD_MASK]     = SC_REG_FIELD(0x0E, 3, 3),
	[F_ADC_EN]              = SC_REG_FIELD(0x0F, 7, 7),
	[F_ADC_RATE]            = SC_REG_FIELD(0x0F, 6, 6),
	[F_IBUS_ADC]            = SC_REG_FIELD(0x12, 0, 7),
	[F_VBUS_ADC]            = SC_REG_FIELD(0x14, 0, 7),
	[F_VBAT_ADC]            = SC_REG_FIELD(0x1A, 0, 7),
	[F_IBAT_ADC]            = SC_REG_FIELD(0x1C, 0, 7),
	[F_TSBAT_ADC]           = SC_REG_FIELD(0x22, 0, 7),
	[F_TDIE_ADC]            = SC_REG_FIELD(0x24, 0, 7),
	[F_ADC_DONE_MASK]       = SC_REG_FIELD(0x5F, 4, 4),
	[F_REGN_OK_MASK]        = SC_REG_FIELD(0x5F, 3, 3),

	/* buck charger register */
	[F_SYS_MIN]             = SC_REG_FIELD(0x30, 0, 2),
	[F_VBAT_REG]            = SC_REG_FIELD(0x31, 0, 6),
	[F_ICC]                 = SC_REG_FIELD(0x32, 0, 5),
	[F_VINDPM_TRACK]        = SC_REG_FIELD(0x33, 5, 6),
	[F_VINDPM]              = SC_REG_FIELD(0x33, 0, 3),
	[F_IINDPM_UPDATE_DIS]   = SC_REG_FIELD(0x34, 6, 6),
	[F_IINDPM]              = SC_REG_FIELD(0x34, 0, 4),
	[F_VBAT_PRECHG_THRE]    = SC_REG_FIELD(0x36, 5, 6),
	[F_IPRECHG]             = SC_REG_FIELD(0x36, 0, 4),
	[F_TERM_EN]             = SC_REG_FIELD(0x37, 7, 7),
	[F_ITERM]               = SC_REG_FIELD(0x37, 0, 3),
	[F_VRECHG]              = SC_REG_FIELD(0x38, 0, 1),
	[F_VBOOST]              = SC_REG_FIELD(0x39, 3, 7),
	[F_IBOOST_LIMIT]        = SC_REG_FIELD(0x39, 0, 2),
	[F_VBOOST_HIGHEST_BIT]  = SC_REG_FIELD(0x3A, 7, 7),
	[F_TSBAT_JEITA_EN]      = SC_REG_FIELD(0x3A, 3, 3),
	[F_BATFET_DIS]          = SC_REG_FIELD(0x3B, 1, 1),
	/* 手册 Table12(0x3C): HIZ_EN 是 bit7; bit5 是 DIS_BUCKCHG_PATH.
	 * 原驱动错映射到 bit5(只停充电路径, REGN 不关不省电), 已修正 */
	[F_HIZ_EN]              = SC_REG_FIELD(0x3C, 7, 7),
	[F_BOOST_EN]            = SC_REG_FIELD(0x3C, 1, 1),
	[F_CHG_EN]              = SC_REG_FIELD(0x3C, 0, 0),
	[F_CHG_TIMER_EN]        = SC_REG_FIELD(0x3F, 6, 6),
	[F_CHG_TIMER]           = SC_REG_FIELD(0x3F, 4, 5),
	[F_VBAT_LOW_OTG]        = SC_REG_FIELD(0x40, 5, 5),
	[F_CHG_STAT]            = SC_REG_FIELD(0x42, 5, 7),
	[F_TDIE_REG_STAT]       = SC_REG_FIELD(0x43, 6, 6),
	[F_TSBAT_WARM_STAT]     = SC_REG_FIELD(0x43, 4, 4),
	[F_TSBAT_COOL_STAT]     = SC_REG_FIELD(0x43, 7, 7),
	[F_IINDPM_STAT]         = SC_REG_FIELD(0x43, 1, 1),
	[F_VINDPM_STAT]         = SC_REG_FIELD(0x43, 0, 0),
	[F_TDIE_REG_MASK]       = SC_REG_FIELD(0x49, 6, 6),
	[F_TSBAT_WARM_MASK]     = SC_REG_FIELD(0x49, 4, 4),
	[F_TSBAT_COOL_MASK]     = SC_REG_FIELD(0x49, 7, 7),
	[F_IINDPM_MASK]         = SC_REG_FIELD(0x49, 1, 1),
	[F_VINDPM_MASK]         = SC_REG_FIELD(0x49, 0, 0),
	[F_CHG_MASK]            = SC_REG_FIELD(0x48, 5, 5),
	[F_TRICKLE_CURRENT]     = SC_REG_FIELD(0x4E, 2, 2),
	[F_CHG_TIMEOUT_MASK]    = SC_REG_FIELD(0x55, 2, 2),
	[F_CHG_TIMEOUT_STAT]    = SC_REG_FIELD(0x51, 2, 2),
	[F_BOOST_FAULT_STAT]    = SC_REG_FIELD(0x57, 0, 0),
	[F_PFM_DIS]             = SC_REG_FIELD(0x3F, 0, 0),

	/* DPDM register */
	[F_FORCE_INDET_EN]      = SC_REG_FIELD_FORCE_WRITE(0x90, 7, 7),
	[F_AUTO_INDET_EN]       = SC_REG_FIELD(0x90, 6, 6),
	[F_HVDCP_EN]            = SC_REG_FIELD(0x90, 5, 5),
	[F_DP_DRIVE]            = SC_REG_FIELD(0x91, 5, 7),
	[F_DM_DRIVE]            = SC_REG_FIELD(0x91, 2, 4),
	[F_VBUS_STAT]           = SC_REG_FIELD(0x94, 5, 7),
	[F_DM_IN5]              = SC_REG_FIELD(0x99, 5, 5),
	[F_DM_IN1]              = SC_REG_FIELD(0x99, 1, 1),
	[F_INPUT_DET_DONE_FLAG] = SC_REG_FIELD(0x94, 2, 2),
	/* 数据手册 Table 11.3.4 (0x95): bit2=INPUT_DET_DONE_MASK,
	 * bit1=DP_OVP_MASK, bit0=DM_OVP_MASK */
	[F_INPUT_DET_DONE_MASK] = SC_REG_FIELD(0x95, 2, 2),
};

/********************COMMON API***********************/
static uint8_t val2reg(enum sc89602d_reg_range id, uint32_t val)
{
	int i;
	uint8_t reg;
	const struct reg_range *range = &sc89602d_reg_range_ary[id];

	if (range->table) {
		if (val <= range->table[0])
			return 0;
		for (i = 0; i < range->num_table - 1; i++) {
			if (val == range->table[i])
				return i;
			if (val > range->table[i] && val < range->table[i + 1])
				return range->round_up ? i + 1 : i;
		}
		return range->num_table - 1;
	}

	if (val <= range->min)
		reg = (range->min - range->offset) / range->step;
	else if (val >= range->max)
		reg = (range->max - range->offset) / range->step;
	else if (range->round_up)
		reg = (val - range->offset) / range->step + 1;
	else
		reg = (val - range->offset) / range->step;

	return reg;
}

static uint32_t reg2val(enum sc89602d_reg_range id, uint8_t reg)
{
	const struct reg_range *range = &sc89602d_reg_range_ary[id];

	/* 查表量程防越界：读回的寄存器值异常时钳到最后一个有效档 */
	if (range->table && reg >= range->num_table)
		reg = range->num_table - 1;

	return range->table ? range->table[reg] : range->offset + range->step * reg;
}

/*********************I2C API***********************/
/* 最原始 I2C 操作: 读写失败累计计数在此层(上层 regmap/field 封装
 * 不重复计), 只计真总线失败, suspend/shutdown 拒访(-ESHUTDOWN)
 * 是预期行为不计入; 计数在 dump_regs 摘要中可见 */
static int sc89602d_i2c_write_byte(struct sc89602d_chip *sc, uint8_t reg, uint8_t val)
{
	struct i2c_client *i2c = sc->client;
	uint8_t buf[2] = {reg, val};
	struct i2c_msg msg = {
		.addr = i2c->addr,
		.flags = 0,
		.len = 2,
		.buf = buf,
	};
	int ret;

	if (atomic_read(&sc->is_shutdown) || atomic_read(&sc->is_suspended)) {
		hm_err("in shutdown/suspend, reject i2c write reg 0x%02x\n", reg);
		return -ESHUTDOWN;
	}

	ret = i2c_transfer(i2c->adapter, &msg, 1);
	if (ret <= 0)
		sc->i2c_wr_err_cnt++;
	return ret > 0 ? 0 : ret;
}

static int sc89602d_read_bytes(struct sc89602d_chip *sc, uint8_t reg, uint8_t len, uint8_t *val)
{
	struct i2c_client *i2c = sc->client;
	uint8_t data = reg;
	struct i2c_msg msg[2] = {
		{.addr = i2c->addr, .flags = 0,     .buf = &data, .len = 1},
		{.addr = i2c->addr, .flags = I2C_M_RD, .buf = val,  .len = len},
	};
	int ret;

	if (atomic_read(&sc->is_shutdown) || atomic_read(&sc->is_suspended)) {
		hm_err("in shutdown/suspend, reject i2c multi-read reg 0x%02x\n", reg);
		return -ESHUTDOWN;
	}

	ret = i2c_transfer(i2c->adapter, msg, ARRAY_SIZE(msg));
	if (ret <= 0)
		sc->i2c_rd_err_cnt++;
	return ret > 0 ? 0 : ret;
}

/* 单字节读 = read_bytes(len=1) 的薄封装, 避免两份重复的
 * msg 构造/拒访检查/失败计数逻辑分叉 */
static int sc89602d_i2c_read_byte(struct sc89602d_chip *sc, uint8_t reg, uint8_t *val)
{
	return sc89602d_read_bytes(sc, reg, 1, val);
}

static int sc89602d_field_read(struct sc89602d_chip *sc,
		enum sc89602d_fields field_id, int *val)
{
	int ret;
	uint8_t reg_val = 0;
	uint8_t mask;

	mutex_lock(&sc->field_op_lock);
	mask = GENMASK(sc89602d_reg_fields[field_id].msb,
			sc89602d_reg_fields[field_id].lsb);
	ret = sc89602d_i2c_read_byte(sc, sc89602d_reg_fields[field_id].reg, &reg_val);
	if (ret >= 0) {
		reg_val &= mask;
		reg_val >>= sc89602d_reg_fields[field_id].lsb;
		*val = reg_val;
	}
	mutex_unlock(&sc->field_op_lock);

	/* 读失败在此统一留痕(与 field_write 对称; -ESHUTDOWN 是休眠期
	 * 预期拒访, 原始接口已打过, 不重复), 限速防总线故障刷屏 */
	if (ret < 0 && ret != -ESHUTDOWN)
		hm_err_ratelimited("read field %d fail: %d\n", field_id, ret);

	return ret;
}

static int sc89602d_field_write(struct sc89602d_chip *sc,
		enum sc89602d_fields field_id, int val)
{
	int ret;
	uint8_t reg_val = 0, tmp;
	uint8_t mask;

	mutex_lock(&sc->field_op_lock);
	mask = GENMASK(sc89602d_reg_fields[field_id].msb,
			sc89602d_reg_fields[field_id].lsb);
	ret = sc89602d_i2c_read_byte(sc, sc89602d_reg_fields[field_id].reg, &reg_val);
	if (ret >= 0) {
		tmp = reg_val & ~mask;
		val <<= sc89602d_reg_fields[field_id].lsb;
		tmp |= val & mask;
		if (sc89602d_reg_fields[field_id].force_write || tmp != reg_val)
			ret = sc89602d_i2c_write_byte(sc, sc89602d_reg_fields[field_id].reg, tmp);
	}
	mutex_unlock(&sc->field_op_lock);

	/* -ESHUTDOWN 是休眠期预期拒访, 原始接口已打过, 不重复 */
	if (ret < 0 && ret != -ESHUTDOWN)
		hm_err_ratelimited("write field %d fail: %d\n", field_id, ret);

	return ret;
}

/*********************CHIP API：纯硬件 set/get 接口***********************/

/* ---- 充电使能 (CHG_EN, 0x3C bit0) ----
 * enable=true 打开充电；false 停止充电（buck 转换器仍工作，继续给系统供电）。
 * 注意：真正开始充电还需 /CE 引脚为低电平（硬件引脚条件）。
 * psy 侧唯一入口: HM_POWER_SUPPLY_PROP_CHARGING_ENABLED
 * (hm-charger chg_disable votable 取反后下发)。 */
static int sc89602d_set_chg_enable(struct sc89602d_chip *sc, bool enable)
{
	return sc89602d_field_write(sc, F_CHG_EN, enable ? 1 : 0);
}

/* ---- OTG(Boost) 使能 (BOOST_EN, 0x3C bit1) ----
 * enable=true 电池反向升压对外供电（OTG 反充耳机/手机等）。
 * 硬件进入 OTG 的条件（芯片自动检查，不满足则不生效）：
 *   VBAT > VBAT_LOW_OTG(2.6/2.8V)、VBUS < VBAT+VSLEEP、REGN OK、
 *   BATFET 导通、电池温度不在 OTG 冷/热窗口，且持续 30ms。
 * 温度超出窗口芯片自动挂起 OTG，恢复后软件重新置位即可。
 * 使能前必须已关充电路径(CHG_EN=0, buck/boost 方向互斥): 由
 * set_otg_vbus 先同步通知框架让路(OTG_SESSION)保证, 本函数不直写
 * CHG_EN(所有权在框架 votable)。 */
static int sc89602d_set_otg_enable(struct sc89602d_chip *sc, bool enable)
{
	return sc89602d_field_write(sc, F_BOOST_EN, enable ? 1 : 0);
}

__maybe_unused static int sc89602d_get_otg_enable(struct sc89602d_chip *sc, bool *enable)
{
	int reg_val, ret;

	ret = sc89602d_field_read(sc, F_BOOST_EN, &reg_val);
	if (ret >= 0)
		*enable = !!reg_val;
	return ret;
}

/* ---- OTG 输出电压 (VBOOST[5:0]，跨 0x39[7:3] 和 0x3A[7] 两个寄存器) ----
 * volt_mv: 3900~9600mV，100mV 步进，越界自动钳位。
 * 芯片 POR 默认 5.1V。OTG 使能期间写会被硬件忽略（BOOST_FREQ 同理），
 * 故只按 DT(scv89601p,vboost)在 init 配置一次; OTG 只由
 * "usb-otg-vbus" regulator 单入口开关, 运行期不再重配。 */
static int sc89602d_set_otg_volt(struct sc89602d_chip *sc, int volt_mv)
{
	int reg_val = val2reg(SC89602D_VBOOST, volt_mv);

	return sc89602d_field_write(sc, F_VBOOST_HIGHEST_BIT, (reg_val & 0x20) >> 5) |
		sc89602d_field_write(sc, F_VBOOST, reg_val & 0x1F);
}

/* ---- OTG VBUS 输出开关(BOOST_EN, usb-otg-vbus regulator 的后端) ----
 * 使能顺序: 外部 VBUS 在位拒开(物理冲突) -> 通知框架就位(关充电/
 * 撤 HIZ/压制假插入, 见 sc89602d_otg_notify) -> BOOST_EN=1。框架
 * 不就位则拒绝使能, 保证 boost 起来时充电侧一定已让开:
 *   - CHG_EN=0: buck 与 boost 功率方向互斥(经 chg_disable votable,
 *     所有权在框架, 本驱动不直写);
 *   - HIZ=0: 高阻态堵死输出路径(经 chg_suspend 撤票);
 *   - VBOOST/IBOOST: BOOST_EN=1 期间写无效(时序互斥), init 已
 *     按 DT 配好。
 * 关断顺序反向: BOOST_EN=0 -> 通知框架恢复充电侧。
 * 芯片另有硬件门: VBAT>VBAT_LOW_OTG / VBUS<VBAT+VSLEEP / 温度
 * 在窗, 条件持续 30ms 才真正起输出; 温度出窗芯片自动挂起 OTG
 * (命令位仍为 1), 恢复后重写本口重启 */
static int sc89602d_get_vbus_present(struct sc89602d_chip *sc, bool *present);
/* DPDM 通路切换定义在 DPDM 段(set_dp_drive 附近), OTG/插入沿先用 */
static int sc89602d_dpdm_switch(struct sc89602d_chip *sc, bool to_chg);

/* OTG 供电会话通知(经 hub psy 同步推给 hm-charger):
 * 框架必须在 5V 出来之前把主充置于安全态——关充电(buck/boost 功率
 * 方向互斥)、撤 HIZ(高阻堵死输出路径)、压制"自己的输出被当成
 * 适配器插入"的假检测; 撤销后再恢复。regulator 路由 extcon 在
 * tcpc 通知链里同步触发, 与框架的 VBUS 采样互相异步, 等采样沿再
 * 动作就晚了(芯片 30ms 后就出 5V), 所以在这里同步通知。
 * 返回非 0 = 框架没就位: 使能路径据此拒绝出 5V——宁可 OTG 用不了,
 * 也不能在充电使能/HIZ 未退的状态下拉 boost。
 * 调用方持 otg_lock; 回调链只碰 field_op_lock, 无锁序反转 */
static int sc89602d_otg_notify(struct sc89602d_chip *sc, bool on)
{
	int ret;

	if (!sc->hub_psy)
		return -ENODEV;

	ret = hm_psy_write_int(sc->hub_psy,
			HM_POWER_SUPPLY_PROP_OTG_SESSION, on ? 1 : 0);
	if (ret)
		hm_err("otg session notify(%d) fail: %d\n", on, ret);

	return ret;
}

static int sc89602d_set_otg_vbus(struct sc89602d_chip *sc, bool en)
{
	bool present = false;
	int ret;

	if (en) {
		ret = sc89602d_get_vbus_present(sc, &present);
		if (ret < 0)
			return ret;
		if (present) {
			hm_err("otg enable rejected: vbus present\n");
			return -EBUSY;
		}

		/* HOST 模式要用 D+/D-, DPDM 交还 AP(拔出沿通常已还,
		 * 丢失沿时这里兜底) */
		sc89602d_dpdm_switch(sc, false);

		/* 先让框架就位(关充/撤 HIZ/关门禁), 再出 5V */
		ret = sc89602d_otg_notify(sc, true);
		if (ret)
			return ret;

		ret = sc89602d_set_otg_enable(sc, true);
		if (ret) {
			sc89602d_otg_notify(sc, false);
			return ret;
		}
		return 0;
	}

	ret = sc89602d_set_otg_enable(sc, false);
	/* 只有确认关闭后才恢复充电侧: 写失败时保持让路状态, 避免
	 * buck/boost 同时工作。通知失败由框架的 VBUS 掉线沿兜底
	 * 撤会话(chg_vbus_irq_cb) */
	if (!ret)
		sc89602d_otg_notify(sc, false);

	return ret;
}

/* ---- OTG 唯一开关入口 ----
 * BOOST_EN 只由 regulator "usb-otg-vbus" 开关(extcon-mtk-usb HOST
 * 模式消费, regulator core 已按消费者计数聚合成一个开关流), 本驱动
 * 不再暴露 psy 写口。充电侧互斥前置不靠调用方记得做: set_otg_vbus
 * 在 BOOST_EN 前后同步通知 hm-charger(OTG_SESSION), 框架不就位则
 * 拒绝出 5V; 外部 VBUS 在位拒开保护同样在 set_otg_vbus 内。
 * 以 otg_hw_on 为唯一状态: 使能失败(拒开/I2C)不记账, 下次 enable
 * 自然重试; 关断失败保持 true, 下次 disable 重试。
 * 调用方须持 otg_lock */
static int sc89602d_otg_reg_set(struct sc89602d_chip *sc, bool en)
{
	int ret = 0;

	mutex_lock(&sc->otg_lock);
	if (en != sc->otg_hw_on) {
		ret = sc89602d_set_otg_vbus(sc, en);
		if (!ret)
			sc->otg_hw_on = en;
	}
	mutex_unlock(&sc->otg_lock);

	return ret;
}

/* ---- 快充电流 (ICHG_CC, 0x32[5:0]) ----
 * curr_ma: 0~3780mA，60mA 步进，向下取整。
 * 特别注意: 写 0 = 禁止充电（不是"0mA 充电"）！
 * 实际电流还受 IINDPM/VINDPM/热调节/JEITA 自动限制。
 * psy 侧唯一入口: HM_POWER_SUPPLY_PROP_CHARGE_CURRENT_MA(ichg votable)。 */
static int sc89602d_set_ichg(struct sc89602d_chip *sc, int curr_ma)
{
	return sc89602d_field_write(sc, F_ICC, val2reg(SC89602D_ICHG, curr_ma));
}

static int sc89602d_get_ichg(struct sc89602d_chip *sc, int *curr_ma)
{
	int reg_val, ret;

	ret = sc89602d_field_read(sc, F_ICC, &reg_val);
	if (ret >= 0)
		*curr_ma = reg2val(SC89602D_ICHG, reg_val);
	return ret;
}

/* ---- 输入电流限制 (IINDPM, 0x34[4:0]) ----
 * curr_ma: 100~3200mA，100mA 步进，越界钳位。
 * 注意: BC1.2 检测完成后芯片会按适配器类型自动改写该寄存器
 * (SDP 500mA/CDP·DCP 1.5A/非标 1~2.4A/未知 500mA)，
 * 需要主机全权控制时置 IINDPM_UPDATE_DIS=1(init 里由 DT 配置)。
 * psy 侧唯一入口: HM_POWER_SUPPLY_PROP_INPUT_CURRENT_MA(icl votable)。 */
static int sc89602d_set_iindpm(struct sc89602d_chip *sc, int curr_ma)
{
	return sc89602d_field_write(sc, F_IINDPM, val2reg(SC89602D_IINDPM, curr_ma));
}

static int sc89602d_get_iindpm(struct sc89602d_chip *sc, int *curr_ma)
{
	int reg_val, ret;

	ret = sc89602d_field_read(sc, F_IINDPM, &reg_val);
	if (ret >= 0)
		*curr_ma = reg2val(SC89602D_IINDPM, reg_val);
	return ret;
}

/* ---- 输入电压限制 (VINDPM, 0x33[3:0]) ----
 * volt_mv: 查表值 4000~4800(100mV 步进)/7600/8200/8400/8600/
 * 10000/10500/10700 mV，向下取最近档；POR 默认 4500mV。
 * VINDPM 生效时输入电压跌破阈值芯片自动降充电电流。
 * 若需 VINDPM 跟踪电池(VBAT+200/250/300mV 取大值)，
 * 用 DT 的 vindpm-track 或直接写 F_VINDPM_TRACK。
 * psy 入口: HM_POWER_SUPPLY_PROP_VINDPM_MV(hm-charger vindpm votable)。 */
static int sc89602d_set_vindpm(struct sc89602d_chip *sc, int volt_mv)
{
	return sc89602d_field_write(sc, F_VINDPM, val2reg(SC89602D_VINDPM, volt_mv));
}

static int sc89602d_get_vindpm(struct sc89602d_chip *sc, int *volt_mv)
{
	int reg_val, ret;

	ret = sc89602d_field_read(sc, F_VINDPM, &reg_val);
	if (ret >= 0)
		*volt_mv = reg2val(SC89602D_VINDPM, reg_val);
	return ret;
}

/* ---- 充电截止电压 (VBAT_REG, 0x31[6:0]) ----
 * volt_mv: 3530~4800mV，10mV 步进，向下取整；POR 默认 4200mV。
 * psy 侧唯一入口: HM_POWER_SUPPLY_PROP_CHARGE_VOLTAGE_MV(fv votable)。 */
static int sc89602d_set_vbat_reg(struct sc89602d_chip *sc, int volt_mv)
{
	return sc89602d_field_write(sc, F_VBAT_REG, val2reg(SC89602D_VBAT_REG, volt_mv));
}

static int sc89602d_get_vbat_reg(struct sc89602d_chip *sc, int *volt_mv)
{
	int reg_val, ret;

	ret = sc89602d_field_read(sc, F_VBAT_REG, &reg_val);
	if (ret >= 0)
		*volt_mv = reg2val(SC89602D_VBAT_REG, reg_val);
	return ret;
}

/* ---- 截止电流 (ITERM) ---- */
static int sc89602d_set_term_curr(struct sc89602d_chip *sc, int curr_ma)
{
	return sc89602d_field_write(sc, F_ITERM, val2reg(SC89602D_ITERM, curr_ma));
}

static int sc89602d_get_term_curr(struct sc89602d_chip *sc, int *curr_ma)
{
	int reg_val, ret;

	ret = sc89602d_field_read(sc, F_ITERM, &reg_val);
	if (ret >= 0)
		*curr_ma = reg2val(SC89602D_ITERM, reg_val);
	return ret;
}

/* ---- 预充电流 (IPRECHG) ---- */
static int sc89602d_set_prechg_curr(struct sc89602d_chip *sc, int ma)
{
	return sc89602d_field_write(sc, F_IPRECHG, val2reg(SC89602D_IPRECHG, ma));
}

static int sc89602d_get_prechg_curr(struct sc89602d_chip *sc, int *ma)
{
	int reg_val, ret;

	ret = sc89602d_field_read(sc, F_IPRECHG, &reg_val);
	if (ret >= 0)
		*ma = reg2val(SC89602D_IPRECHG, reg_val);
	return ret;
}

/* ---- 再充电阈值 (VRECHG) ---- */
__maybe_unused static int sc89602d_set_rechg_volt(struct sc89602d_chip *sc, int mv)
{
	int reg_val;

	if (mv >= 400)
		reg_val = 3;
	else if (mv >= 300)
		reg_val = 2;
	else if (mv >= 200)
		reg_val = 1;
	else
		reg_val = 0;

	return sc89602d_field_write(sc, F_VRECHG, reg_val);
}

/* ---- HIZ 高阻模式 (HIZ_EN, 0x3C bit7) ----
 * enable=true: RBFET/HSFET/LSFET 全关，VBUS 呈高阻，buck 与 REGN 关闭，
 * 系统转由电池经 BATFET 供电（典型用于插入瞬间阻断，或暂停充电省电）。
 * 注意: 插入适配器(VBUS_PRESENT 上升沿)芯片会自动清除此位退出 HIZ；
 * 本接口只写寄存器，不带任何附加动作（原驱动会偷偷改限流，已移除）。 */
static int sc89602d_set_hiz(struct sc89602d_chip *sc, bool enable)
{
	return sc89602d_field_write(sc, F_HIZ_EN, enable ? 1 : 0);
}

static int sc89602d_get_hiz(struct sc89602d_chip *sc, bool *enable)
{
	int reg_val, ret;

	ret = sc89602d_field_read(sc, F_HIZ_EN, &reg_val);
	if (ret >= 0)
		*enable = !!reg_val;
	return ret;
}

/* ---- 看门狗 ----
 * 喂狗: 写 1 到 WD_TIMER_RST（硬件自动清零）。在超时周期内任意时刻调用即可。
 * 警告: 看门狗超时会把全部寄存器恢复默认值（充电电压退回 4.2V、
 * 限流退回 500mA 并退出 host mode）！超时值由 DT wdt-timer 在 init 配置。
 * 喂狗挂在本驱动 poll 轮询(在线 poll-period-ms/离线 30s, 均小于最小
 * 40s 档, 见 poll_work_handler); 休眠窗口由 suspend 关狗/resume 重开
 * 覆盖(见各自函数), 不存在无喂狗者的时间窗 */
static int sc89602d_kick_wdt(struct sc89602d_chip *sc)
{
	return sc89602d_field_write(sc, F_WD_TIMER_RST, 1);
}

/* ---- ship mode (BATFET_DIS, 0x3B bit1) ----
 * 数据手册 Table 11.2.11: 1 = Turn off BATFET（进船运模式），0 = 允许打开。
 * 退出船运模式：插适配器 / 清 BIT / 写 REG_RST / QON 拉低。
 * （原 89601P 驱动写 !en 是 bug，已修正为直接写 en） */
__maybe_unused static int sc89602d_set_shipmode(struct sc89602d_chip *sc, bool en)
{
	return sc89602d_field_write(sc, F_BATFET_DIS, en ? 1 : 0);
}

__maybe_unused static int sc89602d_get_shipmode(struct sc89602d_chip *sc, bool *en)
{
	int reg_val, ret;

	ret = sc89602d_field_read(sc, F_BATFET_DIS, &reg_val);
	if (ret >= 0)
		*en = !!reg_val;
	return ret;
}

/* ---- 芯片寄存器复位 ----
 * 写 REG_RST：全部寄存器回默认值并复位安全定时器，
 * 相当于让芯片回到 POR 状态（也会清掉船运模式的 BATFET_DIS） */
__maybe_unused static int sc89602d_reset(struct sc89602d_chip *sc)
{
	return sc89602d_field_write(sc, F_REG_RST, 1);
}

/* ---- ADC 读取（6 通道, 读透缓存）----
 * 手册 §10.9 与 0x0F(Table10): ADC_RATE=1 为单次模式(init 固定),
 * ADC_EN 写 1 启动一轮全通道转换, 每通道 2ms, 完成后 ADC_EN 自动
 * 清零. 全部通道同轮更新, 快照整批一个时间戳.
 *
 * sc89602d_adc_read(): age <= max_age_ms 命中缓存, 并发读者在刷新
 * 窗口(~22ms)排队, 排队即去重; 传 max_age_ms=0 强制现读. 刷新失败
 * (VBUS/VBAT 双欠压 ADC 不转换 / suspend 拒 I2C 等)保留并返回旧
 * 快照, 从未成功过才报 -ENODATA.
 * 返回值单位: VBUS/VBAT=mV, IBUS/IBAT=mA, TSBAT=NTC 百分比×1000
 * (392 即 0.392%), TDIE=°C; IBUS 在 OTG 方向 LSB 不同(12.6mA vs
 * 11.4mA), 按正向换算.
 * 只能在进程上下文调用(刷新会 msleep). */
static int sc89602d_adc_refresh(struct sc89602d_chip *sc)
{
	uint8_t reg[2];
	int i, raw, ret;

	ret = sc89602d_field_write(sc, F_ADC_EN, 1);
	if (ret < 0)
		return ret;
	msleep(20);             /* 6 通道 x 2ms + 裕量 */

	for (i = 0; i < SC89602D_ADC_MAX; i++) {
		ret = sc89602d_read_bytes(sc, adc_reg_desc[i].reg,
				adc_reg_desc[i].len, reg);
		if (ret < 0)
			goto out;       /* 半途失败: 快照不提交, 旧值继续可用 */

		raw = adc_reg_desc[i].len == 1 ? reg[0] : (reg[0] << 8 | reg[1]);
		sc->adc_snap.val[i] = raw * adc_calc_param[i].step
			/ adc_calc_param[i].ratio;
	}

	/* TDIE: LSB 3.5°C, 8bit 无符号; 换算 TDIE(°C) = code*3.5 - 171
	 * (-40°C 对应 code≈37, 不是 code 0), 取自 vendor 参考驱动
	 * scv89601p_charger.c 的 __scv89601p_get_adc()(*val -= 171)。
	 * 此前按 -40 偏移换算, 结温被整体抬高 131°C(日志 tboard≈
	 * 1660/1700 即 166/170°C) */
	sc->adc_snap.val[SC89602D_ADC_TDIE] -= 171;

	sc->adc_snap.jiffies = jiffies;
	sc->adc_snap.valid = true;
out:
	/* 完成后硬件自清零; 双欠压不转换时残留 1, 防御性关掉——
	 * 失败路径同样要清(残留位会让下次使能语义含糊), 全路径生效 */
	sc89602d_field_write(sc, F_ADC_EN, 0);
	return ret;
}

static int sc89602d_adc_read(struct sc89602d_chip *sc,
		enum sc89602d_adc_channel chan,
		unsigned int max_age_ms, int *val)
{
	int ret = 0;

	if (chan >= SC89602D_ADC_MAX || !val)
		return -EINVAL;

	mutex_lock(&sc->adc_lock);
	if (!sc->adc_snap.valid ||
			jiffies_to_msecs(jiffies - sc->adc_snap.jiffies) > max_age_ms) {
		if (sc89602d_adc_refresh(sc) < 0 && sc->adc_snap.valid)
			hm_err_ratelimited("adc refresh failed, serving stale snapshot\n");
	}

	if (sc->adc_snap.valid)
		*val = sc->adc_snap.val[chan];
	else
		ret = -ENODATA;
	mutex_unlock(&sc->adc_lock);

	return ret;
}

/* ---- 充电状态 ----
 * 读 CHG_STAT(0x42[7:5]) 映射为 psy 标准状态:
 *   涓流/预充/CC/CV → CHARGING, 充电终止(101) → FULL,
 *   未充电 → NOT_CHARGING, OTG 中(VBUS_STAT=111) → DISCHARGING。
 * psy 侧入口: HM_POWER_SUPPLY_PROP_CHG_STATUS(值沿用本枚举)。 */
static int sc89602d_get_charge_status(struct sc89602d_chip *sc, int *psy_stat)
{
	int ret, chg_stat, vbus_stat;

	ret = sc89602d_field_read(sc, F_CHG_STAT, &chg_stat);
	ret |= sc89602d_field_read(sc, F_VBUS_STAT, &vbus_stat);
	if (ret < 0)
		return ret;

	if (vbus_stat == VBUS_STAT_OTG) {
		*psy_stat = POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	}

	switch (chg_stat) {
		case CHG_STAT_NOT_CHARGE:
			*psy_stat = POWER_SUPPLY_STATUS_NOT_CHARGING;
			break;
		case CHG_STAT_TRICKLE_CHARGE:
		case CHG_STAT_PRE_CHARGE:
		case CHG_STAT_FAST_CHARGE_CCMODE:
		case CHG_STAT_FAST_CHARGE_CVMODE:
			*psy_stat = POWER_SUPPLY_STATUS_CHARGING;
			break;
		case CHG_STAT_CHARGE_DONE:
			*psy_stat = POWER_SUPPLY_STATUS_FULL;
			break;
		default:
			*psy_stat = POWER_SUPPLY_STATUS_UNKNOWN;
			break;
	}

	return 0;
}

/* ---- VBUS 在位 ---- */
static int sc89602d_get_vbus_present(struct sc89602d_chip *sc, bool *present)
{
	int reg_val, ret;

	ret = sc89602d_field_read(sc, F_VBUS_PRESENT_STAT, &reg_val);
	if (ret >= 0)
		*present = !!reg_val;
	return ret;
}

/* ---- OTG 故障状态 ---- */
__maybe_unused static int sc89602d_get_otg_fault(struct sc89602d_chip *sc, bool *fault)
{
	int reg_val, ret;

	ret = sc89602d_field_read(sc, F_BOOST_FAULT_STAT, &reg_val);
	if (ret >= 0)
		*fault = !!reg_val;
	return ret;
}

/* ---- BC1.2 同步检测与 DPDM 原始硬件操作 ----
 * 强制检测+等待+取结果见 run_bc12_detect；DP/DM 驱动电平为单步硬件动作。
 */
static int sc89602d_get_vbus_type(struct sc89602d_chip *sc, int *type);
static int sc89602d_set_dp_drive(struct sc89602d_chip *sc, int val);
static int sc89602d_set_dm_drive(struct sc89602d_chip *sc, int val);

/* DP/DM 驱动电平编码（0x91 DP_DRIVE/DM_DRIVE，数据手册 Table 11.3.2），
 * QC2.0 信令用的电平组合就在这几档里 */
#define SC89602D_DPDM_HIZ      0x0
#define SC89602D_DPDM_PULLDN   0x1
#define SC89602D_DPDM_0P6V     0x2
#define SC89602D_DPDM_2P0V     0x3
#define SC89602D_DPDM_2P7V     0x4
#define SC89602D_DPDM_3P3V     0x5

/* ---- DPDM 通路切换(把 D+/D- 交给充电 IC 或还给 AP) ----
 * 连接器上的 D+/D- 经 SoC 的 DPDM 开关在 AP USB PHY 与本芯片之间
 * 复用。做 BC1.2/QC 时必须切到充电侧: AP PHY 在位时 D+ 上拉(1.5k)
 * / D- 下拉会把本芯片驱动的 0.6V 握手电平顶掉, BC1.2 主检测还可能
 * 靠适配器短接 D+/D- 侥幸通过, 但 QC 适配器根本看不到 0.6V 握手,
 * 表现为 DM ack 永远 miss、9V 升不上去。枚举(SDP/CDP)与 OTG 必须
 * 切回 AP。等价于 MTK 平台的 Charger_Detect_Init()/Release()
 * (mt6360/sgm41516d 同样用 usb2-phy 的 BC11 模式实现)。
 * DT 没有 phys 属性时 usb_phy 为 NULL, 本函数返回 -ENODEV 成为空操作 */
static int sc89602d_dpdm_switch(struct sc89602d_chip *sc, bool to_chg)
{
	int mode = to_chg ? SC89602D_PHY_MODE_BC11_SET :
			    SC89602D_PHY_MODE_BC11_CLR;
	int ret;

	if (!sc->usb_phy)
		return -ENODEV;

	ret = phy_set_mode_ext(sc->usb_phy, PHY_MODE_USB_DEVICE, mode);
	if (ret)
		hm_warn("dpdm switch(%s) fail: %d\n",
				to_chg ? "chg" : "usb", ret);

	return ret;
}

/* ---- 强制 BC1.2 检测 + 等待结果（同步组合接口）----
 * 流程：写 FORCE_INDET 启动硬件检测 → 轮询 INPUT_DET_DONE_FLAG
 * （读清零位，每次检测完成重新置 1，本函数独占消费）→ 读 VBUS_STAT
 * 映射为 psy 标准充电类型。
 *
 * wait_ms: 等待超时，<=0 表示自动——按 HVDCP_EN 配置取 3500ms(开)/
 * 1000ms(关)。BC1.2 基础流程(DCD+主/次检测)约 900ms，HVDCP 握手最长
 * 约 3.4s，检测时长不定，因此不能固定延时，必须等完成标志。
 *
 * *type 返回 psy 标准充电类型：
 *   SDP            → POWER_SUPPLY_TYPE_USB
 *   CDP            → POWER_SUPPLY_TYPE_USB_CDP
 *   DCP/HVDCP/非标 → POWER_SUPPLY_TYPE_USB_DCP
 *   无输入/未知适配器/OTG → POWER_SUPPLY_TYPE_UNKNOWN
 *   （OTG 在 psy 无对应类型；需要区分 OTG/无输入/未知时请读原始
 *    VBUS_STAT(0x94[7:5]) 或用 STATUS=DISCHARGING 判断 OTG）
 * 返回值: 0=检测完成；-ETIMEDOUT=超时（*type 仍尽力填充当前值，
 * 注意未完成时结果是 UNKNOWN/旧值，调用方需结合返回码判断）；
 * 其余为 I2C 错误。
 * 只能在进程上下文调用（内部周期性 sleep）；同一时刻只允许一个调用者。
 * 异步路径仍可用：检测完成由 INT 下半部上报 uevent，上层读 psy 的
 * TYPE 属性即可，无需调用本接口。 */
static int sc89602d_run_bc12_detect(struct sc89602d_chip *sc,
		int wait_ms, int *type)
{
	int done = 0;
	int elapsed = 0;
	int ret;

	if (!type)
		return -EINVAL;

	/* 先占住 det_done 的消费权，再启动检测 */
	atomic_set(&sc->bc12_sync_wait, 1);

	/* 清残留完成标志(读清): 插入时 AUTO_INDET 可能已完成并把
	 * done 锁存为 1, 不先消费掉会被第一轮轮询偷走, 立刻拿到
	 * 过期的 VBUS_STAT(旧值/检测中 000) */
	ret = sc89602d_field_read(sc, F_INPUT_DET_DONE_FLAG, &done);
	if (ret < 0)
		goto out;
	done = 0;

	/* 硬件序列只做 BC1.2(F_HVDCP_EN 已强制 0, 见 init_device),
	 * 预算 1s 覆盖 BC1.2 规范 DCD 超时(tDCD_TIMEOUT 900ms)+检测 */
	if (wait_ms <= 0)
		wait_ms = 1000;

	/* DP/DM 释放到 Hi-Z 作为检测起点: 0x91 驱动器若残留电平(如上
	 * 次 QC 握手失败停在请求码上), 会与检测期间芯片内部注入的
	 * DCD 电流源/主检测电压源打架, 结果失真 */
	ret = sc89602d_set_dp_drive(sc, SC89602D_DPDM_HIZ);
	if (ret < 0)
		goto out;
	ret = sc89602d_set_dm_drive(sc, SC89602D_DPDM_HIZ);
	if (ret < 0)
		goto out;

	/* 检测期间 DPDM 必须归充电侧(见 sc89602d_dpdm_switch), 否则
	 * AP PHY 的上拉/下拉会污染 DCD 与主/次检测 */
	sc89602d_dpdm_switch(sc, true);

	/* 启动硬件检测（完成后 FORCE_INDET 位由硬件自动清零） */
	ret = sc89602d_field_write(sc, F_FORCE_INDET_EN, 1);
	if (ret < 0)
		goto out;

	/* 轮询完成标志，25ms 间隔 */
	while (elapsed < wait_ms) {
		msleep(25);
		elapsed += 25;
		ret = sc89602d_field_read(sc, F_INPUT_DET_DONE_FLAG, &done);
		if (ret < 0)
			goto out;
		if (done)
			break;
	}

	/* 读结果并映射为 psy 充电类型；未完成时 VBUS_STAT 是 000 或旧值，
	 * 映射出来是 UNKNOWN，靠返回码区分 */
	ret = sc89602d_get_vbus_type(sc, type);

	/* SDP/CDP 马上要交给 AP 枚举, DPDM 立即还回去(必须在框架
	 * 上报 extcon 之前); DCP 类保持充电侧, 后续 QC 握手还要用 */
	if (ret >= 0 && *type != HM_POWER_SUPPLY_TYPE_USB_DCP &&
			*type != HM_POWER_SUPPLY_TYPE_USB_HVDCP)
		sc89602d_dpdm_switch(sc, false);

out:
	atomic_set(&sc->bc12_sync_wait, 0);
	if (ret >= 0 && !done) {
		hm_info("bc12 detect timeout after %dms, type=%d\n",
				wait_ms, *type);
		return -ETIMEDOUT;
	}
	return ret;
}

static int sc89602d_set_dp_drive(struct sc89602d_chip *sc, int val)
{
	return sc89602d_field_write(sc, F_DP_DRIVE, val);
}

static int sc89602d_set_dm_drive(struct sc89602d_chip *sc, int val)
{
	return sc89602d_field_write(sc, F_DM_DRIVE, val);
}

/* ---- HVDCP(QC2.0) 开关：en=true 握手并请求 9V，false 退出高压回 5V ----
 * 前提：BC1.2 检测已完成且适配器判定为 DCP 类，否则返回 -EOPNOTSUPP。
 *
 * en=true 流程（QC2.0 规范握手，软件接管 DPDM）：
 *   0) 确认 DPDM 在本芯片侧(见 sc89602d_dpdm_switch); 不在就切,
 *      否则握手电平被 AP PHY 顶掉, 后面全部白做
 *   1) DP=0.6V + DM=Hi-Z 持续 1.3s（规范 >=1.25s）
 *   2) DP 保持 0.6V 不放: 适配器进 continuous mode 后自行驱动
 *      DM=0.6V 作为 ack；等 tDM_SRC_ON 后读 DM 比较器留痕
 *      （DM_IN5=0.425V 置位 且 DM_IN1=1V 清零 ≈ 0.6V）——
 *      DRAFT 手册未注明比较器极性, 只做日志不做门禁, 结论以第 4
 *      步 VBUS 实测为准。注意: 这里不能先释放 DP(旧实现如此),
 *      规范握手全程 DP 保持 0.6V, 中途掉落属于规范外动作
 *   3) DP=3.3V + DM=0.6V = 9V 请求码。规范电压表: 5V=D+0.6/D-0,
 *      9V=D+3.3/D-0.6, 12V=D+0.6/D-0.6
 *   4) 轮询 VBUS 电压确认升压（>7.5V，适配器典型几十 ms 内切换），
 *      确认不了（适配器不支持 QC）返回 -ETIMEDOUT，适配器保持
 *      5V 无副作用
 * en=false 流程：当前适配器不是 DCP(即 SDP/CDP，DPDM 在 AP 侧
 *   枚举中)时只清充电侧驱动电平，不切通路不摆码——恢复 5V 对它们
 *   无意义，而 DP 0.6V 会顶掉枚举。DCP 会话则先摆 5V 请求码
 *   (DP=0.6V+DM=0) 60ms 让适配器立即回 5V（直接全释放需等规范
 *   tDISABLE~2s 才退出 QC），再释放 DP/DM，最后尽力轮询 VBUS
 *   回落 <5.5V（不做门禁）。
 *   DM 必须是 0/down 而不是 0.6V: DP0.6+DM0.6 是 12V 请求码,
 *   9V 轨上切 12V 会直接顶到 VBUS_OVP(本板 11V)把输入打掉。
 *
 * 注意：
 * - 只能在进程上下文调用（内部 sleep 约 1.4~2.2s）
 * - 升压成功后 VBUS_STAT 不变化（FSM 不跟踪手动握手），类型回读仍是 DCP，
 *   当前输入电压请读 VBUS ADC
 * - 与 DTS 的 hvdcp-en 自动握手二选一使用，不要同时开（避免争抢 DPDM）
 * - 拔出适配器硬件自动复位 DPDM，无需手动退出 */
static int sc89602d_set_hvdcp(struct sc89602d_chip *sc, bool en)
{
	int type = 0, vbus_mv = 0;
	int dm_425mv = 0, dm_1v = 0;
	int tries;
	int ret;

	if (en) {
		ret = sc89602d_get_vbus_type(sc, &type);
		if (ret < 0)
			return ret;
		if (type != HM_POWER_SUPPLY_TYPE_USB_DCP) {
			hm_info("hvdcp: adapter type %d not DCP, skip\n", type);
			return -EOPNOTSUPP;
		}

		/* 0) 握手前确保 DPDM 在充电侧(BC1.2 结论是 DCP 时本就在,
		 * 这里兜底失去切换会话/恢复路径) */
		sc89602d_dpdm_switch(sc, true);

		/* 1) 起点干净: 两线先都释放到 Hi-Z——残留驱动电平(上次
		 * 会话/失败尝试留下的请求码)会让适配器直接读到错码 */
		ret = sc89602d_set_dp_drive(sc, SC89602D_DPDM_HIZ);
		if (ret < 0)
			return ret;
		ret = sc89602d_set_dm_drive(sc, SC89602D_DPDM_HIZ);
		if (ret < 0)
			return ret;
		/* DP=0.6V 持续 1.3s (规范 >=1.25s), 期间 DM 保持 Hi-Z:
		 * 适配器计时窗口里判的就是 "DP=0.6V, DM≈0" */
		ret = sc89602d_set_dp_drive(sc, SC89602D_DPDM_0P6V);
		if (ret < 0)
			return ret;
		msleep(1300);

		/* 2) DP 保持 0.6V 不放(见上方注释), 等适配器驱动 DM=0.6V */
		msleep(60);				/* tDM_SRC_ON 量级 */

		/* ack 留痕(不做门禁): DM 落 0.425V~1V 比较器窗口即 ≈0.6V */
		sc89602d_field_read(sc, F_DM_IN5, &dm_425mv);
		sc89602d_field_read(sc, F_DM_IN1, &dm_1v);
		hm_info("hvdcp: DM ack (0.425-1V window) %s\n",
				(dm_425mv && !dm_1v) ? "hit" :
				"miss (ordinary DCP?)");

		/* 3) 9V 请求码: DP=3.3V + DM=0.6V
		 * (适配器本就在驱 DM=0.6V, 主动再驱同电平确保请求码完整)
		 * 顺序: 先 DP 后 DM(同 MTK qc.c set_qc_9v)。反过来先在
		 * DP=0.6V 时把 DM 拉到 0.6V, 中间态 DP0.6+DM0.6 正是
		 * 12V 请求码, 部分适配器会瞬时响应顶到 vac-ovp */
		ret = sc89602d_set_dp_drive(sc, SC89602D_DPDM_3P3V);
		if (ret < 0)
			return ret;
		ret = sc89602d_set_dm_drive(sc, SC89602D_DPDM_0P6V);
		if (ret < 0)
			return ret;

		/* 4) 验证：轮询 VBUS 电压，适配器完成切换即确认。
		 * VBUS 正在爬升, max_age 传 0 强制现读, TTL 命中会拿到
		 * 握手前的旧值造成误判 */
		for (tries = 0; tries < 10; tries++) {
			msleep(25);
			ret = sc89602d_adc_read(sc, SC89602D_ADC_VBUS, 0, &vbus_mv);
			if (ret < 0)
				break;
			if (vbus_mv > 7500) {
				hm_info("hvdcp 9v confirmed, vbus=%dmV\n", vbus_mv);
				return 0;
			}
		}
		hm_info("hvdcp 9v not confirmed (adapter no QC?), vbus=%dmV\n",
				vbus_mv);
		/* 请求码还挂在 DP/DM 上——非 QC 适配器不理会它, 但留着
		 * 会污染后续 BC1.2(见 run_bc12_detect 的起点释放)与下一
		 * 轮握手, 尽力释放; 优雅退出(5V 码先行)归 set_hvdcp(false)
		 * /框架安全缺省 */
		sc89602d_set_dp_drive(sc, SC89602D_DPDM_HIZ);
		sc89602d_set_dm_drive(sc, SC89602D_DPDM_HIZ);
		return -ETIMEDOUT;
	}

	/* SDP/CDP 会话: DPDM 在 AP USB PHY 侧, 枚举/数据传输正用着。
	 * 框架收尾对每种协议都会投 HVDCP_ENABLE=0, 5V 会话也不例外;
	 * 这时既不能切通路也不能摆码——DP 被拉到 0.6V 会顶掉 AP 的
	 * 枚举(adb/枚举窗口被这 60~600ms 打断)。适配器本就没进 QC,
	 * 退出流程对它们无意义, 只清掉充电侧残留的驱动电平。 */
	ret = sc89602d_get_vbus_type(sc, &type);
	if (ret < 0 || type != HM_POWER_SUPPLY_TYPE_USB_DCP) {
		sc89602d_set_dp_drive(sc, SC89602D_DPDM_HIZ);
		sc89602d_set_dm_drive(sc, SC89602D_DPDM_HIZ);
		return 0;
	}

	/* 退出高压：先摆 5V 请求码(DP=0.6V + DM=0/pull-down) 60ms,
	 * 适配器立即回 5V(比直接释放快得多), 然后释放 DP/DM 进入
	 * 普通 DCP 状态。摆之前确认 DPDM 在充电侧, 否则码发不出去,
	 * 适配器要等 tDISABLE(~2s)才自己回 5V。
	 * DM 不能给 0.6V: DP0.6+DM0.6 是 12V 请求码(旧实现的注释写
	 * "5V 码"是错的), 9V 轨上切 12V 会顶到本板 vac-ovp=11V,
	 * 适配器升压的几十 ms 内就把输入打掉。对齐 MTK qc.c 的
	 * set_qc_5v 与旧驱动的 set_hvdcp_5v(DP 0.6V + DM 拉低)。
	 * 顺序: 先 DM 拉低再 DP 0.6V——从 9V(DP3.3+DM0.6)状态先动
	 * DP 会经过中间态 DP0.6+DM0.6(=12V 码), 先撤 DM 只经过
	 * (3.3, 0) 这种无效码, 适配器忽略/直接回 5V, 不会误升压 */
	sc89602d_dpdm_switch(sc, true);
	sc89602d_set_dm_drive(sc, SC89602D_DPDM_PULLDN);
	sc89602d_set_dp_drive(sc, SC89602D_DPDM_0P6V);
	msleep(60);
	sc89602d_set_dp_drive(sc, SC89602D_DPDM_HIZ);
	ret = sc89602d_set_dm_drive(sc, SC89602D_DPDM_HIZ);
	if (ret < 0)
		return ret;

	/* 尽力等待 VBUS 回落 <5.5V(典型几十 ms); 超时不报错, 调用方
	 * 后续操作自带 settle 窗 */
	for (tries = 0; tries < 10; tries++) {
		msleep(25);
		if (sc89602d_adc_read(sc, SC89602D_ADC_VBUS, 0, &vbus_mv) < 0)
			break;
		if (vbus_mv < 5500) {
			hm_info("hvdcp exit, vbus back to %dmV\n", vbus_mv);
			break;
		}
	}

	return 0;
}

/* ---- 寄存器 dump（调试用）----
 * 按 HK/BUCK/DPDM 三段打印全量寄存器（每行 8 个），末尾附一行
 * 关键参数解码摘要。I2C 逐字节读取（区间内存在未定义地址，
 * multi-read 会 NACK，不能整段连续读）。
 * 进程上下文调用；失败地址打印 "--" 不中断。
 * 适合调试期周期性打印或故障事件触发，量产建议关闭周期打印 */
static const char * const sc89602d_chg_stat_str[] = {
	"IDLE", "TRKL", "PRE", "CC", "CV", "DONE", "RSV", "RSV"
};
static const char * const sc89602d_vbus_stat_str[] = {
	"NONE", "SDP", "CDP", "DCP", "HVDCP", "UNKN", "NONSTD", "OTG"
};
static const char * const sc89602d_wd_str[] = {
	"off", "40s", "80s", "160s"
};

static void sc89602d_dump_regs(struct sc89602d_chip *sc)
{
	static const struct { uint8_t start, end; const char *name; } sect[] = {
		{0x04, 0x0F, "HK"},
		{0x30, 0x5F, "BK"},
		{0x90, 0x9E, "DP"},
	};
	uint8_t val, ctrl1_r = 0, wd_r = 0;
	char buf[48];
	int i, addr, col, len;
	int chg_stat = 0, vbus_stat = 0;
	int iindpm_r = 0, ichg_r = 0, vreg_r = 0, iterm_r = 0;

	for (i = 0; i < ARRAY_SIZE(sect); i++) {
		for (addr = sect[i].start; addr <= sect[i].end; addr += 8) {
			len = snprintf(buf, sizeof(buf), "%-2s %02X:", sect[i].name, addr);
			for (col = 0; col < 8 && addr + col <= sect[i].end; col++) {
				if (sc89602d_i2c_read_byte(sc, addr + col, &val) == 0)
					len += snprintf(buf + len, sizeof(buf) - len, " %02X", val);
				else
					len += snprintf(buf + len, sizeof(buf) - len, " --");
			}
			hm_info("%s", buf);
		}
	}

	/* 关键参数摘要（寄存器直读 + 换算，不含 ADC，dump 保持轻量） */
	sc89602d_field_read(sc, F_CHG_STAT, &chg_stat);
	sc89602d_field_read(sc, F_VBUS_STAT, &vbus_stat);
	sc89602d_i2c_read_byte(sc, 0x3C, &ctrl1_r);
	sc89602d_i2c_read_byte(sc, 0x07, &wd_r);
	sc89602d_field_read(sc, F_IINDPM, &iindpm_r);
	sc89602d_field_read(sc, F_ICC, &ichg_r);
	sc89602d_field_read(sc, F_VBAT_REG, &vreg_r);
	sc89602d_field_read(sc, F_ITERM, &iterm_r);

	/* BIT() 是 1UL, uint8_t & unsigned long 的运算结果是
	 * unsigned long, 与 %d 不匹配(-Wformat 在 -Werror 下是硬
	 * 错误); 三位都是 0/1, 统一转 int */
	hm_info("SUMMARY: chg=%s type=%s | CHG_EN=%d HIZ=%d OTG=%d WD=%s | IINDPM=%dmA ICHG=%dmA VREG=%dmV ITERM=%dmA | i2c err rd=%u wr=%u\n",
			sc89602d_chg_stat_str[chg_stat & 7],
			sc89602d_vbus_stat_str[vbus_stat & 7],
			(int)(ctrl1_r & BIT(0)), (ctrl1_r >> 7) & 1,
			(ctrl1_r >> 1) & 1,
			sc89602d_wd_str[wd_r & 3],
			reg2val(SC89602D_IINDPM, iindpm_r),
			reg2val(SC89602D_ICHG, ichg_r),
			reg2val(SC89602D_VBAT_REG, vreg_r),
			reg2val(SC89602D_ITERM, iterm_r),
			sc->i2c_rd_err_cnt, sc->i2c_wr_err_cnt);
}

/* ---- 器件识别 ---- */
static bool sc89602d_detect_device(struct sc89602d_chip *sc)
{
	int ret, val;

	ret = sc89602d_field_read(sc, F_PN, &val);
	if (ret < 0 || val != SC89602D_PN_NUM) {
		hm_err("not find sc89602d, part_no = %d, ret = %d\n", val, ret);
		return false;
	}

	sc->dev_id = val;
	return true;
}

/**********************power supply*********************/
/*
 * psy 接口使用说明（供上层 hm 模块参考）：
 *
 * 本 psy 已全 HM 协议化: set/get 的所有属性均为 HM_*, 不暴露任何
 * 标准属性, sysfs 上无属性文件(仅保留 uevent 通知), 只能经
 * HM_PSY_GET/SET_PROP(内核态)读写. 单位: 电压 mV/电流 mA 直传
 * (hm 框架约定, 见 hm_psy.h), 枚举/开关类无单位.
 *
 * 状态类(只读):
 *   CHG_STATUS      充电状态, 值为 POWER_SUPPLY_STATUS_* 枚举
 *   VBUS_PRESENT    VBUS 在位 0/1
 *   VBUS_TYPE       输入源类型, enum hm_power_supply_type(可表达 HVDCP)
 *   TSBAT_ZONE      电池 NTC 热分区, enum hm_jeita_zone
 *   VINDPM_HIT      输入压降折返 0/1(0x43 b0 实时位, 扫描判档用)
 *
 * 实测类(只读, ADC 读透缓存, TTL 缺省 100ms):
 *   VBUS_MV/IBUS_MA/VBAT_MV/IBAT_MA
 *
 * 检测命令口(写, 框架检测管线触发, 转发驱动现成同步接口):
 *   BC12_START      触发一次同步 BC1.2 检测(阻塞~1s), 结果读 VBUS_TYPE
 *   HVDCP_ENABLE    1=QC2.0 握手(阻塞~2s, 返回码即成败) 0=退回 5V
 *
 * 配置类(可写可回读, 回读=寄存器配置值非实测):
 *   PRECHG_MA           → IPRECHG   预充电流(框架暂不仲裁)
 *   INPUT_CURRENT_MA    → IINDPM    输入(IBUS)限流   (icl votable)
 *   CHARGE_CURRENT_MA   → ICHG_CC   充电电流         (ichg votable)
 *   CHARGE_VOLTAGE_MV   → VBAT_REG  充电截止电压     (fv votable)
 *   ITERM_MA            → ITERM     充电截止电流     (iterm votable)
 *   VINDPM_MV           → VINDPM    输入压降门限     (vindpm votable)
 *   CHARGING_ENABLED    → CHG_EN    充电使能 0/1     (chg_disable 取反)
 *   INPUT_SUSPEND       → HIZ_EN    输入挂起 0/1=HIZ (chg_suspend)
 *
 * OTG 不在 psy 上开: BOOST_EN 只由 "usb-otg-vbus" regulator 开关
 * (extcon HOST 模式), 输出档位由 DT(scv89601p,vboost/iboost)init
 * 配置; psy 只提供 OTG_OUT_ON 只读快照给 hm-charger 判源,
 * OTG_SESSION 反向由本驱动写入 hm-charger(见 sc89602d_otg_notify)。
 *
 * 每个控制目标唯一入口; 超量程钳位, 档间值向下取最近档。
 * 休眠期间实测值返回休眠前最后快照(本驱动 suspend 后拒 I2C,
 * 读透缓存回退旧值)。
 * 用户空间入口是 hm-charger 的 usb psy(标准 ABI, x1000 换算)。
 */
/* ---- 输入源类型（直读 0x94[7:5] VBUS_STAT, 映射 enum hm_power_supply_type） ----
 * HM 类型可忠实表达 HVDCP(标准 POWER_SUPPLY_TYPE_* 没有 HVDCP 档);
 * 非标分压适配器(NONSTAND)按 DCP 类处理; OTG/未知/无输入 → UNKNOWN。
 * 注意: BC1.2 检测未完成时 VBUS_STAT 是 000，映射结果为 UNKNOWN，
 * 需要确定完成请用 run_bc12_detect 或等下半部的 uevent */
static int sc89602d_get_vbus_type(struct sc89602d_chip *sc,
		int *type)
{
	int reg_val, ret;

	ret = sc89602d_field_read(sc, F_VBUS_STAT, &reg_val);
	if (ret < 0)
		return ret;

	switch (reg_val) {
		case VBUS_STAT_SDP:
			*type = HM_POWER_SUPPLY_TYPE_USB;
			break;
		case VBUS_STAT_CDP:
			*type = HM_POWER_SUPPLY_TYPE_USB_CDP;
			break;
		case VBUS_STAT_DCP:
		case VBUS_STAT_NONSTAND:
			*type = HM_POWER_SUPPLY_TYPE_USB_DCP;
			break;
		case VBUS_STAT_HVDCP:
			*type = HM_POWER_SUPPLY_TYPE_USB_HVDCP;
			break;
		default:
			*type = HM_POWER_SUPPLY_TYPE_UNKNOWN;
			break;
	}

	return 0;
}

/* ---- 电池 NTC 热分区(直读 TSBAT 状态位, 映射 enum hm_jeita_zone) ----
 * HOT/COLD=严重区(芯片侧硬件已停充), WARM/COOL=降压浮充区,
 * NORMAL=正常; 输出可供上层 JEITA 策略直接消费。
 * 注意: 判定用的是 0x0C TSBAT_HOT/COLD_STAT + 0x43 TSBAT_WARM/COOL_STAT
 * 硬件实时状态位, 精度受档位限制, 非 NTC 电压连续值(TSBAT_ADC 另有) */
/* ---- TSBAT NTC 温度换算 ----
 * TSBAT ADC 输出 V(TSBAT)/REGN 千分比; 经 NTC 分压模型换算成温度。
 * 查表+线性插值, 表按 103AT(R25=10k, B=3435) + 10k 上拉(至 REGN,
 * NTC 下拉到地)标准网络生成; TODO(板级): 如实装网络不同, 加 DT
 * 覆盖(自定义表或 pullup/B 参数)。 */
static const struct {
	int pm;		/* V(TSBAT)/REGN, 千分比(降序) */
	int dc;		/* 对应温度, 0.1°C */
} tsbat_ntc_tbl[] = {
	{ 950, -300 },	{ 886, -200 },	{ 823, -100 },
	{ 742,     0 },	{ 647,  100 },	{ 549,  200 },
	{ 500,  250 },	{ 453,  300 },	{ 365,  400 },
	{ 282,  500 },	{ 221,  600 },	{ 150,  700 },
};

static int sc89602d_get_tsbat_temp_dc(struct sc89602d_chip *sc, int *dc)
{
	int pm = 0, i;

	if (sc89602d_adc_read(sc, SC89602D_ADC_TSBAT, sc->adc_ttl_ms, &pm))
		return -ENODATA;

	/* 表按 pm 降序: 首个 pm >= 读数的档做下界, 与后一档插值 */
	for (i = 0; i < ARRAY_SIZE(tsbat_ntc_tbl); i++)
		if (tsbat_ntc_tbl[i].pm <= pm)
			break;
	if (i == 0) {			/* 超高温端: 钳到表首 */
		*dc = tsbat_ntc_tbl[0].dc;
		return 0;
	}
	if (i == ARRAY_SIZE(tsbat_ntc_tbl)) {	/* 超低温端: 钳到表尾 */
		*dc = tsbat_ntc_tbl[ARRAY_SIZE(tsbat_ntc_tbl) - 1].dc;
		return 0;
	}

	{
		const int pm_hi = tsbat_ntc_tbl[i - 1].pm;
		const int dc_hi = tsbat_ntc_tbl[i - 1].dc;
		const int pm_lo = tsbat_ntc_tbl[i].pm;
		const int dc_lo = tsbat_ntc_tbl[i].dc;

		*dc = dc_lo + (dc_hi - dc_lo) * (pm - pm_lo) / (pm_hi - pm_lo);
	}
	return 0;
}

static int sc89602d_get_tsbat_zone(struct sc89602d_chip *sc,
		int *zone)
{
	int hot = 0, cold = 0, warm = 0, cool = 0;
	int ret;

	ret = sc89602d_field_read(sc, F_TSBAT_HOT_STAT, &hot);
	ret |= sc89602d_field_read(sc, F_TSBAT_COLD_STAT, &cold);
	ret |= sc89602d_field_read(sc, F_TSBAT_WARM_STAT, &warm);
	ret |= sc89602d_field_read(sc, F_TSBAT_COOL_STAT, &cool);
	if (ret < 0)
		return ret;

	if (hot)
		*zone = JEITA_HOT;
	else if (cold)
		*zone = JEITA_COLD;
	else if (warm)
		*zone = JEITA_WARM;
	else if (cool)
		*zone = JEITA_COOL;
	else
		*zone = JEITA_NORMAL;

	return 0;
}

static int sc89602d_get_property(struct power_supply *psy,
		enum power_supply_property psp,
		union power_supply_propval *val)
{
	struct sc89602d_chip *sc = power_supply_get_drvdata(psy);
	int ret = 0;
	bool bval;

	/* 全 HM 协议属性: 无标准属性, sysfs 无文件, 仅内核可达;
	 * 电压电流 mV/mA 直传, 枚举/开关类无单位 */
	switch ((int)psp) {
		/* ---- 状态类(只读) ---- */
		case HM_POWER_SUPPLY_PROP_CHG_STATUS:
			/* 获取充电状态(0x42[7:5] CHG_STAT): 值为
			 * POWER_SUPPLY_STATUS_* 枚举(满电/充电中/未充电), 无单位 */
			ret = sc89602d_get_charge_status(sc, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_VBUS_PRESENT:
			/* 获取 VBUS 在位状态(0x09 b1 VBUS_PRESENT_STAT):
			 * 1=在位 0=不在位, 无单位; 纯读不带副作用——不碰
			 * sc->online(在位沿检测基线只归 reconcile 更新;
			 * 外部 GET 若顺手改基线, 会把 reconcile 的插拔沿
			 * 吞成"无变化", 框架就收不到 USB_DETECT 了) */
			ret = sc89602d_get_vbus_present(sc, &bval);
			if (ret >= 0)
				val->intval = bval ? 1 : 0;
			break;
		case HM_POWER_SUPPLY_PROP_VBUS_TYPE:
			/* 获取输入源类型(0x94[7:5] VBUS_STAT): 值为
			 * enum hm_power_supply_type(可表达 HVDCP), 无单位;
			 * BC1.2 检测完成前为 UNKNOWN */
			ret = sc89602d_get_vbus_type(sc, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_TSBAT_ZONE:
			/* 获取电池 NTC 热分区(TSBAT_HOT/COLD/WARM/COOL 状态位):
			 * 值为 enum hm_jeita_zone, 无单位 */
			ret = sc89602d_get_tsbat_zone(sc, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_TDIE_DC:
			/* 获取主充结温: TDIE ADC(3.5°C/LSB, code*3.5-171, °C;
			 * 换算在 adc_refresh 里完成), 输出 0.1°C 单位 */
			ret = sc89602d_adc_read(sc, SC89602D_ADC_TDIE,
					sc->adc_ttl_ms, &val->intval);
			if (ret >= 0)
				val->intval *= 10;
			break;
		case HM_POWER_SUPPLY_PROP_TSBAT_TEMP_DC:
			/* 获取电池 NTC 温度: TSBAT ADC(千分比 REGN)经
			 * NTC 分压查表换算, 单位 0.1°C */
			ret = sc89602d_get_tsbat_temp_dc(sc, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_VINDPM_HIT:
			/* 获取输入压降折返状态(0x43 b0 VINDPM_STAT 实时位):
			 * 1=输入电压环生效(已折返: VBUS 跌破 VINDPM 门限,
			 * 芯片压输入电流保电压, 适配器撑不住当前 ICL 档)
			 * 0=未折返; 无单位
			 * 注意与 b1 IINDPM_STAT 区分: 电流环贴着 IINDPM 寄存器
			 * 限流值跑属正常供流, 不是折返 */
			ret = sc89602d_field_read(sc, F_VINDPM_STAT,
					&val->intval);
			if (ret >= 0)
				val->intval = !!val->intval;
			break;
		/* ---- 实测类(只读, ADC 读透缓存) ---- */
		case HM_POWER_SUPPLY_PROP_VBUS_MV:
			/* 获取输入 VBUS 实时电压, 单位 mV (ADC 读透缓存) */
			ret = sc89602d_adc_read(sc, SC89602D_ADC_VBUS,
					sc->adc_ttl_ms, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_IBUS_MA:
			/* 获取输入 IBUS 实时电流, 单位 mA (ADC 读透缓存) */
			ret = sc89602d_adc_read(sc, SC89602D_ADC_IBUS,
					sc->adc_ttl_ms, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_VBAT_MV:
			/* 获取电池 VBAT 实时电压, 单位 mV (ADC 读透缓存) */
			ret = sc89602d_adc_read(sc, SC89602D_ADC_VBAT,
					sc->adc_ttl_ms, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_IBAT_MA:
			/* 获取电池 IBAT 实时电流, 单位 mA (ADC 读透缓存) */
			ret = sc89602d_adc_read(sc, SC89602D_ADC_IBAT,
					sc->adc_ttl_ms, &val->intval);
			break;
		/* ---- 配置类回读(读寄存器配置值, 非实测) ---- */
		case HM_POWER_SUPPLY_PROP_PRECHG_MA:
			/* 获取预充电流配置: IPRECHG(0x36), 单位 mA */
			ret = sc89602d_get_prechg_curr(sc, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_INPUT_CURRENT_MA:
			/* 获取输入限流(IBUS)配置: IINDPM(0x34), 单位 mA */
			ret = sc89602d_get_iindpm(sc, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_CHARGE_CURRENT_MA:
			/* 获取充电电流配置: ICHG_CC(0x32), 单位 mA */
			ret = sc89602d_get_ichg(sc, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_CHARGE_VOLTAGE_MV:
			/* 获取充电截止电压配置: VBAT_REG(0x31), 单位 mV */
			ret = sc89602d_get_vbat_reg(sc, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_ITERM_MA:
			/* 获取充电截止电流配置: ITERM(0x37), 单位 mA */
			ret = sc89602d_get_term_curr(sc, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_VINDPM_MV:
			/* 获取输入压降门限配置: VINDPM(0x33) 当前档位,
			 * 单位 mV, 返回的是档位表中的标准档值 */
			ret = sc89602d_get_vindpm(sc, &val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_CHARGING_ENABLED:
			/* 获取充电使能状态(CHG_EN 0x3C b0):
			 * 1=允许充电 0=禁止, 无单位 */
			ret = sc89602d_field_read(sc, F_CHG_EN, &val->intval);
			if (ret >= 0)
				val->intval = !!val->intval;
			break;
		case HM_POWER_SUPPLY_PROP_INPUT_SUSPEND:
			/* 获取输入挂起状态(HIZ_EN 0x3C b7):
			 * 1=挂起(HIZ 中) 0=正常取电, 无单位 */
			ret = sc89602d_get_hiz(sc, &bval);
			if (ret >= 0)
				val->intval = bval ? 1 : 0;
			break;
		case HM_POWER_SUPPLY_PROP_OTG_OUT_ON:
			/* OTG 输出实际开合状态: 取 otg_hw_on(BOOST_EN 已下发
			 * 成功、未被 -EBUSY/I2C 失败回滚), 纯内存快照不读
			 * 寄存器——hm-charger 在 VBUS 采样路径上调用, 不能
			 * 引入 I2C */
			val->intval = READ_ONCE(sc->otg_hw_on) ? 1 : 0;
			break;
		default:
			ret = -EINVAL;
			break;
	}

	return ret;
}

static int sc89602d_set_property(struct power_supply *psy,
		enum power_supply_property psp,
		const union power_supply_propval *val)
{
	struct sc89602d_chip *sc = power_supply_get_drvdata(psy);
	int ret;

	/* 全 HM 协议属性: 每个控制目标唯一入口;
	 * 电压电流 mV/mA 直传, 枚举/开关类无单位 */
	/* 强转 int: HM_POWER_SUPPLY_PROP_* 是自定义扩展值, 不在
	 * enum power_supply_property 枚举范围内, 直接 switch(psp)
	 * 每个 case 都会触发 -Wswitch(本构建 -Werror); get_property
	 * 同样是 switch((int)psp) 的写法 */
	switch ((int)psp) {
		case HM_POWER_SUPPLY_PROP_PRECHG_MA:
			/* 设置预充电流: IPRECHG(0x36), 单位 mA,
			 * 量程 60-1920mA/60mA 步进, 非对齐值向下取档,
			 * 超量程钳位到边界档 */
			ret = sc89602d_set_prechg_curr(sc, val->intval);
			break;
		/* ---- HM 框架 votable 下发口(内核专用, mV/mA) ---- */
		case HM_POWER_SUPPLY_PROP_INPUT_CURRENT_MA:
			/* 设置输入限流, 即 IBUS 输入电流限制(IINDPM 0x34):
			 * hm-charger icl votable 仲裁结果下发口, 单位 mA,
			 * 量程 100-3200mA/100mA 步进, 档间值向下取档 */
			ret = sc89602d_set_iindpm(sc, val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_CHARGE_CURRENT_MA:
			/* 设置充电电流(ICHG_CC 0x32): hm-charger
			 * ichg votable 仲裁结果下发口, 单位 mA,
			 * 量程 0-3780mA/60mA 步进(写 0=禁充) */
			ret = sc89602d_set_ichg(sc, val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_CHARGE_VOLTAGE_MV:
			/* 设置充电截止电压 CV(VBAT_REG 0x31): hm-charger
			 * fv votable 仲裁结果下发口, 单位 mV,
			 * 量程 3.53-4.8V/10mV 步进 */
			ret = sc89602d_set_vbat_reg(sc, val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_ITERM_MA:
			/* 设置充电截止电流(ITERM 0x37): hm-charger
			 * iterm votable 仲裁结果下发口, 单位 mA,
			 * 量程 60-960mA/60mA 步进 */
			ret = sc89602d_set_term_curr(sc, val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_VINDPM_MV:
			/* 设置输入压降门限: VINDPM(0x33) 16 档表
			 * (4.0-4.8V/100mV 步进 + 7.6/8.2/8.4/8.6/10/10.5/10.7V),
			 * 档间值向下取最近档, 超量程钳位; hm-charger
			 * vindpm votable 仲裁结果下发口, 单位 mV */
			ret = sc89602d_set_vindpm(sc, val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_CHARGING_ENABLED:
			/* 设置充电使能(CHG_EN 0x3C b0): 1=允许充电 0=禁止,
			 * 无单位; hm-charger chg_disable votable 取反后下发 */
			ret = sc89602d_set_chg_enable(sc, !!val->intval);
			break;
		case HM_POWER_SUPPLY_PROP_INPUT_SUSPEND:
			/* 设置输入挂起(HIZ_EN 0x3C b7): 1=进高阻, 停止从
			 * 适配器取电(buck/REGN 全关, 系统转电池供电),
			 * 0=恢复取电; 无单位; hm-charger chg_suspend
			 * votable 下发口; 注意插拔适配器硬件会自动清
			 * 此位退出 HIZ */
			ret = sc89602d_set_hiz(sc, !!val->intval);
			break;
		/* ---- 检测命令口: 转发到驱动现成的同步接口 ---- */
		case HM_POWER_SUPPLY_PROP_BC12_START:
			/* 同步 BC1.2 检测(现成接口 run_bc12_detect:
			 * 触发 FORCE_INDET→独占等待完成标志);
			 * intval=等待超时 ms(<=0 自动: 1000/3500),
			 * 本调用阻塞至完成/超时, 无单位;
			 * 检测类型随后读 HM_POWER_SUPPLY_PROP_VBUS_TYPE */
			{
				int type;

				ret = sc89602d_run_bc12_detect(sc,
						val->intval, &type);
				break;
			}
		case HM_POWER_SUPPLY_PROP_HVDCP_ENABLE:
			/* QC2.0 握手开关(现成接口 set_hvdcp), 无单位:
			 * 1=DP0.6V 1.3s→DM3.3V 请求 9V+验证升压(阻塞
			 * ~2s; 0=成功即 QC 适配器, -ETIMEDOUT=普通 DCP
			 * 保持 5V, -EOPNOTSUPP=BC1.2 未完成/非 DCP);
			 * 0=释放 DP/DM, 适配器回 5V */
			ret = sc89602d_set_hvdcp(sc, !!val->intval);
			break;
		default:
			ret = -EINVAL;
			break;
	}

	return ret;
}

/* 全 HM 协议 psy: 属性清单与语义见文件头"psy 接口使用说明".
 * .type 仅作注册元数据. 属性表只列 TYPE 占位: 6.6 的
 * __power_supply_register() 对空表直接 -EINVAL, 而核心对 TYPE 有
 * 特例(sysfs 取 psy->desc->type, 不回调驱动), 拿来占位最省; HM
 * 属性仍走 get/set_property 接口按枚举号访问.
 * .name 必须与 hm-charger 的 PRIMARY_CHG_PSY_NAME 契约一致
 * ("primary_chg_psy"), 否则框架 votable 下发/实测拉取全部找不到
 * 对端; DT "scv89601p,charger_name" 可覆盖(双充场景挂 secondery) */
static const enum power_supply_property sc89602d_psy_props[] = {
	POWER_SUPPLY_PROP_TYPE,
};

static const struct power_supply_desc sc89602d_psy_desc = {
	.name = HM_PSY_PRIMARY_CHG,
	.type = POWER_SUPPLY_TYPE_USB_DCP,
	.get_property = sc89602d_get_property,
	.set_property = sc89602d_set_property,
	.properties = sc89602d_psy_props,
	.num_properties = ARRAY_SIZE(sc89602d_psy_props),
};

/* ---- OTG VBUS regulator("usb-otg-vbus") ----
 * 消费方: extcon-mtk-usb 的 HOST 模式(HOST 角色时 enable 输出
 * OTG VBUS, DTS &extcon_usb 的 vbus-supply 指向本驱动 DT 节点下
 * 的 regulator 子节点, .of_match 按子节点名/regulator-compatible
 * 匹配)。这是 BOOST_EN 的唯一开关入口; ops 只做开关, 电压/限流档
 * 由 DT(scv89601p,vboost/iboost)init 配置, 不做 regulator 调压面
 * (消费方 extcon 也只用 enable/disable)。enable/disable 前后由
 * sc89602d_set_otg_vbus 同步通知 hm-charger(OTG_SESSION);
 * is_enabled 回命令位(温度出窗芯片自动挂起输出时命令位仍为 1) */
static int sc89602d_vbus_reg_enable(struct regulator_dev *rdev)
{
	struct sc89602d_chip *sc = rdev_get_drvdata(rdev);

	return sc89602d_otg_reg_set(sc, true);
}

static int sc89602d_vbus_reg_disable(struct regulator_dev *rdev)
{
	struct sc89602d_chip *sc = rdev_get_drvdata(rdev);

	return sc89602d_otg_reg_set(sc, false);
}

static int sc89602d_vbus_reg_is_enabled(struct regulator_dev *rdev)
{
	struct sc89602d_chip *sc = rdev_get_drvdata(rdev);
	bool on;

	mutex_lock(&sc->otg_lock);
	on = sc->otg_hw_on;
	mutex_unlock(&sc->otg_lock);

	return on;
}

static const struct regulator_ops sc89602d_vbus_reg_ops = {
	.enable = sc89602d_vbus_reg_enable,
	.disable = sc89602d_vbus_reg_disable,
	.is_enabled = sc89602d_vbus_reg_is_enabled,
};

static const struct regulator_desc sc89602d_vbus_reg_desc = {
	.name = "usb-otg-vbus",
	.of_match = "usb-otg-vbus",
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.ops = &sc89602d_vbus_reg_ops,
	.fixed_uV = 5000000,
	.n_voltages = 1,
};

static const struct regulator_init_data sc89602d_vbus_reg_data = {
	.constraints = {
		.valid_ops_mask = REGULATOR_CHANGE_STATUS,
	},
};

static void sc89602d_register_vbus_regulator(struct sc89602d_chip *sc)
{
	struct regulator_config cfg = {
		.dev = sc->dev,
		.driver_data = sc,
		.init_data = &sc89602d_vbus_reg_data,
	};
	struct regulator_dev *reg;

	reg = devm_regulator_register(sc->dev, &sc89602d_vbus_reg_desc,
			&cfg);
	if (IS_ERR(reg))
		/* 不阻 probe: OTG 降级(消费方 regulator_get 失败),
		 * 充电主功能不受影响 */
		hm_err("register vbus regulator fail(%ld)\n",
				PTR_ERR(reg));
}

/**********************interrupt*********************/
/* 前向声明：看门狗超时恢复需要在下半部重放初始化配置 */
static int sc89602d_init_device(struct sc89602d_chip *sc);

/* ---- 向 hm-charger(usb psy) 推 VBUS 原始采样 ----
 * 框架收到 USB_DETECT 后做防抖(在线/离线确认窗), 确认插拔才启动/
 * 停止检测管线与 votable 投票——这是框架侧整条链路的点火信号。
 * 推的是"原始采样", 防抖责任在框架; 本函数失败只警告不重试,
 * 下一次 /INT(状态变化会再触发)会补推 */
static void sc89602d_push_usb_detect(struct sc89602d_chip *sc,
		bool present)
{
	int ret;

	if (!sc->hub_psy)
		return;

	ret = hm_psy_write_int(sc->hub_psy,
			HM_POWER_SUPPLY_PROP_USB_DETECT, present ? 1 : 0);
	if (ret)
		hm_err_ratelimited("push usb detect(%d) failed: %d\n",
				present, ret);
}

/* ---- 全量对账主体(reconcile_lock 持有下运行) ----
 * 读全部关键 STAT 做沿检测: WD/故障/适配器类型/充电相位/TSBAT 分区/
 * VBUS 在位; 有变化才上报/推送。INT 单脉冲可能携带多个事件(芯片
 * 256µs blocking 机制合并), 全量对账天然覆盖; 轮询兜底同套逻辑。
 * 返回 true = 本次检测到看门狗超时并重放了配置, 调用方须在锁外
 * 发布 HM_EVT_CHG_RST(框架据此重投 votable, 修复芯片回缺省值后
 * 与框架仲裁值的错位) */
static bool sc89602d_reconcile_locked(struct sc89602d_chip *sc)
{
	int vbus_stat = -1, chg_stat = -1;
	int wd_stat = 0, tshut = 0, vbus_ovp = 0, chg_timeout = 0, tdie_reg = 0;
	int tsbat_zone = JEITA_NORMAL;
	int det_done = 0;
	uint8_t fault;
	bool present = false;
	bool report = false;
	bool wd_rst = false;
	int ret;

	/* 挂起/关机中 I2C 已被拒访, 不白跑刷错误日志
	 * (resume 会补跑一次对账挂起期间的事件) */
	if (atomic_read(&sc->is_suspended) ||
			atomic_read(&sc->is_shutdown))
		return false;

	/* ---- 看门狗超时恢复 ----
	 * 超时后芯片退出 host mode，全部寄存器回默认值（充电电压退 4.2V、
	 * IINDPM_UPDATE_DIS 被清零等），必须重放配置 + 喂狗 + 上报，
	 * 让上层重新套用策略。WD_TIMEOUT_STAT 是锁存位，
	 * 用 prev_wd_stat 做沿检测，避免锁存期间反复重放。 */
	/* 读失败(I2C 瞬断)只跳过本段, 不放弃整轮——后面插拔/状态各段
	 * 自带 ret>=0 守卫; 失败原因由 field_read 统一出口留痕(限速) */
	ret = sc89602d_field_read(sc, F_WD_TIMEOUT_STAT, &wd_stat);
	if (ret >= 0) {
		if (wd_stat && !sc->prev_wd_stat) {
			hm_err("watchdog timeout! registers reset to default, re-apply config\n");
			sc89602d_init_device(sc);
			sc89602d_kick_wdt(sc);
			report = true;
			wd_rst = true;
		}
		sc->prev_wd_stat = wd_stat;
	}

	/* ---- 故障状态快照 ----
	 * 读 STAT 位（不清 FLAG），任一故障才打印，且仅状态变化时打印一次。
	 * 读失败守卫: 任一位读失败就跳过本次比较——否则 I2C 瞬断时四个
	 * 局部变量全为 0, 会误报 "faults cleared" 且污染 prev_fault
	 * (总线恢复后同一故障被重复告警一次) */
	if (sc89602d_field_read(sc, F_VBUS_OVP_STAT, &vbus_ovp) >= 0 &&
			sc89602d_field_read(sc, F_TSHUT_STAT, &tshut) >= 0 &&
			sc89602d_field_read(sc, F_CHG_TIMEOUT_STAT,
				&chg_timeout) >= 0 &&
			sc89602d_field_read(sc, F_TDIE_REG_STAT,
				&tdie_reg) >= 0) {
		fault = (vbus_ovp ? BIT(0) : 0) | (tshut ? BIT(1) : 0) |
			(chg_timeout ? BIT(2) : 0) | (tdie_reg ? BIT(3) : 0);
		if (fault != sc->prev_fault) {
			if (fault)
				hm_err("fault: vbus_ovp=%d tshut=%d chg_timeout=%d tdie_reg=%d\n",
						vbus_ovp, tshut, chg_timeout, tdie_reg);
			else
				hm_info("faults cleared\n");
			sc->prev_fault = fault;
			if (fault)
				report = true;
		}
	}

	/* ---- 适配器类型变化（含 BC1.2 检测完成）----
	 * VBUS_STAT 变化（如 000→001/010/011/100/110）说明检测完成或
	 * 更换了适配器，上报让上层刷新 TYPE 并重设 IINDPM */
	/* det_done 标志读清零：同步 BC1.2 检测(run_bc12_detect)进行中时
	 * 由它独占消费，下半部跳过读，避免把完成事件偷走 */
	if (!atomic_read(&sc->bc12_sync_wait))
		sc89602d_field_read(sc, F_INPUT_DET_DONE_FLAG, &det_done);

	ret = sc89602d_field_read(sc, F_VBUS_STAT, &vbus_stat);
	if (ret >= 0 && vbus_stat != sc->prev_vbus_stat) {
		hm_info("vbus type changed: %d -> %d (det_done=%d)\n",
				sc->prev_vbus_stat, vbus_stat, det_done);
		sc->prev_vbus_stat = vbus_stat;
		report = true;
	}

	/* ---- 充电状态变化（含充电完成/停止）----
	 * 相位迁移即事件: 充满(CHARGE_DONE)是上层"充电完成"的权威源 */
	ret = sc89602d_field_read(sc, F_CHG_STAT, &chg_stat);
	if (ret >= 0 && chg_stat != sc->prev_chg_stat) {
		hm_info("chg stat: %d -> %d%s\n",
				sc->prev_chg_stat, chg_stat,
				chg_stat == CHG_STAT_CHARGE_DONE ?
					" (charge done)" : "");
		sc->prev_chg_stat = chg_stat;
		report = true;
	}

	/* ---- 电池 NTC 热分区变化（JEITA）----
	 * HOT/COLD 硬件侧已停充, WARM/COOL 降额浮充; 上层 JEITA 策略经
	 * HM_POWER_SUPPLY_PROP_TSBAT_ZONE 消费, 这里沿检测留痕 */
	if (sc89602d_get_tsbat_zone(sc, &tsbat_zone) >= 0 &&
			tsbat_zone != sc->prev_tsbat_zone) {
		hm_info("tsbat zone: %d -> %d (0=COLD 1=COOL 2=NORMAL 3=WARM 4=HOT)\n",
				sc->prev_tsbat_zone, tsbat_zone);
		sc->prev_tsbat_zone = tsbat_zone;
		report = true;
	}

	/* ---- VBUS 在位变化（插拔） ---- */
	if (sc89602d_get_vbus_present(sc, &present) >= 0 &&
			present != sc->online) {
		sc->online = present;
		/* 推给框架: 防抖确认后触发检测管线与 votable 投票 */
		hm_info("vbus %s\n", present ? "attached" : "detached");
		/* DPDM 跟着插拔走: 插入即归充电侧(BC1.2/QC 要用),
		 * 拔出后交还 AP(枚举下一根线与 OTG 都要) */
		sc89602d_dpdm_switch(sc, present);
		sc89602d_push_usb_detect(sc, present);
		report = true;
	}

	/* 仅在有变化时通知上层，避免 uevent 风暴 */
	if (report)
		power_supply_changed(sc->psy);

	return wd_rst;
}

/* ---- 全量对账入口(INT 下半部与周期轮询共用) ----
 * irq_work 与 poll_work 是 system_wq 上两个独立 work, 可并行
 * 到达: 沿检测基线(prev_online)的读-比较-写必须整体串行, 并发会
 * 双推 USB_DETECT/双 uevent(框架幂等但日志重复), 极端交错还会互相
 * 覆盖基线漏掉沿. 锁内只做对账; HM_EVT_CHG_RST 的发布放锁外——
 * 订阅方回调(hm-charger rerun_election)会回写本芯片 I2C, 耗时
 * 不可控, 不得占着对账锁(锁序: reconcile_lock → vote_lock →
 * field_op_lock, 无反向路径).
 * src 仅用于日志区分调用来源("poll"/"irq"), 不参与逻辑 */
static void sc89602d_reconcile(struct sc89602d_chip *sc, const char *src)
{
	bool wd_rst;

	//hm_info("reconcile from %s\n", src);

	mutex_lock(&sc->reconcile_lock);
	wd_rst = sc89602d_reconcile_locked(sc);
	mutex_unlock(&sc->reconcile_lock);

	if (wd_rst) {
		struct hm_notify n = { .rst = { .wd_timeout = true } };

		hm_event_publish(HM_EVT_CHG_RST, &n);
	}
}

/* ---- 周期对账(INT 兜底保险, 永续运行/两档频率) ----
 * /INT 是 256µs 窄脉冲, 手册明确低脉冲期间的事件不补发只改寄存器;
 * 系统繁忙时边沿中断也可能丢——事件驱动为主, 本轮询为辅。
 * 覆盖两个方向的丢 INT:
 *   在位 5s 快轮: 跟动态(拔出/JEITA/故障/充电相位), 最坏 5s 补推;
 *   离线 30s 慢轮: 关键盲区——拔出后若 poll 停了, 插入再丢 INT 就
 *   无人发现; 离线不停只降频(电池成本: 每轮 ~10 次 I2C 读, 可忽略),
 *   reconcile 的在位沿检测最坏 30s 补推 USB_DETECT 给框架。
 * 只对账不决策: 周期性重放充电参数("set 保活")是框架 votable 的
 * 禁区(驱动重放会与框架仲裁结果打架)。
 * 注意: 本函数绝不 cancel/start 自己(自身上下文同步取消=死锁);
 * 挂起/关机后不再自重排(见函数内门禁), 由 PM 回调 cancel、
 * resume/probe 重新拉起 */
static void sc89602d_poll_work_handler(struct work_struct *work)
{
	struct sc89602d_chip *sc = container_of(work,
			struct sc89602d_chip,
			poll_work.work);
	unsigned int period;

	sc89602d_reconcile(sc, "poll");

	/* 喂狗(WD 开启时): 本轮询在线 poll-period-ms(缺省 5s)/离线
	 * 30s, 均小于最小 40s WD 档, 轮询节奏即喂狗节奏, 不会漏窗;
	 * 休眠期 poll 已收, 由 suspend 关狗覆盖(无无喂狗者窗口) */
	if (sc->cfg->wdt_timer > 0)
		sc89602d_kick_wdt(sc);

	/* 周期 dump(调试开关 dump_regs, 缺省关, 见其 MODULE_PARM_DESC):
	 * - 打开时 75 个寄存器地址逐字节读 ≈ 5ms 总线时间/轮, 5s 周期
	 *   占比 <0.1%, 总线无压力
	 * - 避让 BC1.2 检测窗口: dump 区段含 0x94, 其 INPUT_DET_DONE_
	 *   FLAG 是读清位, 检测期间读走会让 run_bc12_detect 等不到
	 *   完成标志; 残余微秒级竞态由框架 ≤BC12_RETRY_MAX 次重做兜底 */
	if ((dump_regs && !atomic_read(&sc->bc12_sync_wait)))
		sc89602d_dump_regs(sc);

	if (!sc->poll_period_ms)
		return;

	/* 休眠/关机门禁: cancel_delayed_work_sync 对"回调里自我重排"
	 * 有竞态豁免(unless it requeues itself), 不加门禁会在休眠竞态
	 * 下残留 pending, 每 30s 空转唤醒一次系统; 拦在这里最坏多跑
	 * 一轮早退的 reconcile, resume 会重新拉起 */
	if (atomic_read(&sc->is_suspended) ||
			atomic_read(&sc->is_shutdown))
		return;

	period = sc->online ? sc->poll_period_ms : SC89602D_POLL_IDLE_MS;
	schedule_delayed_work(&sc->poll_work, msecs_to_jiffies(period));
}

/* 拉起/重置对账轮询(mod 语义: 已 pending 则重置计时, 幂等) */
static void sc89602d_poll_start(struct sc89602d_chip *sc)
{
	if (sc->poll_period_ms)
		mod_delayed_work(system_wq, &sc->poll_work,
				msecs_to_jiffies(sc->poll_period_ms));
}

/* INT 下半部: 对账 + 插入沿补对账(轮询节奏由 poll handler 每轮按
 * 在位状态自管, 两档频率; 拉起点只有 probe/resume) */
static void sc89602d_irq_work_handler(struct work_struct *work)
{
	struct sc89602d_chip *sc = container_of(work,
			struct sc89602d_chip,
			irq_work.work);
	unsigned int delay;

	sc89602d_reconcile(sc, "irq");

	/* 插入瞬间的 /INT 常早于 VBUS 有效(见 SC89602D_IRQ_RETRY_CNT),
	 * 首轮对账读到 present=0 属预期, 按 100/200/400/800ms 递补;
	 * 已确认在位或次数用尽即停。仅离线方向的 INT 会置位
	 * irq_retry, 拔出方向不补 */
	if (sc->online || sc->irq_retry <= 0)
		return;

	delay = 100U << (SC89602D_IRQ_RETRY_CNT - sc->irq_retry);
	sc->irq_retry--;
	hm_info("vbus still absent, retry in %ums\n", delay);
	schedule_delayed_work(&sc->irq_work, msecs_to_jiffies(delay));
}

static irqreturn_t sc89602d_irq_handler(int irq, void *data)
{
	struct sc89602d_chip *sc = data;

	/* 离线时的 INT 多半是插入: /INT 早于 VBUS 有效, 需要下半部补
	 * 对账才能抓住; 在位时的 INT 是拔出/故障, 无需补 */
	sc->irq_retry = sc->online ? 0 : SC89602D_IRQ_RETRY_CNT;

	schedule_delayed_work(&sc->irq_work, msecs_to_jiffies(10));

	return IRQ_HANDLED;
}

static int sc89602d_register_interrupt(struct sc89602d_chip *sc)
{
	int ret;

	ret = devm_gpio_request(sc->dev, sc->irq_gpio, "sc89602d-irq");
	if (ret < 0) {
		hm_err("failed to request GPIO%d, ret=%d\n", sc->irq_gpio, ret);
		return ret;
	}

	ret = gpio_direction_input(sc->irq_gpio);
	if (ret < 0) {
		hm_err("failed to set GPIO%d, ret=%d\n", sc->irq_gpio, ret);
		return ret;
	}

	sc->irq = gpio_to_irq(sc->irq_gpio);
	if (sc->irq < 0) {
		hm_err("failed gpio_to_irq GPIO%d\n", sc->irq_gpio);
		return sc->irq;
	}

	ret = devm_request_threaded_irq(sc->dev, sc->irq, NULL,
			sc89602d_irq_handler,
			IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
			"sc89602d_irq", sc);
	if (ret < 0) {
		hm_err("request thread irq failed:%d\n", ret);
		return ret;
	}

	/* enable_irq_wake 由 suspend/resume 成对管理，这里不要开启，
	 * 否则 suspend 里再次 enable 会造成 unbalanced */

	return 0;
}

/**********************init**********************/
static int sc89602d_parse_dt(struct sc89602d_chip *sc)
{
	struct device_node *np = sc->dev->of_node;
	int i;

	struct {
		char *	name;
		int	*conv_data;
	} props[] = {
		{"scv89601p,pfm-dis", &(sc->cfg->pfm_dis)},
		{"scv89601p,vsys-min", &(sc->cfg->vsys_min)},
		{"scv89601p,vbat-low-otg", &(sc->cfg->vbat_low_otg)},
		{"scv89601p,ipre-chg", &(sc->cfg->pre_chg_curr)},
		{"scv89601p,itrickle", &(sc->cfg->itrickle)},
		{"scv89601p,itermination", &(sc->cfg->term_chg_curr)},
		{"scv89601p,vbat-reg-mv", &(sc->cfg->vbat_cv)},
		{"scv89601p,vrechg-volt", &(sc->cfg->vrechg_volt)},
		{"scv89601p,hvdcp-en", &(sc->cfg->hvdcp_en)},
		{"scv89601p,wdt-timer", &(sc->cfg->wdt_timer)},
		{"scv89601p,en-safety-timer", &(sc->cfg->en_chg_saft_timer)},
		{"scv89601p,charge-timer", &(sc->cfg->charge_timer)},
		{"scv89601p,vac-ovp", &(sc->cfg->vac_ovp)},
		{"scv89601p,iboost", &(sc->cfg->iboost)},
		{"scv89601p,vboost", &(sc->cfg->vboost)},
		{"scv89601p,vindpm-track", &(sc->cfg->vindpm_track)},
		{"scv89601p,vindpm-int-mask", &(sc->cfg->vindpm_int_mask)},
		{"scv89601p,iindpm-int-mask", &(sc->cfg->iindpm_int_mask)},
		{"scv89601p,auto-dpdm-en", &(sc->cfg->auto_dpdm_en)},
		{"scv89601p,iindpm-update-dis", &(sc->cfg->iindpm_update_dis)},
	};

	/* 框架架构走手动 QC 握手(set_hvdcp), DT 的 hvdcp-en 已被
	 * init_device 强制忽略, 配了 1 说明理解有偏差, 提醒一句 */
	if (sc->cfg->hvdcp_en)
		hm_err("hvdcp-en ignored: manual QC handshake only, see set_hvdcp\n");
	/* 同类: 框架所有权与硬件自动行为互斥的配置, init 一并强制 */
	if (sc->cfg->auto_dpdm_en)
		hm_err("auto-dpdm-en ignored: forced bc12 pipeline only, see run_bc12_detect\n");
	if (sc->cfg->vindpm_track)
		hm_err("vindpm-track ignored: vindpm owned by hm-charger votable\n");
	/* vac_ovp<=6000mV 会让 QC 探测的 9V 顶到 OVP: 用 QC 必须 >=11000 */
	if (sc->cfg->vac_ovp <= 6000)
		hm_err("vac-ovp=%d (<=6V) conflicts with QC 9V probe, use >=11000\n",
				sc->cfg->vac_ovp);

	sc->irq_gpio = of_get_named_gpio(np, "scv89601p,intr-gpio", 0);
	if (sc->irq_gpio < 0)
		hm_err("%s: intr-gpio not available\n", __func__);

	of_property_read_string(np, "scv89601p,charger_name", &sc->cfg->chg_name);

	of_property_read_u32(np, "scv89601p,adc-cache-ttl-ms", &sc->adc_ttl_ms);
	if (!sc->adc_ttl_ms)
		sc->adc_ttl_ms = SC89602D_ADC_TTL_DFLT_MS;

	of_property_read_u32(np, "scv89601p,poll-period-ms",
			&sc->poll_period_ms);
	if (!sc->poll_period_ms)
		sc->poll_period_ms = SC89602D_POLL_DFLT_MS;

	/* 本表 DT 值一律真实单位: 电压 mV / 电流 mA / 时间 s 或 h;
	 * init_device 写寄存器前经 val2reg/枚举换算函数取档,
	 * 越界自动钳位。不要配寄存器原始编码(旧 vendor 习惯) */
	/* 配置字段按芯片寄存器口径用 int, of_property_read_u32() 要
	 * u32 *, 表项指针显式转换(本构建 -Werror, 类型不符即失败) */
	for (i = 0; i < ARRAY_SIZE(props); i++)
		of_property_read_u32(np, props[i].name,
				(u32 *)props[i].conv_data);

	/* WD 开启时轮询周期即喂狗节奏, 必须小于超时窗(否则轮询间隙
	 * 就超时): 在线档 poll-period-ms 与离线档 30s 都要满足——
	 * 最小 WD 档 40s > 30s, 离线恒满足, 只需校验在线档 */
	if (sc->cfg->wdt_timer > 0 &&
			sc->poll_period_ms >= sc->cfg->wdt_timer * 1000)
		hm_err("poll-period-ms(%u) >= wdt-timer(%ds): watchdog starves between polls, lower poll period or disable wd\n",
				sc->poll_period_ms, sc->cfg->wdt_timer);

	/* iindpm-update-dis=0 与强制值相反, 对称告警(其余三个强制项
	 * 在函数开头已有同款) */
	if (!sc->cfg->iindpm_update_dis)
		hm_err("iindpm-update-dis=0 ignored: icl owned by hm-charger votable, forced 1\n");

	return 0;
}

/* ---- DT 真实单位 → 寄存器档位换算 ----
 * DT 属性一律真实单位(mV/mA/s/h), 线性量程经 val2reg 换算;
 * 非均匀档位的枚举量在此按各自档表取档(取整方向见各注释) */
static int sc89602d_vac_ovp_to_reg(int mv)
{
	/* 档位 6/11/12/14V, 向上取档(不够高一档就拦住) */
	if (mv <= 6000)
		return 0;
	if (mv <= 11000)
		return 1;
	if (mv <= 12000)
		return 2;
	return 3;
}

static int sc89602d_wdt_to_reg(int sec)
{
	/* 档位 关/40/80/160s, 向上取档(不小于请求值) */
	if (sec <= 0)
		return 0;
	if (sec <= 40)
		return 1;
	if (sec <= 80)
		return 2;
	return 3;
}

static int sc89602d_chg_timer_to_reg(int hours)
{
	/* 档位 5/8/12/24h, 向上取档 */
	if (hours <= 5)
		return 0;
	if (hours <= 8)
		return 1;
	if (hours <= 12)
		return 2;
	return 3;
}

static int sc89602d_vsys_min_to_reg(int mv)
{
	/* 档位非均匀(2600~3400 步 200, 3500~3700 步 100), 就近取档 */
	static const int tbl[] = { 2600, 2800, 3000, 3200, 3400,
				   3500, 3600, 3700 };
	int i, best = 0;

	for (i = 1; i < ARRAY_SIZE(tbl); i++)
		if (abs(mv - tbl[i]) < abs(mv - tbl[best]))
			best = i;

	return best;
}

static int sc89602d_init_device(struct sc89602d_chip *sc)
{
	int i;
	struct {
		enum sc89602d_fields	field_id;
		int			conv_data;
	} props[] = {
		{F_PFM_DIS, sc->cfg->pfm_dis},
		/* 电压/电流类: 真实单位经 val2reg/枚举表换算(取整方向
		 * 见各换算函数注释); DT 配的即所得, 越界由换算钳位 */
		{F_VBUS_OVP, sc89602d_vac_ovp_to_reg(sc->cfg->vac_ovp)},
		{F_SYS_MIN, sc89602d_vsys_min_to_reg(sc->cfg->vsys_min)},
		{F_VBAT_LOW_OTG, sc->cfg->vbat_low_otg >= 2800 ? 1 : 0},
		{F_IPRECHG, val2reg(SC89602D_IPRECHG, sc->cfg->pre_chg_curr)},
		{F_TRICKLE_CURRENT, sc->cfg->itrickle >= 75 ? 1 : 0},
		{F_ITERM, val2reg(SC89602D_ITERM, sc->cfg->term_chg_curr)},
		{F_VBAT_REG, val2reg(SC89602D_VBAT_REG, sc->cfg->vbat_cv)},
		{F_VRECHG, clamp_val(sc->cfg->vrechg_volt, 100, 400) / 100 - 1},
		/* 截止使能默认打开（充满自动停充），无运行时关闭场景 */
		{F_TERM_EN, 1},
		/* HVDCP 硬件自动检测必须关闭(强制 0, 忽略 DT hvdcp-en):
		 * 框架架构是 "BC1.2(快) -> 5V 扫描 -> 手动 QC 探测(set_hvdcp)",
		 * 若硬件插入后接着自动做 HVDCP 握手: 1) VBUS_STAT 会变成
		 * HVDCP, 框架 BC1.2 透传拿到 USB_HVDCP 既非 DCP 也非 CDP,
		 * QC 适配器被当未知/SDP(500mA)收尾; 2) set_hvdcp 手动握手
		 * 前置(VBUS_STAT==DCP)永远不满足; 3) 检测耗时 1s->3.5s */
		{F_HVDCP_EN, 0},
		{F_WD_TIMEOUT, sc89602d_wdt_to_reg(sc->cfg->wdt_timer)},
		{F_CHG_TIMER_EN, sc->cfg->en_chg_saft_timer},
		{F_CHG_TIMER, sc89602d_chg_timer_to_reg(sc->cfg->charge_timer)},
		{F_IBOOST_LIMIT, val2reg(SC89602D_IBOOST, sc->cfg->iboost)},
		/* VINDPM 跟踪必须关(强制 0, 忽略 DT vindpm-track): 开启时
		 * 硬件按 VBAT+200/250/300 改写 VINDPM, 与框架 vindpm
		 * votable 的仲裁/扫描布防互斥(QC 相位 7V 布防会被顶掉,
		 * 检测退化成纯掉线判档) */
		{F_VINDPM_TRACK, 0},
		{F_VINDPM_MASK, sc->cfg->vindpm_int_mask},
		{F_IINDPM_MASK, sc->cfg->iindpm_int_mask},
		/* 插入自动 DPDM 检测必须关(强制 0, 忽略 DT auto-dpdm-en):
		 * 框架走 forced BC1.2 管线, 自动检测会在插入沿抢跑, 与
		 * run_bc12_detect 对 det_done(读清位)的独占等待互斥 */
		{F_AUTO_INDET_EN, 0},
		/* IINDPM 芯片自动更新必须禁(强制 1, 忽略 DT):
		 * ICL 的唯一所有者是 hm-charger 的 icl votable。DT 缺省 0 时,
		 * 扫描末档打崩适配器 -> 恢复的 VBUS 上升沿触发芯片重跑 BC1.2
		 * -> 检测完成自动改写 IINDPM(类型默认值), 会覆盖框架刚投下的
		 * 扫描结果, 且 votable 值未变不会重新下发, 错位持续到下次投票 */
		{F_IINDPM_UPDATE_DIS, 1},
		/* 注意：数据手册默认 TSBAT_JEITA_EN=1（JEITA 保护使能）。
		 * 原驱动在 init 写 0 关掉芯片自带 JEITA，把温度策略交给上层——
		 * 这里保持原行为；如需硬件 JEITA 保护，改回 1。 */
		{F_TSBAT_JEITA_EN, 0},
	};

	/* 寄存器复位 */
	sc89602d_field_write(sc, F_REG_RST, 1);
	msleep(10);

	for (i = 0; i < ARRAY_SIZE(props); i++)
		sc89602d_field_write(sc, props[i].field_id,
				props[i].conv_data);

	/* OTG 输出电压(mV, 3900~9600/100 向下取档): 走 set_otg_volt
	 * 统一换算并处理 0x39[7:3]+0x3A[7] 跨位域写。修复: 旧约定把
	 * DT 值当寄存器原值拆位直写, 而 DT 习惯写 mV(如 5300)——
	 * 截位后落在错误档位(5300 → 档 52 → 9.1V), regulator 路径
	 * (extcon HOST)不重配 vboost, 会带着错误电压开 OTG */
	sc89602d_set_otg_volt(sc, sc->cfg->vboost);

	/* 中断屏蔽策略：
	 * - 屏蔽噪声类：TSBAT 温度区间、TDIE_REG、IINDPM/VINDPM 状态、CHG、ADC/REGN
	 * - 保持使能（下半部有明确处理动作）：
	 *   插入/拔出   0x5F VBUS_PRESENT_MASK 默认未屏蔽
	 *   BC1.2 完成  0x95 INPUT_DET_DONE_MASK 默认未屏蔽
	 *   关键故障源：看门狗超时(0x0E6)、TSHUT(0x0E5)、VBUS_OVP(0x0E1)、
	 *               充电超时(0x55 bit2) */
	sc89602d_field_write(sc, F_TSBAT_HOT_MASK, 1);
	sc89602d_field_write(sc, F_TSBAT_COLD_MASK, 1);
	sc89602d_field_write(sc, F_TSBAT_WARM_MASK, 1);
	sc89602d_field_write(sc, F_TSBAT_COOL_MASK, 1);
	sc89602d_field_write(sc, F_TDIE_REG_MASK, 1);
	sc89602d_field_write(sc, F_IINDPM_MASK, 1);
	sc89602d_field_write(sc, F_VINDPM_MASK, 1);
	sc89602d_field_write(sc, F_CHG_MASK, 1);
	sc89602d_field_write(sc, F_ADC_DONE_MASK, 1);
	sc89602d_field_write(sc, F_REGN_OK_MASK, 1);
	/* 关键故障源显式写 0 保持未屏蔽（默认即 0，防止被改过后无人恢复） */
	sc89602d_field_write(sc, F_WD_TIMEOUT_MASK, 0);
	sc89602d_field_write(sc, F_VBUS_OVP_MASK, 0);
	sc89602d_field_write(sc, F_CHG_TIMEOUT_MASK, 0);

	/* 安全默认的起始状态：由上层策略再调 set 接口修改 */
	sc89602d_set_iindpm(sc, 500);
	sc89602d_set_ichg(sc, 500);
	sc89602d_field_write(sc, F_ADC_RATE, 1);

	return 0;
}

/**********************system**********************/
static int sc89602d_charger_probe(struct i2c_client *client)
{
	struct sc89602d_chip *sc;
	struct power_supply_desc *psy_desc;
	struct power_supply_config psy_cfg = {};
	int ret;
	bool present = false;

	hm_info("probe enter: i2c-%d addr=0x%02x\n",
			client->adapter->nr, client->addr);

	sc = devm_kzalloc(&client->dev, sizeof(*sc), GFP_KERNEL);
	if (!sc)
		return -ENOMEM;

	sc->dev = &client->dev;
	sc->client = client;
	sc->adapter = client->adapter;
	sc->cfg = &sc89602d_default_cfg;
	mutex_init(&sc->field_op_lock);
	mutex_init(&sc->adc_lock);
	mutex_init(&sc->reconcile_lock);
	mutex_init(&sc->otg_lock);
	atomic_set(&sc->is_shutdown, 0);
	atomic_set(&sc->is_suspended, 0);
	INIT_DELAYED_WORK(&sc->irq_work, sc89602d_irq_work_handler);
	INIT_DELAYED_WORK(&sc->poll_work, sc89602d_poll_work_handler);
	/* 状态缓存初始化必须在注册中断之前，避免 INT 先到时
	 * 下半部与 probe 并发写缓存 */
	sc->prev_vbus_stat = -1;
	sc->prev_chg_stat = -1;
	sc->prev_fault = 0;
	sc->prev_wd_stat = 0;
	atomic_set(&sc->bc12_sync_wait, 0);

	i2c_set_clientdata(client, sc);

	/* DPDM 平台开关(见 sc89602d_dpdm_switch): DT 未配 phys 属性时
	 * 返回 NULL, 驱动退化为不做切换; phy 未就绪则 defer——
	 * 少了这步 BC1.2/QC 会在 AP PHY 仍占着 D+/D- 的情况下跑,
	 * 表现为 QC 握手必失败 */
	sc->usb_phy = devm_phy_optional_get(sc->dev, "usb2-phy");
	if (IS_ERR(sc->usb_phy)) {
		ret = PTR_ERR(sc->usb_phy);
		if (ret == -EPROBE_DEFER)
			goto err_out;
		hm_warn("get usb2-phy fail(%d), dpdm switch disabled\n", ret);
		sc->usb_phy = NULL;
	} else if (sc->usb_phy) {
		/* 上机第一条确认: DT phys 绑定成功(没这条 = overlay 没刷对,
		 * DPDM 切不过去, QC 必然失败) */
		hm_info("usb2-phy ready, DPDM switch enabled\n");
	} else {
		hm_warn("no usb2-phy in DT, DPDM switch disabled (QC will fail)\n");
	}

	/* 获取 hm-charger 中枢句柄: 未注册则 defer, i2c core 重试 probe
	 * (框架 obj-y 内建, 必然会就绪; 持久引用无需 put)。
	 * 必须放在注册 psy/中断之前: 本 probe 后续只有它可能返回
	 * -EPROBE_DEFER, 若在中断/工作项/psy 注册之后再 defer, 错误
	 * 路径清理不干净, 已注册的中断或已调度的 work 会引用即将随
	 * devres 释放的 sc, 延迟执行即 UAF */
	ret = hm_psy_get_by_name(&sc->hub_psy, "usb");
	if (ret) {
		hm_info("hm hub not ready, deferring probe\n");
		goto err_out;
	}

	if (!sc89602d_detect_device(sc)) {
		hm_err("device not detected(i2c-%d addr=0x%02x)\n",
				client->adapter->nr, client->addr);
		ret = -ENODEV;
		goto err_out;
	}

	sc89602d_parse_dt(sc);
	hm_info("dt parsed\n");

	ret = sc89602d_init_device(sc);
	if (ret < 0) {
		hm_err("init device fail(%d)\n", ret);
		goto err_out;
	}
	hm_info("device init done\n");

	psy_cfg.drv_data = sc;
	psy_desc = devm_kzalloc(sc->dev, sizeof(*psy_desc), GFP_KERNEL);
	if (!psy_desc) {
		ret = -ENOMEM;
		goto err_out;
	}
	*psy_desc = sc89602d_psy_desc;
	if (sc->cfg->chg_name)
		psy_desc->name = sc->cfg->chg_name;

	sc->psy = devm_power_supply_register(sc->dev, psy_desc, &psy_cfg);
	if (IS_ERR(sc->psy)) {
		ret = PTR_ERR(sc->psy);
		hm_err("register psy(%s) fail(%d)\n", psy_desc->name, ret);
		goto err_out;
	}
	hm_info("psy(%s) registered\n", psy_desc->name);

	/* OTG VBUS regulator(消费方 extcon-mtk-usb HOST 模式), 失败
	 * 只降级不阻 probe(见注册函数注释) */
	sc89602d_register_vbus_regulator(sc);

	if (sc->irq_gpio >= 0) {
		ret = sc89602d_register_interrupt(sc);
		if (ret < 0) {
			hm_err("register irq fail(%d)\n", ret);
			goto err_out;
		}
	}

	device_init_wakeup(sc->dev, 1);

	/* 上报初始在线状态; 开机前适配器已插入的场景, /INT 不会再来,
	 * 这里补推一次点火框架管线 */
	sc89602d_get_vbus_present(sc, &present);
	sc->online = present;
	if (present)
		sc89602d_dpdm_switch(sc, true);	/* 开机已插着: DPDM 归充电侧 */
	sc->prev_tsbat_zone = JEITA_NORMAL;	/* kzalloc 清零=COLD, 校正 */
	sc89602d_push_usb_detect(sc, present);
	power_supply_changed(sc->psy);

	/* 对账轮询无条件拉起: 在位快轮跟动态, 离线慢轮守插入
	 * (插入丢 INT 的兜底, 见 poll_work_handler) */
	sc89602d_poll_start(sc);

	hm_info("sc89602d probe successfully!\n");
	return 0;

err_out:
	mutex_destroy(&sc->field_op_lock);
	mutex_destroy(&sc->adc_lock);
	mutex_destroy(&sc->otg_lock);
	mutex_destroy(&sc->reconcile_lock);
	/* 不在此处 devm_kfree(sc): devres 按注册逆序释放, sc 是最早
	 * 注册的资源因而最后释放; 提前释放会让随后 teardown 的 psy/
	 * 中断 devres 持有悬空 drv_data */
	return ret;
}

static void sc89602d_charger_remove(struct i2c_client *client)
{
	struct sc89602d_chip *sc = i2c_get_clientdata(client);

	/* 顺序很关键：先关中断（防新 INT 再调度 work）→ 收掉在跑/已调度的
	 * work → 复位寄存器 → 置关机标志兜底。
	 * 如果不 cancel 就返回，REG_RST 触发的 INT 调度的 work 会在
	 * devm 释放 sc 之后执行，造成 use-after-free */
	if (sc->irq_gpio >= 0)
		disable_irq(sc->irq);
	cancel_delayed_work_sync(&sc->irq_work);
	cancel_delayed_work_sync(&sc->poll_work);
	sc89602d_field_write(sc, F_REG_RST, 1);
	atomic_set(&sc->is_shutdown, 1);
	mutex_destroy(&sc->field_op_lock);
	mutex_destroy(&sc->adc_lock);
	mutex_destroy(&sc->otg_lock);
	mutex_destroy(&sc->reconcile_lock);
}

static void sc89602d_charger_shutdown(struct i2c_client *client)
{
	struct sc89602d_chip *sc = i2c_get_clientdata(client);

	if (!sc)
		return;

	/* 顺序：关中断 → 收尾寄存器 → 置关机标志 → 收掉可能在跑的 work。
	 * is_shutdown 必须最后置位（否则自己的收尾写会被拒绝）；
	 * 置位后再 cancel，窗口期内被调度到的 work 会被
	 * i2c 层的 -ESHUTDOWN 拦住直接退出。 */
	if (sc->irq_gpio >= 0)
		disable_irq(sc->irq);
	sc89602d_set_dp_drive(sc, 0);
	sc89602d_set_dm_drive(sc, 0);
	sc89602d_field_write(sc, F_REG_RST, 1);
	atomic_set(&sc->is_shutdown, 1);
	cancel_delayed_work_sync(&sc->irq_work);
}

#ifdef CONFIG_PM_SLEEP
static int sc89602d_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct sc89602d_chip *sc = i2c_get_clientdata(client);
	int ret = 0;

	/* 关看门狗(必须在 is_suspended 置位前写, 此后 I2C 被拒):
	 * 休眠期间 poll 已收、无喂狗者, WD 超时会把充电参数复位到
	 * POR——休眠中充电是常态场景, 参数闪断不可接受; resume 按
	 * DT 档位重开(见该函数)。写失败仅告警: WD 保持开最坏在
	 * 休眠中复位一次, INT wake 唤醒后 resume 的 reconcile 会
	 * 检出 WD_TIMEOUT_STAT 并重放 init, 自愈 */
	if (sc->cfg->wdt_timer > 0) {
		ret = sc89602d_field_write(sc, F_WD_TIMEOUT, 0);
		if (ret)
			hm_err("disable wdt before suspend fail(%d), chip may reset during sleep\n",
					ret);
	}

	/* 置位后所有 i2c 访问立即被拒绝（返回 -ESHUTDOWN），
	 * 防止休眠过程中 psy 上层或其他模块仍在读写 i2c：
	 * 1) 避免 sc89602d_adc_refresh 里的 msleep 拖慢休眠；
	 * 2) 避免 i2c 控制器先于本设备 suspend 后访问挂总线 */
	atomic_set(&sc->is_suspended, 1);

	/* 收掉对账轮询, 否则休眠期间每 5s 唤醒一次系统;
	 * resume 补跑的 irq_work 会按在位状态重新拉起 */
	cancel_delayed_work_sync(&sc->poll_work);

	/* irq_gpio 未配置时 sc->irq 未注册（为 0），严禁对 irq0 操作 */
	if (sc->irq_gpio >= 0) {
		if (device_may_wakeup(dev))
			enable_irq_wake(sc->irq);
		disable_irq(sc->irq);
	}

	return 0;
}

static int sc89602d_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct sc89602d_chip *sc = i2c_get_clientdata(client);

	if (sc->irq_gpio >= 0)
		enable_irq(sc->irq);
	if (sc->irq_gpio >= 0 && device_may_wakeup(dev))
		disable_irq_wake(sc->irq);

	/* 恢复 i2c 访问，并上报一次状态（休眠期间插拔可能已变化） */
	atomic_set(&sc->is_suspended, 0);

	/* 重开看门狗(suspend 已关): 按 DT 档位重写超时寄存器并立刻
	 * 喂一次, 从新窗口起算; 随后的 poll 轮询接管持续喂狗 */
	if (sc->cfg->wdt_timer > 0) {
		sc89602d_field_write(sc, F_WD_TIMEOUT,
				sc89602d_wdt_to_reg(sc->cfg->wdt_timer));
		sc89602d_kick_wdt(sc);
	}

	schedule_delayed_work(&sc->irq_work, msecs_to_jiffies(50));
	/* 对账轮询同步复活(离线也无条件: 休眠期间插入且 INT 丢失时,
	 * 离线慢轮是唯一发现者) */
	sc89602d_poll_start(sc);

	return 0;
}

static const struct dev_pm_ops sc89602d_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(sc89602d_suspend, sc89602d_resume)
};
#endif /* CONFIG_PM_SLEEP */

static const struct of_device_id sc89602d_of_device_id[] = {
	{.compatible = "sc,sc89602d"},
	{.compatible = "sc,scv89601p"}, /* 兼容旧 DTS */
	{},
};
MODULE_DEVICE_TABLE(of, sc89602d_of_device_id);

static struct i2c_driver sc89602d_charger_driver = {
	.driver = {
		.name = "sc89602d",
		.of_match_table = of_match_ptr(sc89602d_of_device_id),
#ifdef CONFIG_PM_SLEEP
		.pm = &sc89602d_pm_ops,
#endif
	},
	.probe = sc89602d_charger_probe,
	.remove = sc89602d_charger_remove,
	.shutdown = sc89602d_charger_shutdown,
};
module_i2c_driver(sc89602d_charger_driver);

MODULE_DESCRIPTION("Southchip SC89602D Charger Driver (hw interface only, psy exposed)");
MODULE_VERSION(SC89602D_DRV_VERSION);
MODULE_LICENSE("GPL");
MODULE_AUTHOR("ranxuefeng2022");

