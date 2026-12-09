// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2026 ranxuefeng2022
 */
/*
 * hm_cms_core.c - 充电管理服务(CMS): 参数填充 + 异常检测 + 关机看护
 *                                        (纯同步查询服务)
 *
 * 数据流(与 hm_chg_engine 的协作):
 *   引擎每 tick ①感知填充 ctx 测量段后, 在②查询阶段 GET cms_psy 的
 *   CTX_PTR(携带 ctx 指针); 本 GET case 同步完成三件事:
 *     - 查表填充参数结果段(FFC 阶梯电流/温度限流);
 *     - 异常检测(判定+留痕, 动作归引擎/框架 votable);
 *     - 关机看护(KPOC 拔线限时关机 + 低电硬底兜底);
 *   返回即全部完成, 引擎直接进③计算④执行。
 *
 * 无自有线程/工作队列: cms 只在引擎 tick 上下文里被同步调用
 * (CTX_PTR 契约: 仅引擎每 tick 一次, 见 hm_psy.h),
 * 全框架单线程化, 无并发顾虑; 异常检测/看护的迟滞计数等持久状态
 * 存本 chip, 计数节奏 = 引擎 tick 节奏(在位 1s/离线 10s)。
 *
 * 边界: 充电执行权在引擎——cms 不碰主充。保护类动作是例外: 关机
 * 看护(uevent/kernel_power_off)与电量上限的关充票(见 smart_chg)——
 * 它们是安全策略而非充电功率调节, 且判据(vbat_cell/ui_soc/离线沿)
 * 本就产自本模块的查询上下文; 节拍都由引擎②查询驱动, cms 不自起
 * 线程。
 */
#define HM_LOG_TAG "HMCHG_CMS:"

#include "hm_log.h"
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/reboot.h>
#include "hm_bootmode.h"
#include "hm_event.h"
#include "hm_psy.h"
#include "voter.h"
#include "hm_cms.h"
#include "hm_ffc.h"

/* 回路总阻抗兜底占位(mΩ): 电池 DCIR + 板级走线/连接器。
 * 唯一口径已移到 hm-battery(BATT_R_MOHM, DT hm,batt-r-mohm),
 * 这里只兜 battery psy 未就绪的首拍, 不能退化成 R=0(电芯估计偏高)。
 * 取 50(合理区间 30~100 的中位偏下): 配小了=欠补偿=提前退出直充
 * (安全偏置); 配大了=过补偿=过充方向。按电池规格收: ≥5000mAh
 * 取 40, 3500~5000 取 50~60, <3000 取 70~80。
 * TODO(标定): 上机双电流法 R=ΔV/ΔI 实测后经 DT hm,batt-r-mohm
 * 或 BATT_R_MOHM SET 更新; 低温下内阻可翻倍, 严谨做法按温度/SOC
 * 查表 */
#define CMS_BATT_R_DFLT_MO	50

/* IR 补偿上限(mV): 口径与 MTK 原生 PE5 的 ircmp-vclamp 一致(本板 <100>)。
 * 电芯估计 = 采样电压 - min(ibat*r, 本上限)。不封顶时, 阻抗标定偏大或
 * 大电流(6A x 50mΩ = 300mV)会把电芯电压估得过低, 导致 IR 前馈/CV
 * 判据提前、直充过早退出; 封顶后与 MTK 侧 mtk_hm_chg_tables.h 的
 * MTK_HM_IR_CMP_VCLAMP_MV 保持同一行为。 */
#define CMS_IR_CMP_VCLAMP_MV	100

/* 满充电压/截止电流不设 cms 侧 DT 兜底: votable 始终有
 * DEFAULT 票(hm_chg 的 chg-fv-mv/chg-iterm-ma), 引擎另投
 * FFC 的 norm_cv/iterm(按温区/cycle) */

/* ---- 温区限流表: 通用"温度区间 → 电流"查表(DT 可配, 代码缺省兜底) ----
 * 行结构: [lo, hi) 区间(0.1°C, 含 lo 不含 hi, 行间首尾相接) + 电流
 * (mA); cur=0 表示该区禁充; 温度在表外(低于首行/高于末行)同样按禁
 * 充处理(安全方向)。查表是纯函数, 无状态无回滞——防边界抖动的回滞
 * 如需要加在消费侧, 表本体保持可替换可 dump。
 * 结构与 33W/44W 两套缺省参数见 hm_cms.h(宏 HM_CMS_PWR_LEVEL 选套) */

/* DT 解析: 每行 3 列 <lo hi cur>, 行数自动 = 元素数/3。
 * 未配置 / 元素数非 3 的倍数 / 任一行 hi<=lo → 告警回落缺省表 */
static void hm_cms_temp_table_init(struct device *dev,
		struct device_node *np, const char *prop,
		struct hm_cms_temp_table *tbl,
		const struct hm_temp_row *dflt, int dflt_rows,
		const char *name)
{
	struct hm_temp_row *rows;
	int count, n, i, j;
	u32 v[3];

	tbl->name = name;
	tbl->dflt = dflt;
	tbl->dflt_rows = dflt_rows;

	count = of_property_count_u32_elems(np, prop);
	if (count <= 0)
		return;				/* 未配置: 缺省表兜底 */

	if (count % 3) {
		hm_warn("%s: %s elems=%d not multiple of 3, use default\n",
				name, prop, count);
		return;
	}

	n = count / 3;
	rows = devm_kcalloc(dev, n, sizeof(*rows), GFP_KERNEL);
	if (!rows)
		return;

	for (i = 0; i < n; i++) {
		for (j = 0; j < 3; j++)
			if (of_property_read_u32_index(np, prop,
					i * 3 + j, &v[j]))
				goto bad;
		if ((int)v[1] <= (int)v[0])
			goto bad;		/* hi<=lo: 非法行 */
		rows[i].lo_dc = v[0];
		rows[i].hi_dc = v[1];
		rows[i].cur_ma = v[2];
	}

	tbl->dt = rows;
	tbl->dt_rows = n;
	hm_info("%s: %d rows from dt\n", name, n);
	/* 与 dtsi 同排版(3 列), 逐行回显便于对比核对 */
	hm_info("%s: %8s %8s %8s\n", name, "lo(0.1C)", "hi(0.1C)", "cur(mA)");
	for (i = 0; i < n; i++)
		hm_info("%s: %8d %8d %8d\n", name,
				rows[i].lo_dc, rows[i].hi_dc,
				rows[i].cur_ma);
	return;

bad:
	hm_warn("%s: %s malformed at row %d, use default\n",
			name, prop, i);
	/* 半途失败的 devm 数组随 probe 生命周期释放, 此处留给缺省表接管 */
}

/* 公共查表接口: 选表(DT 优先, 缺省兜底)后查纯函数(hm_math.h,
 * 宿主机可单测)。新温度源三步接入: 定义缺省表 → probe 里 init →
 * chg_params 里查表填 ctx */
static int hm_cms_temp_cur(const struct hm_cms_temp_table *tbl,
		int temp_dc)
{
	const struct hm_temp_row *r = tbl->dt ? tbl->dt : tbl->dflt;
	int n = tbl->dt ? tbl->dt_rows : tbl->dflt_rows;

	return hm_temp_tbl_cur(r, n, temp_dc);
}

/* ---- KPOC 拔线看护(值取自 mtk_charger kpoc_power_off_check) ---- */
#define HM_KPOC_UNPLUG_VBUS_MV	2500	/* vbus 低于此值判拔线 */
#define HM_KPOC_SHUTDOWN_WAIT_MS 200000	/* 拔线后等用户态优雅关机上限,
					 * 超时 kernel_power_off 兜底 */
#define HM_KPOC_HRESET_SHIELD_MS 2000	/* PD 硬复位瞬断屏蔽窗(重谈期
					 * 间 vbus 掉一下不当拔线) */
#define HM_KPOC_UEVENT_RESEND_MS 60000	/* 等待期 CHGSTAT 重发周期(取
					 * MTK charger_send_kpoc_uevent 的
					 * 60s 限频; MTK 在 200s 等待内
					 * 不重发, 这里补上: 用户态晚起/
					 * 首包丢失兜底, 最多补发 3 次) */

/* ---- 低电硬底看护(Android 失灵时的最后防线, 见 hm_cms_batt_floor) ----
 * 连续 HM_BATT_FLOOR_HITS 拍同时满足
 *   - OCV 估计 < batt_floor_mv(vbat_cell 优先——本模块 smart_chg 已
 *     挤掉 IR 压降, 重载毛刺不会误触发; vbat_cell 未算出回退实测);
 *   - ibat ≤ 0(净放电; 只要还有净流入, 预充自己会抬电压, 不抢);
 *   - soc ≤ 0(FG 报 0% 或无数据 -1 均视为无异议; FG 校准漂移报 >0
 *     时不在保护范围, 硬件 UVLO 兜底)
 * → kernel_power_off()。非 KPOC: Android(level≤1% 且非充电即关)
 *   早该关而没关 = health HAL/framework 卡死; KPOC: 坏适配器充不
 *   进耗尽到硬底。阈值刻意比 Android 决策线狠——它是保险丝,
 *   不是决策者 */
#define HM_BATT_FLOOR_DFLT_MV	3250	/* OCV 硬底缺省, 电池规格书
					 * 标定; DT hm,cms,batt-floor-mv
					 * 可覆盖 */
#define HM_BATT_FLOOR_HITS	3	/* 连续确认拍数; 注意离线拍是
					 * 10s 慢轮(3 拍=30s), 更快的
					 * 塌落由硬件 UVLO 收尾 */

struct hm_cms_chip {
	struct device			*dev;
	struct hm_chg_ctx		*ctx;	/* 引擎交接的上下文指针 */

	/* FFC 单调递减约束(同温区内电流只降不升, 见 chg_params):
	 * 拔线/温区切换时重置; 单次插入充电器会话内有效 */
	int				ffc_last_zone;	/* 上拍温度区间索引(-1=无/已重置) */
	int				ffc_floor_ma;	/* 本区间内已到过的最低电流(mA) */
	struct hm_ffc_table		ffc_tbl;	/* FFC 阶梯充电表 */

	/* 温区限流表(DT 可配, 缺省兜底, 见 hm_cms_temp_*):
	 * 普充 ×1 + 快充亮屏/灭屏 ×2, 共 2 源 × 3 档 6 张 */
	struct hm_cms_temp_table	tbat_tbl;
	struct hm_cms_temp_table	tboard_tbl;
	struct hm_cms_temp_table	tbat_fchg_on_tbl;
	struct hm_cms_temp_table	tbat_fchg_off_tbl;
	struct hm_cms_temp_table	tboard_fchg_on_tbl;
	struct hm_cms_temp_table	tboard_fchg_off_tbl;

	int				boot_mode;	/* 开机模式(phone_params 每拍
						 * 集中取, 场景的模式门共用,
						 * 不各自重复调) */

	/* 满充参数源: hm-charger 的 fv/iterm votable(框架唯一真值,
	 * 用户态/电池算法/缺省值都经它投票); 只读, 经 hm_vot() 按名
	 * 取, 不自持指针(集中缓存见 voter.h) */

	/* 异常检测持久状态(TODO): 迟滞计数等;
	 * 因 CTX_PTR 单调用者契约, 计数节奏 = 引擎 tick */

	/* ---- 关机看护持久状态(判定/动作都在引擎 tick 上下文跑) ---- */
	bool				kpoc_armed;	/* 已 sense 到过在线(开机竞态后才武装:
					 * 引擎先于 usb psy/适配器就绪时
					 * usb_online 恒 false, 不武装就不
					 * 会把"从未插线"误判成拔线) */
	bool				kpoc_unplug;	/* 拔线已确认, 限时关机中 */
	unsigned long			kpoc_deadline;	/* 优雅关机等待期限(超时硬关) */
	unsigned long			kpoc_next_uevent; /* 等待期下一次 CHGSTAT 重发时刻 */
	int				batt_floor_mv;	/* OCV 硬底阈值, DT 可覆盖 */
	int				floor_hits;	/* 低电硬底连续满足计数 */
};

/* 快充会话判据: 读 chg_suspend 生效值(主充被挂起 = 直充会话中,
 * 与引擎 main_chg_suspended 同款读法——生效值即"主充不是充电路径"
 * 的物理事实, 不依赖投票名)。换表滞后一拍(选表先于本拍算法步进),
 * 无碍 */
static bool hm_cms_fastchg_active(struct hm_cms_chip *chip)
{
	return hm_vot_effective(HM_VOT_CHG_SUSPEND) > 0;
}

/* ---- 满充参数填充: ctx->cms.fv_mv/iterm_ma 的唯一赋值点 ----
 * 数据全部来自 FFC 表的 DT 解析结果(fill_ffc 暂存到 ctx), 表失配
 * 才用代码缺省兜底; 不碰 voter API——选定值由引擎每拍回投
 * FV/ITERM votable 下发主充(hm_chg_engine_chg_fv_iterm_landing),
 * cms 回读 votable(含引擎回投票)会成自锁环:
 *   快充会话(泵在跑): fv = 表末步 cv(兜底 4480 保守档);
 *     iterm = 表末步 iterm = 泵退出电流(现 1500mA, bus≈750mA
 *     ——泵 UCP 硬底 ~0.1-0.2A bus, 取 750mA 不赌适配器小电流
 *     段; 引擎 vbat 门限 ~2A 通常先退, 此值为下限保证);
 *   普充: fv = 表 norm_cv 列(温区普充档, 如高温 4200/老化 4450,
 *     兜底 4500); iterm 固定 300mA(≈0.043C, 规格满充点内)——
 *     泵退出交棒主充后按 300 收满, 快充的大 iterm 不外溢;
 * 快充/普充切换沿(泵退出交棒)fv 同值(表 cv==norm_cv)平滑 */
#define HM_CMS_TERM_FV_DFLT_MV		4500	/* 普充表外兜底: 规格
						 * 书充电限制电压 */
#define HM_CMS_TERM_FV_FAST_DFLT_MV	4500	/* 快充表失配兜底:
						 * 原 battery_cv 保守
						 * 档, 低于普充兜底
						 * (VOTE_MIN 取小生效) */
#define HM_CMS_TERM_ITERM_DFLT_MA	300	/* 普充固定截止电流 */
#define HM_CMS_TERM_ITERM_FAST_DFLT_MA	1500	/* 快充表失配兜底:
						 * 泵退出电流, bus
						 * ≈750mA */

static void hm_cms_fill_term_params(struct hm_cms_chip *chip,
		struct hm_chg_ctx *ctx)
{
	if (hm_cms_fastchg_active(chip)) {
		/* 快充会话: 表末步 cv + 泵退出电流 */
		ctx->cms.fv_mv = ctx->cms.ffc_fv_mv > 0 ? ctx->cms.ffc_fv_mv
				: HM_CMS_TERM_FV_FAST_DFLT_MV;
		ctx->cms.iterm_ma = ctx->cms.ffc_iterm_ma > 0 ? ctx->cms.ffc_iterm_ma
				: HM_CMS_TERM_ITERM_FAST_DFLT_MA;
	} else {
		/* 普充: 温区普充档 + 固定 300mA 收满 */
		ctx->cms.fv_mv = ctx->cms.norm_cv_mv > 0 ? ctx->cms.norm_cv_mv
				: HM_CMS_TERM_FV_DFLT_MV;
		ctx->cms.iterm_ma = HM_CMS_TERM_ITERM_DFLT_MA;
	}
}

/* ================================================================== */
/* 关机看护(由引擎②查询驱动, 每拍同步执行; 节奏 = 引擎 tick)         */
/* ================================================================== */

/* ---- KPOC 拔线看护(非 KPOC 零开销) ----
 * 确认拔线(usb 离线 + vbus < 2.5V)后: 发一次 CHGSTAT=1 uevent 通知
 * 用户态(KPOC 关机动画进程; 与 MTK mtk_chgstat_notify 同 env, 按
 * env 过滤的监听者无感接替——发送者是本 cms 设备而非 MTK charger/
 * 引擎设备, 按设备路径过滤的监听者需适配)→ 限时 200s 等优雅关机 →
 * 超时 kernel_power_off()(用户态卡死/没起来时的最后兜底, 防止拔线
 * 后设备常亮耗尽电池)。
 * 误判防线:
 *   - 离线沿本身已过 hm-charger 防抖(offline ≥ 2×扫描 settle), 这里
 *     再复核 vbus 实测(usb psy 读失败回 0 同样判拔线——主充挂了的
 *     KPOC 也没有可用的充电路径, 关机是正确处置);
 *   - PD 硬复位重谈的 vbus 瞬断: 2s 屏蔽窗, 起点由事件总线中枢
 *     记账(hm_transient_*, 查询见 hm_cms_exec_kpoc 开头; mtk
 *     ta_hardreset 同语义);
 *   - uevent 进入拔线态发一次, 等待期内每 60s 补发: MTK 的 60s
 *     限频只覆盖反复调用, 200s 等待内并不重发; 这里补发覆盖 KPOC
 *     用户态晚起/首包丢失, 不重置 200s deadline。 */
static void hm_cms_kpoc_notify(struct hm_cms_chip *chip)
{
	char *env[2] = { "CHGSTAT=1", NULL };

	chip->kpoc_next_uevent = jiffies +
			msecs_to_jiffies(HM_KPOC_UEVENT_RESEND_MS);
	kobject_uevent_env(&chip->dev->kobj, KOBJ_CHANGE, env);
}

static void hm_cms_exec_kpoc(struct hm_cms_chip *chip,
		const struct hm_chg_ctx *ctx)
{
	if (!hm_boot_is_kpoc())
		return;

	/* PD 硬复位屏蔽窗内的"离线"不判拔线: 瞬态起点在总线中枢记账,
	 * 这里只按 KPOC 的窗长查询(自家的 hreset 订阅/窗口随之拆除) */
	if (hm_transient_age_ms(HM_TRANSIENT_PD_HRESET) <
			HM_KPOC_HRESET_SHIELD_MS)
		return;

	if (chip->kpoc_unplug) {
		if (time_after_eq(jiffies, chip->kpoc_deadline)) {
			hm_info("kpoc: graceful shutdown timeout, power off\n");
			kernel_power_off();
		} else if (time_after_eq(jiffies, chip->kpoc_next_uevent)) {
			/* 用户态没起来或首包丢失: 周期补发, deadline 不动 */
			hm_cms_kpoc_notify(chip);
			hm_info("kpoc: CHGSTAT=1 resent (unplug wait)\n");
		}
		return;
	}

	if (!chip->kpoc_armed) {
		/* 开机竞态: KPOC 必带线起机, 首次 sense 到在线才算武装 */
		if (ctx->usb.usb_online)
			chip->kpoc_armed = true;
		return;
	}

	if (ctx->usb.usb_online || ctx->usb.vbus_mv >= HM_KPOC_UNPLUG_VBUS_MV)
		return;				/* 还在线 / 瞬断 */

	/* 拔线确认: 首次 uevent + 限时(等待期内由上面的分支周期补发) */
	chip->kpoc_unplug = true;
	chip->kpoc_deadline = jiffies +
			msecs_to_jiffies(HM_KPOC_SHUTDOWN_WAIT_MS);
	hm_cms_kpoc_notify(chip);

	hm_info("kpoc: charger unplugged (vbus=%dmV), notify userspace, power off in %ums\n",
			ctx->usb.vbus_mv, HM_KPOC_SHUTDOWN_WAIT_MS);
}

/* ---- 低电硬底看护(条件与 rationale 见 HM_BATT_FLOOR_*) ----
 * 与 KPOC 拔线看护并列的最后防线: Android/用户态失灵无人关机时由
 * 内核掐断, 防电池深放到保护板锁死(锁死后须充电唤醒, 用户侧即
 * "充不进电"事故)。不做 uevent 优雅期: 能走到这里说明决策方已死
 * 且 0%/硬底下已无数据可保; 连续 N 拍确认本身就是宽限 */
static void hm_cms_batt_floor(struct hm_cms_chip *chip,
		const struct hm_chg_ctx *ctx)
{
	int cell_mv;

	/* OCV 估计优先(smart_chg 已挤掉 IR 压降); 未算出时回退实测
	 * vbat——重载毛刺由 soc 双门与连续拍数兜住 */
	cell_mv = hm_ctx_vbat_cell(ctx);
	if (cell_mv <= 0)
		return;				/* 无数据: 不判 */

	if (cell_mv >= chip->batt_floor_mv || ctx->bat.ibat_ma > 0 ||
			ctx->bat.soc > 0) {
		chip->floor_hits = 0;
		return;
	}

	if (++chip->floor_hits < HM_BATT_FLOOR_HITS)
		return;

	hm_info("batt floor hit: cell=%dmV ibat=%dmA soc=%d, power off\n",
			cell_mv, ctx->bat.ibat_ma, ctx->bat.soc);
	kernel_power_off();
}

/* ---- 手机参数(总成里最先调用): 手机侧环境参数, 各场景共用 ----
 * 开机模式(LK ATAG): 一次开机内不变(hm_boot_mode 自带惰性缓存),
 * 在此集中取一次存 chip, 场景的模式门用 chip->boot_mode */
static void hm_cms_boot_params(struct hm_cms_chip *chip)
{
	chip->boot_mode = hm_boot_mode();
}

/* ---- 电量上限(电池保护): 到限关充, 低于回充 ----
 * 配置在 battery psy(CHARGE_CONTROL_LIMIT, 用户态可设, RAM 态断电
 * 即失, 非正常开机实际恒 0), 故不设模式门。判据即投票: votable 即
 * 状态(同值重投被短路), soc 是分钟级慢变量不用防抖, 判据插拔无关
 * (拔线耗到限下, 重插自然回充), 无本地状态机。直充路径由引擎快充
 * 门以同判据关(chg_disable 票管不住泵); status 诚实报
 * NOT_CHARGING, 满充样式展示归用户态策略 */
static void hm_cms_ui_soc_limit(struct hm_cms_chip *chip,
		struct hm_chg_ctx *ctx)
{
	hm_vot_vote(HM_VOT_CHG_DISABLE, HM_VOTER_CMS_LIMIT,
			ctx->bat.chg_limit_soc > 0 &&
			ctx->bat.ui_soc >= ctx->bat.chg_limit_soc, 0);
}

/* ---- 温区禁充看护: 温区表的 0 电流区经 chg_disable 票表达 ----
 * 判据只认 fill_temp_limit 的查表布尔(tbat/tboard_chg_prohibit,
 * 用实际温度查普充表, 与开机模式无关)——KPOC/META 同样禁充,
 * 不再需要 boot_mode 参与判据(2026-11 前靠它区分"0 区禁充"与
 * "模式门清 0 无意见", 是语义复用的补丁 + 温控洞)。直充路径由
 * 引擎快充门关(chg_disable 生效值检查 + 禁充时三限流非零门
 * 亦不满足) */
static void hm_cms_temp_guard(struct hm_cms_chip *chip,
		struct hm_chg_ctx *ctx)
{
	hm_vot_vote(HM_VOT_CHG_DISABLE, HM_VOTER_CMS_TEMP,
			ctx->cms.tbat_chg_prohibit || ctx->cms.tboard_chg_prohibit,
			0);
}

/* ---- FFC 阶梯充电: 电流 + 末步截止参数(暂存) ----
 * 三维查表(tbat × cycle × vbat), 见 hm_ffc.h。
 * 含同温区内电流单调递减约束(只降不升, 防步骤边界抖动)。
 * 末步截止参数(cv/iterm)只暂存到 ctx->ffc_*——按场景选定生效值
 * 归 hm_cms_fill_term_params(快充用 ffc_*, 普充用 norm_cv/全局)。
 * 模式门(内置): 非正常开机清 0 = 无意见(回落 DT 缺省)。 */
static void hm_cms_fill_ffc(struct hm_cms_chip *chip,
		struct hm_chg_ctx *ctx)
{
	const struct hm_ffc_step *last;
	int zone_idx, ffc_cur;

	if (chip->boot_mode != HM_BOOT_NORMAL) {
		ctx->cms.ichg_ffc_ma = 0;
		ctx->cms.ffc_fv_mv = 0;
		ctx->cms.ffc_iterm_ma = 0;
		ctx->cms.ffc_fault_cv_mv = 0;
		ctx->cms.ffc_fault_iterm_ma = 0;
		ctx->cms.norm_cv_mv = 0;
		return;
	}

	last = hm_ffc_last_step(&chip->ffc_tbl,
			ctx->bat.tbat, ctx->bat.bat_cycle);
	zone_idx = hm_ffc_zone_idx(&chip->ffc_tbl,
			ctx->bat.tbat, ctx->bat.bat_cycle);
	ffc_cur = hm_ffc_lookup(&chip->ffc_tbl,
			ctx->bat.tbat, ctx->bat.bat_cycle, hm_ctx_vbat_cell(ctx));

	/* 单调递减约束:
	 *   同区间: ffc_cur 钳到已到过的最低值(步骤只往后走, 电流
	 *   只减不增; 防查表边界抖动导致回升)
	 *   温区切换: 重置(新区间的表就是新策略, 可从大电流开始)
	 *   拔线: 清标记(下次插入从 step[0] 重走) */
	if (!ctx->usb.usb_online) {
		chip->ffc_last_zone = -1;
		chip->ffc_floor_ma = 0;
	} else if (zone_idx < 0 || zone_idx != chip->ffc_last_zone) {
		chip->ffc_last_zone = zone_idx;
		chip->ffc_floor_ma = ffc_cur;
	} else if (ffc_cur > chip->ffc_floor_ma) {
		ffc_cur = chip->ffc_floor_ma;
	} else {
		chip->ffc_floor_ma = ffc_cur;
	}

	ctx->cms.ichg_ffc_ma = ffc_cur;

	/* 末步截止参数只暂存, 不直接改 ctx->cms.fv_mv/iterm_ma——
	 * 场景选定(快充/普充)统一在 hm_cms_fill_term_params */
	if (last) {
		ctx->cms.ffc_fv_mv = last->cv_mv;
		ctx->cms.ffc_iterm_ma = last->iterm_ma;
		ctx->cms.ffc_fault_cv_mv = last->fault_cv_mv;
		ctx->cms.ffc_fault_iterm_ma = last->fault_iterm_ma;
		ctx->cms.norm_cv_mv = last->norm_cv_mv;
	} else {
		ctx->cms.ffc_fv_mv = 0;
		ctx->cms.ffc_iterm_ma = 0;
		ctx->cms.ffc_fault_cv_mv = 0;
		ctx->cms.ffc_fault_iterm_ma = 0;
		ctx->cms.norm_cv_mv = 0;
	}
}

/* ---- 电池/主板温度限流: 温区查表, 按充电场景选表 ----
 * 场景 = 普充 | 快充亮屏 | 快充灭屏(共 2 源 × 3 档 6 张表)。
 * 模式门(内置): 非正常开机清 0 = 无意见(回落 DT 缺省)。 */
static void hm_cms_fill_temp_limit(struct hm_cms_chip *chip,
		struct hm_chg_ctx *ctx)
{
	struct hm_cms_temp_table *tbat, *tboard;

	/* 禁充判定先行, 与开机模式无关(KPOC/META 同样要温度保护,
	 * 2026-11 前绑 boot_mode 是温控洞): 用实际温度查表, 落在
	 * 0 电流区/表外即禁充, 结果放独立布尔——不复用 ichg 的 0
	 * (那里 0=无意见, 与模式门清 0 混淆)。统一以普充表为禁充
	 * 基准(各场景表的 0 区保持一致, dtsi 已如此), 避免亮灭屏
	 * 翻转改变禁充边界 */
	ctx->cms.tbat_chg_prohibit =
			hm_cms_temp_cur(&chip->tbat_tbl, ctx->bat.tbat) == 0;
	ctx->cms.tboard_chg_prohibit =
			hm_cms_temp_cur(&chip->tboard_tbl, ctx->usb.tboard) == 0;

	if (chip->boot_mode != HM_BOOT_NORMAL) {
		ctx->cms.ichg_tbat_ma = 0;
		ctx->cms.ichg_tboard_ma = 0;
		return;
	}

	if (hm_cms_fastchg_active(chip)) {
		tbat = ctx->bat.screen_on ? &chip->tbat_fchg_on_tbl
				      : &chip->tbat_fchg_off_tbl;
		tboard = ctx->bat.screen_on ? &chip->tboard_fchg_on_tbl
					: &chip->tboard_fchg_off_tbl;
	} else {
		tbat = &chip->tbat_tbl;
		tboard = &chip->tboard_tbl;
	}

	ctx->cms.ichg_tbat_ma = hm_cms_temp_cur(tbat, ctx->bat.tbat);
	ctx->cms.ichg_tboard_ma = hm_cms_temp_cur(tboard, ctx->usb.tboard);
}

/* ---- 电池本体电压估计(阻抗补偿, 纯测量换算, 无模式门) ---- */
static void hm_cms_fill_cell_est(struct hm_cms_chip *chip,
		struct hm_chg_ctx *ctx)
{
	/* 回路阻抗唯一口径在 hm-battery(BATT_R_MOHM), 引擎每拍已采进
	 * ctx; battery psy 未就绪的首拍用缺省兜底 */
	int r_mohm = ctx->bat.batt_r_mohm > 0 ? ctx->bat.batt_r_mohm
					 : CMS_BATT_R_DFLT_MO;
	int ircmp_mv = ctx->bat.ibat_ma * r_mohm / 1000;

	/* 补偿量封顶(防呆): 见 CMS_IR_CMP_VCLAMP_MV */
	if (ircmp_mv > CMS_IR_CMP_VCLAMP_MV)
		ircmp_mv = CMS_IR_CMP_VCLAMP_MV;

	ctx->cms.vbat_cell_mv = ctx->bat.vbat_mv - ircmp_mv;
}

/* ---- 智能充电总成: 场景函数的扁平编排(顺序即依赖) ----
 * 手机参数 → 参数填充(满充/FFC/温区/阻抗) → 动作类场景。
 * 各 fill 函数内置模式门(非正常开机自清 0), 编排层零 goto。
 * 新场景做成同款 (chip, ctx) 函数, 在此按依赖挂调用 */
static void hm_cms_smart_chg(struct hm_cms_chip *chip,
		struct hm_chg_ctx *ctx)
{
	hm_cms_fill_cell_est(chip, ctx);
	hm_cms_boot_params(chip);
	hm_cms_fill_ffc(chip, ctx);
	hm_cms_fill_term_params(chip, ctx);
	hm_cms_fill_temp_limit(chip, ctx);

	/* ---- 动作类场景 ---- */
	hm_cms_ui_soc_limit(chip, ctx);
	hm_cms_temp_guard(chip, ctx);
}

/* ---- cms_psy: 引擎查询口(GET), 同步完成 填充+检测 ----
 * 引擎每 tick 感知完, 携带 ctx 指针 GET CTX_PTR:
 * 本 case 用测量段(tbat/tboard/vbat...)查表填参数结果段,
 * 并跑异常检测, 然后返回——引擎拿到返回时 ctx 已就绪 */
static int hm_cms_get_prop(struct power_supply *psy,
		enum power_supply_property psp,
		union power_supply_propval *val)
{
	struct hm_cms_chip *chip = power_supply_get_drvdata(psy);
	struct hm_chg_ctx *ctx;

	switch ((int)psp) {
		case HM_POWER_SUPPLY_PROP_CTX_PTR:
			/* val->strval 为引擎带来的 ctx 指针(内建双方,
			 * 终身有效); 收存并同步完成 填充+检测。
			 * 空指针防御: 本 psy 无属性表(用户空间够不到),
			 * 但内核里任何一处误传 NULL 都会直接砸在下游
			 * 写 ctx 的第一行 */
			ctx = (struct hm_chg_ctx *)val->strval;
			if (!ctx)
				return -EINVAL;
			chip->ctx = ctx;

			hm_cms_smart_chg(chip, ctx);

			/* 关机看护放最后: 低电硬底要用 smart_chg 刚填的
			 * vbat_cell; KPOC 用感知段的 usb_online/vbus */
			hm_cms_exec_kpoc(chip, ctx);
			hm_cms_batt_floor(chip, ctx);
			return 0;
		default:
			return -EINVAL;
	}
}

/* 6.6 的 __power_supply_register() 对空属性表直接返回 -EINVAL,
 * 属性表不能为空. 只列 TYPE: 它是核心特例(sysfs 读 type 走
 * psy->desc->type, 不回调驱动), 拿来占位; 真实数据仍由
 * hm_cms_get_prop() 经 set/get 接口按枚举号取(不经属性表). */
static const enum power_supply_property hm_cms_psy_props[] = {
	POWER_SUPPLY_PROP_TYPE,
};

static const struct power_supply_desc hm_cms_psy_desc = {
	.name = HM_PSY_CMS,
	.type = POWER_SUPPLY_TYPE_UNKNOWN,
	.get_property = hm_cms_get_prop,
	.properties = hm_cms_psy_props,
	.num_properties = ARRAY_SIZE(hm_cms_psy_props),
};

/* ---- DT 参数解析: probe 里唯一的一站式取参口 ----
 * 各属性语义/单位/钳位见各赋值处注释; 温区限流表解析见
 * hm_cms_temp_table_init(缺省表按 HM_CMS_PWR_LEVEL 选套) */
static void hm_cms_parse_dt(struct hm_cms_chip *chip)
{
	struct device_node *np = chip->dev->of_node;

	/* 低电硬底阈值: 电池规格书值; DT 未配/配 0 用缺省 */
	of_property_read_u32(np, "hm,cms,batt-floor-mv",
			(u32 *)&chip->batt_floor_mv);
	if (chip->batt_floor_mv <= 0)
		chip->batt_floor_mv = HM_BATT_FLOOR_DFLT_MV;

	/* 温区限流表: 六张表同形初始化(纯数据配置——行只增不改形,
	 * 与 votable "行为单元不建注册表"的裁决不同类, 数据配置恰是
	 * 表驱动的正确用法); DT 未配/格式错由 init 各自回落缺省表 */
	{
		const struct {
			const char			*prop;
			struct hm_cms_temp_table	*tbl;
			const struct hm_temp_row	*dflt;
			int				dflt_rows;
			const char			*name;
		} tbls[] = {
			{ "hm,cms,tbat-cur-table",	&chip->tbat_tbl,
			  hm_cms_tbat_dflt,		ARRAY_SIZE(hm_cms_tbat_dflt),
			  "tbat" },
			{ "hm,cms,tboard-cur-table",	&chip->tboard_tbl,
			  hm_cms_tboard_dflt,		ARRAY_SIZE(hm_cms_tboard_dflt),
			  "tboard" },
			{ "hm,cms,tbat-cur-table-fchg-on",
			  &chip->tbat_fchg_on_tbl,
			  hm_cms_tbat_fchg_on_dflt,
			  ARRAY_SIZE(hm_cms_tbat_fchg_on_dflt),
			  "tbat-fchg-on" },
			{ "hm,cms,tbat-cur-table-fchg-off",
			  &chip->tbat_fchg_off_tbl,
			  hm_cms_tbat_fchg_off_dflt,
			  ARRAY_SIZE(hm_cms_tbat_fchg_off_dflt),
			  "tbat-fchg-off" },
			{ "hm,cms,tboard-cur-table-fchg-on",
			  &chip->tboard_fchg_on_tbl,
			  hm_cms_tboard_fchg_on_dflt,
			  ARRAY_SIZE(hm_cms_tboard_fchg_on_dflt),
			  "tboard-fchg-on" },
			{ "hm,cms,tboard-cur-table-fchg-off",
			  &chip->tboard_fchg_off_tbl,
			  hm_cms_tboard_fchg_off_dflt,
			  ARRAY_SIZE(hm_cms_tboard_fchg_off_dflt),
			  "tboard-fchg-off" },
		};
		int i;

		for (i = 0; i < ARRAY_SIZE(tbls); i++)
			hm_cms_temp_table_init(chip->dev, np,
					tbls[i].prop, tbls[i].tbl,
					tbls[i].dflt, tbls[i].dflt_rows,
					tbls[i].name);
	}

	/* FFC 阶梯充电表(无缺省表, DT 未配时 valid=false → 无意见) */
	hm_ffc_parse_dt(chip->dev, np, &chip->ffc_tbl);
}

static int hm_cms_probe(struct platform_device *pdev)
{
	struct hm_cms_chip *chip;
	struct power_supply_config psy_cfg = { };
	struct power_supply *psy;

	hm_info("probe enter\n");

	chip = devm_kzalloc(&pdev->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;
	chip->dev = &pdev->dev;

	hm_cms_parse_dt(chip);

	/* 引擎 GET CTX_PTR 时经 get_drvdata 取 chip, 必须随注册传入 */
	psy_cfg.drv_data = chip;
	psy = devm_power_supply_register(&pdev->dev, &hm_cms_psy_desc,
			&psy_cfg);
	if (IS_ERR(psy)) {
		/* 6.6 内核对空属性表直接返回 -EINVAL */
		hm_err("register cms psy fail(%ld)\n", PTR_ERR(psy));
		return PTR_ERR(psy);
	}

	platform_set_drvdata(pdev, chip);

	/* 注: KPOC 拔线的 HRESET 屏蔽不再走事件订阅——瞬态起点由总线
	 * 中枢记账(hm_transient_*), 本模块零订阅零回调, 连"注册失败
	 * 降级"的路径一并消失 */

	hm_info("probe ok\n");
	return 0;
}

static int hm_cms_remove(struct platform_device *pdev)
{
	return 0;
}

static const struct of_device_id hm_cms_of_match[] = {
	{ .compatible = "hm,cms", },
	{ },
};
MODULE_DEVICE_TABLE(of, hm_cms_of_match);

static struct platform_driver hm_cms_driver = {
	.driver = {
		.name = "hm-cms",
		.of_match_table = hm_cms_of_match,
	},
	.probe = hm_cms_probe,
	.remove = hm_cms_remove,
};

module_platform_driver(hm_cms_driver);
MODULE_AUTHOR("ranxuefeng2022");
MODULE_DESCRIPTION("HM charging management service (sync query: params fill + abnormal check)");
MODULE_LICENSE("GPL");
