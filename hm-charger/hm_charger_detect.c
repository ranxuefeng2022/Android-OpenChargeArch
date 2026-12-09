// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2026 ranxuefeng2022
 */
/*
 * hm_charger_detect.c - 充电检测管线与输入协议选择
 *
 * 从 hm_charger.c 按域拆出(见 hm_charger.h 的四编译单元说明):
 * BC1.2 → 5V 功率扫描 → QC 探测 → QC 扫描 → 收尾 的状态机,
 * 以及 5V/HVDCP/PPS 协议的选择与执行(菜单发布在收尾, 点菜口是
 * usb psy 的 PROTOCOL_SELECT)。
 *
 * 状态机与 hm_fchg_sm 的 fchg 状态机同款风格(2026-12 统一):
 *   - 每状态一个 handler, 返回下一状态或 DET_KEEP;
 *   - 迁移唯一经 chg_det_set_state() 应用(单点日志/越界兜底);
 *   - handler 额外返回下一拍间隔(ms, <0 = 停转等外部沿),
 *     由 chg_det_work 统一重排——取代旧版散在 case 里的
 *     goto resched/out。
 * det_work 跑 chip->det_wq 专属队列(管线含秒级阻塞段, 不占
 * system_wq, 见 chg_chip.det_wq 注释)。
 */
#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>

#define HM_LOG_TAG "HMCHG_USB:"

#include "hm_log.h"
#include "hm_bootmode.h"
#include "hm_charger.h"
#include "voter.h"

/* 本文件私有的扫描/门限参数(DT 解析在 hub, 共享常量见 hm_charger.h) */
#define PWR_DET_STEP_POLL_MS	50	/* 窗口内折返轮询间隔, 兼首采延迟 */
#define PWR_DET_VBAT_FALLBACK_MV	4400	/* 电池 psy 读不到时的假设值 */
/* 负载验证门: 实测抽取低于档位此百分比 = 负载受限(本档空通过)。
 * 留调节余量——ICL 环自身精度 ±10%, 卡太紧会把饱和抽取的好
 * 适配器误判成负载受限而低估能力 */
#define PWR_DET_LOAD_RATIO_PCT	70
/* HVDCP 采纳快径判据(协议缺省/点菜已收拢引擎, 引擎的入场门用
 * vbat_cell 精确判据 HM_ENG_HVDCP_HEADROOM_MV): 与引擎同值 */
#define CHG_HVDCP_RAIL_MV	7000	/* vbus 高于此值判在 9V 轨(9V±5% 与
					 * 5V 轨之间干净分界) */
/* META(1)/ADVMETA(5) 开机插入的 ICL 上限, mA(MTK select_charging_
 * current_limit 的 META 分支 + IC 侧 AICR=200mA 兜底同值) */
#define CHG_META_ILIM_MA	200

static const char * const det_st_text[] = {
	"IDLE", "BC12", "PWR", "HVDCP", "PWR_QC", "DONE",
};

/* ---- BC1.2 / QC(HVDCP) 检测钩子 ----
 * 均经主充 psy 转发到驱动现成的同步接口, 框架不实现检测时序 */

/* 触发 BC1.2 检测: 调主充 run_bc12_detect 同步接口(触发→独占等待
 * 完成标志, 本调用阻塞 ~1s)。插入时硬件虽已自动跑过, 主动再做
 * 一次确保结论属于本框架; 结果由同一拍的 chg_bc12_poll 读取 */
static int chg_bc12_start(struct chg_chip *chip)
{
	struct power_supply *psy;

	psy = chg_primary_psy(chip);
	if (!psy)
		return -ENODEV;

	/* 0=主充自动选超时 */
	return hm_psy_write_int(psy,
			HM_POWER_SUPPLY_PROP_BC12_START, 0);
}

/* 读 BC1.2 检测结果(检测在 start 已同步跑完, 读一次即结果);
 * 直接透传 HM_POWER_SUPPLY_TYPE_*, 不做映射; 无效(UNKNOWN)重跑
 * 由状态机 DET_BC12 重拍完成 */
static int chg_bc12_poll(struct chg_chip *chip, int *result)
{
	struct power_supply *psy;

	*result = HM_POWER_SUPPLY_TYPE_UNKNOWN;

	psy = chg_primary_psy(chip);
	if (!psy)
		return -ENODEV;			/* 主充不可达: 状态机等待重试 */

	/* 读失败保持 UNKNOWN(状态机据此重跑检测), 成功透传不映射 */
	hm_psy_read_int(psy, HM_POWER_SUPPLY_PROP_VBUS_TYPE, result);

	return 0;
}

/* 启动 QC 探测: 调主充 set_hvdcp 同步接口, DP0.6V 1.3s→DM3.3V 的
 * 规范时序 + 请求 9V + 升压验证全在主充内完成(本调用阻塞 ~2s),
 * 返回码即结论(0=QC 适配器 / -ETIMEDOUT=普通 DCP 保持 5V, 安全
 * 空跑 / -EOPNOTSUPP=BC1.2 未完成或非 DCP); 暂存待 poll 取走 */
static int chg_hvdcp_probe_start(struct chg_chip *chip)
{
	struct power_supply *psy;

	psy = chg_primary_psy(chip);
	if (!psy) {
		chip->hvdcp_probe_rc = -ENODEV;
		return -ENODEV;
	}

	chip->hvdcp_probe_rc = hm_psy_write_int(psy,
			HM_POWER_SUPPLY_PROP_HVDCP_ENABLE, 1);
	return chip->hvdcp_probe_rc;
}

/* 读 QC 探测结果(探测在 start 已同步完成, 直接取暂存结论) */
static int chg_hvdcp_probe_poll(struct chg_chip *chip, bool *ok)
{
	*ok = !chip->hvdcp_probe_rc;
	return 0;
}

/* 读主充 vindpm 折返状态(扫描期布防值见 chg_pwr_sweep_phase):
 * 适配器撑不住当前 ICL 档时 VBUS 下垂触发输入电压环(主充
 * VINDPM_STAT=1), 芯片压输入电流保电压——该档实际未通过只是
 * 没掉线。读不到状态返回 false 不误杀, 由掉线(completion)兜底 */
static bool chg_pwr_vindpm_hit(struct chg_chip *chip)
{
	struct power_supply *psy;
	int v;

	psy = chg_primary_psy(chip);
	if (!psy)
		return false;

	if (hm_psy_read_int(psy,
				HM_POWER_SUPPLY_PROP_VINDPM_HIT, &v))
		return false;

	return !!v;
}

/* 电池电压读取(vindpm 布防用); 电池 psy 不可达按保守假设值 */
static unsigned int chg_pwr_vbat_mv(struct chg_chip *chip)
{
	int mv;

	if (!hm_psy_get_by_name(&chip->bat_psy, HM_PSY_BATTERY) &&
			!hm_psy_read_mv(chip->bat_psy,
				POWER_SUPPLY_PROP_VOLTAGE_NOW, &mv) &&
			mv > 0)
		return mv;

	return PWR_DET_VBAT_FALLBACK_MV;
}

/* PD(PPS) 头的 5V ICL: PD 协商电流, 无则对端 Rp 广播, 再与 eMark
 * 线缆上限取小; 胶水未起/查询失败回保守 500(SDP 级)。PD 合同是
 * 适配器的承诺值, 对 PPS 头比实测扫描更可信(跳过扫描的兜底) */
static unsigned int chg_pd_icl_ma(struct chg_chip *chip)
{
	struct hm_tcpc_info ti;
	union power_supply_propval val = {
		.strval = (const char *)&ti,
	};
	unsigned int icl;

	if (hm_psy_get_by_name(&chip->hm_tcpc_psy, HM_PSY_TCPC))
		return 500;

	if (HM_PSY_GET_PROP(chip->hm_tcpc_psy,
			HM_POWER_SUPPLY_PROP_TCPC_INFO_PTR, &val))
		return 500;

	if (ti.contract_ma > 0)
		icl = ti.contract_ma;
	else if (ti.rp_curr_ma > 0)
		icl = ti.rp_curr_ma;
	else
		icl = 500;

	/* eMark 线缆上限(0=无 eMark, 规范上 3A 内, 不再额外收紧) */
	if (ti.cable_ma > 0)
		icl = min(icl, (unsigned int)ti.cable_ma);

	return max(icl, 500u);
}

static bool chg_pwr_step_passes(struct chg_chip *chip,
		unsigned int step)
{
	unsigned long deadline;
	int real_ma;

	/* 输入已消失, 不等直接判败 */
	if (!READ_ONCE(chip->usb_raw))
		return false;

	reinit_completion(&chip->sweep_drop);
	hm_vot_vote(HM_VOT_ICL, HM_VOTER_POWER_DETECT, true, step);

	/* 窗口内轮询: 掉线(completion)或折返任一先到即判败, 失败档
	 * 不必耗满 settle 窗; 先睡一个轮询间隔再首采, 避开 ICL 阶跃
	 * 瞬态把能稳住的好适配器误杀 */
	deadline = jiffies + msecs_to_jiffies(chip->pwr_step_settle_ms);
	do {
		msleep(PWR_DET_STEP_POLL_MS);

		if (try_wait_for_completion(&chip->sweep_drop))
			return false;	/* 窗口内收到掉线信号 */

		if (chg_pwr_vindpm_hit(chip))
			return false;	/* 窗口内已折返, 早退 */

		if (READ_ONCE(chip->pd_pps_head))
			return false;	/* PPS 头迟到沿: 停扫, 收尾走 PD 数据 */
	} while (time_before(jiffies, deadline));

	/* 窗口耗尽: 收尾再各查一次, 兜住最后一段轮询间隔 */
	if (try_wait_for_completion(&chip->sweep_drop))
		return false;

	if (!READ_ONCE(chip->usb_raw) || chg_pwr_vindpm_hit(chip) ||
			READ_ONCE(chip->pd_pps_head))
		return false;

	/* 负载验证: ICL 是上限不是命令, 实抽 = min(档位, 需求)。
	 * 实测远低于档位(高 SoC 重插/CV taper/关充票)时本档对适配器
	 * 零考验——"通过"是空通过, 再爬也不产生信息, 判负载受限
	 * 即止爬: 落点是最后一个负载真跟得上的档(已验证), 高出的
	 * 余量风险由运行期硬件 vindpm 自保兜底(安全方向)。
	 * 读不到实测不误杀照常通过(vindpm_hit 同哲学);
	 * 口径用 chg_get_adapter_ibus_ma: 检测期泵未起、非 PPS,
	 * 自然落到主充 IBUS ADC——正是本相位的供电源 */
	if (!chg_get_adapter_ibus_ma(chip, &real_ma) && real_ma > 0 &&
			(unsigned int)real_ma * 100 <
			step * PWR_DET_LOAD_RATIO_PCT) {
		hm_info("sweep: load-limited (step %u, real %dmA), stop climbing\n",
				step, real_ma);
		return false;
	}

	return true;
}

/*
 * 充电头等效电路模型：
 *
 *   充电头 = 理想电压源 Vsrc 串联内阻 Rout
 *   （Rout 包含变压器绕组、整流管、输出电容 ESR、线缆和接触电阻）
 *
 * 输出电压：
 *   Vout = Vsrc - I * Rout
 *
 * 输出功率：
 *   P(I) = Vout * I = Vsrc*I - I²*Rout
 *
 * P(I) 是一条开口向下的抛物线。对 I 求导并令其为零：
 *   dP/dI = Vsrc - 2*I*Rout = 0
 *   => I_peak = Vsrc / (2*Rout)
 *
 * 物理含义：
 *   - I < I_peak 时，Vsrc*I 的线性增长快于 I²*Rout 的损耗，P 随 I 增大；
 *   - I > I_peak 时，内阻损耗开始占主导，P 随 I 增大而下降。
 *
 * 因此，仅凭内阻分压这一项，输出功率在数学上就必然存在一个峰值拐点，
 * 不需要任何保护电路介入。该峰值点即为充电头在给定 Vsrc/Rout 下的
 * 理论最大输出功率点，也是实际可用的工作上限。
 */

static unsigned int chg_pwr_sweep_phase(struct chg_chip *chip,
		unsigned int cap, unsigned int start_ma,
		unsigned int sweep_vindpm_mv)
{
	unsigned int stable = 0, cur = start_ma;

	/* 扫描期布防 vindpm: 5V 相位取 max(vbat+300, 4500); QC 相位
	 * 按 9V 轨取 DT 配置值 —— vbat+300 在 9V 轨上够不着适配器的
	 * 限流折叠(折到 5V 也不触发), 检测会退化成纯掉线判档 */
	hm_vot_vote(HM_VOT_VINDPM, HM_VOTER_POWER_DETECT, true,
			sweep_vindpm_mv);
	hm_dbg("sweep vindpm armed at %umV\n", sweep_vindpm_mv);

	while (cur <= cap) {
		if (!chg_pwr_step_passes(chip, cur))
			break;			/* 停在上一档 */

		stable = cur;
		cur += PWR_DET_STEP_MA;
	}

	stable = max(stable, PWR_DET_START_MA);

	/* 落在结果上; vindpm 落回常设折返保护 vbat+300(DEFAULT 持有,
	 * 撤扫描布防后 VOTE_MAX 生效的即它)——不显式落回的话 QC 相位
	 * 的高门限会残留在 IC, 回 5V 后输入环持续折返反而限充 */
	hm_vot_vote(HM_VOT_ICL, HM_VOTER_POWER_DETECT, true, stable);
	hm_vot_vote(HM_VOT_VINDPM, HM_VOTER_DEFAULT, true,
			chg_pwr_vbat_mv(chip) + PWR_DET_VINDPM_HEADROOM_MV);
	hm_vot_vote(HM_VOT_VINDPM, HM_VOTER_POWER_DETECT, false, 0);

	hm_dbg("sweep result %umA\n", stable);
	return stable;
}

/* 退出 PPS: 胶水复位栈侧充电策略并显式请求 5V 固定档(AW 栈的
 * 策略复位不发 PD 消息, 不显式要 5V 适配器会停在最后的 PPS 电压)。
 * 只管活会话的主动退出; 拔出/硬复位沿胶水自清 pps_en, 不经这里 */
static int chg_pps_exit(struct chg_chip *chip)
{
	if (hm_psy_get_by_name(&chip->hm_tcpc_psy, HM_PSY_TCPC))
		return -ENODEV;		/* 无 PD 平台层(非 tcpc 项目) */

	return hm_psy_write_int(chip->hm_tcpc_psy,
			HM_POWER_SUPPLY_PROP_TCPC_PPS_EN, 0);
}

/* 把选定协议作用到适配器: 5V/HVDCP 走主充 psy 的 QC 命令口;
 * PPS 走平台胶水 psy "hm_tcpc"的 APDO 策略开关(请求对已由
 * VBUS_REQ_MV/IBUS_REQ_MA 透传先行写齐, 缓存在胶水侧) */
static int chg_protocol_apply(struct chg_chip *chip, int proto)
{
	struct power_supply *psy = chg_primary_psy(chip);
	int rc = 0;

	if (!psy)
		return -ENODEV;

	switch (proto) {
		case HM_CHG_PROTO_5V:
			/* QC 扫描后适配器停在 9V, 必须显式降回 5V: 写 0 释放
			 * 主充 DP/DM, 适配器退出 continuous mode 回 5V;
			 * 普通 DCP 上是安全空跑(本就 5V); PD 头上 QC 本就
			 * 没握上, 同样空跑 */
			rc = hm_psy_write_int(psy,
					HM_POWER_SUPPLY_PROP_HVDCP_ENABLE, 0);
			break;
		case HM_CHG_PROTO_HVDCP:
			/* 重新走完整 QC 握手请求 9V(主充内部时序, 阻塞 ~2s);
			 * 前置(BC1.2=DCP 且探测命中)在 protocol_select 已校验 */
			rc = hm_psy_write_int(psy,
					HM_POWER_SUPPLY_PROP_HVDCP_ENABLE, 1);
			break;
		case HM_CHG_PROTO_PPS:
			/* 进 PPS: 拨 APDO 策略开关, 首笔请求用胶水缓存的
			 * 请求对(空 0/0 胶水拒 -EAGAIN 上抛, 调用方重试) */
			rc = hm_psy_get_by_name(&chip->hm_tcpc_psy,
					HM_PSY_TCPC);
			if (rc)
				return -ENODEV;	/* 无 PD 平台层(非 tcpc 项目) */
			rc = hm_psy_write_int(chip->hm_tcpc_psy,
					HM_POWER_SUPPLY_PROP_TCPC_PPS_EN, 1);
			break;
		default:
			rc = 0;
			break;
	}

	return rc;
}

/* KPOC 进水禁高压(镜像 MTK: WD 事件仅在 KPOC 下拨 enable_hv_charging,
 * mtk_charger notify_adapter_event 的 MTK_TYPEC_WD_STATUS case;
 * 非 KPOC 的进水只压 500mA 不禁协议)。拦三处: QC 探测入口
 * (探测本身会切 9V)/协议选择(HVDCP/PPS)/已在高压轨上的沿处理
 * (wd_work 弹回 5V) */
bool chg_hv_banned(struct chg_chip *chip)
{
	return hm_boot_is_kpoc() && chip->water_detected;
}

/* Context: 须持有 chip->proto_lock(见 chg_chip 字段注释): 协议账本
 * (sel_protocol/adapter_max_*)与 ICL 票的下发序列靠它原子; 含 ~2s
 * 阻塞握手, 只能在可睡眠上下文调用 */
static int chg_protocol_select_locked(struct chg_chip *chip, int proto)
{
	bool from_pps = false;
	int rc;
	int vbus_mv;

	/* 菜单只在 DET_DONE 发布: 管线运行期间拒绝选择(过早选
	 * HVDCP 会投下未测(可能为 0)的 ICL 而停充; QC 探测进行中
	 * 进 PPS, DP/DM 握手会打架 CC 上的 PD 协商). complete() 自己
	 * 的安全缺省调用发生在置 DONE 之后, 不受影响 */
	if (chip->det_st != DET_DONE)
		return -EAGAIN;

	/* 自 PPS 切出: 先弹回固定 PDO 再走目标协议路径(QC 握手/回 5V
	 * 都假定固定档在轨)。退出失败轨没动, 原样上抛本会话留在 PPS。
	 * 退出成功即账本落 5V——物理事实是"已在 5V 固定档"(pps_exit
	 * 显式请求 5V 固定档, PPS 退出永远经停 5V, 不会直接落 9V),
	 * 账本必须此刻承认而非等下一跳: 后继 apply 失败/switch 早退
	 * 的窗口里, PROTOCOL_NOW 与 rollback 分支都依赖它如实
	 * (adapter_max 不用在预设, 下方 switch 会按目标档重写) */
	if (chip->sel_protocol == HM_CHG_PROTO_PPS &&
			proto != HM_CHG_PROTO_PPS) {
		rc = chg_pps_exit(chip);
		if (rc)
			return rc;
		chip->sel_protocol = HM_CHG_PROTO_5V;
		from_pps = true;
	}

	switch (proto) {
		case HM_CHG_PROTO_5V:
			chip->adapter_max_mv = 5000;
			chip->adapter_max_ma = chip->icl_5v_ma ? : 500;
			break;
		case HM_CHG_PROTO_HVDCP:
			if (!chip->hvdcp_ok || chg_hv_banned(chip))
				return -EINVAL;
			/* QC2.0 固定请求 9V 档(见主充 set_hvdcp);
			 * VOLTAGE_MAX 语义 = 当前协商档位电压上限 */
			chip->adapter_max_mv = 9000;
			chip->adapter_max_ma = chip->icl_hvdcp_ma;
			break;
		case HM_CHG_PROTO_PPS:
			/* KPOC 进水禁高压同样拦 PPS 直充(MTK enable_hv_charging
			 * 门拦全部高压快充路径, hm 对应 QC/PPS 两族) */
			if (chg_hv_banned(chip))
				return -EINVAL;
			/* PPS 的菜单门(有无 APDO)/请求对校验/区间钳位
			 * +PD 粒度取整全在平台胶水侧; 这里只要求请求对
			 * 已写齐(胶水同款 -EAGAIN, 提前拒免空跑)并记账 */
			if (!chip->pps_req_mv || !chip->pps_req_ma)
				return -EAGAIN;	/* 请求对未写齐 */
			chip->adapter_max_mv = chip->pps_req_mv;
			chip->adapter_max_ma = chip->pps_req_ma;
			break;
		default:
			return -EINVAL;
	}

	/* 采纳快径: 目标 HVDCP 且实测已在 9V 轨(QC 扫描刚把适配器协商
	 * 上去, DP/DM 仍处 QC 驱动态)——轨不动、握手免做, 账本直接落
	 * 新档; 无轨切换, 也不需要下方的 ICL 安全钳制。QC 探测只会在
	 * QC 适配器上成功, 9V 轨 + hvdcp_ok 蕴含当前就是 QC 模式, 采纳
	 * 无歧义。!from_pps 守卫: 本调用刚做过 PPS 退出时轨正从 PPS
	 * 电压(~9V)滑向 5V(百 ms 级), 残值读数会假命中本门, 而 DP/DM
	 * 实际在 PD 模式非 QC——采纳即错账; 且 PPS 退出必经停 5V,
	 * "已在 9V"的前提物理上不可能成立 */
	if (!from_pps && proto == HM_CHG_PROTO_HVDCP &&
			!chg_get_vbus_mv(chip, &vbus_mv) &&
			vbus_mv >= CHG_HVDCP_RAIL_MV) {
		chip->sel_protocol = proto;
		hm_vot_vote(HM_VOT_ICL, HM_VOTER_POWER_DETECT, true,
				chip->adapter_max_ma);
		power_supply_changed(chip->usb_psy);
		hm_info("protocol: %d %umV %umA (adopt 9v rail)\n", proto,
				chip->adapter_max_mv, chip->adapter_max_ma);
		return 0;
	}

	/* 切轨前先把 ICL 压回安全值: 握手/升降压的 ~2s 里输入轨在换,
	 * 沿用旧档 ICL 等于拿旧档电流拉新档电压(5V 实测值挂上 9V 轨
	 * 功率近翻倍, 弱适配器会折返甚至握手失败); 切完由下面落新档 */
	hm_vot_vote(HM_VOT_ICL, HM_VOTER_POWER_DETECT, true,
			PWR_DET_START_MA);

	rc = chg_protocol_apply(chip, proto);
	if (rc) {
		/* 切换失败轨没动: 还原旧协议档位, 别停在安全值上 */
		hm_vot_vote(HM_VOT_ICL, HM_VOTER_POWER_DETECT, true,
				chip->sel_protocol == HM_CHG_PROTO_HVDCP ?
				chip->icl_hvdcp_ma :
				(chip->icl_5v_ma ? : 500));
		return rc;
	}

	chip->sel_protocol = proto;
	hm_vot_vote(HM_VOT_ICL, HM_VOTER_POWER_DETECT, true,
			chip->adapter_max_ma);
	power_supply_changed(chip->usb_psy);
	hm_info("protocol: %d %umV %umA\n", proto,
			chip->adapter_max_mv, chip->adapter_max_ma);
	return 0;
}

/* 对外唯一入口: proto_lock 把四个入口(引擎/confirm/wd_work/工厂)
 * 排成队列再走 locked 体, 交错窗口从"账本混合态"收敛为"后到者
 * 覆盖先到者"——后者是意图竞争(两调用方本来就要不同协议), 内在
 * 且无害; 前者才是 bug */
int chg_protocol_select(struct chg_chip *chip, int proto)
{
	int rc;

	mutex_lock(&chip->proto_lock);
	rc = chg_protocol_select_locked(chip, proto);
	mutex_unlock(&chip->proto_lock);
	return rc;
}

/* ------------------------------------------------------------------ */
/* 充电检测状态机                                                      */
/* ------------------------------------------------------------------ */

/* 状态迁移唯一应用点(与 fchg_set_state 同款): KEEP 哨兵/同态不动;
 * 越界值兜底回 IDLE——名字表只覆盖合法值, 脏值直接喂索引会读越界 */
static void chg_det_set_state(struct chg_chip *chip,
		enum chg_det_st st)
{
	if (st == DET_KEEP || chip->det_st == st)
		return;

	if ((unsigned)st >= ARRAY_SIZE(det_st_text) ||
			(unsigned)chip->det_st >= ARRAY_SIZE(det_st_text)) {
		hm_warn("det: invalid state %d -> %d, reset to idle\n",
				chip->det_st, st);
		chip->det_st = DET_IDLE;
		return;
	}

	hm_info("det: %s -> %s\n", det_st_text[chip->det_st],
			det_st_text[st]);
	chip->det_st = st;
}

static void chg_det_complete(struct chg_chip *chip)
{
	if (!chip->usb_present)
		return;

	chg_det_set_state(chip, DET_DONE);
	hm_info("pipeline took %ums\n",
			jiffies_to_msecs(jiffies - chip->det_jiffies));

	chg_type_confirm(chip);
}

/* PPS 头短路收尾: 跳过 QC 探测/9V 扫描, ICL 取 PD 数据后按 PPS
 * 类型收尾(classify 见 chg_type_confirm)。各阶段入口的迟到沿门
 * 共用本口, 保证无论 PD 事件何时到, 会话都以"PPS 头"结论落地 */
static void chg_pd_complete(struct chg_chip *chip)
{
	chip->icl_5v_ma = chg_pd_icl_ma(chip);
	chip->icl_hvdcp_ma = 0;
	chip->pwr_5v_done = true;
	chg_det_complete(chip);
}

/* ---- 各状态 handler: 返回下一拍间隔(ms); <0 = 停转 ----
 * 停转 = 收尾态(DET_DONE 后无事件)或等外部沿(插入/防抖/主充就绪
 * 都会重踢)。迁移统一经 chg_det_set_state() 应用, handler 内不
 * 直接写 chip->det_st */
static int chg_det_st_bc12(struct chg_chip *chip)
{
	int r, rc;

	/* ADVMETA(5): 跳过整条检测管线加速 META 开机(对齐 mt6360/
	 * mt6362 的 attach&&meta 强制 SDP, 不跑 BC12/功率扫描/QC 探测),
	 * 直接按 SDP 收尾; ICL 由 HM_VOTER_BOOTMODE 常压 200(META 限流),
	 * confirm 的安全缺省(select 5V)只落 icl_5v_ma 兜底 500, 取小后
	 * 即 200 */
	if (hm_boot_mode() == HM_BOOT_ADVMETA) {
		hm_info("advmeta: skip pipeline, force sdp\n");
		chip->bc12_result = HM_POWER_SUPPLY_TYPE_USB;
		chg_det_complete(chip);
		return -1;
	}

	/* start 即同步跑完(阻塞 ~1s), 同一拍直接读结果, 无需分拍轮询;
	 * 主充未就绪(-ENODEV)只等待重试且不占重做次数——避免开机竞态
	 * 把好适配器收尾成 SDP */
	rc = chg_bc12_start(chip);
	if (rc == -ENODEV)
		return DET_POLL_MS;

	chip->bc12_attempts++;

	rc = chg_bc12_poll(chip, &r);
	if (rc == -ENODEV)
		return DET_POLL_MS;

	chip->bc12_result = r;
	if (r == HM_POWER_SUPPLY_TYPE_USB_DCP ||
			r == HM_POWER_SUPPLY_TYPE_USB_CDP) {
		/* USB 域通知前置: 类型在 BC1.2 已定论, 枚举(SDP/CDP)
		 * 不该等后面的 ~2s 功率扫描; 只动 chg_type_usb, confirm
		 * 的幂等门比较 chg_type 不受影响, 收尾语义(安全缺省/
		 * 事件载荷)原样走 */
		chip->chg_type_usb = r;
		chg_extcon_report(chip);
		power_supply_changed(chip->usb_psy);

		/* 两者都先扫 5V 能力(适配器还在 BC1.2 后的空闲态);
		 * QC 探测只跟 DCP, 在扫描之后 */
		chg_det_set_state(chip, DET_PWR);
		return DET_POLL_MS;
	}

	/* 结果不在有效范围(UNKNOWN): 重跑本阶段(重拍后 handler 从头
	 * 执行, chg_bc12_start 会再次触发检测), 最多 BC12_RETRY_MAX 次 */
	if (r == HM_POWER_SUPPLY_TYPE_UNKNOWN &&
			chip->bc12_attempts < BC12_RETRY_MAX) {
		hm_warn("bc12: attempt %d/%d invalid, rerun\n",
				chip->bc12_attempts, BC12_RETRY_MAX);
		return DET_POLL_MS;
	}

	/* SDP/未知(重做耗尽): 能力由规范固定, 直接收尾 */
	chg_det_complete(chip);
	return -1;
}

/* 5V 功率扫描 →(DCP)QC 探测入口 */
static int chg_det_st_pwr(struct chg_chip *chip)
{
	bool is_cdp = (chip->bc12_result ==
			HM_POWER_SUPPLY_TYPE_USB_CDP);
	unsigned int cap = is_cdp ?
		PWR_DET_CAP_CDP_MA : PWR_DET_CAP_DCP_MA;
	unsigned int start = is_cdp ?
		chip->pwr_start_cdp_ma : chip->pwr_start_dcp_ma;

	/* PPS 头(PD 先于管线就绪): 不做 5V 功率扫描, ICL 取 PD 数据
	 * 直接收尾, 也不做后续 QC 探测 */
	if (READ_ONCE(chip->pd_pps_head)) {
		chg_pd_complete(chip);
		return -1;
	}

	/* 一次阻塞式线性扫描, 耗时上界 = 档数 x settle; det_work 是
	 * 可睡眠上下文, 阻塞合法(BC12/HVDCP 检测同风格)。等防抖重进
	 * 本态时不重扫 */
	if (!chip->pwr_5v_done) {
		chip->icl_5v_ma = chg_pwr_sweep_phase(chip,
				cap, start,
				max(chg_pwr_vbat_mv(chip) +
				    PWR_DET_VINDPM_HEADROOM_MV,
				    PWR_DET_VINDPM_MIN_MV));
		chip->pwr_5v_done = true;
	}

	if (!READ_ONCE(chip->usb_present))
		return -1;		/* 拔出在别处处理 */

	/* 掉线已采样、确认窗在跑: 等防抖落定再推进, 免得对死适配器
	 * 做 2s QC 探测还发假类型事件; 落定后要么离线路径收线, 要么
	 * 毛刺吸收接着走 */
	if (!READ_ONCE(chip->usb_raw))
		return chip->debounce_offline_ms;

	if (chip->bc12_result == HM_POWER_SUPPLY_TYPE_USB_CDP) {
		/* CDP: 不做 QC 探测, 收尾 */
		chip->icl_hvdcp_ma = 0;
		chg_det_complete(chip);
		return -1;
	}

	/* PPS 头迟到沿: 扫描已被短路停在此, 不做 QC 探测, 按 PD 数据
	 * 收尾 */
	if (READ_ONCE(chip->pd_pps_head)) {
		chg_pd_complete(chip);
		return -1;
	}

	/* DCP: 接着 QC 探测 */
	chg_det_set_state(chip, DET_HVDCP);
	return DET_POLL_MS;
}

/* QC(HVDCP) 探测 */
static int chg_det_st_hvdcp(struct chg_chip *chip)
{
	bool ok;

	/* PPS 头迟到沿(上一拍与本级之间到达): 对 PD 头的 QC 空探 ~2s
	 * 无意义, 按 PD 数据收尾 */
	if (READ_ONCE(chip->pd_pps_head)) {
		chg_pd_complete(chip);
		return -1;
	}

	/* KPOC 进水禁高压: QC 探测本身会把适配器切上 9V, 高压被禁时
	 * 不探测, 按普通 DCP 收尾(hvdcp_ok=false → confirm 不报
	 * HVDCP) */
	if (chg_hv_banned(chip)) {
		hm_info("hv banned(kpoc water), skip qc probe\n");
		chip->hvdcp_ok = false;
		chip->icl_hvdcp_ma = 0;
		chg_det_complete(chip);
		return -1;
	}

	/* 探测同步阻塞完成(含 QC 握手与升压验证, ~2s), 同一拍直接取
	 * 结论; 主充未就绪只等待重试, 不把好适配器误判成普通 DCP */
	if (chg_hvdcp_probe_start(chip) == -ENODEV)
		return DET_POLL_MS;

	chg_hvdcp_probe_poll(chip, &ok);

	chip->hvdcp_ok = ok;
	if (ok) {
		/* 探测命中: 转 QC 模式扫描 */
		chg_det_set_state(chip, DET_PWR_QC);
	} else {
		/* 普通 DCP: 5V 扫描已测过它 */
		chg_det_complete(chip);
	}
	/* 命中/未命中都重排: 未命中路径 complete 后按 DONE 停转,
	 * 多付的一拍空转无副作用(与原版 goto resched 同行为) */
	return DET_POLL_MS;
}

/* QC 模式功率扫描(9V 轨) */
static int chg_det_st_pwr_qc(struct chg_chip *chip)
{
	/* PPS 头迟到沿(双协议头 QC 探测命中, 但 PD 随后就绪): 不在
	 * 9V 轨上扫描——收尾分类为 PPS, 9V 由 type_confirm 的安全
	 * 缺省(select 5V)弹回 */
	if (READ_ONCE(chip->pd_pps_head)) {
		chg_pd_complete(chip);
		return -1;
	}
	/* 探测命中时主充 set_hvdcp 已把适配器协商到 9V(进入 QC 模式
	 * 这步探测时完成, 无需再进), 直接在 9V 下扫 QC 模式能力;
	 * 上限用 HVDCP 专属档 */
	chip->icl_hvdcp_ma = chg_pwr_sweep_phase(chip,
			PWR_DET_CAP_HVDCP_MA, chip->pwr_start_hvdcp_ma,
			chip->pwr_qc_vindpm_mv);
	chg_det_complete(chip);
	return -1;
}

void chg_det_work(struct work_struct *ws)
{
	struct chg_chip *chip =
		container_of(ws, struct chg_chip, det_work.work);
	int poll_ms = -1;

	pm_stay_awake(chip->dev);

	/* 拔出: 离线路径正在拆机(chg_det_stop 的 cancel_work_sync
	 * 在等本次运行), 到此为止, 不再推进状态机 */
	if (!READ_ONCE(chip->usb_present) && chip->det_st != DET_IDLE)
		goto out;

	switch (chip->det_st) {
		case DET_BC12:
			poll_ms = chg_det_st_bc12(chip);
			break;
		case DET_PWR:
			poll_ms = chg_det_st_pwr(chip);
			break;
		case DET_HVDCP:
			poll_ms = chg_det_st_hvdcp(chip);
			break;
		case DET_PWR_QC:
			poll_ms = chg_det_st_pwr_qc(chip);
			break;
		default:
			break;		/* IDLE/DONE: 停转, 等外部沿再踢 */
	}

out:
	pm_relax(chip->dev);
	if (poll_ms >= 0)
		queue_delayed_work(chip->det_wq, &chip->det_work,
				msecs_to_jiffies(poll_ms));
}

void chg_det_start(struct chg_chip *chip)
{
	/* 检测完成前的插入安全 ICL, 刻意低于 SDP 级 500mA
	 * (BC1.2 还没跑, 先按最弱源算)。必须投 HM_VOTER_POWER_DETECT:
	 * icl 是 VOTE_MIN 仲裁, 常设票(DEFAULT)不撤的话扫描档位与
	 * 收尾 ICL 永远压不过 200mA, 整个会话被钉死; 同 client
	 * 重投是替换语义, 后续逐级自然接管 */
	hm_vot_vote(HM_VOT_ICL, HM_VOTER_POWER_DETECT, true, PWR_DET_START_MA);
	/* ichg 不投 DEFAULT 票: 电流目标由 engine 每拍投 smart_chg(cms
	 * 温区值, 普充/快充/非正常都有值), DEFAULT 反而会以 VOTE_MIN
	 * 压住快充直充电流(普充 3A vs 快充 6A 路径不同), 或 engine 缺席
	 * 时把普充推到硬件上限。fv/iterm 保留 DEFAULT——FFC 未配时兜底 */
	hm_vot_vote(HM_VOT_FV, HM_VOTER_DEFAULT, true, chip->chg_fv_mv);
	hm_vot_vote(HM_VOT_ITERM, HM_VOTER_DEFAULT, true, chip->chg_iterm_ma);

	/* META(1)/ADVMETA(5) 开机限流(对齐 MTK select_charging_current_
	 * limit 的 META 分支 + IC 侧 AICR=200mA 兜底, mtk_basic_charger.c):
	 * 常设票压住整个会话的 ICL 上限(VOTE_MIN 与扫描档位自然取小);
	 * MTK 在 IC init 时即压 200mA, 本框架检测完成前 ICL 本就被
	 * POWER_DETECT 压在 200mA(PWR_DET_START_MA), 开机带线窗口等价 */
	if (chip->meta_ilim_en) {
		int m = hm_boot_mode();

		if (m == HM_BOOT_META || m == HM_BOOT_ADVMETA)
			hm_vot_vote(HM_VOT_ICL, HM_VOTER_BOOTMODE, true,
					CHG_META_ILIM_MA);
	}

	chip->chg_type = HM_POWER_SUPPLY_TYPE_UNKNOWN;
	chip->bc12_result = HM_POWER_SUPPLY_TYPE_UNKNOWN;
	chip->hvdcp_ok = false;
	chip->adapter_max_mv = 0;
	chip->adapter_max_ma = 0;
	chip->pps_req_mv = 0;
	chip->pps_req_ma = 0;
	chip->icl_5v_ma = 0;
	chip->icl_hvdcp_ma = 0;
	chip->sel_protocol = HM_CHG_PROTO_5V;
	chip->bc12_attempts = 0;
	chip->pwr_5v_done = false;
	chip->chg_type_usb = HM_POWER_SUPPLY_TYPE_UNKNOWN;
	chip->det_jiffies = jiffies;

	chg_det_set_state(chip, DET_BC12);
	mod_delayed_work(chip->det_wq, &chip->det_work, 0);
}

/* 拔出: 停机并清掉所有检测证据, 下次插入从零开始 */
void chg_det_stop(struct chg_chip *chip)
{
	cancel_delayed_work_sync(&chip->det_work);
	/* 迟到 PD 沿可能正在 type_work 里跑 chg_type_confirm: 先等它
	 * 结束再清会话证据, 避免"clear 与 confirm 写 chg_type"交错.
	 * 两个 work 都收掉后不会再有 confirm 在跑, 无需再持 type_lock
	 * (持了反而有自锁风险: confirm 路径可能间接回到这里) */
	cancel_work_sync(&chip->type_work);

	chg_det_set_state(chip, DET_IDLE);
	chip->chg_type = HM_POWER_SUPPLY_TYPE_UNKNOWN;
	chip->bc12_result = HM_POWER_SUPPLY_TYPE_UNKNOWN;
	chip->hvdcp_ok = false;
	chip->adapter_max_mv = 0;
	chip->adapter_max_ma = 0;
	chip->pps_req_mv = 0;
	chip->pps_req_ma = 0;
	chip->icl_5v_ma = 0;
	chip->icl_hvdcp_ma = 0;
	chip->sel_protocol = HM_CHG_PROTO_5V;
	chip->pwr_5v_done = false;
	/* PPS 头锁存随会话证据一起清。注意 det_start 不清: PD 协商
	 * 可能抢在 VBUS 防抖确认(det_start)之前就绪, 起管时清会
	 * 丢掉刚锁存的 PPS 判定 */
	chip->pd_pps_head = false;

	/* 拔出: USB 域通知全清(数据能力/充电档归零) */
	chip->chg_type_usb = HM_POWER_SUPPLY_TYPE_UNKNOWN;
	chg_extcon_report(chip);
}
