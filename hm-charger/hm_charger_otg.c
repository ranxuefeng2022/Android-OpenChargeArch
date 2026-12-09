// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2026 ranxuefeng2022
 */
/*
 * hm_charger_otg.c - OTG 供电会话管理
 *
 * 从 hm_charger.c 按域拆出(见 hm_charger.h 的四编译单元说明)。
 * 职责: 本机转源角色(供电给配件)期间, 把充电侧让开(关充+强制
 * 撤挂起+拆检测会话), 并压制"采样到自己的 boost 输出"造成的
 * 假插入。VBUS 开关本身归 tcpc/extcon 原生链, 本模块不碰。
 */
#include <linux/kernel.h>

#define HM_LOG_TAG "HMCHG_USB:"

#include "hm_log.h"
#include "hm_charger.h"
#include "voter.h"

/* 失去受电姿态(转源角色)的公共拆机路径: 撤票+停检测(同真实拔出);
 * 在位已确认的借防抖走标准离线(uevent+事件发布在 debounce_work
 * 上下文完成, 调用方若在通知链回调里, 不得嵌套 publish——blocking
 * notifier 的读写锁嵌套有死锁风险)。幂等; OTG 会话进入时调用 */
static void chg_sink_posture_drop(struct chg_chip *chip)
{
	chg_response_cable_cb(chip, false);

	mutex_lock(&chip->lock);
	if (chip->usb_present) {
		chip->usb_raw = false;
		mod_delayed_work(system_wq, &chip->debounce_work, 0);
	}
	mutex_unlock(&chip->lock);
}

/* 主充是否正在出 OTG 5V(现势读口, 纯内存快照不读寄存器)。
 * 正常路径由主充驱动在 BOOST_EN 前后同步通知(OTG_SESSION); 本读口
 * 兜底通知失败/框架缺失的情况: VBUS 采样按"在位"上来时先看是不是
 * 自己的输出, 别当适配器插入 */
bool chg_otg_output_on(struct chg_chip *chip)
{
	struct power_supply *psy = chg_primary_psy(chip);
	int v;

	if (!psy || hm_psy_read_int(psy,
				HM_POWER_SUPPLY_PROP_OTG_OUT_ON, &v))
		return false;

	return !!v;
}

/* OTG 供电会话(主充驱动同步通知, 见 scv89601p.c sc89602d_otg_notify):
 * 进入时 VBUS 上马上就是自己的 boost 输出——先关门禁(假插入), 关充
 * 电(HM_VOTER_OTG)+撤挂起(HIZ 高阻会堵死 boost 输出路径)落定后再拆
 * 在跑的充电/检测会话(让路失败时受电姿态/在位全保留); 退出时撤票,
 * votable 把真实仲裁值重新落进
 * 芯片。VBUS 开关本身归 tcpc/extcon 原生链, 本框架不碰。
 * 通知先于 BOOST_EN、撤销晚于 BOOST_EN=0, 所以本框架永远不会在
 * 自己的输出上起充电/检测。幂等; 进程上下文调用。
 * 返回 <0 = 让路没写下去(主充不可达/I2C 失败): 调用方(主充驱动)
 * 据此拒绝出 5V——安全态不成立就不许 boost */
int chg_otg_session_set(struct chg_chip *chip, bool on)
{
	int rc = 0, rc2;

	if (on == chip->otg_active)
		return 0;

	if (on) {
		chip->otg_active = true;	/* 先关门禁(VBUS 采样) */
		rc = hm_vot_vote(HM_VOT_CHG_DISABLE, HM_VOTER_OTG, true, 0);
		/* HIZ=0 是 boost 输出的硬前提: VOTE_SET_ANY 下别的
		 * client 的挂起票撤不掉(任一 true 即 true), 用 override
		 * 强制拉低, 退出时释放并重放真实仲裁值 */
		rc2 = vote_override(hm_vot(HM_VOT_CHG_SUSPEND),
				HM_VOTER_OTG, true, 0);
		if (!rc)
			rc = rc2;
		if (rc) {
			/* 让路失败: 回滚会话, 别让驱动在危险态下拉 boost。
			 * 拆机推迟到投票落定后: sink_posture_drop 的强制
			 * 离线是 mod(0), 先拆再回滚的话窗口抢在回滚前
			 * 提交, boost 没出、受电姿态没丢, 在位却被拆成
			 * 离线, 要等下一次物理沿才愈合 */
			hm_err("otg session start fail: %d, rollback\n", rc);
			vote_override(hm_vot(HM_VOT_CHG_SUSPEND),
					HM_VOTER_OTG, false, 0);
			hm_vot_vote(HM_VOT_CHG_DISABLE, HM_VOTER_OTG, false, 0);
			chip->otg_active = false;
			return rc;
		}
		chg_sink_posture_drop(chip);
	} else {
		chip->otg_active = false;
		/* 释放失败时 vote_override() 会保留 override 状态(硬件
		 * 仍停在 override 值), 这里至少要把失败暴露出来: 否则
		 * 后续同值投票不会重发, HIZ/挂起与框架长期不一致(M2) */
		rc = vote_override(hm_vot(HM_VOT_CHG_SUSPEND), HM_VOTER_OTG,
				false, 0);
		if (rc)
			hm_err("otg end: release suspend override failed: %d\n",
					rc);
		rc2 = hm_vot_vote(HM_VOT_CHG_DISABLE, HM_VOTER_OTG, false, 0);
		if (rc2)
			hm_err("otg end: withdraw chg_disable failed: %d\n",
					rc2);
	}
	hm_info("otg session %s\n", on ? "start" : "end");
	return 0;
}
