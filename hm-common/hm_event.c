// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2026 ranxuefeng2022
 */
/*
 * hm_event.c - 模块间通信的公共事件总线
 *
 * 框架唯一的 blocking notifier chain; register/unregister/publish
 * 对所有 hm 模块导出. 只在 hm-common 构建一次(见本目录 Makefile).
 */
#include <linux/export.h>
#include <linux/jiffies.h>
#include <linux/limits.h>
#include <linux/notifier.h>
#include <linux/sched/clock.h>
#include <linux/time64.h>

#define HM_LOG_TAG "HMCHG_EVENT:"
#include "hm_log.h"

#include "hm_event.h"

static BLOCKING_NOTIFIER_HEAD(hm_event_nh);

/* ---- 瞬态屏蔽中枢(契约见 hm_event.h) ----
 * 只记起点不清除: 查询方自带窗长做"距上次瞬态不足 N ms"判据;
 * 单个 unsigned long 的 WRITE_ONCE/READ_ONCE, 无锁 */
static unsigned long hm_transient_jf[HM_TRANSIENT_NUM];

static void hm_transient_mark(enum hm_transient_id id)
{
	unsigned long now = jiffies;

	/* jiffies 回绕经过 0 时(INITIAL_JIFFIES 为负, 32 位开机约
	 * 5 分钟到 0)会与"从未发生"哨兵 0 撞车: 抬到 1, 引入的龄
	 * 误差 <=1ms */
	if (!now)
		now = 1;
	WRITE_ONCE(hm_transient_jf[id], now);
}

unsigned long hm_transient_age_ms(enum hm_transient_id id)
{
	unsigned long jf = READ_ONCE(hm_transient_jf[id]);

	if (!jf)
		return ULONG_MAX;		/* 从未发生: 按足够老处理 */

	return jiffies_to_msecs(jiffies - jf);
}
EXPORT_SYMBOL_GPL(hm_transient_age_ms);

/* 回调链耗时看门狗(参照 tcpc 栈 TCPC_NOTIFY_OVERTIME 的做法,
 * tcpci.c 里 local_clock() 包住 srcu_notifier_call_chain 超时 WARN):
 * hm_event.h 约定回调是"快照+踢 work"级——本测量包的是整条链
 * (所有订阅者串行之和, 不区分个体), 超限报事件号+耗时.
 *
 * 阈值校准(10ms):
 *   - 合规回调(写 jiffies/排 work/netlink 入队)在 µs 级;
 *   - CHG_RST 的 rerun 链(7 个 votable, 值变化时回写主充 I2C, ms
 *     级)已收编: hm-charger 的回调只踢 rst_work, 重活在 work 里
 *     跑。它此前是全框架唯一的自留例外(本阈值即为它校准), 收编后
 *     合规回调回到 µs 级; 阈值维持 10ms 不再收紧——console 唤醒/
 *     慢终端等调度抖动仍需余量, 紧阈值只会换来误报;
 *   - >10ms 只剩违规: 回调内睡眠(~ms 级及以上的协议握手/忙等/
 *     循环轮询), 正是"重活丢 workqueue"约定要挡的东西.
 *
 * 不照抄 WARN_ON 而用限频 err: WARN 染 taint 且 panic_on_warn
 * 机型直接关机, 生产不可承受; hm_err_ratelimited 自带限频
 * (5s 窗/10 条)防故障刷屏. 定位路径: 事件号 + 各发布点发布前的
 * hm_info(typec/pd/hreset/wd 均有)即能锁定发布者, 再经事件号
 * switch 找订阅者.
 */
#define HM_EVT_NOTIFY_OVERTIME_MS	10
#define HM_EVT_NOTIFY_OVERTIME_NS	(HM_EVT_NOTIFY_OVERTIME_MS * \
					 NSEC_PER_MSEC)

int hm_event_register_notifier(struct notifier_block *nb)
{
	return blocking_notifier_chain_register(&hm_event_nh, nb);
}
EXPORT_SYMBOL_GPL(hm_event_register_notifier);

void hm_event_unregister_notifier(struct notifier_block *nb)
{
	blocking_notifier_chain_unregister(&hm_event_nh, nb);
}
EXPORT_SYMBOL_GPL(hm_event_unregister_notifier);

int hm_event_publish(unsigned long event, void *data)
{
	u64 t = local_clock();
	unsigned long long elapsed_us;
	int ret;

	/* 内置瞬态记账, 先于回调链(订阅方与查询方同沿看到一致起点)。
	 * 只认本头定义的载荷契约; 无载荷/未知事件不碰 */
	if (event == HM_EVT_TCPC_HARD_RESET && data &&
			hm_hreset_issued(((const struct hm_notify *)data)->hreset.state))
		hm_transient_mark(HM_TRANSIENT_PD_HRESET);

	ret = blocking_notifier_call_chain(&hm_event_nh, event, data);

	/* local_clock 双读 ~百 ns 级, 对 µs 级回调可忽略不计 */
	elapsed_us = div_u64(local_clock() - t, NSEC_PER_USEC);
	if (elapsed_us > HM_EVT_NOTIFY_OVERTIME_MS * USEC_PER_MSEC)
		hm_err_ratelimited("event %lu chain took %llu us (limit %u ms), "
				"subscriber slept or overworked in callback\n",
				event, elapsed_us, HM_EVT_NOTIFY_OVERTIME_MS);

	return ret;
}
EXPORT_SYMBOL_GPL(hm_event_publish);
