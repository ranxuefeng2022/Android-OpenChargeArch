/* SPDX-License-Identifier: GPL-2.0 */
/* Copyright (c) 2015-2017, 2019 The Linux Foundation. All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 and
 * only version 2 as published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */
/*
 * voter.h - hm 模块共用的投票框架
 *
 * 移植自高通成熟的 pmic-voter. 相对 upstream 的差异:
 *   - client 用字符串而非 int 下标, 首次投票时注册, 跨模块用户
 *     不会撞下标;
 *   - 全局名字注册表 + find_votable(), 模块 B 能拿到模块 A 创建
 *     的 votable;
 *   - 增加 destroy_votable() / vote_override() / rerun_election();
 *   - 无 debugfs 接口: 可观测性来自 vote() 的选举日志(受
 *     dynamic-debug 控制); API 级强制票是 vote_override().
 *   - 导出面按实际使用收缩(2026-12): 删除零用户的查询族
 *     (get_effective_client / is_override_vote_enabled 等)与外部
 *     加锁族(lock_votable 等), 内部实现转 static——此前约一半
 *     导出符号无外部调用方, 接口宽度与真实用例对齐。
 *
 * 典型用法: 属主(hm-charger)在 probe() 里 hm_vot_create() 创建并
 * 直接填进集中缓存 hm_vots[], 使用者经 hm_vot()/hm_vot_vote() 按
 * index 访问(内部惰性 find 兜底探测顺序), 不再各模块自持指针。
 * votable 与 client 名是跨模块契约, 集中定义在下方的
 * HM_VOTABLE_* 与 HM_VOTER_* 常量, 不要散落字符串字面量。
 *
 * ---- API 导览(按身份对号入座, 详细契约见各分区) ----
 *   投票方(所有模块)   hm_vot_vote() / hm_vot_effective() / hm_vot()
 *   属主(hm-charger)   hm_vot_create() / hm_vot_destroy()
 *   特殊口             vote_override() / rerun_election() /
 *                      get_client_vote() / is_client_vote_enabled()
 *   属主回调内         is_client_vote_enabled_locked()
 *   第二属主预留       create_votable() / destroy_votable() /
 *                      find_votable() / votable_is_dead()
 *   (最后一组是裸原语: 无线充/双泵等新硬件端点的属主模块自建
 *   votable 时用。当前框架唯一属主是 hm-charger(硬件写路径收在
 *   它的回调里), 该组暂无第二用户, 保留为迁移路径)
 */
#ifndef __HM_VOTER_H__
#define __HM_VOTER_H__

#include <linux/types.h>

#include "hm_log.h"

struct votable;

enum votable_type {
	VOTE_MIN,		/* 启用票中的最小值胜出 */
	VOTE_MAX,		/* 启用票中的最大值胜出 */
	VOTE_SET_ANY,		/* 任一 client 投 true 即 true */
	NUM_VOTABLE_TYPES,
};

/* ------------------------------------------------------------------ */
/* 底层原语(第二属主预留; 框架内只有 voter.c 与下方 inline 使用)       */
/* ------------------------------------------------------------------ */

/*
 * 生命周期(voter.c 内部用引用计数实现, 对使用者只暴露结论):
 *   - find_votable() 返回时已持有一份引用(经 hm_vot() 缓存后作为
 *     "永期"引用保活, 不释放);
 *   - 属主 destroy_votable() 只把对象标记 dead 并摘出注册表, 内存
 *     由持有方保活;
 *   - dead 之后 vote()/vote_override()/rerun_election() 返回
 *     -ENODEV, 不会再碰回调与 data——已缓存的旧指针不会 UAF。
 */
struct votable *create_votable(const char *name, int votable_type,
		int (*callback)(struct votable *votable, void *data,
				int effective_result,
				const char *effective_client),
		void *data);
void destroy_votable(struct votable *votable);

/* 查任意模块创建的 votable; 没有返回 NULL */
struct votable *find_votable(const char *name);

/* 属主是否已销毁(dead). NULL 视为已销毁 */
bool votable_is_dead(struct votable *votable);

/* 底层投票/查询(hm_vot_vote()/hm_vot_effective() 的原语形态) */
int vote(struct votable *votable, const char *client_str,
		bool enabled, int val);
int get_effective_result(struct votable *votable);

/* ------------------------------------------------------------------ */
/* 投票方接口(所有模块; 日常代码只需要这一区)                          */
/* ------------------------------------------------------------------ */

/* ---- 跨模块 votable 名(create_votable/find_votable 的公共契约) ----
 * 属主(hm-charger)创建、多个消费者按名查找。名字是跨模块契约,
 * 集中在此, 两侧(创建/查找)都用本常量, 不散落字符串字面量 */
#define HM_VOTABLE_ICL			"icl"		/* 输入限流, mA */
#define HM_VOTABLE_ICHG			"ichg"		/* 充电电流, mA */
#define HM_VOTABLE_FV			"fv"		/* 浮充电压, mV */
#define HM_VOTABLE_ITERM		"iterm"		/* 终止电流, mA */
#define HM_VOTABLE_VINDPM		"vindpm"	/* 输入压降门限, mV */
#define HM_VOTABLE_CHG_DISABLE		"chg_disable"	/* 任一 true 关充 */
#define HM_VOTABLE_CHG_SUSPEND		"chg_suspend"	/* 任一 true 挂起 */

/*
 * 集中式 votable 缓存(各模块不再自持指针):
 *
 * 传统做法是每个模块 chip 里放 struct votable *xxx_votable, 用
 * hm_votable_get_by_name(&chip->xxx, "名字") 惰性缓存。5 个模块
 * 共 21 个指针字段、32 处样板 find 调用, 重复且容易漏。
 *
 * 这里把缓存集中到 voter.c 的一个数组(每个 votable 一份),
 * 属主 hm_vot_create() 注册时直接写入, 消费方全部用 index 接口:
 *
 *   属主: hm_vot_create(HM_VOT_ICHG, VOTE_MIN, cb, data)
 *         hm_vot_destroy(HM_VOT_ICHG)
 *   使用: hm_vot(HM_VOT_ICHG)                   → struct votable *
 *         hm_vot_vote(HM_VOT_ICHG, client, en, val)
 *         hm_vot_effective(HM_VOT_ICHG)        → int
 *
 * 并发安全: find_votable 本身 mutex 保护; 缓存指针赋值在所有
 * 支持架构上是原子的(指针写入), 最坏竞态是多查一次 find(良性);
 * dead 检测后重查, rebind(属主 re-probe)自动拿到新实例。
 *
 * lifecycle: create/destroy 在 hm-charger probe/remove(属主),
 * 消费方只需处理 "not created yet"(hm_vot() 返回 NULL)。
 */
enum hm_vot_id {
	HM_VOT_ICL,
	HM_VOT_ICHG,
	HM_VOT_FV,
	HM_VOT_ITERM,
	HM_VOT_VINDPM,
	HM_VOT_CHG_DISABLE,
	HM_VOT_CHG_SUSPEND,
	HM_VOT_NUM,
};

/* 名字表(与 enum 同序); 属主错误打印等只读场景可用 */
extern const char *const hm_vot_names[HM_VOT_NUM];
/* 集中缓存(写在 voter.c, 对外只经 hm_vot() 访问) */
extern struct votable *hm_vots[HM_VOT_NUM];

/* 按 index 获取 votable(dead 自动重查); 未创建返回 NULL */
static inline struct votable *hm_vot(enum hm_vot_id id)
{
	struct votable *v;

	if (id >= HM_VOT_NUM)
		return NULL;
	v = READ_ONCE(hm_vots[id]);
	if (v && !votable_is_dead(v))
		return v;
	/* 未缓存或已死: 重查并更新缓存 */
	v = find_votable(hm_vot_names[id]);
	if (v)
		WRITE_ONCE(hm_vots[id], v);
	return v;
}

/* 按 index 投票(未创建返回 -ENODEV) */
static inline int hm_vot_vote(enum hm_vot_id id, const char *client,
		bool enabled, int val)
{
	struct votable *v = hm_vot(id);

	if (!v)
		return -ENODEV;
	return vote(v, client, enabled, val);
}

/* 按 index 读生效值(未创建返回 -ENODATA) */
static inline int hm_vot_effective(enum hm_vot_id id)
{
	struct votable *v = hm_vot(id);

	if (!v)
		return -ENODATA;
	return get_effective_result(v);
}

/* ---- 跨模块 voter 名(投票身份注册表, 防撞名 + 一眼看清全框架
 * 谁投了什么票)。字符串值即 votable 里的 client 名, 集中在这是
 * 为了: ① 各模块不在自己 .c 里重复 #define; ② 新模块投票前先查
 * 这里有没有已占用的身份; ③ 将来跨模块按名查票(get_client_vote)
 * 时两侧都用同一常量 */
#define HM_VOTER_DEFAULT		"DEFAULT_VOTER"	/* hm-charger: DT 缺省基线 */
#define HM_VOTER_POWER_DETECT	"POWER_DETECT_VOTER" /* hm-charger: 功率扫描 */
#define HM_VOTER_OTG			"OTG_VOTER"	/* hm-charger: OTG 会话 */
#define HM_VOTER_BOOTMODE		"BOOTMODE_VOTER" /* hm-charger: META 限流 */
#define HM_VOTER_WATER			"WATER_VOTER"	/* hm-charger: 进水限流 */
#define HM_VOTER_THERMAL		"thermal"	/* hm-charger: AP 热控 */
#define HM_VOTER_ENG_TERM		"chg_engine_term" /* engine: 普充截止 */
#define HM_VOTER_ENG_SMART		"smart_chg"	/* engine: 智能充电落地 */
#define HM_VOTER_CMS_LIMIT		"chg_limit"	/* cms: 电量上限 */
#define HM_VOTER_CMS_TEMP		"cms_temp"	/* cms: 温区禁充 */
#define HM_VOTER_FCHG			"fchg_algo"	/* fchg: 直充会话挂起 */
#define HM_VOTER_FACTORY		"factory"	/* hm-sysfs: 产线强制 */
#define HM_VOTER_RESTART		"RESTART_VOTER" /* hm-charger: 重启前安全态
							 * override(挂起强制释放;
							 * 置后不撤, 重启在即) */

/* ------------------------------------------------------------------ */
/* 属主接口(hm-charger; 新硬件端点属主见上方底层原语区)                */
/* ------------------------------------------------------------------ */

/*
 * 属主侧注册/注销: 创建即把结果写入集中缓存(hm_vot() 立即可见,
 * 消费方连首次 find 都省了), destroy 置 dead 触发重查。返回 0 或
 * -errno(重名 -EEXIST/参数 -EINVAL/内存 -ENOMEM)。属主以外的
 * 模块不应直接碰 create_votable()/destroy_votable()。
 */
int hm_vot_create(enum hm_vot_id id, int votable_type,
		int (*callback)(struct votable *votable, void *data,
				int effective_result,
				const char *effective_client),
		void *data);
/* 未创建过的 id 安全空转(destroy_votable(NULL) 容忍) */
void hm_vot_destroy(enum hm_vot_id id);

/* ------------------------------------------------------------------ */
/* 特殊口(语义见各注释; 使用前先读)                                   */
/* ------------------------------------------------------------------ */

/*
 * 强制票: enabled=true 时无视选举结果, 直接把 val 下发回调
 * (OTG 让路/restart 安全态用); false 重放真实仲裁值。
 * override_client 必须是持久字符串(static/kstrdup): 按指针存, 不拷贝。
 */
int vote_override(struct votable *votable, const char *override_client,
		bool enabled, int val);

/*
 * 重选并重下发当前仲裁结果(值不变也强制走一次回调): 主充寄存器
 * 被外部复位(WD 超时)后, votable 缓存的"已下发"状态失真, 用它
 * 把全部仲裁值重新落进芯片。NULL 安全(-EINVAL)。
 */
int rerun_election(struct votable *votable);

/* 读指定 client 的票面值; 从未投票/查询未知名回 -EINVAL */
int get_client_vote(struct votable *votable, const char *client_str);

/* 指定 client 的票是否在生效(enabled) */
bool is_client_vote_enabled(struct votable *votable,
		const char *client_str);

/*
 * 同上, 但要求调用方已持有该 votable 的 vote 锁——框架内唯一合法
 * 场景是属主的 votable 回调(回调本就跑在锁下, 见 create_votable),
 * 用于在回调里打印当前票面。回调外请用不带 _locked 的版本。
 */
bool is_client_vote_enabled_locked(struct votable *votable,
		const char *client_str);

#endif /* __HM_VOTER_H__ */
