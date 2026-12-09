// SPDX-License-Identifier: GPL-2.0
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
 * voter.c - hm 模块共用的投票框架(移植自高通成熟的 pmic-voter)
 *
 * 相对 upstream 源码的改动:
 *   - include 修正(upstream 引 pmic-voter.h, 此处改名);
 *   - 所有公开接口补 EXPORT_SYMBOL_GPL;
 *   - 删 debugfs 接口(status/force_val/force_active): 可观测性由
 *     vote() 选举日志承担; force_active
 *     无非 debugfs 的设置途径, 一并移除, API 级覆盖用
 *     vote_override();
 *   - vote() switch 的 default 分支改为跳 out 标签解锁返回
 *     (upstream 持 vote_lock 直接 return, 非法类型会漏锁);
 *   - 值不变而生效 client 变了时 vote() 也触发回调(upstream 仅
 *     值变化触发), 保证 effective_client_id 不陈旧, 回调总能拿到
 *     新鲜的"谁"上下文; 回调必须幂等;
 *   - bug fix: vote_override() 的 NULL 回调保护(无回调建的
 *     votable 会崩); 注册表插入移到 create_votable() 末尾并做
 *     原子查重(原错误路径会把已释放的 votable 留在链表上);
 *   - 查询 API(is_client_vote_enabled/get_client_vote)不再把被查
 *     名字注册为副作用(upstream 查未知名会占一个槽).
 *   - 导出面收缩(2026-12): get_effective_client / is_override_
 *     vote_enabled 族零用户, 整体删除; lock_votable / votable_get
 *     等仅本文件使用的包装转 static——外部"原子读多状态"的用例
 *     出现时再重新导出, 不预支接口面.
 */
#include <linux/compiler.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>

/* 日志按模块过滤的固定 tag; 必须在第一个本地 include 之前定义
 * (voter.h 自身也会引入 hm_log.h) */
#define HM_LOG_TAG "HMCHG_VOTE:"

#include "hm_log.h"
#include "voter.h"

#define NUM_MAX_CLIENTS		32

static DEFINE_SPINLOCK(votable_list_slock);
static LIST_HEAD(votable_list);

/* 集中式 votable 缓存(见 voter.h hm_vot()): 各模块按 index 访问,
 * 不再自持 struct votable * 指针。子目录各自成模块, 头文件内联
 * hm_vot() 要引用这两个数组, 必须导出符号 */
const char *const hm_vot_names[HM_VOT_NUM] = {
	[HM_VOT_ICL]		= HM_VOTABLE_ICL,
	[HM_VOT_ICHG]		= HM_VOTABLE_ICHG,
	[HM_VOT_FV]		= HM_VOTABLE_FV,
	[HM_VOT_ITERM]		= HM_VOTABLE_ITERM,
	[HM_VOT_VINDPM]		= HM_VOTABLE_VINDPM,
	[HM_VOT_CHG_DISABLE]	= HM_VOTABLE_CHG_DISABLE,
	[HM_VOT_CHG_SUSPEND]	= HM_VOTABLE_CHG_SUSPEND,
};
EXPORT_SYMBOL_GPL(hm_vot_names);
struct votable *hm_vots[HM_VOT_NUM];
EXPORT_SYMBOL_GPL(hm_vots);

struct client_vote {
	bool	enabled;
	int	value;
};

struct votable {
	const char		*name;
	const char		*override_client;
	struct list_head	list;
	struct client_vote	votes[NUM_MAX_CLIENTS];
	int			num_clients;
	int			type;
	int			effective_client_id;
	int			effective_result;
	int			override_result;
	struct mutex		vote_lock;
	void			*		data;
	int			(*callback)(struct votable *votable,
					void *data,
					int effective_result,
					const char *effective_client);
	char			*client_strs[NUM_MAX_CLIENTS];

	/* 生命周期: kref 保护内存(find 时在链表锁内取引用), dead 由
	 * 属主在 destroy_votable() 里置位(写受 vote_lock 保护), 任何
	 * 投票接口看到 dead 都直接 -ENODEV, 不再碰回调与 data */
	struct kref		kref;
	bool			dead;

	bool			voted_on;
	/* 上次回调下发失败: 同值重复投票时不能按 similar_vote 短路,
	 * 否则失败的下发永远没有重试机会(M1) */
	bool			callback_pending;
};

/**
 * vote_set_any() - SET_ANY 选举
 * @votable:	votable 对象
 * @client_id:	最新投票者的 client 编号
 * @eff_res:	输出: 按投票结果置 0 或 1
 * @eff_id:	输出: 恒等于传入的 client_id
 *
 * SET_ANY 的值恒等于 enabled, 没有"弃权"的概念, 因此选举过程中
 * effective_id 永远有效.
 *
 * Context:	须持有 votable->lock
 */
static void vote_set_any(struct votable *votable, int client_id,
				int *eff_res, int *eff_id)
{
	int i;

	*eff_res = 0;

	for (i = 0; i < votable->num_clients && votable->client_strs[i]; i++)
		*eff_res |= votable->votes[i].enabled;

	*eff_id = client_id;
}

/**
 * vote_min() - 取启用票中的最小值; 无启用票时结果与 id 均为 -EINVAL
 *
 * Context:	须持有 votable->lock
 */
static void vote_min(struct votable *votable, int client_id,
			int *eff_res, int *eff_id)
{
	int i;

	*eff_res = INT_MAX;
	*eff_id = -EINVAL;
	for (i = 0; i < votable->num_clients && votable->client_strs[i]; i++) {
		if (votable->votes[i].enabled
				&& *eff_res > votable->votes[i].value) {
			*eff_res = votable->votes[i].value;
			*eff_id = i;
		}
	}
	if (*eff_id == -EINVAL)
		*eff_res = -EINVAL;
}

/**
 * vote_max() - 取启用票中的最大值; 无启用票时结果与 id 均为 -EINVAL
 *
 * Context:	须持有 votable->lock
 */
static void vote_max(struct votable *votable, int client_id,
			int *eff_res, int *eff_id)
{
	int i;

	*eff_res = INT_MIN;
	*eff_id = -EINVAL;
	for (i = 0; i < votable->num_clients && votable->client_strs[i]; i++) {
		if (votable->votes[i].enabled
				&& *eff_res < votable->votes[i].value) {
			*eff_res = votable->votes[i].value;
			*eff_id = i;
		}
	}
	if (*eff_id == -EINVAL)
		*eff_res = -EINVAL;
}

static int get_client_id(struct votable *votable, const char *client_str,
		bool register_new)
{
	int i;

	for (i = 0; i < votable->num_clients; i++) {
		if (votable->client_strs[i]
		 && (strcmp(votable->client_strs[i], client_str) == 0))
			return i;
	}

	/* 新 client: 占第一个空槽 */
	for (i = 0; i < votable->num_clients; i++) {
		if (!votable->client_strs[i]) {
			if (!register_new)
				return -EINVAL;	/* 查询未知的 client */

			votable->client_strs[i]
				= kstrdup(client_str, GFP_KERNEL);
			if (!votable->client_strs[i])
				return -ENOMEM;
			return i;
		}
	}
	return -EINVAL;
}

static char *get_client_str(struct votable *votable, int client_id)
{
	if (!votable || (client_id == -EINVAL))
		return NULL;

	return votable->client_strs[client_id];
}

static void votable_release(struct kref *kref)
{
	struct votable *votable = container_of(kref, struct votable, kref);
	int i;

	/* 到这里已无任何持有者, 对象必然已 dead 且已摘出注册表 */
	for (i = 0; i < votable->num_clients && votable->client_strs[i]; i++)
		kfree(votable->client_strs[i]);

	kfree(votable->name);
	mutex_destroy(&votable->vote_lock);
	kfree(votable);
}

/* 引用计数取放: 仅本文件使用(find/destroy/缓存填充的内部协议),
 * 不导出——外部持有者经 hm_vot() 的"永期引用"模式, 不自行 get/put */
static void votable_get(struct votable *votable)
{
	if (votable)
		kref_get(&votable->kref);
}

static void votable_put(struct votable *votable)
{
	if (votable)
		kref_put(&votable->kref, votable_release);
}

bool votable_is_dead(struct votable *votable)
{
	return !votable || READ_ONCE(votable->dead);
}
EXPORT_SYMBOL_GPL(votable_is_dead);

/* vote 锁的取放: 仅本文件使用。曾经的"外部原子读多状态"导出
 * 用例从未出现, 收回; 需要时把 _locked 查询族一并重新导出 */
static void lock_votable(struct votable *votable)
{
	mutex_lock(&votable->vote_lock);
}

static void unlock_votable(struct votable *votable)
{
	mutex_unlock(&votable->vote_lock);
}

bool is_client_vote_enabled_locked(struct votable *votable,
					const char *client_str)
{
	int client_id;

	if (!votable || !client_str)
		return false;

	client_id = get_client_id(votable, client_str, false);
	if (client_id < 0)
		return false;

	return votable->votes[client_id].enabled;
}
EXPORT_SYMBOL_GPL(is_client_vote_enabled_locked);

bool is_client_vote_enabled(struct votable *votable, const char *client_str)
{
	bool enabled;

	if (!votable || !client_str)
		return false;

	lock_votable(votable);
	enabled = is_client_vote_enabled_locked(votable, client_str);
	unlock_votable(votable);
	return enabled;
}
EXPORT_SYMBOL_GPL(is_client_vote_enabled);

/* get_client_vote 的锁内体: 仅本文件使用 */
static int get_client_vote_locked(struct votable *votable,
		const char *client_str)
{
	int client_id;

	if (!votable || !client_str)
		return -EINVAL;

	client_id = get_client_id(votable, client_str, false);
	if (client_id < 0)
		return -EINVAL;

	if ((votable->type != VOTE_SET_ANY)
			&& !votable->votes[client_id].enabled)
		return -EINVAL;

	return votable->votes[client_id].value;
}

int get_client_vote(struct votable *votable, const char *client_str)
{
	int value;

	if (!votable || !client_str)
		return -EINVAL;

	lock_votable(votable);
	value = get_client_vote_locked(votable, client_str);
	unlock_votable(votable);
	return value;
}
EXPORT_SYMBOL_GPL(get_client_vote);

/* 生效值读取的锁内体(override 优先): 仅本文件使用 */
static int get_effective_result_locked(struct votable *votable)
{
	if (!votable)
		return -EINVAL;

	if (votable->override_result != -EINVAL)
		return votable->override_result;

	return votable->effective_result;
}

int get_effective_result(struct votable *votable)
{
	int value;

	if (!votable)
		return -EINVAL;

	lock_votable(votable);
	value = get_effective_result_locked(votable);
	unlock_votable(votable);
	return value;
}
EXPORT_SYMBOL_GPL(get_effective_result);

int vote(struct votable *votable, const char *client_str, bool enabled, int val)
{
	int effective_id = -EINVAL;
	int effective_result;
	int client_id;
	int rc = 0;
	bool similar_vote = false;

	if (!votable || !client_str)
		return -EINVAL;

	lock_votable(votable);

	/* 属主已销毁: 对象内存由持引用方保活, 但不能再动回调/data */
	if (READ_ONCE(votable->dead)) {
		rc = -ENODEV;
		goto out;
	}

	client_id = get_client_id(votable, client_str, true);
	if (client_id < 0) {
		rc = client_id;
		goto out;
	}

	/*
	 * SET_ANY 忽略 val, 置成 enabled, 让选举对各种类型都
	 * 按值工作
	 */
	if (votable->type == VOTE_SET_ANY)
		val = enabled;

	if ((votable->votes[client_id].enabled == enabled) &&
		(votable->votes[client_id].value == val)) {
		hm_dbg("%s: %s,%d same vote %s of val=%d\n",
				votable->name,
				client_str, client_id,
				enabled ? "on" : "off",
				val);
		similar_vote = true;
	}

	votable->votes[client_id].enabled = enabled;
	votable->votes[client_id].value = val;

	/* 上一次下发失败时不能短路: 同值重投是唯一的重试途径 */
	if (similar_vote && votable->voted_on && !votable->callback_pending) {
		hm_dbg("%s: %s,%d Ignoring similar vote %s of val=%d\n",
				votable->name,
				client_str, client_id, enabled ? "on" : "off", val);
		goto out;
	}

	hm_dbg("%s: %s,%d voting %s of val=%d\n",
			votable->name,
			client_str, client_id, enabled ? "on" : "off", val);
	switch (votable->type) {
	case VOTE_MIN:
		vote_min(votable, client_id, &effective_result, &effective_id);
		break;
	case VOTE_MAX:
		vote_max(votable, client_id, &effective_result, &effective_id);
		break;
	case VOTE_SET_ANY:
		vote_set_any(votable, client_id,
				&effective_result, &effective_id);
		break;
	default:
		rc = -EINVAL;
		goto out;
	}

	/*
	 * 无启用票时回调收到 NULL 字符串和 -EINVAL 结果. 不仅值变
	 * 触发, 值不变而生效 client 变了也触发: 回调总能拿到新鲜的
	 * "谁"上下文, get_effective_client() 不报陈旧 client.
	 */
	if (!votable->voted_on
			|| (effective_result != votable->effective_result)
			|| (effective_id != votable->effective_client_id)) {
		votable->effective_client_id = effective_id;
		votable->effective_result = effective_result;
		hm_info("%s: effective vote is now %d voted by %s,%d\n",
				votable->name, effective_result,
				get_client_str(votable, effective_id),
				effective_id);
		if (votable->callback
				&& (votable->override_result == -EINVAL)) {
			rc = votable->callback(votable, votable->data,
					effective_result,
					get_client_str(votable, effective_id));
			/*
			 * 下发失败: 记 pending, 让同值重复投票绕过上面的
			 * similar_vote 短路重试(M1). effective_* 保持"期望
			 * 值", 与 votes[] 的选举结果一致; 是否已写进硬件
			 * 由下次投票/rerun_election() 的结果决定.
			 */
			WRITE_ONCE(votable->callback_pending, rc != 0);
		}
	}

	votable->voted_on = true;
out:
	unlock_votable(votable);
	return rc;
}
EXPORT_SYMBOL_GPL(vote);

int vote_override(struct votable *votable, const char *override_client,
		  bool enabled, int val)
{
	int rc = 0;

	/* override_client 必须是持久字符串(static/kstrdup): 按指针
	 * 存, 不拷贝 */
	if (!votable || !override_client || !votable->callback)
		return -EINVAL;

	lock_votable(votable);

	if (READ_ONCE(votable->dead)) {
		unlock_votable(votable);
		return -ENODEV;
	}

	if (enabled) {
		rc = votable->callback(votable, votable->data,
					val, override_client);
		if (!rc) {
			votable->override_client = override_client;
			votable->override_result = val;
		}
	} else {
		rc = votable->callback(votable, votable->data,
				votable->effective_result,
				get_client_str(votable, votable->effective_client_id));
		/*
		 * 只有重放成功的才算释放 override(M2). 失败时硬件仍停在
		 * override 值上, 这里清状态会让框架误以为已回到普通仲裁,
		 * 之后同值投票都不会再下发——保留 override 并返回错误,
		 * 由调用方重试
		 */
		if (!rc)
			votable->override_result = -EINVAL;
	}
	WRITE_ONCE(votable->callback_pending, rc != 0);

	unlock_votable(votable);
	return rc;
}
EXPORT_SYMBOL_GPL(vote_override);

int rerun_election(struct votable *votable)
{
	int rc = 0;
	int effective_result;

	if (!votable)
		return -EINVAL;

	lock_votable(votable);

	if (READ_ONCE(votable->dead)) {
		unlock_votable(votable);
		return -ENODEV;
	}

	effective_result = get_effective_result_locked(votable);
	if (votable->callback) {
		rc = votable->callback(votable,
				votable->data,
				effective_result,
				get_client_str(votable, votable->effective_client_id));
		WRITE_ONCE(votable->callback_pending, rc != 0);
	}
	unlock_votable(votable);
	return rc;
}
EXPORT_SYMBOL_GPL(rerun_election);

/*
 * 链表扫描. take_ref 时在链表锁内 kref_get: destroy_votable() 是
 * "先摘链(同一把锁)再放创建者引用", 所以只要对象还在链表上, 计数
 * 一定 >= 1, 不会取到 0 计数. 返回的指针在调用方 put 前保持有效.
 */
static struct votable *find_votable_scan(const char *name, bool take_ref)
{
	unsigned long flags;
	struct votable *v, *found = NULL;

	if (!name)
		return NULL;

	spin_lock_irqsave(&votable_list_slock, flags);
	list_for_each_entry(v, &votable_list, list) {
		if (strcmp(v->name, name) == 0) {
			found = v;
			if (take_ref)
				kref_get(&v->kref);
			break;
		}
	}
	spin_unlock_irqrestore(&votable_list_slock, flags);

	return found;
}

struct votable *find_votable(const char *name)
{
	return find_votable_scan(name, true);
}
EXPORT_SYMBOL_GPL(find_votable);

/*
 * 入注册表; 调用方早查之后有同名 votable 抢先入表则 -EEXIST.
 * 保持是 create_votable() 的最后一步, 错误路径才不会把已释放的
 * votable 留在链表上(find_votable() 会走进已释放内存).
 */
static int votable_list_add_unique(struct votable *votable)
{
	struct votable *v;
	unsigned long flags;

	spin_lock_irqsave(&votable_list_slock, flags);
	list_for_each_entry(v, &votable_list, list) {
		if (!strcmp(v->name, votable->name)) {
			spin_unlock_irqrestore(&votable_list_slock, flags);
			return -EEXIST;
		}
	}
	list_add(&votable->list, &votable_list);
	spin_unlock_irqrestore(&votable_list_slock, flags);

	return 0;
}

struct votable *create_votable(const char *name,
				int votable_type,
				int (*callback)(struct votable *votable,
						void *data,
						int effective_result,
						const char *effective_client),
				void *data)
{
	struct votable *votable;
	int rc;

	if (!name)
		return ERR_PTR(-EINVAL);

	/* 早查只判重, 不能取引用(取了没人归还) */
	votable = find_votable_scan(name, false);
	if (votable)
		return ERR_PTR(-EEXIST);

	if (votable_type >= NUM_VOTABLE_TYPES) {
		hm_err("Invalid votable_type specified for voter\n");
		return ERR_PTR(-EINVAL);
	}

	votable = kzalloc(sizeof(struct votable), GFP_KERNEL);
	if (!votable)
		return ERR_PTR(-ENOMEM);

	votable->name = kstrdup(name, GFP_KERNEL);
	if (!votable->name) {
		kfree(votable);
		return ERR_PTR(-ENOMEM);
	}

	votable->num_clients = NUM_MAX_CLIENTS;
	votable->callback = callback;
	votable->type = votable_type;
	votable->data = data;
	votable->override_result = -EINVAL;
	mutex_init(&votable->vote_lock);
	kref_init(&votable->kref);	/* 创建者持有一份引用 */

	/* 首次投票前 effective_result 与 client 状态无效, 置 -EINVAL */
	votable->effective_result = -EINVAL;
	if (votable->type == VOTE_SET_ANY)
		votable->effective_result = 0;
	votable->effective_client_id = -EINVAL;

	rc = votable_list_add_unique(votable);
	if (rc) {
		kfree(votable->name);
		kfree(votable);
		return ERR_PTR(rc);
	}

	return votable;
}
EXPORT_SYMBOL_GPL(create_votable);

void destroy_votable(struct votable *votable)
{
	unsigned long flags;

	if (!votable)
		return;

	/*
	 * 先置 dead 再摘链:
	 *   - 正在 vote() 里的调用方与销毁互斥(vote_lock), 结束后再进
	 *     来的投票看到 dead 直接 -ENODEV, 不会再调回调碰 data;
	 *   - 跨模块缓存的旧指针可能仍持有引用, 对象内存活到最后一个
	 *     votable_put(), 不 UAF(H2)
	 */
	lock_votable(votable);
	WRITE_ONCE(votable->dead, true);
	unlock_votable(votable);

	spin_lock_irqsave(&votable_list_slock, flags);
	list_del(&votable->list);
	spin_unlock_irqrestore(&votable_list_slock, flags);

	/* 归还创建者的引用; 其它持有者各自 put 后才真正释放 */
	votable_put(votable);
}
EXPORT_SYMBOL_GPL(destroy_votable);

/*
 * 属主侧注册/注销(集中缓存的写入口):
 *   - create 成功即写入 hm_vots[], 消费方 hm_vot() 立即可见, 连
 *     首次按名 find 都省了; 缓存额外持一份"永期"引用(与 find 填充
 *     路径同款), 属主 destroy 后旧对象由它保活, 并发拿到旧指针的
 *     消费方只看到 dead(-ENODEV), 不 UAF;
 *   - destroy 不清缓存条目: hm_vot() 的 dead 检测自动重查, 旧引用
 *     保活到被下一代 create 覆盖(仅 unbind/re-probe 场景, 泄漏一
 *     个 dead 对象, 换取无锁读的绝对安全)。
 * 同一 id 的 create/destroy 由属主 probe/remove 串行(driver core
 * 保证), 这里不做额外加锁。
 */
int hm_vot_create(enum hm_vot_id id, int votable_type,
		int (*callback)(struct votable *votable, void *data,
				int effective_result,
				const char *effective_client),
		void *data)
{
	struct votable *v;

	if (id >= HM_VOT_NUM || votable_type >= NUM_VOTABLE_TYPES)
		return -EINVAL;

	v = create_votable(hm_vot_names[id], votable_type, callback, data);
	if (IS_ERR(v))
		return PTR_ERR(v);

	votable_get(v);
	WRITE_ONCE(hm_vots[id], v);
	return 0;
}
EXPORT_SYMBOL_GPL(hm_vot_create);

void hm_vot_destroy(enum hm_vot_id id)
{
	if (id >= HM_VOT_NUM)
		return;

	destroy_votable(READ_ONCE(hm_vots[id]));
}
EXPORT_SYMBOL_GPL(hm_vot_destroy);

/* 合成模块 hm_common(voter.o + hm_event.o) 的模块声明放这一份
 * 即可(两份会告警): 不写 license 会以 unspecified 加载, taint 内核 */
MODULE_AUTHOR("ranxuefeng2022");
MODULE_DESCRIPTION("HM charger shared library (votable + event bus), no probe/init by design");
MODULE_LICENSE("GPL");
