// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2026 ranxuefeng2022
 */
/*
 * hm_netlink.c - hm 框架内核→用户态事件通道(netlink 实现)
 *
 * 设计要点(稳定性):
 *   - 事件总线回调跑在发布者上下文(可能是 work/irq 线程),
 *     netlink_unicast 可能睡眠 → 回调里只入 sk_buff 排队,
 *     独立 work 做 actual send(解耦, 不阻塞发布者);
 *   - payload 拷贝(不传指针), sk_buff 在发送完成前始终有效;
 *   - 排队有界(memalloc 压力时 netlink_alloc_skb 可能失败,
 *     丢弃该条事件并打计数, 不堆积不阻塞);
 *   - 无用户态监听者时 nlmsg_multicast 返回 -ESRCH, 静默忽略
 *     (正常场景: HAL 未起时内核事件不堆积)。
 */
#define HM_LOG_TAG "HMCHG_NETLINK:"

#include "hm_log.h"
#include "hm_netlink.h"

#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/netlink.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <net/sock.h>

#include "hm_event.h"

/* 排队节点(有界, 防 OOM) */
struct hm_nl_node {
	struct list_head	list;
	struct hm_netlink_msg	msg;
};

struct hm_netlink_priv {
	struct sock		*nl_sock;
	struct notifier_block	nb;		/* 事件总线订阅 */
	spinlock_t		lock;		/* 保护 pending 队列 */
	struct list_head	pending;	/* 待发送队列 */
	atomic_t		queue_len;	/* 当前队列深度 */
	struct work_struct	send_work;	/* 发送 work */
	atomic_t		dropped;	/* 丢包计数(诊断) */
	bool			initialized;
};

#define HM_NL_QUEUE_MAX		32	/* 排队上限: 超过丢弃最旧 */

static struct hm_netlink_priv hm_nl;

/* ---- 发送 work: 上下文独立, 可睡眠 ---- */
static void hm_netlink_send_work(struct work_struct *ws)
{
	struct hm_nl_node *node;
	unsigned long flags;
	LIST_HEAD(local_list);

	/* 一次性摘下全部待发(缩短锁窗口) */
	spin_lock_irqsave(&hm_nl.lock, flags);
	list_splice_init(&hm_nl.pending, &local_list);
	atomic_set(&hm_nl.queue_len, 0);
	spin_unlock_irqrestore(&hm_nl.lock, flags);

	while (!list_empty(&local_list)) {
		struct sk_buff *skb;
		int msg_len;

		node = list_first_entry(&local_list,
				struct hm_nl_node, list);
		list_del(&node->list);

		msg_len = sizeof(node->msg) - HM_NETLINK_MAX_PAYLOAD
				+ node->msg.payload_len;
		skb = nlmsg_new(msg_len, GFP_KERNEL);
		if (!skb) {
			hm_dbg("alloc skb fail, drop event %u\n",
					node->msg.event);
			atomic_inc(&hm_nl.dropped);
			kfree(node);
			continue;
		}

		{
			struct nlmsghdr *nlh = nlmsg_put(skb, 0, 0,
					NLMSG_DONE, msg_len, 0);

			memcpy(nlmsg_data(nlh), &node->msg, msg_len);

			/* 组播: 无监听者返回 -ESRCH, 静默 */
			nlmsg_multicast(hm_nl.nl_sock, skb, 0,
					HM_NETLINK_GROUP, GFP_KERNEL);
		}

		kfree(node);
		cond_resched();
	}
}

/* ---- 事件总线回调: 只入队(不可睡眠上下文安全) ---- */

/* payload 拷贝宏: 取 min(sizeof(结构体), 缓冲区), 拷贝到消息节点.
 * 新事件类型加 case 时一行调用; min_t 防结构体改大越界 */
#define HM_NL_PAYLOAD(type) do {					\
	if (data) {							\
		node->msg.payload_len = min_t(int,			\
				sizeof(struct type),			\
				HM_NETLINK_MAX_PAYLOAD);			\
		memcpy(node->msg.payload, data,				\
				node->msg.payload_len);			\
	}								\
} while (0)

static int hm_netlink_evt_rcv(struct notifier_block *nb,
		unsigned long event, void *data)
{
	struct hm_nl_node *node;
	unsigned long flags;

	if (!hm_nl.initialized)
		return NOTIFY_DONE;

	node = kzalloc(sizeof(*node), GFP_ATOMIC);
	if (!node) {
		atomic_inc(&hm_nl.dropped);
		return NOTIFY_DONE;
	}

	node->msg.event = (__u32)event;
	node->msg.timestamp_ms = jiffies_to_msecs(jiffies);

	/* 事件→payload 映射表(新事件加 case 一行); 未知事件
	 * payload_len=0 只传 ID(不猜大小)。data 是 struct hm_notify *
	 * (tagged union): 成员都起始于偏移 0, 从包装基址按事件拷
	 * sizeof(成员) 字节与裸传成员等价——线格式逐事件不变,
	 * 用户态解法(hm_netlink_demo)不动 */
	switch (event) {
	case HM_EVT_PWR_USB_STATUS_CHANGED:
		HM_NL_PAYLOAD(hm_evt_pwr_data);
		break;
	case HM_EVT_PWR_CHG_TYPE_CHANGED:
		HM_NL_PAYLOAD(hm_evt_chg_type_data);
		break;
	case HM_EVT_CHG_RST:
		HM_NL_PAYLOAD(hm_evt_chg_rst);
		break;
	case HM_EVT_CP_FAULT:
		HM_NL_PAYLOAD(hm_evt_cp_fault);
		break;
	case HM_EVT_TCPC_TYPEC_ATTACH:
		HM_NL_PAYLOAD(hm_evt_tcpc_typec);
		break;
	case HM_EVT_TCPC_PD_STATE:
		HM_NL_PAYLOAD(hm_evt_tcpc_pd);
		break;
	case HM_EVT_TCPC_HARD_RESET:
		HM_NL_PAYLOAD(hm_evt_tcpc_hreset);
		break;
	case HM_EVT_TCPC_WD_STATUS:
		HM_NL_PAYLOAD(hm_evt_tcpc_wd);
		break;
	default:
		break;
	}

	/* 入队(有界: 超限丢最旧) */
	spin_lock_irqsave(&hm_nl.lock, flags);
	if (atomic_read(&hm_nl.queue_len) >= HM_NL_QUEUE_MAX) {
		/* 丢最旧: 用户态更关心最新事件 */
		struct hm_nl_node *oldest;

		oldest = list_last_entry(&hm_nl.pending,
				struct hm_nl_node, list);
		list_del(&oldest->list);
		kfree(oldest);
		atomic_dec(&hm_nl.queue_len);
		atomic_inc(&hm_nl.dropped);
	}
	list_add(&node->list, &hm_nl.pending);
	atomic_inc(&hm_nl.queue_len);
	spin_unlock_irqrestore(&hm_nl.lock, flags);

	schedule_work(&hm_nl.send_work);

	return NOTIFY_DONE;
}

/* ---- 手动发送 API(一般不用, 事件自动转发已覆盖) ---- */
int hm_netlink_send(unsigned long event, void *data, int data_len)
{
	/* 复用事件回调的入队逻辑 */
	hm_netlink_evt_rcv(&hm_nl.nb, event, data);
	return 0;
}
EXPORT_SYMBOL_GPL(hm_netlink_send);

/* ---- init / exit ---- */
int hm_netlink_init(void)
{
	struct netlink_kernel_cfg cfg = {
		.groups	= HM_NETLINK_GROUP,
		.input	= NULL,		/* 内核不收(单向) */
	};

	if (hm_nl.initialized)
		return 0;			/* 幂等 */

	hm_nl.nl_sock = netlink_kernel_create(&init_net,
			HM_NETLINK_PROTO, &cfg);
	if (!hm_nl.nl_sock) {
		hm_err("netlink socket create fail\n");
		return -ENOMEM;
	}

	spin_lock_init(&hm_nl.lock);
	INIT_LIST_HEAD(&hm_nl.pending);
	atomic_set(&hm_nl.queue_len, 0);
	atomic_set(&hm_nl.dropped, 0);
	INIT_WORK(&hm_nl.send_work, hm_netlink_send_work);

	/* 订阅事件总线: 所有 publish 的事件自动转发 */
	hm_nl.nb.notifier_call = hm_netlink_evt_rcv;
	hm_event_register_notifier(&hm_nl.nb);

	hm_nl.initialized = true;
	hm_info("netlink init ok: proto=%d group=%d\n",
			HM_NETLINK_PROTO, HM_NETLINK_GROUP);
	return 0;
}
EXPORT_SYMBOL_GPL(hm_netlink_init);

void hm_netlink_exit(void)
{
	struct hm_nl_node *node;

	if (!hm_nl.initialized)
		return;

	hm_nl.initialized = false;

	/* 先摘通知链(不再收新事件), 再收 work, 最后清队列 */
	hm_event_unregister_notifier(&hm_nl.nb);
	cancel_work_sync(&hm_nl.send_work);

	while (!list_empty(&hm_nl.pending)) {
		node = list_first_entry(&hm_nl.pending,
				struct hm_nl_node, list);
		list_del(&node->list);
		kfree(node);
	}

	if (hm_nl.nl_sock)
		netlink_kernel_release(hm_nl.nl_sock);

	hm_info("netlink exit (dropped=%d)\n", atomic_read(&hm_nl.dropped));
}
EXPORT_SYMBOL_GPL(hm_netlink_exit);
