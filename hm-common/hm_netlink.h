/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2026 ranxuefeng2022
 *
 * hm_netlink.h - hm 框架内核→用户态事件通道(netlink)
 *
 * 与 hm_event(内核到内核 notifier)对称: 本模块把 hm_event 总线
 * 上发布的所有事件自动转发到用户态(netlink multicast), 功能模块
 * 零改动——它们已经在调 hm_event_publish(), 这里自动桥接。
 *
 * 用户态用法(见 tools/hm_netlink_demo.c):
 *   socket(AF_NETLINK, SOCK_RAW, HM_NETLINK_PROTO)
 *   bind(订阅 HM_NETLINK_GROUP)
 *   recvmsg 解析 struct hm_netlink_msg
 *
 * 约定:
 *   - 协议号/组号在此集中定义, 用户态 include 本头或复制常量;
 *   - payload 即 hm_event 的 void *data 快照(定长结构, 见各事件
 *     的 payload 定义于 hm_event.h), 转发时拷贝, 不传指针;
 *   - 事件是"边沿"(发生了什么), 与 hm_event 的语义一致;
 *   - 用户态不需要 ACK/回复, 单向广播。
 */
#ifndef __HM_NETLINK_H__
#define __HM_NETLINK_H__

#include <linux/types.h>

/* netlink 协议号(自定义, 须在 include/uapi/linux/netlink.h 的
 * NLMSG_MIN_TYPE 以上且不与内核既有协议冲突; 32~63 是预留自定义区)
 * 用户态与内核共用此值 */
#define HM_NETLINK_PROTO		32

/* 组播组(用户态 bind 时订阅) */
#define HM_NETLINK_GROUP		1

/* 单条消息最大 payload(字节), 与 netlink 页大小对齐 */
#define HM_NETLINK_MAX_PAYLOAD		256

/* 用户态接收到的消息头(NLMSG_DATA(nlh) 处) */
struct hm_netlink_msg {
	__u32	event;			/* enum hm_event(与内核一致) */
	__u32	timestamp_ms;		/* jiffies_to_miffies(jiffies),
					 * 单调递增, 排序用 */
	__u32	payload_len;		/* 有效 payload 字节数 */
	__u8	payload[HM_NETLINK_MAX_PAYLOAD];
};

/* 内核侧 API(仅 hm-common 内部 + hm-sysfs 初始化用) */
int hm_netlink_init(void);
void hm_netlink_exit(void);

/* 手动发送(绕过事件总线, 用于非事件类数据推送; 一般不用,
 * 事件自动转发已覆盖) */
int hm_netlink_send(unsigned long event, void *data, int data_len);

#endif /* __HM_NETLINK_H__ */
