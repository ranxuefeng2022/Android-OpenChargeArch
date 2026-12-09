// SPDX-License-Identifier: GPL-2.0
/*
 * hm_netlink_demo.c - hm 框架 netlink 事件监听 demo(epoll)
 *
 * 编译: gcc -o hm_netlink_demo hm_netlink_demo.c
 * 运行: ./hm_netlink_demo
 *
 * 监听 hm 框架内核侧发布的所有事件(hm_event 总线自动转发),
 * 解析 payload 并打印。生产可用作 HAL 的骨架。
 *
 * 事件 ID 与内核 enum hm_event(hm_event.h)一致, 这里用
 * 数值常量(避免内核头依赖); 事件的 payload 结构与
 * hm_event.h 中的 struct hm_evt_* 一致。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/epoll.h>
#include <linux/netlink.h>
#include <arpa/inet.h>

/* ---- 与内核 hm_netlink.h / hm_event.h 保持一致 ---- */
#define HM_NETLINK_PROTO		32
#define HM_NETLINK_GROUP		1
#define HM_NETLINK_MAX_PAYLOAD		256

/* 事件 ID(镜像 enum hm_event) */
#define HM_EVT_PWR_UPDATE		0
#define HM_EVT_PWR_USB_STATUS_CHANGED	1
#define HM_EVT_PWR_CHG_TYPE_CHANGED	2
#define HM_EVT_CHG_RST			3
#define HM_EVT_TCPC_TYPEC_ATTACH	4
#define HM_EVT_TCPC_PD_STATE		5
#define HM_EVT_TCPC_HARD_RESET		6
#define HM_EVT_TCPC_WD_STATUS		7

/* 消息头(镜像 struct hm_netlink_msg) */
struct hm_netlink_msg {
	unsigned int	event;
	unsigned int	timestamp_ms;
	unsigned int	payload_len;
	unsigned char	payload[HM_NETLINK_MAX_PAYLOAD];
};

/* 事件 payload 结构(镜像 hm_event.h) */
struct hm_evt_pwr_data {
	unsigned char	usb_online;
};
struct hm_evt_chg_type_data {
	int		chg_type;
	unsigned int	max_mv;
	unsigned int	max_ma;
};
struct hm_evt_chg_rst {
	unsigned char	wd_timeout;
};
struct hm_evt_tcpc_typec {
	unsigned char	online;
	int		attach;
	unsigned char	polarity;
};
struct hm_evt_tcpc_pd {
	int		pd_state;
	int		contract_mv;
	int		contract_ma;
};
struct hm_evt_tcpc_hreset {
	int		state;
};
struct hm_evt_tcpc_wd {
	unsigned char	water;
};

static volatile int running = 1;
static int drop_count = 0;

static void sig_handler(int sig)
{
	running = 0;
}

static const char *evt_name(unsigned int event)
{
	static char unknown[32];

	switch (event) {
	case HM_EVT_PWR_UPDATE:		return "PWR_UPDATE";
	case HM_EVT_PWR_USB_STATUS_CHANGED: return "USB_STATUS_CHANGED";
	case HM_EVT_PWR_CHG_TYPE_CHANGED:	return "CHG_TYPE_CHANGED";
	case HM_EVT_CHG_RST:		return "CHG_RST";
	case HM_EVT_TCPC_TYPEC_ATTACH:	return "TCPC_TYPEC_ATTACH";
	case HM_EVT_TCPC_PD_STATE:	return "TCPC_PD_STATE";
	case HM_EVT_TCPC_HARD_RESET:	return "TCPC_HARD_RESET";
	case HM_EVT_TCPC_WD_STATUS:	return "TCPC_WD_STATUS";
	default:
		snprintf(unknown, sizeof(unknown), "UNKNOWN(%u)", event);
		return unknown;
	}
}

/* 解析并打印 payload */
static void print_payload(struct hm_netlink_msg *msg)
{
	printf("[%10u] %-22s", msg->timestamp_ms, evt_name(msg->event));

	switch (msg->event) {
	case HM_EVT_PWR_USB_STATUS_CHANGED:
		if (msg->payload_len >= sizeof(struct hm_evt_pwr_data))
			printf(" online=%u",
				((struct hm_evt_pwr_data *)msg->payload)->usb_online);
		break;
	case HM_EVT_PWR_CHG_TYPE_CHANGED:
		if (msg->payload_len >= sizeof(struct hm_evt_chg_type_data)) {
			struct hm_evt_chg_type_data *d =
				(struct hm_evt_chg_type_data *)msg->payload;
			printf(" type=%d max=%umV %umA", d->chg_type,
					d->max_mv, d->max_ma);
		}
		break;
	case HM_EVT_CHG_RST:
		if (msg->payload_len >= sizeof(struct hm_evt_chg_rst))
			printf(" wd_timeout=%u",
				((struct hm_evt_chg_rst *)msg->payload)->wd_timeout);
		break;
	case HM_EVT_TCPC_TYPEC_ATTACH:
		if (msg->payload_len >= sizeof(struct hm_evt_tcpc_typec)) {
			struct hm_evt_tcpc_typec *d =
				(struct hm_evt_tcpc_typec *)msg->payload;
			printf(" online=%u attach=%d polarity=%u",
					d->online, d->attach, d->polarity);
		}
		break;
	case HM_EVT_TCPC_PD_STATE:
		if (msg->payload_len >= sizeof(struct hm_evt_tcpc_pd)) {
			struct hm_evt_tcpc_pd *d =
				(struct hm_evt_tcpc_pd *)msg->payload;
			printf(" pd_state=%d contract=%dmV %dmA",
					d->pd_state, d->contract_mv,
					d->contract_ma);
		}
		break;
	case HM_EVT_TCPC_HARD_RESET:
		if (msg->payload_len >= sizeof(struct hm_evt_tcpc_hreset))
			printf(" state=%d",
				((struct hm_evt_tcpc_hreset *)msg->payload)->state);
		break;
	case HM_EVT_TCPC_WD_STATUS:
		if (msg->payload_len >= sizeof(struct hm_evt_tcpc_wd))
			printf(" water=%u",
				((struct hm_evt_tcpc_wd *)msg->payload)->water);
		break;
	default:
		printf(" payload_len=%u", msg->payload_len);
		break;
	}

	printf("\n");
}

int main(void)
{
	struct sockaddr_nl src_addr = { 0 };
	struct epoll_event ev, events[4];
	int nl_fd, ep_fd, nfds, i;
	char buf[4096];

	signal(SIGINT, sig_handler);
	signal(SIGTERM, sig_handler);

	/* 1. 创建 netlink socket */
	nl_fd = socket(AF_NETLINK, SOCK_RAW, HM_NETLINK_PROTO);
	if (nl_fd < 0) {
		perror("socket");
		return 1;
	}

	/* 2. bind(订阅组播组) */
	src_addr.nl_family = AF_NETLINK;
	src_addr.nl_groups = HM_NETLINK_GROUP;
	if (bind(nl_fd, (struct sockaddr *)&src_addr,
			sizeof(src_addr)) < 0) {
		perror("bind");
		close(nl_fd);
		return 1;
	}

	/* 3. epoll 注册 */
	ep_fd = epoll_create1(0);
	if (ep_fd < 0) {
		perror("epoll_create1");
		close(nl_fd);
		return 1;
	}

	ev.events = EPOLLIN;
	ev.data.fd = nl_fd;
	if (epoll_ctl(ep_fd, EPOLL_CTL_ADD, nl_fd, &ev) < 0) {
		perror("epoll_ctl");
		close(ep_fd);
		close(nl_fd);
		return 1;
	}

	printf("hm_netlink_demo: listening on proto=%d group=%d\n",
			HM_NETLINK_PROTO, HM_NETLINK_GROUP);
	printf("Press Ctrl+C to exit\n\n");

	/* 4. 事件循环 */
	while (running) {
		nfds = epoll_wait(ep_fd, events, 4, 1000);

		if (nfds < 0) {
			if (errno == EINTR)
				continue;
			perror("epoll_wait");
			break;
		}

		for (i = 0; i < nfds; i++) {
			if (events[i].data.fd == nl_fd) {
				ssize_t len = recv(nl_fd, buf, sizeof(buf),
						MSG_DONTWAIT);

				if (len < 0) {
					if (errno != EAGAIN)
						perror("recv");
					continue;
				}

				/* 解析 netlink 消息(可能粘包多条) */
				struct nlmsghdr *nlh;

				for (nlh = (struct nlmsghdr *)buf;
						NLMSG_OK(nlh, (unsigned int)len);
						nlh = NLMSG_NEXT(nlh, len)) {
					struct hm_netlink_msg *msg;

					if (nlh->nlmsg_type == NLMSG_DONE) {
						msg = (struct hm_netlink_msg *)
								NLMSG_DATA(nlh);
						print_payload(msg);
					} else {
						fprintf(stderr,
							"unexpected nlmsg_type %d\n",
							nlh->nlmsg_type);
						drop_count++;
					}
				}
			}
		}
	}

	printf("\nhm_netlink_demo: exit (dropped=%d)\n", drop_count);

	close(ep_fd);
	close(nl_fd);
	return 0;
}
