// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2026 ranxuefeng2022
 */
/*
 * hm_ufcs.c - UFCS 快充协议适配器(骨架)
 *
 * 职责: 把决策核的中性请求(电压/电流对 + 协议选择)翻译成 UFCS
 * 协议栈的总线命令。决策核按"能力∩偏好"选定 UFCS 后, 胶水
 * (hm_fchg_psy.c) 把 FCHG_WR_USB_* 路由到本 psy——本文件是
 * UFCS 协议与 hm 框架之间唯一的接缝。
 *
 * 适配器时序契约: 决策核的三写(VBUS_REQ/IBUS_REQ/PROTO_SELECT)
 * 到达顺序不构成约束——请求对先到只代表"目标已知", 适配器应
 * 缓存之, 在 PROTOCOL_SELECT 到达那一刻按本协议规范自身的时序
 * 发完整进栈序列(PD 是请求对先行, 其它协议未必)。
 *
 * psy 三件套契约(每个快充适配器必须支持, 值语义见 hm_psy.h):
 *   VBUS_REQ_MV    写: 请求电压(决策核已按 UFCS 粒度落格)
 *   IBUS_REQ_MA    写: 请求电流(同上)
 *   PROTOCOL_SELECT 写: 进/出 UFCS(值 = enum hm_chg_proto)
 *
 * 协议栈接入 TODO(联调时逐条点亮, 点亮前本骨架对请求回
 * -ENOSYS——决策核会在 FAST_REQ 干净中止并退避, 安全降级):
 *   [ ] 多拍握手: 进栈握手是多拍过程时, SELECT 每拍推进一段并
 *       返回 -EAGAIN(核的 fast_enter_retry 重试环消化), 完成才
 *       返回 0——勿在 set_property 里阻塞等握手;
 *       并复核 FCHG_ENTER_RETRY_MAX(=5) 是否够本协议握手拍数,
 *       不够把它挪进 fchg_proto_caps 按协议配置
 *   [ ] TODO_ufcs_enter:  进协议(握手/协商命令序列)
 *   [ ] TODO_ufcs_exit:   退协议(回经典 5V 档)
 *   [ ] TODO_ufcs_request: 电源请求命令(vbus/ibus 已落格直发)
 *   [ ] caps 校正: hm_fchg_sm.c 的 fchg_proto_caps_tbl[UFCS]
 *       粒度/喂狗按 UFCS 规范复核(当前占位 10mV/50mA/0)
 *   [ ] 检测上报: 检测侧(hub)识别 UFCS 头后置 ctx->fast_cap.ufcs,
 *       并把引擎感知阶段的过渡桥(chg_type 推导)改为真上报
 */
#define HM_LOG_TAG "HMCHG_UFCS:"

#include "hm_log.h"
#include "hm_psy.h"

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>

struct hm_ufcs {
	struct platform_device	*pdev;
};

/* ---- psy 三件套 ---- */

static int hm_ufcs_psy_set(struct power_supply *psy,
		enum power_supply_property psp,
		const union power_supply_propval *val)
{
	switch ((int)psp) {
	case HM_POWER_SUPPLY_PROP_VBUS_REQ_MV:
		/* TODO_ufcs_request: 把 val->intval 发给 UFCS 栈 */
		hm_info("request vbus %dmV (skeleton, not wired)\n",
				val->intval);
		return -ENOSYS;
	case HM_POWER_SUPPLY_PROP_IBUS_REQ_MA:
		/* TODO_ufcs_request 的电流半 */
		hm_info("request ibus %dmA (skeleton, not wired)\n",
				val->intval);
		return -ENOSYS;
	case HM_POWER_SUPPLY_PROP_PROTOCOL_SELECT:
		/* val = HM_CHG_PROTO_UFCS(进) / HM_CHG_PROTO_5V(退) */
		hm_info("select %d (skeleton, not wired)\n", val->intval);
		return -ENOSYS;
	default:
		return -EINVAL;
	}
}

static int hm_ufcs_psy_get(struct power_supply *psy,
		enum power_supply_property psp,
		union power_supply_propval *val)
{
	/* 将来可上报协议栈状态(在会话/喂狗余量等), 核暂不消费 */
	return -ENOSYS;
}

static const enum power_supply_property hm_ufcs_psy_props[] = {
	POWER_SUPPLY_PROP_TYPE,
};

static const struct power_supply_desc hm_ufcs_psy_desc = {
	.name			= HM_PSY_UFCS,
	.type			= POWER_SUPPLY_TYPE_UNKNOWN,
	.properties		= hm_ufcs_psy_props,
	.num_properties		= ARRAY_SIZE(hm_ufcs_psy_props),
	.get_property		= hm_ufcs_psy_get,
	.set_property		= hm_ufcs_psy_set,
};

static int hm_ufcs_probe(struct platform_device *pdev)
{
	struct hm_ufcs *u;
	struct power_supply_config cfg = { };
	struct power_supply *psy;

	u = devm_kzalloc(&pdev->dev, sizeof(*u), GFP_KERNEL);
	if (!u)
		return -ENOMEM;
	u->pdev = pdev;

	cfg.drv_data = u;
	cfg.of_node = pdev->dev.of_node;
	psy = devm_power_supply_register(&pdev->dev, &hm_ufcs_psy_desc, &cfg);
	if (IS_ERR(psy)) {
		hm_err("register psy fail(%ld)\n", PTR_ERR(psy));
		return PTR_ERR(psy);
	}

	platform_set_drvdata(pdev, u);
	hm_info("ufcs adapter skeleton ready (psy %s)\n", HM_PSY_UFCS);
	return 0;
}

static const struct of_device_id hm_ufcs_of_match[] = {
	{ .compatible = "hm,ufcs-adapter", },
	{ },
};
MODULE_DEVICE_TABLE(of, hm_ufcs_of_match);

static struct platform_driver hm_ufcs_driver = {
	.driver = {
		.name = "hm-ufcs",
		.of_match_table = hm_ufcs_of_match,
	},
	.probe = hm_ufcs_probe,
};

module_platform_driver(hm_ufcs_driver);
MODULE_AUTHOR("ranxuefeng2022");
MODULE_DESCRIPTION("HM UFCS protocol adapter (skeleton)");
MODULE_LICENSE("GPL");
