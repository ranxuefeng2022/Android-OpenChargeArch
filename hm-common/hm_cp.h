/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2026 ranxuefeng2022
 *
 * hm_cp.h - 电荷泵(cp psy)载荷契约域
 *
 * 本头是 hm_psy.h 按域拆分出的"电荷泵域": 变比枚举与故障位图,
 * 消费方是 fchg 算法/引擎与各 cp 驱动(sc854x 等)。原定义在驱动 .c
 * 里, 消费方按 hm_psy.h 的属性注释"见 HM_CP_FAULT_*"索取时却无处
 * 可 include——契约类型必须与属性 ID 同住中央域头。
 * 位图是跨芯片抽象: 位义固定, 各 cp 驱动把自家寄存器事件映射进来
 * (芯片位地址见各自驱动), 不在此处绑定具体寄存器。
 */
#ifndef __HM_CP_H__
#define __HM_CP_H__

/* 宿主单测门(tests/): 契约域头两端可编译——内核侧 bits.h,
 * 宿主侧 3 行 shim。位值两端一致(BIT 语义相同), 不引入第二事实源 */
#ifdef __KERNEL__
#include <linux/bits.h>
#else
#define BIT(nr)		(1U << (nr))
#endif

enum hm_cp_mode {
	HM_CP_MODE_2_TO_1 = 0,	/* 电容分压 2:1(直充主档) */
	HM_CP_MODE_1_TO_1,	/* 1:1 直通(bypass)模式 */
};

/* CP_FAULTS 的位定义(驱动对账消费读清事件后 OR 锁存, REG_RST 清) */
#define HM_CP_FAULT_VBAT_OVP		BIT(0)	/* 电池过压 */
#define HM_CP_FAULT_IBAT_OCP		BIT(1)	/* 电池过流 */
#define HM_CP_FAULT_VBUS_OVP		BIT(2)	/* 输入过压 */
#define HM_CP_FAULT_IBUS_OCP		BIT(3)	/* 输入过流 */
#define HM_CP_FAULT_IBUS_UCP		BIT(4)	/* 输入欠流(下降沿) */
#define HM_CP_FAULT_VOUT_OVP		BIT(5)	/* 泵输出过压 */
#define HM_CP_FAULT_VAC_OVP		BIT(6)	/* VAC 侧过压 */
#define HM_CP_FAULT_VDROP_OVP		BIT(7)	/* 压差过压(SC8548D 无此事件, 位保留) */
#define HM_CP_FAULT_TSHUT		BIT(8)	/* 热关断 */
#define HM_CP_FAULT_SS_TIMEOUT		BIT(9)	/* 软启动超时 */
#define HM_CP_FAULT_REG_TIMEOUT		BIT(10)	/* 环路调节超时(SC8548D 无此事件, 位保留) */
#define HM_CP_FAULT_PIN_DIAG		BIT(11)	/* 引脚自检失败 */
#define HM_CP_FAULT_WD_TIMEOUT		BIT(12)	/* 看门狗超时 */
#define HM_CP_FAULT_VBUS_UVLO		BIT(13)	/* 输入欠压下降沿 */
#define HM_CP_FAULT_PMID2OUT_UVP		BIT(14)	/* PMID2OUT 欠压(输入短路保护) */
#define HM_CP_FAULT_PMID2OUT_OVP		BIT(15)	/* PMID2OUT 过压(输出短路保护) */

#endif /* __HM_CP_H__ */
