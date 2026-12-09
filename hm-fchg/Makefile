# 快充协议域 (hm-fchg): MTK typec/tcpc 协议栈的平台胶水
# (hm_mtk_tcpc, psy 契约名 "hm_tcpc", 事件 HM_EVT_TCPC_*;
# 契约见 hm_psy.h / hm_event.h).
# hm-common 的 include 路径由父目录 Makefile 统一提供(subdir-ccflags-y).
#
# 本目录必须能看到 tcpc 协议栈头文件: tcpm.h 用引号 include 自带的
# tcpci_config.h 等, 只会在 -I 路径里解析. 本项目经 CONFIG_AW_USBPD
# 选的是 tcpc_aw 变体(drivers/power/supply/Makefile 已给全目录加过
# 一次, 此处显式再声明, 避免依赖那份隐式传导): tcpc/ 与 tcpc_aw/
# 两套头文件的结构体布局不同(tcpm_remote_power_cap 的 min/max 数组
# 顺序相反), 混用会字段错位, 不可换成 tcpc/inc.
subdir-ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/typec/tcpc_aw/inc

# hm_mtk_tcpc 依赖 MTK tcpc 协议栈(tcpc_aw 头文件), 独立门控
# HM_CHG_ARCH_MTK: 关掉后框架其余部分平台无关照常编译,
# psy "hm_tcpc" 不存在, hm-charger 的 PPS/协议选择自动降级
# 走非 PD 路径(5V/QC).
# 直充(电荷泵)算法: 与平台无关(只经 psy 与 "usb"/"fc_main_psy"/
# "chg_suspend" votable 交互), 挂框架总开关 HM_CHG_ARCH。
# hm_mtk_pe.c / hm_zr_tcpc.c 为预留空占位, 有实现后再挂进来
# (平台相关的同样挂各自 ARCH 开关)
# 决策核(hm_fchg_sm)与胶水(hm_fchg_psy)分体: 核只经 io 注入访问
# 外界, 宿主机可单测(tests/hm_fchg_sm_test.c, make check);
# 胶水提供 psy/DT/真实 io 后端。
# 坑: 必须复合模块(-y 合成一个 hm_fchg_algo.ko)——写成两个独立
# obj 条目会编出两个 .ko, 胶水对 hm_fchg_sm_tick 的调用是跨模块
# 符号, 没有 EXPORT_SYMBOL 直接链接失败
obj-$(CONFIG_HM_CHG_ARCH) += hm_fchg_algo.o
hm_fchg_algo-y := hm_fchg_psy.o hm_fchg_sm.o

# 协议适配器(骨架): 各自独立 psy, 胶水按会话协议路由请求。
# UFCS/SCP 平台无关挂框架总开关; PE 绑 MTK 协议栈挂 MTK 开关。
# 各适配器点亮协议栈 TODO 后才有实际功能, 骨架对请求回 -ENOSYS
# (决策核在 FAST_REQ 干净中止, 安全降级), 不影响既有 PPS 路径
obj-$(CONFIG_HM_CHG_ARCH) += hm_ufcs.o hm_scp.o
obj-$(CONFIG_HM_CHG_ARCH_MTK) += hm_mtk_pe.o
obj-$(CONFIG_HM_CHG_ARCH_MTK) += hm_mtk_tcpc.o
