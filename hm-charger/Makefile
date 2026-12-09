# hm-charger: usb psy 宿主(在位防抖/检测管线/协议选择/ICL 仲裁)
# hm-common 的 include 路径由父目录 Makefile 统一提供
# (subdir-ccflags-y)
#
# 模块由四个编译单元组成(hm_charger.ko 不变, 内部按职责拆分,
# 共享接缝见 hm_charger.h):
#   hm_charger_hub.c     中心枢纽(psy/votable/防抖/事件/probe)
#   hm_charger_detect.c  检测管线 + 协议选择
#   hm_charger_meas.c    测量源封装(四族)
#   hm_charger_otg.c     OTG 供电会话
# 复合模块名 hm_charger.o 不得与任一成分同名(kbuild 约束),
# 故主文件名为 hm_charger_hub.c(git mv 保留历史)。
hm_charger-y := hm_charger_hub.o hm_charger_detect.o \
		hm_charger_meas.o hm_charger_otg.o
obj-$(CONFIG_HM_CHG_ARCH) += hm_charger.o
