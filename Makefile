# hm 框架父目录的构建入口.
# 由 drivers/power/supply/Makefile 以 obj-$(CONFIG_HM_CHG_ARCH) 下钻;
# hm-common 在前: 它是下方模块链接的支持库(内建对象不讲究链接
# 顺序, 但库在前是惯例)

# hm-common 的 include 路径在此统一提供一次. 必须是
# subdir-ccflags-y: 普通 ccflags-y 只作用于本 Makefile 编译的对象
# (本文件只下钻不编译), 且不会传导进子目录.
# 注意: M= 外部模块模式下 $(src) 是绝对路径, $(srctree)/$(src)
# 会拼出错误路径; 沿用本目录 Makefile 既有的 $(DEVICE_MODULES_PATH)
# 写法, 两种构建模式下均正确.
subdir-ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/power/supply/hm_charger/hm-common

# 总开关 HM_CHG_ARCH(自定义 hm 框架); MTK 平台胶水另有
# HM_CHG_ARCH_MTK 在 hm-fchg/Makefile 内部门控
obj-$(CONFIG_HM_CHG_ARCH) += hm-common/
obj-$(CONFIG_HM_CHG_ARCH) += hm-charger/
obj-$(CONFIG_HM_CHG_ARCH) += hm-chg-engine/
obj-$(CONFIG_HM_CHG_ARCH) += hm-cms/
obj-$(CONFIG_HM_CHG_ARCH) += hm-battery/
obj-$(CONFIG_HM_CHG_ARCH) += hm-chgic/
obj-$(CONFIG_HM_CHG_ARCH) += hm-fchg/
obj-$(CONFIG_HM_CHG_ARCH) += hm-sysfs/
