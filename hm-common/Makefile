# hm 共享支持库: 只构建一次, 所有 hm-* 模块链接它; 重复编译本
# 目录源码会分裂 votable 注册表(find_votable() 找不到其它模块
# 创建的 votable), 严禁在别处再编本目录源码.
# voter+hm_event+hm_bootmode 合成一个 hm_common: =y 内建进 vmlinux,
# =m 时是 hm_common.ko(所有导出符号已 EXPORT_SYMBOL_GPL, 其余 hm-*.ko
# 都依赖它, 手动 insmod 时它必须最先; modprobe 按符号依赖自动排序).
# 库不能比使用者更"模块": Kconfig 上所有使用方 depends on
# HM_CHG_ARCH, tristate 传播天然保证库 内建/模块 与使用方同级.
obj-$(CONFIG_HM_CHG_ARCH) += hm_common.o
hm_common-y := voter.o hm_event.o hm_bootmode.o hm_netlink.o
