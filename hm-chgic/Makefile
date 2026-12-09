# 充电 IC 驱动: 主充 buck(scv89601p, psy 契约名 "primary_chg_psy")
# + 快充主 IC 电荷泵(sc8548d/SC8548D, psy 契约名 "fc_main_psy";
# psy 名契约见 hm-charger 与 hm_psy.h, DT charger_name 可覆盖——
# 双泵并联从泵必须经它挂独立名, fchg 胶水的 hm,fchg-cp2-psy-name
# 指向同名).
# hm-common 的 include 路径由父目录 Makefile 统一提供(subdir-ccflags-y)
# sc8548d.c 替代原 sc854x.c: 寄存器层按 SC8548D 正式 datasheet 全量
# 重写, DT 属性名(compatible/sc854x,*)沿用, 存量 DT 零改动.
obj-$(CONFIG_HM_CHG_ARCH) += scv89601p.o
obj-$(CONFIG_HM_CHG_ARCH) += sc8548d.o
