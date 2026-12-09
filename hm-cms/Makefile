# hm-cms: 充电管理服务(异常检测 + 智能充电参数填充)
# 复合模块: 部件名不得与模块同名 —— hm_cms-y 里若含 hm_cms.o,
# make 会报 "Circular hm_cms.o <- hm_cms.o dependency dropped" 且
# 部件永不被编译(ld 报 cannot open hm_cms.o), 因此主逻辑文件
# 叫 hm_cms_core.c。模块名保持 hm_cms.ko 不变, 打包/加载清单无感。
obj-$(CONFIG_HM_CHG_ARCH) += hm_cms.o
hm_cms-y := hm_cms_core.o hm_ffc.o
