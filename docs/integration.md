# 集成指南

从零把 hm_charger 接到一块新板 / 换一颗充电 IC / 换一个平台,
分别要动什么。核心判断依据: **本框架的分层承诺是"换件局部手术"** ——
先看改动落在哪一层, 再看下表。

| 你要做什么 | 要动的层 | 不用动的层 |
|---|---|---|
| 换主充/电荷泵芯片 | hm-chgic | 其余全部 |
| 换平台(MTK→展锐等) | 平台 tcpc 胶水(hm-fchg/hm_*_tcpc.c) | 算法/引擎/cms |
| 调充电策略参数 | DT | 代码 |
| 新增快充协议 | hm-fchg 协议适配器骨架 | 状态机 |
| 新增温区/限流策略 | hm-cms 表 | 逻辑 |

## 1. 编译接入

```
drivers/power/supply/hm_charger/
├── Kconfig          # CONFIG_HM_CHG_ARCH(总开关)
│                    # CONFIG_HM_CHG_ARCH_MTK(平台胶水)
└── Makefile         # 各子模块独立开关
```

把目录放进内核树, 开 `CONFIG_HM_CHG_ARCH=y`; MTK 平台加开
`CONFIG_HM_CHG_ARCH_MTK`(tcpc/typec 协议胶水)。关掉平台项时
PPS 自动降级 5V/QC 路径。

## 2. DT 接线(最小可用)

```
/* 主充 buck(必配) */
i2c {
    charger@6b {
        compatible = "sc,sc89602d";   /* 旧名 "sc,scv89601p" 兼容 */
        reg = <0x6b>;
        /* 见 datasheet 标定 */
    };
};

/* 电荷泵(直充必配, 完整属性见 bindings/southchip,sc8548d.yaml) */
    pump@6a {
        compatible = "sc,sc8548d";
        reg = <0x6a>;
        sc854x,irq-gpio = <&tlmm 42 0>;
        sc854x,bat-ovp-threshold = <4650>;
        /* 双泵板: 第二颗配 role=<2> + charger-name="fc_slave_psy" */
    };

/* 快充算法(策略参数, 完整属性见 bindings/hm,fchg-algo.yaml) */
fchg_algo {
    compatible = "hm,fchg-algo";
    hm,fchg-cp-psy-name = "fc_main_psy";
    hm,fchg-bypass-enter-ma = <2000>;     /* 0 = 关闭 1:1 直通 */
};
```

**分层约定**: 硬件标定(保护阈值/变比档/折算效率)归泵节点,
"怎么充"的策略量(电流上限/迟滞门/温区界)归算法节点。

## 3. 换一颗新充电 IC(以电荷泵为例)

芯片驱动是纯硬件接口层, 实现 psy 契约即可接入:

1. **必达接口**(hm_psy_props.h 的 cp 域):
   - 测量: `VBUS_MV / IBUS_MA / VBAT_MV / CP_VOUT_MV`;
   - 状态: `CHARGING_ENABLED`(命令位) `CP_SWITCHING`(实测位)
     `CP_FAULTS`(位图, hm_cp.h);
   - 配置: `CP_MODE`(变比, 切换前置条件: 停泵) `REG_RST`;
   - 可选: 保护阈值读写口(供调机)。
2. **行为契约**:
   - 使能写 1 需确认"电流真正建立"(或如实返回失败码);
   - MODE 写入在使能中拒绝(-EBUSY);
   - 故障标志读清语义 → 驱动内 OR 锁存, CP_FAULTS 返回锁存快照;
   - REG_RST 后自动重放 init 配置。
3. 注册 psy 名缺省 `fc_main_psy`(算法的会话锚), 或 DT 改名后在算法
   节点指向。

参考实现: `hm-chgic/sc8548d.c`(电荷泵, 含双泵并联/1:1 bypass)。

## 4. 换平台

平台差异全部隔离在 `hm-fchg/hm_<platform>_tcpc.c`(psy "hm_tcpc"):
typec/PD/PPS 的协议执行归平台 tcpc 栈, 框架经该 psy 下发请求对
(VBUS_REQ_MV/IBUS_REQ_MA + PROTOCOL_SELECT)。新平台:

1. 实现 `hm_<platform>_tcpc.c`(参考 hm_mtk_tcpc.c), 注册同名 psy;
2. Makefile/Kconfig 加平台门;
3. 协议能力经事件载荷(HM_EVT_TCPC_*)上报, 框架自动收。

## 5. 调试与验证

- **宿主测试门**(无需内核树): `make -C tests check`
  —— 改状态机/折算公式先过这个再上机;
- 日志: `dmesg | grep HMCHG`(全框架统一前缀); 双泵板再
  `grep 'master:\|slave:'` 分离两颗轨迹;
- 状态机迁移日志一行一迁移, 日志即完整轨迹;
- 快充统计/电流轨迹见各模块头注的观测口说明。

## 6. bring-up 顺序建议

1. 主充 + battery(普充通路)→ 2. 引擎/cms 限流闭环 →
3. 2:1 泵快充(先单泵)→ 4. 双泵并联 → 5. 1:1 bypass 切换 →
6. 协议适配器联调(UFCS/SCP/PE)。
