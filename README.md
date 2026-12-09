# hm_charger

**A layered Linux-kernel charging framework for phones/tablets — with a
host-testable fast-charge core.** Detection pipeline, protocol selection,
direct charging (PPS + 2:1 switched-cap, incl. 1:1 bypass), thermal limits
and userspace interface. Swap a charger IC = touch one directory; swap a
platform = touch one glue file; policy code runs lock-free on a single
tick. The decision core compiles and runs on a host machine — 312
regression checks with no kernel tree required.

> 文档为中文(目标读者为国内充电/内核工程圈), 架构见
> [docs/architecture.md](docs/architecture.md), 集成见
> [docs/integration.md](docs/integration.md)。

[![CI](https://github.com/GITHUB_USER/hm-charger/actions/workflows/tests.yml/badge.svg)](https://github.com/GITHUB_USER/hm-charger/actions/workflows/tests.yml)
[![License: GPL-2.0](https://img.shields.io/badge/License-GPL--2.0-blue.svg)](LICENSE)
[![tests](https://img.shields.io/badge/host%20tests-312%20passing-brightgreen.svg)](tests/)

## 30 秒验证(不需要内核树)

```sh
$ make -C tests check
cc -Wall -Wextra -Werror -O2 -std=c11 -DHM_FCHG_SM_HOST ...
56 checks, 0 failures    # 纯函数: 泵折算/前馈/查表
256 checks, 0 failures   # 快充状态机: 会话轨迹/故障退避/双泵/1:1 bypass
```

快充状态机(hm_fchg_sm.c)与纯函数库(hm_math.h)不依赖任何内核头:
psy/votable/时钟经 `struct hm_fchg_io` 注入, tests/ 提供脚本化假后端
——喂测量序列, 断言状态轨迹与 io 写序。**改迁移逻辑先宿主回归再上机**,
是本项目的硬规矩([CONTRIBUTING](CONTRIBUTING.md))。

## 架构

```mermaid
flowchart TB
    USR["用户态<br/>HAL / thermal / 工厂工具"]
    SYSFS["hm-sysfs 接口层<br/>(唯一对外开口)"]
    HUB["hm-charger 中心枢纽 + usb psy<br/>检测管线 · 协议选择 · 7 个 votable 属主"]
    ENG["hm-chg-engine 唯一节拍源<br/>感知→查询→计算→执行 (1s/5s/10s)"]
    CMS["hm-cms 温区限流/FFC 查表<br/>(无线程, 同步填充)"]
    FCHG["hm-fchg 快充状态机<br/>(无线程, 宿主可测)"]
    CHGIC["hm-chgic 芯片驱动<br/>scv89602d 主充 buck · sc8548d 电荷泵(双泵)"]
    BAT["hm-battery battery psy"]
    COMMON["hm-common<br/>voter · event · psy 契约 · 纯函数库"]

    USR -->|sysfs| SYSFS
    SYSFS -->|psy 属性 / votable| HUB
    HUB -->|①感知 ctx 快照| ENG
    ENG -->|②GET CTX_PTR| CMS
    ENG -->|④SET FCHG_STEP| FCHG
    ENG <-.->|事件总线| CHGIC
    HUB --> CHGIC
    FCHG -->|psy 契约| CHGIC
    CHGIC --> BAT
    HUB --- COMMON
```

三条通道承载全部模块间通信: **psy 属性**(状态/配置)、**votable**(多源
限流仲裁)、**事件总线**(边沿广播)——模块间零符号耦合。

## 设计要点

- **psy 即总线**: 换芯片只动 hm-chgic, 换平台只动平台胶水;
- **votable 治理**: 任何模块限充只能投票, 并发写硬件入口收敛到单点;
- **单线程节拍器**: cms 与快充算法无线程无锁, 寄生在引擎 tick 里;
- **宿主可测决策核**: 312 项回归不需要内核树(见上);
- **1:1 bypass 直充**: 电流目标低于阈值切入旁路(迟滞双向切换), 手册
  时序(停泵→MODE→按模式重配保护→使能)收进电荷泵驱动。

## 快速开始

- 宿主测试: `make -C tests check`
- 集成到内核树: 目录放入 `drivers/power/supply/hm_charger`, Kconfig 开
  `CONFIG_HM_CHG_ARCH`(MTK 平台加 `CONFIG_HM_CHG_ARCH_MTK`);
- DT 配置见 [bindings](docs/devicetree/bindings/power/supply/),
  接线指南见 [docs/integration.md](docs/integration.md)。

## 文档

| 文档 | 内容 |
|---|---|
| [架构](docs/architecture.md) | 分层/数据流/并发模型/状态机纪律 |
| [集成指南](docs/integration.md) | 换芯片/换平台/DT 配置/bring-up 顺序 |
| [DT bindings](docs/devicetree/bindings/power/supply/) | 设备树契约(电荷泵/算法) |
| [贡献指南](CONTRIBUTING.md) | 补丁流程 + 测试门硬性要求 |

## 状态

框架/算法/双泵/1:1 bypass 已实片验证; 协议适配器(UFCS/SCP/PE)为骨架。

## 许可

[GPL-2.0](LICENSE) · 含第三方衍生组件声明见 [NOTICE](NOTICE)。
