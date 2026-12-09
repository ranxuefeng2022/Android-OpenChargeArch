# hm_charger 充电框架架构与代码评审

> **文档性质**: 2026-11-29 时点的评审快照。其中部分结论已被后续演进
> 取代——已知差异: ①"可测试性 5 分(无单测钩子)"已过时, 决策核现为
> 宿主可测(tests/, make check 312 项); ②stat 统计/sysfs 已裁撤;
> ③快充算法已重构(1:1 bypass 双模式/迟滞切换/Isys 慢速外环)。
> 保留原文以记录设计演化, 现状以 docs/architecture.md 与代码为准。

> 评审对象:`drivers/power/supply/hm_charger/` 全目录(9 个功能目录 + hm-common + tools,
> C 源码与头文件共 16,615 行,含 2 个空占位文件)。
> 评审方法:全量通读(hm_psy.h/voter/hm_charger/engine/cms/battery/fchg_algo/sysfs/
> netlink/bootmode/ffc/tcpc 胶水逐行;两颗 chgic 驱动结构级通读)+ 构建系统(Kconfig/
> Makefile 两级)/DT 参考文档/tools 对照。本机无内核树,结论以人工静态核查为准,
> 每一处 bug 均给出可复核的行号与推理链。
> 评审日期:2026-11-29。

---

## 0. 总体结论(先回答问题)

**架构:是一流的。** 设计语言与高通 charger stack(pmic-voter/voter 治理)、Google
Pixel 充电栈(单线程策略节拍器)、MTK mtk_charger(平台胶水隔离)同代,且在
"跨模块解耦"这一维上做得比典型 vendor 框架更彻底。分层、职责边界、失败路径、
生命周期、可观测性五个维度都是第一梯队的水准。

**代码:专业,但离"顶级"还差最后一公里。** 显著高于业内 vendor 代码平均线
(注释、单位纪律、错误处理、并发论证都是标杆级),但存在 **1 处编译错误、
2 处真实功能 bug、1 组契约漂移**——"顶级"的门槛是零已知缺陷 + 可验证性,
当前未达。这些缺陷全部可修,修完后本框架在同等规模(1~2 万行)的手机充电
框架里可以排进第一梯队。

| 维度 | 评分(10) | 一句话 |
|---|---|---|
| 分层与模块边界 | 9 | psy-as-bus + 零符号耦合,换芯片/换平台局部手术 |
| 并发与生命周期设计 | 8.5 | 单线程节拍器 + voter 收敛写路径;残余 2 处竞态窗口 |
| 错误处理与失败路径 | 9 | 读失败保持旧值/降级不阻 probe/失败可重试,全链一致 |
| 注释与可维护性 | 9.5 | "为什么"型注释 + 编号坑位(H1/H2/M1/M2),最大资产 |
| 契约一致性 | 7 | 中央契约规则正确,但有 3 处自己违反自己 |
| 正确性(静态核查) | 6.5 | 1 编译错误 + 2 功能 bug(见 §3) |
| 可测试性 | 5 | 无单测钩子、无 debugfs,voter 不可 dump |
| 构建与仓库卫生 | 7.5 | 两级 Kconfig 清晰;tags/规格书 PDF 入库偏脏 |

---

## 1. 架构总览(评审者视角的复述,兼作框架文档)

```
                      用户态(HAL / thermal / 工厂工具)
        ───────────────────────────────────────────────────
   sysfs: /sys/class/power_supply/{usb,battery,hm_factory}   netlink(HM_NL_GROUP)
   proc : /proc/{Charge,Battery,TypeC}                        (hm_netlink, 默认关)
        ───────────────────────────────────────────────────
   hm-sysfs(接口层:唯一对外开口,零符号引用)
        │ psy 属性读写 / votable 投票
   ┌────┴─────────────────────────────────────────────────┐
   │ hm-charger(中心枢纽 + usb psy)                       │
   │  在位防抖 → 检测管线(BC12→5V扫描→QC探测→QC扫描)      │
   │  → 类型收尾/协议选择(5V/HVDCP/PPS) → extcon/uevent   │
   │  7 个 votable 的属主(icl/ichg/fv/iterm/vindpm/       │
   │  chg_disable/chg_suspend),回调单点写主充             │
   └────┬─────────────────────────────────────────────────┘
        │ ① 感知(usb/battery psy 采集→冻结 ctx 快照)
   ┌────┴──────────────┐   ② 查询(GET CTX_PTR,同步服务)
   │ hm-chg-engine     │──────────────► hm-cms(纯查表+看护,无线程)
   │ (唯一节拍源:      │   ④ 执行(SET FCHG_STEP,同步一拍)
   │ 专属 wq 单循环,   │──────────────► hm-fchg/hm_fchg_algo
   │ 1s/5s/10s 变速)   │                 (PPS+2:1 泵状态机,无线程)
   └────┬──────────────┘
        │ 事件总线 hm_event(blocking notifier, 全向广播)
   hm-fchg/hm_mtk_tcpc(平台胶水: psy "hm_tcpc", PD/PPS/typec 翻译,独立 Kconfig)
        │
   hm-chgic: scv89601p(主充 buck, psy "primary_chg_psy")
             sc854x(电荷泵,  psy "fc_main_psy")     ← 只表达硬件,无策略
   hm-battery(battery psy: FG 采集/状态对账/满充锁存/阻抗口径)
   hm-common(voter + event + bootmode + netlink + log,合成 hm_common)
```

三条通信通道职责分明:**psy 属性(状态/配置)、votable(多源限流仲裁)、事件总线
(边沿广播)**——"状态问 psy、能力问事件载荷、写路径走 votable"贯穿全部模块,
没有一处越界。

### 1.1 架构亮点(为什么给"一流")

1. **跨模块零符号耦合**。功能模块之间不 include 对方私有头、不引用对方符号,
   一切经 power_supply 属性 + 中央枚举 ID 空间(hm_psy.h 单一 enum,offset=64
   与未来标准属性隔离)。换主充芯片只动 hm-chgic;换平台只动 hm_mtk_tcpc
   (HM_CHG_ARCH_MTK 独立门控,关掉后 PPS 自动降级 5V/QC)。这是把
   power_supply 当总线用的彻底版本,业内少见。
2. **voter 治理收敛全部硬件写路径**。移植高通 pmic-voter 且不是照抄:修了
   upstream 三个 bug(漏锁/注册表脏链/查询副作用,见 voter.c 头注),补了
   kref 生命周期(dead 标志 + 引用保活,防跨模块 UAF)、callback_pending
   重试语义(下发失败后同值重投不被 similar_vote 短路)。任何模块想限制
   充电,只能投票,不能直接写芯片——并发写硬件的入口从 N 个收敛到 7 个回调。
3. **策略层单线程化**。cms 与 fchg_algo 都没有自己的线程/workqueue,以
   "GET CTX_PTR / SET FCHG_STEP 同步服务"的模型寄生在引擎 tick 里——
   策略计算零锁零并发,这是 Google 充电栈的同款思路,是整个框架最聪明的一笔。
   引擎自身一个专属 wq 单实例串行,四阶段一拍一份冻结快照,时序天然不乱。
4. **事件总线设计克制且带执法**。边沿语义(状态问 psy)、tagged union 载荷
   (hm_notify,参照 tcp_notify)、回调纪律("快照+踢 work"),并且有耗时看门狗
   (链程 >10ms 限频报错,校准依据写在注释里:最重合法路径 7 个 votable
   rerun 是 ms 级)。用 err 而非 WARN 的理由(panic_on_warn 生产不可承受)
   也留了痕。
5. **并发与生命周期的论证密度高**。H1(notifier 读锁内不得嵌套 publish/
   cancel)、H2(kref 防 UAF)、H5(type_lock 挡 TOCTOU)、M1/M2(下发失败
   重试/override 释放失败保留状态)、remove 路径的 dead 门 + 双 cancel 收口
   "检-行非原子"窗口、engine remove 先摘通知链再收 work(防 pending 定时器
   打已销毁 wq)。每一处都是真实踩过或推演过的坑,不是模板注释。
6. **单位纪律与口径唯一性**。内部一律 mV/mA/0.1°C,µV/µA 换算只发生在
   hm_psy_read_mv/ma 两个封装里("错一位就是 1000 倍事故");阻抗口径
   (BATT_R_MOHM)、电芯电压口径(hm_ctx_vbat_cell)、截止口径(cms fill_term)
   全框架各只有一个生产者。
7. **可观测性内建**。每 tick 三段式全量日志(usb/bat/cms)、状态迁移留痕、
   放行门沿打印全部输入、三路 VBAT 对照日志(路径压降直接可观)、协议选择
   记账日志。bring-up 友好度远超一般 vendor 驱动。

### 1.2 架构层面的保留意见(没给满分的原因)

- **A. 指针经 psy strval 传递是内核内私有契约**(CTX_PTR/FCHG_STEP/
  TCPC_INFO_PTR)。依赖"双方都随本树编译、指针终身有效"这一隐含前提:
  =y/=m 混载、跨树版本错配、或将来有人把 hm-fchg 单独回移到旧内核,都没有
  防护。建议:载荷结构加 magic + sizeof 版本字段,SET/GET 两侧校验不符即
  -EPROTO,把契约从注释升级为运行时检查。
- **B. 中央头正在变成单体**。hm_psy.h 461 行同时承担:属性 ID、类型枚举、
  故障位图、ctx 结构、psy 名注册表、读写 API。已拆出 hm_tcpc.h 开了个好头,
  建议继续按域拆(hm_charger 域/hm_cp 域/hm_ctx 单独一个头),否则每加一个
  属性全框架重编,评审 diff 噪声也大。
- **C. 检测管线是同步阻塞风格**(BC12 ~1s、QC 握手 ~2s 都阻塞在 det_work),
  跑在 system_wq 上。单会话串行下正确性没问题,但 system_wq 是共享资源,
  2s 级阻塞占用不体面;engine 已有专属 wq 先例,det_work 应同待遇。
- **D. 引擎"③计算"阶段基本空壳**(作者自留 TODO),协议治理只覆盖 HVDCP,
  PPS 的进出场时机全在 fchg_algo——职责切分本身说得通,但"引擎四阶段"的
  叙事与实现有落差,文档(注释)应如实降级为"三阶段+执行"。
- **E. 隐式时序契约靠注释维护**。典型:fchg 直充时 fv/iterm 走快充档、退出
  交棒后走普充档,依赖"cms 在 CTX_PTR 填充、引擎随后回投 votable"的先后
  顺序;cms 注释里甚至讨论了"cms 回读 votable 会自锁"的反例。这类"谁在
  什么节拍写什么、谁不准回读"的矩阵值得沉淀成 docs/ 里的一张表,新模块
  接入时按表对号,而不是考古注释。
- **F. 无测试接口**。查表函数(hm_cms_temp_cur/hm_ffc_lookup)、CC 步进、
  温区阶梯全是纯函数,却没有任何可独立调测的入口(对比 upstream voter 有
  debugfs)。见 §5 P2。

---

## 2. 与业界对标

| 对标物 | hm_charger 的相对位置 |
|---|---|
| 高通 pmic-voter / charger stack | voter 直接继承并修复+加固(生命周期/重试),治理思路对齐;缺 debugfs |
| Google Pixel 充电栈 | "单线程节拍器 + 同步服务模块"模型一致;hm 把 psy 当 IPC 用得更彻底 |
| MTK mtk_charger/mtk_battery | 胶水隔离与降级路径(pps_en 缺席走 5V/QC)明显更干净;MTK 侧兼容口径(META 限流/KPOC 看护/进水策略)做了逐项对齐并留注释溯源 |
| 一般 vendor chgic 驱动 | scv89601p/sc854x 是常规 vendor 风格(gpio 旧 API、dump_regs module_param),但对外契约被压到 psy 属性,策略不上移——合格 |

结论:**设计是第一梯队的**;差距不在想法,在工程收尾(见下)。

---

## 3. 代码级缺陷清单(静态核查确认,按严重度排序)

### P0-1 编译错误:hm_fchg_algo.c:706 裸用未声明的 `ctx`

```c
static void hm_fchg_algo_cc_step(struct hm_fchg_algo *a,
        struct hm_fchg_meas *m)
{
        int target_ibus;
        ...
        hm_info("[cc] vbat=%dmV vcell=%d fv=%d ...",
                m->vbat_mv, hm_ctx_vbat_cell(a->ctx), ctx->fv_mv,   // ← ctx 未声明
```

`hm_fchg_algo_cc_step` 作用域内没有 `ctx` 局部量(328/526/720/752 行的其它
函数才有 `const struct hm_chg_ctx *ctx = a->ctx;`)。**该错误在 HEAD 提交里
就已存在**(fa2042e),不是本次暂存的 HM_FCHG_*_ST 枚举改名引入。本机无内核
树编译不了(见记忆),所以一直没被抓住——这正是需要 CI 编译门的直接论据。
修复:`ctx->fv_mv` → `a->ctx->fv_mv`(或函数头补局部量)。

### P0-2 功能 bug:hm_charger.c chg_get_tboard_dc() 滤波结果被无条件覆盖

```c
        ret = chg_pull_primary_adc(chip, HM_POWER_SUPPLY_PROP_TDIE_DC, &raw);
        if (!ret) {
                ... /* EMA 低通 / 硬过热直通,三分支 */
                *tboard_dc = chip->tboard_flt_dc;
        }

        *tboard_dc = CHG_TBOARD_DFLT_DC;      /* ← 1828 行:无条件覆盖,恒 25.0°C */
```

按注释意图,这行应在 `else`(读失败回 25°C)分支里。现状:**TBOARD_DC 永远
上报 250**,后果链——引擎 ctx.tboard 恒 25°C → cms 的 tboard 温区表
(33W 档 60°C 起降流、65°C 禁充)永远落在全额区 → **主板/结温过温限流整体
失效**,§hm_charger 头部那套精心设计的 EMA 防乒乓滤波(2026-11 实测复盘)
全部白做;fchg 侧 tboard 硬门(60°C 退直充)同样失明。唯一还活着的是泵/主充
驱动层的过热保护。这不是风格问题,是温控洞。修复:把该行挪进 else 分支
(并把 bring-up 观测日志按注释承诺降 hm_dbg)。

### P0-3 功能 bug:hm_battery.c probe 顺序颠倒,charge_full_mah 初值错误

```c
        bat_param_init(chip);  /* 再初值: charge_full_mah 引用 design */
        bat_parse_dt(chip);    /* 先 DT: design 容量就位 */
```

两行注释互相矛盾,代码顺序执行的是"先初值后 DT":param_init 里
`charge_full_mah = charge_full_design_mah` 时 design 还是 0(kzalloc 初值),
初值实际落 0。影响有限(bat_refresh 每秒重算且 bat_get_chg_full 有 design
兜底),但 SOH 首拍会按 0 算出异常值,且注释与行为不符。修复:交换两行
顺序,注释同步改一致。

### P1-1 契约漂移:enum hm_jeita_zone 定义在驱动 .c,却是中央属性值契约

hm_psy.h 的 `HM_POWER_SUPPLY_PROP_JEITA_ZONE`(注释: battery psy,只读)与
`HM_POWER_SUPPLY_PROP_TSBAT_ZONE` 都以 `enum hm_jeita_zone` 为值契约,但该
枚举只定义在 hm-chgic/scv89601p.c:61。这正是 hm_psy.h 注释里自己批评并修过
的问题(原话:"消费方按 hm_psy.h 的属性注释来索取时却无处可 include——契约
类型必须与属性 ID 同住在中央头",hm_cp_mode 因此入头)。另外 battery psy
根本没有实现 JEITA_ZONE 的 get case(读之 -EINVAL),属性注释声明与实现脱节。
修复:枚举移入 hm_psy.h(或 hm_tcpc.h 同款的域头);JEITA_ZONE 要么实现
要么从枚举注释里改口径。

### P1-2 契约漂移:psy 名裸字符串漏网(违反自家"名字走中央常量"规则)

- hm_chg_engine.c:448 `"primary_chg_psy"`(应为 HM_PSY_PRIMARY_CHG);
- hm_battery.c:177 `"primary_chg_psy"`(同上);
- hm_fchg_algo.c:1225 `desc.name = "fchg_algo_psy"`(应为 HM_PSY_FCHG_ALGO,
  引擎侧已用常量,生产/消费两侧不对称)。

### P1-3 语义小 bug:hm_sysfs force_* show 打印 -22 而非承诺的 -1

`get_client_vote()` 对从未投票的 client 返回 -EINVAL(-22),force_ichg/icl/fv
的 show 直接 `%d` 打印。产线脚本若按 "-1=释放" 判读会误判。修复:show 里
`v = get_client_vote(...); v = (v == -EINVAL) ? -1 : v;`(或统一封装)。

### P1-4 竞态窗口:chg_protocol_select 双入口,仅一方持 type_lock

`chg_type_confirm()`(det_work/type_work,持 type_lock)与
`chg_usb_set_prop(PROTOCOL_SELECT)`(engine/工厂直写,无锁)都会调
`chg_protocol_select()`,后者读改写 `sel_protocol/adapter_max_mv/
adapter_max_ma/icl_5v_ma` 并投 ICL 票。det_st==DET_DONE 门不能互斥(confirm
路径自身就在 DET_DONE 下运行)。交错后果:账本混合态 + 双份 ICL 投票序列,
最坏表现为协议切换失败后 ICL 恢复到错误档(有 200mA 底线兜底,不致危险,
但账本会脏)。修复:select 内部拿 type_lock(confirm 改为先释放再进,或
换成专门的 protocol_lock;注意 select 含 ~2s 阻塞握手,锁内阻塞可接受——
本来 confirm 持 type_lock 时也在做同样的事)。

### P1-5 惰性 psy 缓存非原子(hm_psy_get_by_name)

check-then-set 无同步:两个上下文并发首调(例:det_work 与 uevent 读路径
同时碰 primary_chg_psy)会各自 `power_supply_get_by_name` 各取一份引用,
败者引用永久泄漏。框架策略是"持有到生命周期结束、从不 put",所以只是
理论泄漏;但这是公共 inline API,新用法(会 put 的场景)一旦出现就是真
use-after-put 风险。建议:cmpxchg 写缓存,或改为 GFP 原子安全的一次性
串行化(注释已自我声明该限制,算已知妥协,列此存档)。

### P2 级(风格/卫生,不构成正确性风险)

- hm_log.h 头注说前缀 "HMCHG",实际 `HM_LOG_PREFIX ""`——HMCHG 由各模块
  tag 自带,`grep HMCHG` 仍有效,但文档与实现双重来源易误导后来者;且格式串
  `" " HM_LOG_PREFIX " "` 多一个前导空格。
- hm_charger.c 2599 行偏重:检测管线(~800 行)/OTG 会话/协议选择/VBUS 防抖
  /auxadc 封装完全可以拆 3~4 个文件,chip 结构体 40+ 字段已经是"上帝对象"
  苗头。
- 引擎每拍无条件 hm_info 全量日志(hm_chg_engine.c:220)+ battery 每秒
  汇总日志:量产噪声大,建议按 tboard 注释同款"标定后降 dbg"处理,或用
  dynamic_debug 站点化。
- voter NUM_MAX_CLIENTS=32 满表时 get_client_id 静默 -EINVAL,无告警——
  新模块投票 mysteriously 失效时无现场可查,建议满表打一次 err。
- `tags` 生成文件、docs/ 下 PDF/zip 规格书(sc8548d.pdf 等)与源码同库,
  建议 .gitignore + 独立 artifact 存储;usbif 规范合集亦然。
- hm_zr_tcpc.c / hm_mtk_pe.c 空占位(0 行)——有 Makefile 注释交代,可接受,
  但建议文件里放一行注释说明预留意图,空文件在有些工具链下会被静默跳过。
- scv89601p.c 用旧 API(linux/gpio.h、of_gpio)——vendor 血统,建议换
  gpio/consumer.h 一批;不影响功能。

### 复核过、确认"不是 bug"的热点(留档,防止后人重查)

- vote() 回调在 vote_lock 下做 I2C 写:与 upstream 语义一致,且回调纪律
  (不回投、不拿别锁)目前全部合规;
- OTG 会话门禁在 chip->lock 外读、锁下复查的窗口:chg_vbus_irq_cb 1559 行
  分支已论证,成立;
- hm_vot() 缓存永期引用 + dead 检测重绑(unbind/re-probe 泄漏一个 dead
  对象换无锁读):voter.c 尾注已声明,是明知的取舍;
- netlink GFP_ATOMIC 入队 + work 发送 + 有界丢最旧:正确;
- engine remove 的"先 unregister 后 cancel work"顺序:正确(反序有 UAF)。

---

## 4. 软件工程思想符合度

| 原则 | 符合度 | 证据 |
|---|---|---|
| 高内聚低耦合 | ★★★★★ | 零符号耦合 + 中央契约;换件/换平台成本局部化 |
| 单一职责 | ★★★★☆ | cms/algo/engine/接口层边界干净;hm-charger 偏杂(枢纽+管线+OTG+auxadc) |
| 显式契约 | ★★★★☆ | 属性/载荷/名字集中定义且带语义注释;3 处漏网见 P1 |
| 失败路径设计 | ★★★★★ | 降级不阻 probe、读失败保旧值、下发失败可重试、重启/拔线安全态兜底 |
| 防御式编程 | ★★★★☆ | DT 钳位/表外禁充/空指针防御/越界状态兜底;voter 满表静默是漏网 |
| 可观测性 | ★★★★☆ | 日志体系(tag+函数名+全量拍日志);缺 debugfs/status dump 节点 |
| 可测试性 | ★★☆☆☆ | 纯函数查表无可测入口,无任何单测/模糊测试钩子 |
| 文档 | ★★★★☆ | 代码内注释顶级;缺一份框架级数据流文档(本文档 §1 可作首版) |
| 一致性 | ★★★★☆ | 自定规则执行率高,违例均已列出 |

---

## 5. 改进路线图(建议优先级)

**P0(立即,发布阻断)**
1. 修 hm_fchg_algo.c:706 编译错误;
2. 修 chg_get_tboard_dc() 覆盖 bug(温控洞);
3. 修 bat_probe 顺序;
4. 建 CI:交叉编译 allmodconfig(至少本目录)+ smatch 跑一遍——本机编不了
   不是不编译的理由,这两个缺陷任何一个都会被编译门/静态检查拦下。

**P1(本迭代内)**
5. jeita 枚举入中央头;3 处裸字符串改常量;sysfs show 的 -1 语义;
6. chg_protocol_select 加锁收口双入口;
7. strval 载荷加 magic/版本校验,契约运行时化;
8. tags 入 .gitignore,规格书移出源码库。

**P2(下迭代)**
9. 可测试性:votable debugfs dump(全 client 票面+生效值,upstream 同款);
   查表/步进纯函数抽成可单测形态(kernel-selftests 或最小 host 编译壳);
10. hm_charger.c 拆文件(检测管线/OTG/协议/测量源四块);
11. hm_psy.h 按域拆分;
12. det_work 迁专属 wq;量产日志降级策略。

---

## 6. 结语

这套框架的**架构判断力是一流的**:知道该把复杂性放在哪(中央契约、voter
单点写、单线程节拍),也知道不该把复杂性放在哪(chgic 不做策略、cms 不起
线程、胶水不掺和检测)。代码工程能力专业偏上,注释质量是我见过的内核充电
代码里最好的之一——问题恰恰都出在"没有编译门/测试门兜底"的那类低级伤
(编译错误、覆盖顺序、初始化顺序),属于工程流程缺口而非能力缺口。把 §5
的 P0/P1 清完,这套框架对得起"顶级"两个字;现在还差一步。
