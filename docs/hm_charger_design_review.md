# hm_charger 设计模式与软件工程评审

> **文档性质**: 2026-11-29 时点的评审快照。其中部分结论已被后续演进
> 取代——已知差异: ①"可测试性 5 分(无单测钩子)"已过时, 决策核现为
> 宿主可测(tests/, make check 312 项); ②stat 统计/sysfs 已裁撤;
> ③快充算法已重构(1:1 bypass 双模式/迟滞切换/Isys 慢速外环)。
> 保留原文以记录设计演化, 现状以 docs/architecture.md 与代码为准。

> 评审对象:`drivers/power/supply/hm_charger/`(与 `hm_charger_framework_review.md`
> 2026-11-29 的架构/缺陷评审互补:那份回答"分层对不对、有没有 bug",本份回答
> "边界上的结构质量——耦合藏在哪、扩展点缺在哪")。
> 评审日期:2026-12-01。同日本文 §6 记录了随评审落地的第一批重构。

---

## 0. 结论

解耦骨架(三通道分离 + 单写者 + 单线程节拍)是对的。结构性债务集中在四类:

| # | 问题 | 违反的原则 | 严重度 |
|---|---|---|---|
| D1 | 跨模块时序耦合经共享仲裁器隐式传递,依赖图只在注释里 | 信息隐藏 / 显式依赖 | 高 |
| D2 | hm_psy.h 是全框架公共耦合点(God Header) | 接口隔离 | 高 |
| D3 | hm_psy_get_by_name 是 Service Locator,且曾有正反两套生命周期语义 | 显式依赖 / DRY | 中高 |
| D4 | hm-charger 一个模块九种角色 | 单一职责 | 中高 |
| D5 | 扩展点未插件化:加类型/协议/回调曾是散弹式修改 | 开闭原则 | 中 |

## 1. 模式地图(框架隐式使用的模式,显式命名)

| 模块 | 模式 | 证据 |
|---|---|---|
| hm_event | Observer(带执法:链程看门狗 + 瞬态记账中枢) | hm_event.c |
| voter | Arbitration(多源限流收敛为单写点) | voter.c vote() |
| hm-chg-engine | Template Method(①感知→②查询→③计算→④执行)+ 唯一时钟源 | hm_chg_engine_loop |
| hm-cms / hm_fchg_algo | 寄生策略(无线程,同步服务在引擎 tick 里,零锁零并发) | CTX_PTR / FCHG_STEP |
| hm_chg_ctx | Blackboard(测量段/参数段分属不同写者) | hm_psy.h |
| chg_det_st / hm_fchg_state | State 机 ×2(风格曾不一致:det 内嵌 case,fchg 单点迁移) | 各自 .c |
| chg_protocol_select | Strategy(5V/HVDCP/PPS,switch 硬编码,见 D5b) | hm_charger.c |
| hm-sysfs | Facade(唯一对外开口,零符号引用) | hm_sysfs.c |
| votable/psy 名表 | Registry | voter.h / hm_psy.h |
| chg_get_vbus_mv 等 | Strategy 的手写版("换数据源只改函数体") | hm_charger.c |

## 2. 缺陷清单

### D1 时序耦合经共享仲裁器隐式传递(先修文档,语义显式化按需)

"跨模块零符号引用"的代价:数据依赖改走全局状态,编译器看不见。三条隐式边:

1. cms 判"快充会话中"读 CHG_SUSPEND 生效值,写者是 fchg 上一拍的票
   (hm_cms_core.c hm_cms_fastchg_active / hm_fchg_algo.c suspend_vote)
   ——选温区表滞后一拍,cms 注释自认"无碍",但这是对当前逻辑成立,不是对结构成立;
2. fchg 的电流上限读 ICHG 生效值,写者是引擎本 tick 的 ichg_landing,
   其输入又是 cms 本 tick 填的 ctx——引擎→cms→fchg 链全靠 loop 调用顺序撑着;
3. "会话状态"寄生在硬件写路径:chg_suspend 本语义是"主充挂起",
   引擎/cms 拿它当"直充会话在跑"读(表示耦合);OTG 用 override 强制拉低、
   restart 也 override——三个语义挤一个仲裁器。

**修法**:依赖矩阵文档化(本文 §4 即首版);更深一步把"会话在跑"升级为显式
事实(fchg 经 psy 暴露只读状态),cms/engine 读显式接口而非推断——该改动需
上机验证,列为按需项。

### D2 hm_psy.h God Header

曾同时承担:属性 ID、类型枚举、故障位图、ctx、psy 名注册表、读写 API。
建议按域拆:`hm_psy.h`(API)/`hm_psy_props.h`(属性枚举,变动最频繁)/
`hm_chg_ctx.h`(三方契约)/`hm_cp.h`。2026-12-01 已把类型映射表与 jeita
枚举收进本头(见 §6),拆分本身留待下迭代。

### D3 Service Locator 式取依赖

`hm_psy_get_by_name` 在任意调用点按字符串惰性解析:依赖不可见、失败延迟到
运行时、check-then-set 非原子(已知妥协,见架构评审 P1-5)。框架用纪律缓解
(每模块一个 collect 函数)。曾经的问题:hm-sysfs 自养"remove 时 put"变体,
与公共封装"永期持有"语义相反——已统一(§6)。

### D4 hm-charger 九种角色

检测管线 / 协议选择 / OTG 会话 / VBUS 防抖 / 四族测量源聚合(vbus/tboard/
adapter_vbus/ibus)/ extcon-uevent 出口 / votable 属主 / wakeup-restart 兜底 /
IIO auxadc 客户端。变化的理由各不相同(换板改测量源、换平台改协议)。建议四刀
拆文件:`hm_charger_detect.c`(管线+协议)/`hm_charger_meas.c`(测量源)/
`hm_charger_otg.c`/主文件留 hub+psy+votable;det 状态机重写成 fchg 风格
(handler-return-next-state + 单点迁移)。纯文件级重构,psy 契约不变。

### D5 开闭原则缺口

a) **加一种充电类型曾要动 7 处**:hm_psy.h 枚举 → chg_std_type →
   chg_std_usb_type → chg_extcon_report → chg_usb_types[] →
   sf_chg_type_name → chg_type_confirm 分类。前若干处是同一张映射表的手抄。
   **已修**:hm_psy.h hm_type_rows 单一事实源,消费方查表(§6);残余同步点
   仅 chg_usb_types[](派生物,注释已交叉引用)。
b) **加一种协议要动 ~6 处**:hm_chg_proto 枚举 → protocol_apply/select 两处
   switch → 检测管线新阶段 → engine proto_gov → sysfs force_protocol 边界。
   协议是天然 Strategy,现 switch 化焊死在 hub。有第二平台协议需求时再做
   `struct hm_proto_ops` 注册表。
c) **7 个 votable 回调同构(打印票面 + 下发主充属性)**。2026-12-01 曾
   表驱动收编(描述行 + 通用回调),当日回退:各 votable 的下发逻辑预期
   会**单独演化**(某项要附带动作/特殊错误处理),独立函数是独立修改
   单元,合并体里只能开特例分支——样板重复是被接受的代价,设计意图
   已注释在回调区(hm_charger.c)。属主模板样板的复杂度另见 D3(本轮
   voter 导出面已收缩,见 §6)。
d) **votable 回调单 sink**:全部仲裁结果经 chg_set_prop_to_primary_chg 落
   主充 psy。单路供电成立;加无线充/双泵时破(ibus 选源注释自认"双泵需逐
   泵求和")。当前设计的扩展边界,记档。

### D6 DRY 小账

force_* sysfs 三对 show/store 同构(已由 sf_factory_vote_val 收敛读取侧);
det_start/det_stop 会话清零块互为镜像(待抽);battery 五个 bat_get_* 同构
(已有 helper,可接受)。

### D7 生命周期/并发模式不统一

dead 哨兵只在 hm-charger;cms/fchg 用 devm;battery 手工+devm 混合。
battery 曾有一把初始化后从未使用的 mutex——已删除并补无锁论证注释(§6)。
hm-sysfs 的 proc 与 sysfs 两扇门共享 HM_VOTER_FACTORY 身份写同一 votable,
写 A 改变 B 的回读——工厂脚本混用两个口会互相打架,建议 proc 只读化或拆身份。

### D8 可测试性

温控/前馈纯函数(hm_cms_temp_cur / ffc_lookup / 非线性步长 / calc_vbus /
ichg_to_ibus)是模块私有 static,宿主机测不了,而它们恰是"错一位就是 1000
倍事故"的逻辑。修法:纯函数抽到 hm-common 头 + host 端最小编译壳 + 表驱动
用例——无内核树也能跑,是当前约束下唯一可行的验证门。

### D9 卫生

hm-fg-algo 空目录(已删);hm_zr_tcpc.c / hm_mtk_pe.c 空占位(已补意图
注释);tags 为工作区生成文件、未入库(.gitignore 已挡)。docs/ 下 PDF/zip
规格书建议移出源码库(未动)。

## 3. 做得对的:别为了模式而模式

1. 不给两颗 chgic 造"通用充电 IC 抽象类"——psy 属性契约已是合适厚度的抽象;
2. 不把 cms/fchg 的寄生同步服务改自线程——单线程节拍消灭整类状态空间;
3. 不把 voter 字符串 client 改枚举注册——字符串即接口,跨模块不撞号。

## 4. 引擎 tick 依赖矩阵(新模块接入对号入座)

一拍内(hm_chg_engine_loop 顺序即依赖,后行可读前行所写):

| 步 | 动作 | 读 | 写 | 跨拍滞后(已知且良性) |
|---|---|---|---|---|
| ① | collect | usb/battery psy(含 battery 1s 刷新链缓存) | ctx 测量段 | battery 数据 ≤1 拍;tboard EMA 状态在 hm-charger 读时算 |
| ② | GET CTX_PTR → cms | ctx 测量段;**CHG_SUSPEND 生效值** | ctx 参数段;CMS_LIMIT/CMS_TEMP 票 | **挂起判定滞后 1 拍**(写者是上拍⑦的 fchg 票;换温区表晚一拍) |
| ③ | ichg_landing | ctx 参数段(本拍②填) | ICHG votable(ENG_SMART) | — |
| ④ | fv/iterm_landing | ctx 参数段 | FV/ITERM votable | — |
| ⑤ | normal_chg_term | FV/ITERM 生效值(本拍③④);CHG_SUSPEND(上拍);主充 CHG_STATUS 现读 | CHG_DISABLE 票;battery FULL_LATCH 写 | suspend 判定 1 拍;FULL_LATCH 到 battery 刷新链 ≤1 拍 |
| ⑥ | hvdcp_check | ctx;fv 生效值 | PROTOCOL_SELECT 写(hm-charger proto_lock 内同步执行) | — |
| ⑦ | fchg_check → SET FCHG_STEP | ctx(本拍);**ICHG 生效值(本拍③)**;泵 psy | CHG_SUSPEND/FCHG 票;PPS 请求对;泵命令 | fchg 的 ichg 上限与③同拍,无滞后 |

**纪律(违者自锁/脏账)**:
- cms 不得回读 votable(引擎会回投它刚填的值,成自锁环——cms 注释有反例);
- fchg 不得直接写主充 psy(挂起必须走 CHG_SUSPEND 仲裁);
- 引擎外任何人不得 SET FCHG_STEP / GET CTX_PTR(单调用者契约);
- ⑤⑥⑦ 写 psy 的路径全部同步完成(引擎 wq 单线程,天然串行);
- 事件回调(notifier 读锁下)只准快照+踢 work(H1),重活一律 own work。

**已知语义过载(开放项)**:CHG_SUSPEND 同时承载"硬件挂起命令"与"直充
会话事实"两个语义,OTG/restart 用 override 介入。根治 = fchg 暴露显式会话
状态,cms/engine 改读之(需上机验证退出沿行为后做)。

## 5. 优化路线

**已完成(2026-12-01 第一批,§6)**:tboard 温控洞、jeita 枚举入中央头、裸字符串
4 处、类型映射合一、sysfs lazy-psy 统一 + force_* 读值契约、battery 死锁
清理、注释漂移、卫生项;voter 导出面收缩。

**已完成(2026-12-01 第二批)**:hm_psy.h 按域拆分(hm_psy_props.h 属性契约 /
hm_chg_ctx.h 引擎三方契约 / hm_cp.h 泵域,原头变伞形,消费方零改动);
hm-charger 四刀拆文件(hm_charger_hub/detect/meas/otg.c + hm_charger.h 内部
接缝,hm_charger.ko 名不变);det 机 fchg 化(handler 返回下一拍间隔 +
chg_det_set_state 单点迁移 + 越界兜底,取代 case 内嵌 goto resched/out);
det_work 迁专属 wq hm_charger_det(分配失败降级 system_wq,remove 侧守卫);
纯函数收编 hm-common/hm_math.h + tests/ 宿主机单测(45 checks,无内核树
可跑,框架首个可执行验证门);量产周期日志降 hm_dbg(引擎每拍汇总 /
battery 刷新汇总 / fchg cc-cv 详情,沿/门/迁移保持 hm_info,
dynamic_debug 运行时可开)。

**下迭代**:chg_reset_voters 手工撤票清单(批量撤票 API 的回调风暴语义)。

**按需**:协议 ops 插件化;votable 多 sink 路由;chg_suspend 会话语义显式化;
proc/sysfs 的 FACTORY 身份拆分;量产 y/m 决策(kref/dead 层去留)。

## 6. 2026-12-01 落地记录(本批全部经 git diff 复查,无编译验证条件)

| 改动 | 文件 | 性质 |
|---|---|---|
| tboard 滤波结果无条件覆盖修复(温控洞,架构评审 P0-2);观测日志按注释承诺降 hm_dbg | hm_charger.c | bug 修复 |
| jeita 枚举入中央头(P1-1);JEITA_ZONE 属性注释改口径(battery 未实现) | scv89601p.c → hm_psy.h | 契约搬迁 |
| 裸字符串收口:engine/battery 的 "primary_chg_psy"、fchg desc.name(P1-2);"RESTART" voter 入注册表 | 4 文件 + voter.h | 契约收口 |
| HM_FCHG_ALGO_PSY_NAME 兼容宏删除(两侧都用 HM_PSY_FCHG_ALGO) | hm_psy.h 等 | 清理 |
| 7 个 votable 回调表驱动收编(通用回调 + chg_vot_ctx) | hm_charger.c | **当日回退**:维护者判定各回调会单独演化,独立函数是独立修改单元,合并体反而堵路;设计意图已注释在回调区 |
| voter 导出面收缩:voter.h 按身份重排(导览:投票方 3/属主 2/特殊 4/回调内 1/第二属主预留 4);删零用户符号(get_effective_client ×2、is_override_vote_enabled ×2);内部专用转 static(votable_get/put、lock/unlock、_locked 查询族);导出 25+ → 15 | voter.h + voter.c | 收缩(见 §2 D3) |
| rst_work 的 7 连 rerun 改 HM_VOT_NUM 循环(加新 votable 零改动) | hm_charger.c | 简化 |
| 类型映射单一事实源 hm_type_rows + hm_chg_grade(hm_type_row_lookup);TYPE/USB_TYPE/extcon/proc 名全部查表 | hm_psy.h + hm_charger.c + hm_sysfs.c | 重构(逐值同行为) |
| hm-sysfs lazy-psy 统一走 hm_psy_get_by_name(删除 remove 时 put 的反向语义);force_* show 的 -EINVAL→-1(P1-3) | hm_sysfs.c | 收口 |
| battery 死 mutex 删除 + 无锁论证注释 | hm_battery.c | 收口 |
| fchg 步长表注释漂移修正(1.5s→1s)+ 单位标注 | hm_fchg_algo.c | 注释 |
| 删 hm-fg-algo 空目录;占位文件补意图注释;新增 .gitignore(tags) | 杂项 | 卫生 |

**第二批(同日,结构手术)**:

| 改动 | 文件 | 说明 |
|---|---|---|
| hm_psy.h 按域拆分:hm_psy_props.h(属性/类型/映射表)+ hm_chg_ctx.h(ctx/fchg_step)+ hm_cp.h(泵域);原头伞形兼容 | hm-common ×4 | 消费方零改动(D2) |
| 纯函数收编 hm_math.h:温区查表/非线性步长/2:1 泵折算/前馈;无内核依赖 | hm-common + cms + fchg | D8,tests/ 回归 |
| tests/ 宿主机单测:hm_math_test.c + Makefile(make check),45 用例 | tests/ | 框架首个可执行验证门 |
| hm-charger 四刀:hub(1390 行)/detect(796)/meas(237)/otg(108)+ hm_charger.h(247)内部接缝;git mv 保留历史;hm_charger.ko 不变 | hm-charger ×5 + Makefile | D4,原单文件 2615 行 |
| det 机 fchg 化:4 个 st_* handler 返回下一拍间隔(-1=停转),chg_det_set_state 单点迁移 + 越界兜底 + 同态去抖 | hm_charger_detect.c | 与 fchg 状态机风格统一 |
| det_work 迁专属 wq(hm_charger_det, WQ_UNBOUND, 1);失败降级 system_wq | hm_charger_hub.c | P2,秒级阻塞段不再占共享队列 |
| 量产周期日志降 hm_dbg(动态可开):引擎拍汇总/battery 汇总/fchg cc-cv | engine/battery/fchg | P2 |

行为不变性论证要点:类型映射表逐 case 对照旧 switch(含 PD/UNKNOWN 回落);
回退后的 7 个回调与合并前逐字一致;tboard 读失败分支语义 = 注释声明的
原意;voter 收缩只动可见性(删/static),未动任何保留函数的实现。
