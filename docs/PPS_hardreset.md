# PPS 充电 Hard Reset 循环问题分析报告

> 调试笔记(原创分析)。文中出现的芯片型号/驱动文件名仅用于标识
> 硬件与软件对象, 分析结论为实测推导。

- **日志来源**:`APLog_2026_1031_173816__1/`(kernel_log_1/2/3/4/5/7/13,覆盖 17:38~22:35 约 5 小时)
- **平台**:实片 调试环境(MTK 框架 + vendor 驱动)
- **PD 控制器**:aw35615(自带 PD 协议栈,tcpc_aw 目录,非 MTK tcpm)
- **直充链路**:PE5 算法(mtk_pe5.c)→ pd_adapter(mtk_pd_adapter.c)→ aw35615 → PPS 适配器 → sc854x 电荷泵(2:1)
- **测试头**:5V/3A + 9V/3A + 12V/2.75A(33W)固定档 + PPS APDO(广播 5~11V/3A)
- **分析日期**:2026-11-24

---

## 1. 问题现象

- PPS 直充过程中反复出现 VBUS 掉电重协商,充电功率被钉死在 ~18W(2A × 9V 级);
- log 中 `pe50_stop reset ta(1), hardreset ta(1)` 以 **~4.7s 一轮**的节奏循环,5 小时累计 **3000+ 次**;
- 每个 log 文件中约 40% 的 PPS 请求失败(`apdo_num = 0`),失败/成功比长期稳定;
- 充电本身仍在缓慢进行(每轮循环内 ≤2A 的请求成功,SOC 缓慢上升)。

## 2. 根因结论(四层因果链)

### 第 1 层:适配器 PPS 能力虚标(触发源)

| 项目 | 内容 |
|---|---|
| 广播能力 | PPS APDO = 5~11V / **3A**(`pd_authentication cap_idx[4], 5000mV ~ 11000mV, 3000mA`) |
| 实际能力 | **~9.4V / 28W 撑不到 2 秒** |
| 证据 | t=35.6:请求 8983mV/3000mA 成功后 **2s** PD 掉线(event 15 → state 0);t=356.1:请求 9380mV/3000mA 成功后 **1.2s** 源重播 caps(`peSinkEvaluateCaps`)并打回 5V/2A |
| 判定 | 广播撑不住的能力 = 不合规(虚标);退出动作(重播 caps / Hard Reset)= PD 规范允许的合法机制 |

### 第 2 层:能力信息断层(手机侧根问题)

- 适配器撑不住后重播的 caps 中 PPS 已**降额为 2A**;
- **aw35615 协议栈缓存如实更新为 2A**——信息到了协议栈层;
- 但 **PE5 没有用上**:`pd_authentication` 只在 attach 时执行一次(后期 6 个 log 中出现 0 次),`ta_ready` 跨 stop/start 不清、不重新认证——**PE5 至死拿着 3A 的旧地图继续爬流**。

### 第 3 层:PE5 恢复策略过激 + 无自愈(hardreset 永动机)

```
PE5 按 3A 旧地图爬流到 2256mA+
  ↓
aw_request_apdo 本地三合一校验: MaxCurrent×50(=2000) ≥ 2256? 不成立
  ↓ (请求根本没上线, 直接返回失败)
pe50_set_ta_cap_cc/cv fail(-4)
  ↓
PE5 错误路径: sinfo.hardreset_ta = true → pe50_stop(hardreset ta)
  ↓ 【MTK 设计假设: set_ta_cap 失败 = TA/链路异常, hardreset 回已知态最快】
4.7s 后 PE5 重启 —— 但:
  · 不重新认证(ta_ready 未清) → 还是 3A 旧地图
  · 无失败记忆 / 无降流重试 / 无退避 / 无熔断
  ↓
再爬到 2A+ → 再挂 → 再 hardreset …… 永动
```

三重叠加:**触发器**(本地校验拒绝越界请求)+ **反应设计**(fail 即 hardreset,无中间档)+ **无自愈**(重启后不刷新能力数据)。

### 第 4 层:误导性日志 + 感知渠道缺失(帮凶)

- `The source does not support the PPS function` 实际含义是"**请求超出(降额后)APDO 范围**",严重误导排查方向;
- `inquire pdp fail(-4)`:PDP 查询失败,power limit=0W,功率维度约束缺失;
- `not support or reject status message`:Get_Status 被适配器拒绝,适配器状态/温度**零通知**。

## 3. 关键数据证据

### 3.1 成功/失败边界(时间演化)

| 时间段 | 现象 | 数据 |
|---|---|---|
| t<400s | **3A 时代** | >2A 成功 62 笔,最高 9391mV×3000mA=28.2W |
| t=400~800s | 过渡期 | 3A/2A 交错(44 成功 / 79 失败),适配器在降额边缘挣扎 |
| t>800s 起 | **永久 2A** | 成功上限恰好 2000mA,**失败全部 ≥2256mA,5 小时不变** |

> 2000 边界的来源:失败要求 aw 缓存 `MaxCurrent×50 < apdo_cur`,即缓存 MaxCurrent ≤2250;结合 healthd `Amax=2000` 收敛为 2A。缓存唯一写入者是收到的 Source Capabilities → **适配器确实重播了 2A caps**。

### 3.2 请求间隔(14s 保活猜想对账)

- log_1 共 1706 笔 PPS 请求,**>8s 的间隔仅 2 处**(21.9s @ t=35.6、12.1s @ t=356.1);
- 两次首发触发分别距上一笔请求 **2s / 1.2s**——**与超时无关**;
- 12.1s gap 是被踢后 PE5 走 stop/hardreset/重认证流程的恢复耗时,**是果不是因**。

**结论:本案不是"14s 无请求触发源侧看门狗"。** 但该架构缺陷真实存在(见 §6),稳态场景会发作。

### 3.3 责任划分

| 事件 | 发起方 | 合规性 |
|---|---|---|
| 前两次掉 VBUS(3A 时代) | **适配器**(合法退出机制) | 退出合规;广播撑不住的 3A 不合规 |
| 后续 550+ 次 hardreset | **手机**(PE5) | caps 不刷新 + fail 即 hardreset,均属软件缺陷 |
| 2A 时代的越界请求 | 手机(未上线) | 被 aw 本地拦截,未构成线上违规 |

## 4. 协议合规性分析

- **源(PD 规范)**:可用功率变化时应发新 Source Capabilities;无法维持合同时可 Hard Reset——适配器的退出动作合规;**广播无法维持的能力不合规**;
- **汇(sink)**:请求应在当前有效 caps 范围内——PE5 按陈旧缓存请求越界值,若未被本地拦截即构成违规(aw35615 拦截反而保护了合规性);
- aw35615 收到新 caps 后按规范重评估并请求 5V/2A(`peSinkEvaluateCaps` → `SinkRequest`),该环节无问题。

## 5. 关键日志关键词速查

| 关键词 | 看什么 |
|---|---|
| `pd_set_cap type:3` | PE5 的 PPS 请求(mV/mA),看后 3 行 `apdo_num` |
| `apdo_num = 4 / 0` | 4=校验通过;0=越界或 caps 为空(区分看前一行 `Received.NumDataObjects`) |
| `does not support the PPS function` | ⚠️ 误导日志,实际=请求超出 APDO 范围 |
| `SinkRequestpps` | 实际发出的线上请求 |
| `SinkRequest ObjectPosition = 1, Voltage = 5000` | 被打回 5V 固定档(源终止 PPS 的标志) |
| `peSinkEvaluateCaps` | 源重播了 Source Capabilities(降额/主动 HR 前兆) |
| `pd_authentication cap_idx` | APDO 真实能力(min~max mV, mA),**只在 attach 时出现** |
| `pd_get_cap_pdo` | 固定档 caps |
| `pe50_stop reset ta` | PE5 停止;`hardreset ta(1)`=手机主动 HR |
| `event = 15` + `pd state =` | PD 连接状态变化(state=0=掉线) |
| `not Attached.SNK` | PD 附着丢失 |
| `pe50_get_ita_lmt` | PE5 当前认为的电流上限(与 APDO 实际能力对比) |
| `Amax=` / `Vmax=`(healthd) | 适配器能力快照 |
| `inquire pdp fail` | PDP 查询失败 |
| `not support or reject status message` | Get_Status 被拒(适配器状态零感知) |

```bash
# 常用组合
grep -A3 "pd_set_cap type:3" kernel_log | less      # 请求成败时间线
grep -n "pe50_stop reset ta" kernel_log              # HR 风暴节奏
grep -E "pd_authentication cap_idx|Amax=" kernel_log # 能力基准与降额证据
grep -nE "peSinkEvaluateCaps|SinkRequest ObjectPosition" kernel_log  # 源侧主动行为时刻
```

## 6. 附:架构性 PPS 保活缺陷(本案无罪,但存在)

- MTK PD 栈无周期 PPS 重请求(`PD_TIMER_SINK_REQUEST` 仅 100ms 且只在收到 WAIT 后启动);
- PE5 轮询 DT 配 10s(`polling-interval=<10000>`),`pe50_set_ta_cap_cc/cv` 同值去重会把无请求窗口拉到 20s+;
- `mtk_pd_adapter.c` 的 `pd_set_wdt/pd_enable_wdt` 是**空桩**(PE5 布防的 10s TA 看门狗实际不存在);
- 一旦进入稳态保持区(如 实片 调试的静默保持区钉死 ita),无请求窗口可超源侧看门狗(规范 10s / 实测 14s)→ Hard Reset。
- **已实现修复**:mtk_pe5.c 独立 5s 保活定时器(ka_timer)+ set_ta_cap 去重 4s 时间兜底,详见代码。

## 7. 修复方案(按收益排序)

### 7.1 PE5 失败降流重试 + caps 刷新 + 风暴熔断(核心)

**mtk_pe5.c / mtk_pe5.h**:

```c
/* data 结构加字段 */
int ta_fail_cnt;    /* 连续 set_ta_cap 失败计数 */
int hardreset_cnt;  /* 本会话 hardreset 次数 */

/* 宏 */
#define PE50_TA_RETRY_STEP_MA   500   /* 失败降流步长 */
#define PE50_TA_RETRY_FLOOR_MA  1000  /* 降流下限 */
#define PE50_TA_FAIL_MAX        3     /* 连续失败上限, 超过才 hardreset */
#define PE50_HARDRESET_MAX      5     /* 会话 HR 熔断阈值 */
```

- **失败分支**(cc/cv 两处):先 `pe50_refresh_ta_caps(info)`(复用 `pe50_check_ta_ready` 的认证块,重新走 `pe50_hal_authenticate_ta` 更新 auth_data)→ 未超限则 `ita_setting -= 500` 下拍重试,`return 0` 不停机;成功清零 `ta_fail_cnt`;
- **熔断**:`pe50_stop` 中 hardreset_ta 时计数,超 5 次 `ta_ready=false` + `stop_algo=1`,本会话退到普充;`pe50_algo_data_partial_reset` 清两个计数。

### 7.2 aw_request_apdo 越界钳位重发 + 修日志

**platform_helpers.c:738**:apdo_num=0 时二次扫描找电压可覆盖的 APDO,电流钳到其 `MaxCurrent×50` 后照发;真无可覆盖时日志改为 `request XXXmV XXXmA out of all APDO range`。

### 7.3 验证与配套

1. **换正规 11V/3A PPS 头交叉复测**:确认 9.4V/28W 踢出与静默降额是否为该测试头个体缺陷;
2. 保留已实现的 5s PPS 保活兜底;
3. 长期:pd_authentication 增加定期/事件触发刷新机制(与 7.1 的失败刷新互补)。

## 8. 一句话总揽

> **测试头虚标(广播 3A 实撑 ~28W)是导火索;它按规范合法退出并降额重播 2A caps,但 PE5 拿着 attach 时的 3A 旧地图继续越界请求,被 aw35615 本地拒绝后以"fail 即 hardreset"的方式把单次退出放大成 5 小时 3000+ 次的风暴;误导日志与感知渠道缺失掩盖了全貌;14s 保活猜想本案无罪。修复重心:让 PE5 学会跟着头的新 caps 走(失败刷新+降流重试+熔断)。**
