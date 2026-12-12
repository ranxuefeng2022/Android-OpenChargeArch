/* SPDX-License-Identifier: GPL-2.0
 *
 * Copyright (c) 2026 ranxuefeng2022
 *
 * hm_fchg_sm.h - 快充直充状态机决策核(宿主两端可编译)
 *
 * 定位: 从快充算法拆出的"可测核"——全部迁移/安全/闭环决策
 * 收在本头与 hm_fchg_sm.c, 一切硬件访问(psy 读写/votable/时钟)经
 * struct hm_fchg_io 注入。目标侧胶水(hm_fchg_psy.c)提供真实后端,
 * 宿主侧(tests/hm_fchg_sm_test.c)提供脚本化假后端: 喂测量序列 ->
 * 断言状态轨迹。迁移逻辑从此改一次、宿主先回归、再上机。
 *
 * 宿主安全约定(与 hm_math.h 同一模式, 见其头注):
 *   - 不 include 任何内核头; 契约域头(hm_chg_ctx/hm_cp)自带 shim;
 *   - min/max/clamp/时间比较自带内联, 不与内核宏撞定义;
 *   - 时间轴统一为毫秒(unsigned long), 比较用有符号差值, 对
 *     32 位回绕安全(与内核 time_before 同一技巧)。
 */
#ifndef __HM_FCHG_SM_H__
#define __HM_FCHG_SM_H__

#include "hm_chg_ctx.h"
#include "hm_cp.h"

/* hm_math.h(纯函数库)提供 hm_clamp/hm_round_* 等内联, 宿主两端
 * 可编译; 在此 include 使 fchg_clamp 等包装能委托 */
#include "hm_math.h"

/* 宿主侧补内核缩写类型(types.h 的 u32 一类; 契约域头只带 stdint,
 * 本域用到哪个补哪个, 勿全家桶) */
#ifndef __KERNEL__
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
#endif

/* ---- 状态 enum 与名字表(同一处定义, 加状态两处同步) ---- */
enum hm_fchg_state {
	HM_FCHG_ST_IDLE = 0,	/* 空闲: 退避 + 重进决策 */
	HM_FCHG_ST_SUSPEND,	/* 挂起主充(输入 HIZ) */
	HM_FCHG_ST_FAST_REQ,	/* 请求目标档并进快充协议(PPS/UFCS/SCP/PE) */
	HM_FCHG_ST_PUMP_EN,	/* 写变比(驱动随写重配保护) -> 开泵
				   (含模式切换的重新开泵) */
	HM_FCHG_ST_CC,		/* 恒流(闭环跟随 ichg_req; 2:1/1:1 按 session_bypass) */
	HM_FCHG_ST_CV,		/* 恒压阶梯降流(两模式共用) */
	HM_FCHG_ST_EXIT_STOP,	/* 退出第一步: 停泵 + 等 VBUS 跌落 + 弹回 5V */
	HM_FCHG_ST_EXIT_RESUME,	/* 退出第二步: 解挂主充 */

	/* handler 返回值哨兵: 本轮不迁移, 不会写进 a->state */
	HM_FCHG_ST_KEEP = -1,
};

extern const char * const hm_fchg_state_name[HM_FCHG_ST_EXIT_RESUME + 1];

/* ---- io 注入面: 状态机需要的全部外界能力 ----
 * prop 用中性枚举(不带 HM_POWER_SUPPLY_PROP_ 前缀): 决策核不感知
 * psy 协议, 胶水侧负责映射——状态机因此可在宿主机编译运行。
 * id 不带方向: 方向由方法承担(fchg_io_rd/wr), 与 psy 属性"一个
 * ID + get/set 两口"同构——同一寄存器的读写共用一个 id, grep 一个
 * token 即得全部访问点(方向入名的旧方案同一寄存器两个名字, 已发
 * 生过 SLAVE_CHG_EN/SLAVE_EN 的命名漂移)。单向 prop 在另一方向的
 * 后端 switch 无 case, 误用回 -EINVAL */
enum fchg_io_prop {
	/* ---- 主泵 ---- */
	FCHG_IO_CP_FAULTS = 0,	/* 读: 泵故障位图(OR 锁存) */
	FCHG_IO_CP_VBAT_OVP_MV,/* 读: 泵 VBAT OVP 实配阈值 */
	FCHG_IO_CP_VOUT_MV,	/* 读: 泵输出脚 VOUT 实测(≈电池端子;
				 * 使能窗下界的手册基准) */
	FCHG_IO_CP_EFF_PCT,	/* 读: 泵 2:1 折算效率%(芯片特性,
				 * 随泵 DT 标定, 折算消费) */
	FCHG_IO_CP_MODE,	/* 读写: 泵变比(enum hm_cp_mode) */
	FCHG_IO_CP_VBUS_MV,	/* 读: 泵侧输入电压 */
	FCHG_IO_CP_IBUS_MA,	/* 读: 泵侧输入电流 */
	FCHG_IO_CP_SWITCHING,	/* 读: 泵在开关(真实在充) */
	FCHG_IO_CP_CHG_EN,	/* 读写: CHG_EN 命令位(保护动作会自清,
				 * 读侧即自清检测) */
	FCHG_IO_CP_REG_RST,	/* 写: 泵复位(清故障锁存) */
	FCHG_IO_CP_EXIT_FAST,	/* 写: 快充退场硬件初始化(停泵 + 变比/
				 * 输入侧阈值回 DT 2:1——驱动侧完成,
				 * 退场与拔线路径调用) */

	/* ---- 适配器(协议侧, 按会话协议路由) ---- */
	FCHG_IO_USB_VBUS_REQ_MV,/* 写: 快充请求电压(已按协议粒度落格) */
	FCHG_IO_USB_IBUS_REQ_MA,/* 写: 快充请求电流 */
	FCHG_IO_FAST_MODE,	/* 写: 快充模式命令, 值=意图开关:
					 *   1 = 进快充会话(此刻按适配器时序发进栈序列)
					 *   0 = 退回经典 5V 档(退场用)
					 * 与 SESSION_PROTO 分工: 那是路由键(发给谁),
					 * 这是模式命令(何时进/退)。协议值由胶水翻译成
					 * 适配器 psy 的 PROTOCOL_SELECT(会话协议/5V) */
	FCHG_IO_SESSION_PROTO,	/* 写: 会话协议告知(值=enum fchg_io_proto)。
					 * 胶水据此把后续请求路由到对应协议适配器
					 * 的 psy——必须在请求对之前下发 */

	/* ---- 双泵扩展(单泵板: PUMPS_AVAIL 读 1, 从泵各 prop 永不使用) ---- */
	FCHG_IO_CP_PUMPS_AVAIL,	/* 读: 板级泵数(1=单泵, 2=双泵) */
	FCHG_IO_CP_SLAVE_SWITCHING,	/* 读: 从泵在开关(起振确认用) */
	FCHG_IO_CP_SLAVE_EN,	/* 读写: 从泵使能(CHG_EN 命令位, 读侧
					 * 即保护自清检测) */
	FCHG_IO_CP_SLAVE_FAULTS,	/* 读: 从泵故障位图(降级通道) */
	FCHG_IO_CP_SLAVE_IBUS_MA,	/* 读: 从泵输入电流(失衡检测,
						 * 芯片不暴露则读 0=检测自动关闭) */
	FCHG_IO_PROP_NR,
};

/* 协议选择的中性值(与 hm_psy_props.h 的 enum hm_chg_proto 同值,
 * 决策核只用这两个, 完整枚举归胶水/psy 契约) */
enum fchg_io_proto {
	FCHG_PROTO_5V = 0,
	FCHG_PROTO_PPS = 2,
	FCHG_PROTO_PE = 3,
	FCHG_PROTO_UFCS = 4,
	FCHG_PROTO_SCP = 5,
	FCHG_PROTO_NR,
};

/* 协议能力(协议固有量, 与适配器合同无关):
 *   粒度——请求值必须落在的步进网格;
 *   喂狗——协议要求的周期性重发(0 = 无要求)。
 * 电压窗口/电流上限不在此: 那是泵与电池的物理边界(cfg),
 * 协议侧窗口由适配器钳(超出会被 rc 拒, 核走重试) */
struct fchg_proto_caps {
	int	vbus_step_mv;
	int	ibus_step_ma;
	u32	keepalive_ms;
};
extern const struct fchg_proto_caps fchg_proto_caps_tbl[FCHG_PROTO_NR];
extern const char * const fchg_proto_name[FCHG_PROTO_NR];


/* 快充源 PDO(单条调压档): 列表元素与选档结果共用同一类型——
 * 选档 = 列表元素的整体拷贝。请求窗/电流上限的前置钳位输入:
 * 出界请求在协议层被拒的反应式收敛(apply_fail 预算)换为发出前
 * 钳死。max_ma<=0 或 min>=max 视为不可用 */
#define FCHG_SRC_PDO_MAX	4	/* PPS 常见 1~2 条 APDO + 余量 */

struct fchg_src_pdo {
	int	min_mv;		/* 调压下限(低于被拒) */
	int	max_mv;		/* 调压上限(高于被拒) */
	int	max_ma;		/* 电流能力(APDO 上限) */
};

struct fchg_src_caps {
	int	nr;			/* 有效条数, <=0 = 未知 */
	struct fchg_src_pdo	pdo[FCHG_SRC_PDO_MAX];
};

struct hm_fchg_io {
	void *	priv;
	/* 单调毫秒时钟: 目标侧 jiffies_to_miffies(jiffies);
	 * 宿主侧假时钟由测试推进(退避/超时/喂狗全靠它) */
	unsigned long (*now_ms)(void *priv);
	/* 依赖就绪: usb/cp psy 已解析 + chg_suspend votable 存在 */
	bool (*ready)(void *priv);
	int (*rd)(void *priv, int prop, int *val);
	int (*wr)(void *priv, int prop, int val);
	/* 主充挂起仲裁(hm-charger votable), rc 同 psy 写 */
	int (*vote_suspend)(void *priv, bool en);
	/* ichg votable 生效值(mA), <=0 = 无有效限流 */
	int (*effective_ichg)(void *priv);
	/* 快充源(适配器)PDO 列表: 全部可用调压档(PPS APDO/UFCS 组)。
	 * 失败/空表 = 未知, 核退回 DT 静态窗(兼容未实现按需上报的
	 * 协议适配器) */
	int (*src_pdo_get)(void *priv, struct fchg_src_caps *out);
};


/* ---- 配置(DT, 纯数据) ----
 * 全部是策略/闭环模型参数, 无一字落泵寄存器: 泵硬件标定(保护
 * 阈值/变比档/效率)随泵节点 DT(sc8548d), 本侧只留"怎么充"的
 * 决策量; 泵特性读回(VBAT_OVP/效率)归 algo 运行时字段, 不在此 */
struct hm_fchg_cfg {
	int	ichg_max_ma;	/* 电池侧快充电流上限 */
	int	ibus_max_ma;	/* IBUS 请求上限(APDO 留边) */
	int	vbus_min_mv;
	int	vbus_max_mv;
	int	cv_step_ma;	/* CV 阶梯降流步长 */
	int	cable_mohm;	/* 线缆+接口输入侧阻抗(mΩ) */
	int	tbat_min_dc;	/* 0.1°C */
	int	tbat_max_dc;
	int	tboard_max_dc;
	/* 双泵从泵管理(单泵板不消费): 迟滞双阈值, add > shed + 余量 */
	int	pump_add_ibus_ma;	/* 实测 IBUS 达到 → 开从泵 */
	int	pump_shed_ibus_ma;	/* 实测 IBUS 低于 → 关从泵 */
	int	pump_imbal_ibus_ma;	/* 主从输入电流差超过 → 失衡 abort */
	/* 1:1 直通(bypass)充电: 迟滞双向切换——电流目标(限流/阶梯
	 * 降流)低于 enter 切 1:1(2:1 泵小电流段开关损耗占比高, 直通
	 * 更省更凉), 高于 return 切回 2:1(直通路径电流能力有限),
	 * [enter, return] 为保持带防模式振荡 */
	int	bypass_enter_ma;	/* 电流目标 < 此值 → 切 1:1;
						 * 0 = 关闭直通(宿主单测缺省
						 * 即 0: 既有用例的限流脚本
						 * 不受新路径影响) */
	int	bypass_return_ma;	/* 电流目标 > 此值 → 切回 2:1
						 * (须 > enter + 迟滞带宽) */
	int	bypass_ichg_max_ma;	/* 1:1 会话电流封顶(直通路径
						 * 电流能力/热设计上限) */
	int	bypass_vbus_min_mv;	/* 1:1 请求电压窗下限(约电芯水平) */
	int	bypass_vbus_max_mv;	/* 1:1 请求电压窗上限 */
	int	bypass_pump_add_ibus_ma;	/* bypass 会话加泵门(实测 IBUS 达到);
						 * 0 = bypass 不做泵管理(始终单泵) */
	int	bypass_pump_shed_ibus_ma;	/* bypass 会话减泵门(实测 IBUS 低于) */
};

/* ---- 一拍测量快照(只在 tick 内使用) ----
 * 输入侧 vbus/ibus 是合并口径(ctx 优先, 泵 ADC 兜底, 双泵聚合),
 * 不属于任一泵实例故无前缀; 主/从泵各自的字段带 master_/slave_ */
struct hm_fchg_meas {
	int	vbus_mv;
	int	ibus_ma;
	int	vbat_mv;
	int	ibat_ma;
	int	tbat_dc;
	int	tboard_dc;

	bool	master_switching;
	u32	master_faults;
	bool	master_cp_en;	/* CHARGING_ENABLED 命令位: 硬件保护动作会自清, 自清后不会自恢复 */

	bool	slave_switching;	/* 从泵在开关(双泵板, 单泵板恒 false) */
	u32	slave_faults;	/* 从泵故障位图(独立通道: 从泵故障走降级不走 abort) */
	bool	slave_cp_en;	/* 从泵 CHG_EN 硬件命令位——与 a->slave_on
				 * (软件请求)对比即检测"使能被保护自清/写丢" */
	int	slave_ibus_ma;	/* 从泵输入电流(读 0 = 芯片不暴露, 失衡检测跳过) */
};

/* ---- 状态机本体(胶水持有, 测试直接栈上构造) ----
 * 字段前缀约定: master_ = 主泵芯片实例的状态(故障基线/热锁存/
 * 特性读回, 均从主泵 psy 读得, 概念上与 slave_ 家族对称);
 * slave_ = 从泵可选子系统(单泵板整体不参与, fchg_slave_* 函数
 * 属地); 无前缀 = 会话/协议/闭环主路径(状态机推进/请求值/去抖
 * 计数, 与泵实例无关, 单泵板双泵板语义相同) */
struct hm_fchg_algo {
	const struct hm_fchg_io	*io;	/* 注入面, probe 后终身有效 */
	const struct hm_chg_ctx	*ctx;	/* 引擎每拍 SET 时更新 */
	bool			enable;
	struct hm_fchg_cfg	cfg;

	enum hm_fchg_state	state;
	int			proto;		/* 本会话快充协议(会话期锁定, precheck 从 proto_req 绑定) */
	int			proto_req;	/* 引擎选定的协议(每拍随载荷更新);
					 * 会话中变更 = 切换协议指令, 触发有序退场 */
	struct fchg_proto_caps	caps;		/* 本会话协议能力(precheck 从表载入) */
	struct fchg_src_pdo	src;		/* 本会话源能力(precheck 从适配器
						 * 读, 全 0 = 未知退 DT 窗) */
	bool			done_latch;	/* 本轮已正常截止 */
	int			fail_count;	/* 连续失败次数(开泵成功即清);
					 * >= FCHG_FAIL_MAX 即锁定(派生, 不另设字段) */
	unsigned long		retry_until;	/* 失败退避截止(毫秒轴) */
	/* 状态私有运行时字段命名约定:
	 *   _hits = 连续拍计数(去抖, 达阈值触发动作)
	 *   _retry = 动作重试次数(失败递增, 上限后放弃)
	 *   _until = 等待截止时刻(ms 轴)  _sent = 已下发值缓存(去抖)
	 * 多状态复用(cp_off_hits/slave_shed_hits 等)表示归属 CC/CV 公共的
	 * "充电活跃段"子活动, 两 case 各列一次, 边界多清一次是安全方向 */
	int			fast_enter_retry;	/* 快充协议进栈重试计数 */
	int			pump_start_retry;	/* 开泵电压窗口重试计数 */
	int			cp_off_hits;	/* CP_SWITCHING=0 连续拍数(去抖) */
	unsigned long		exit_until;	/* 退出等待截止: VBUS 跌落/端子回落两段
						 * 各武装一次; VBUS 段超时可续期一次
						 * (见 exit_extended) */
	bool			exit_5v_sent;	/* 本轮退出已成功下发 5V 请求 */
	bool			exit_extended;	/* 退出等待已续期一次(停振确认: 超时
						 * 强放时泵仍在开关则 +10s, 只续一次,
						 * 见 st_exit_stop 的超时分支) */

	/* 本轮请求值 */
	int			ichg_req_ma;	/* 电池侧请求电流(每拍跟随限流) */
	int			isys_trim_ma;	/* 慢速外环: 系统负载修偏(电池侧
						 * mA, CC 内重滤波 EMA, 会话边界
						 * 清零; 折算基数 = ichg_req +
						 * 此值, 把被系统偷走的电流
						 * 补回让 IBAT 收敛到限流) */
	int			ibus_req_ma;	/* 适配器侧请求电流 */
	int			vbus_req_mv;	/* CC 积分目标 / PPS 首笔请求 */
	int			vbus_sent_mv;	/* 已写进 PPS 的 VBUS(去抖用) */
	int			ibus_sent_ma;	/* 已写进 PPS 的 IBUS */

	u32			master_faults_base;	/* 主泵进泵前故障基线 */
	u32			slave_faults_base;	/* 从泵故障基线(precheck) */
	int			apply_fail_hits;	/* CC/CV 请求下发连续失败计数 */
	bool			master_pump_thermal;	/* 主泵 TSHUT 置位(abort 走冷却退避) */
	int			master_vbat_ovp_mv;	/* 泵电池侧 OVP 实测阈值(前馈封顶用) */
	int			master_eff_pct;	/* 泵 2:1 折算效率%(precheck 从泵
						 * psy 读回, 读失败沿用上次值/
						 * 缺省 100) */

	/* 双泵从泵管理(pumps_avail<2 时全部不参与) */
	int			pumps_avail;	/* 板级泵数(precheck 读入) */
	bool			slave_on;	/* 从泵请求态(会话级) */
	bool			slave_active;	/* 从泵已确认在开关(请求在+实测开关,
					 * 从泵管理每拍维护)——单泵容量封顶的解除条件 */
	bool			slave_banned;	/* 从泵起振失败, 本会话禁再开 */
	int			slave_start_hits; /* 从泵请求后未起振连续拍数 */
	int			slave_shed_hits;	/* 低电流关泵去抖计数 */
	int			slave_imbal_hits;	/* 双泵失衡连续拍数(去抖) */
	unsigned long		slave_thermal_until;	/* 从泵热冷却截止(期间不加泵) */

	int			cv_ov_hits;	/* CV 连续吃不满拍数 */
	int			term_hits;	/* 连续满足截止电流拍数 */

	/* 1:1 直通(bypass)域: 会话模式 + 迟滞切换 */
	bool			session_bypass;	/* 本会话工作在 1:1(precheck 按
						 * 初始电流选定, CC/CV 迟滞
						 * 重评估可中途翻转到 PUMP_EN
						 * 重新开泵; 换算/前馈/请求窗
						 * 随它切换) */
	bool			flip_pending;	/* 模式切换在途: CC/CV 翻转时
						 * 置位, pump_started 消费
						 * (重取故障基线吸收停泵沿
						 * 事件) */
	unsigned long		last_req_jf;	/* 最近成功下发请求时刻(喂狗, 毫秒轴) */
};

/* ---- 对外 API ---- */
void hm_fchg_sm_init(struct hm_fchg_algo *a);	/* 清运行时字段到 IDLE */
void hm_fchg_sm_tick(struct hm_fchg_algo *a);	/* 引擎每拍驱动一次 */

/* ---- io 快捷内联: 调用点只写 (a, prop, val), priv 由包装统一携带 ----
 * 用 static inline 而非宏: 类型检查 + 可 grep(fchg_io_*)+ 可单步。
 * 36 处调用点若手写 a->io->rd(a->io->priv, ...) 两遍 priv,
 * io 签名一变就是 36 个坑 */
static inline int fchg_io_rd(struct hm_fchg_algo *a, int prop, int *val)
{
	return a->io->rd(a->io->priv, prop, val);
}
static inline int fchg_io_wr(struct hm_fchg_algo *a, int prop, int val)
{
	return a->io->wr(a->io->priv, prop, val);
}
static inline unsigned long fchg_io_now(struct hm_fchg_algo *a)
{
	return a->io->now_ms(a->io->priv);
}
static inline bool fchg_io_ready(struct hm_fchg_algo *a)
{
	return a->io->ready(a->io->priv);
}
static inline int fchg_io_vote_suspend(struct hm_fchg_algo *a, bool en)
{
	return a->io->vote_suspend(a->io->priv, en);
}
static inline int fchg_io_ichg(struct hm_fchg_algo *a)
{
	return a->io->effective_ichg(a->io->priv);
}

/* ---- 宿主安全内联(不与内核宏撞名, 见 hm_math.h 头注) ---- */
static inline int fchg_min(int a, int b) { return hm_min(a, b); }
static inline int fchg_max(int a, int b) { return hm_max(a, b); }
static inline int fchg_clamp(int v, int lo, int hi)
{
	return hm_clamp(v, lo, hi);
}

/* 有符号差值比较: 32 位轴上回绕安全(内核 time_before 同一技巧),
 * 64 位轴(宿主)恒正确 */
static inline bool fchg_time_after(unsigned long a, unsigned long b)
{
	return (long)(a - b) > 0;
}
static inline bool fchg_time_before(unsigned long a, unsigned long b)
{
	return (long)(a - b) < 0;
}

#endif /* __HM_FCHG_SM_H__ */
