# ControlAlgorithm 契约布局 v1.1（D0-1，D0-R1 修订版）

> 文档整理说明（2026-11-05）：本文定义目标语义，不是全量开工清单。实际状态查[状态表](../plans/robot_control_execution_status.yaml)，本批步骤查[双终端执行单](../plans/d3_two_terminal_parallel_plan.md)。

2026-11-05多机型设计补充：[多自由度躯干](../design/torso_multidof_design.md)。通用torso按命名关节数组及模型绑定，支持单轴升降与3自由度折叠等形态；MOS kLinearServo绝对高度仅为兼容语义。独立或联合臂腰命令组由插件能力声明，不固定分组，不新增基类/loader或因本补充修改ABI布局。下文腰/头相关例子属于MOS，不代表所有机型。

日期：2026-11-04。修订级别：**D0-R2 收口勘误版**（含 [d0_r2 验收单](../history/plans/d0_r2_acceptance_and_d1_scope_2026-11-04.md) §2 勘误）。修订：D0-R1（首轮审核 [d0_review](../history/reviews/d0_review_2026-11-04.md) R01/R02/R03/R05/R07 关闭；修订对照见 [d0_r1_revision_notes](../history/reviews/d0_r1_revision_notes.md)）。状态：**当前算法实施规范；契约导出已落位，ABI正式冻结仍按D5推进**。

上游输入：[总体架构基线 v1.0](../design/robot_control_architecture_baseline_v1.0.md)、[接口语义稿](../history/reviews/robot_control_interface_spec_v0.1.md) §5、[收口评审](../history/reviews/architecture_review_r01_r12_2026-11-04.md)。

## 1. 文件与包归属

| 项 | 决定 |
|---|---|
| 契约头家 | `unistackbot_algorithm/control/`（契约头族独立导出 target `unistackbot_algorithm::contract`） |
| 契约 target 依赖 | **零依赖**，D1已落位独立导出；全功能algorithm包为兼容旧消费者保留FK依赖，纯契约消费不传递KDL/urdfdom |
| FK 工具 | 留 `urdf_fk` 独立 target；契约不传递 |
| 数学源码 | 原维护仓；适配包持有注册宏与原库链接 |

文件：`contract_version.hpp`（版本/指纹/公共词汇）、`types.hpp`（全部载荷）、`algorithm.hpp`（基类）、`capabilities.hpp`（能力与绑定）。

## 2. ABI 版本规则

1. `kAlgorithmAbiVersion`（uint32，初值 1）。**任何布局/虚表变化递增并全量重编插件；无"minor 追加字段"豁免**。
2. 首版同 lumos-dev 工具链，ABI 指纹全匹配（§6）。
3. RT 载荷（ObservationView/AlgorithmCommand/CycleInput/CycleOutput）固定布局平凡可复制；非 RT 配置对象允许 std 容器。
4. 所有定容数组越界 = 拒绝该载荷（`AdmissionReason::kInputInvalid`），不截断续用（§4.6）。

## 3. 基类与调用域

```cpp
namespace unistackbot_algorithm
{
class ControlAlgorithm
{
public:
	virtual ~ControlAlgorithm() = default;
	[[nodiscard]] virtual ConfigureResult configure(const AlgorithmConfig & config) = 0;
	[[nodiscard]] virtual ActivateResult activate(const ObservationView & initial) = 0;
	[[nodiscard]] virtual Admission submit(const AlgorithmCommand & command,
	                                       const ObservationView & observation) = 0;
	[[nodiscard]] virtual StepResult step(const CycleInput & input, CycleOutput & output) = 0;
	[[nodiscard]] virtual DeactivateResult deactivate(const DeactivateRequest & request) = 0;
};
}
```

**唯一执行线程（R07 修订）**：`configure/activate/submit/step/deactivate` 全部由宿主**同一个非 RT 执行线程**串行调用（生命周期请求排队进同一执行器；不存在"准备线程 + submit 执行器"两线程进同一插件）。插件内部线程由适配器私有管理。RT 环**零调用**插件，只读宿主发布的原子快照（含 anchored/state 旗标——由执行线程写，RT 读 relaxed/acquire）。

## 4. 类型布局

### 4.1 公共词汇（R02：四域分立）

```cpp
inline constexpr uint32_t kAlgorithmAbiVersion = 1;
inline constexpr std::size_t kMaxResourceName   = 48;
inline constexpr std::size_t kMaxResources      = 32;   // 命令资源 (kMaxJoints 先例)
inline constexpr std::size_t kMaxEndEffectors   = 4;    // 命名末端帧 (双臂=2, 通用上界)
inline constexpr std::size_t kMaxObsFields      = 128;
inline constexpr std::size_t kMaxInterfaceRefs  = 96;
inline constexpr std::size_t kMaxAtomicGroups   = 4;
inline constexpr std::size_t kMaxEvents         = 8;
inline constexpr std::size_t kMaxNameLen        = 256;  // 路径容量
using ResourceName = char[kMaxResourceName];

// 域A 调用状态 (方法成败, 无业务语义)
enum class Status : uint8_t
{ kOk=0, kRejected, kNotReady, kInvalid, kUnsupported, kTimeout, kFault };
// 域B 受理拒绝 (Admission.reason; 与 ROS API §6 逐值对齐)
enum class AdmissionReason : uint8_t
{ kNone=0, kWorkspace=11, kJointLimit=12, kSoftStop=13, kNotAuthorized=14,
  kIdConflict=15, kStaleEpoch=16, kUnsupportedCmd=17, kInputInvalid=18,
  kNotReady=19, kExpired=20, kCapacity=21 };
// 域C 算法运行态 (生命周期 §1/§6、ROS ControlState 逐值对齐)
enum class AlgorithmState : uint8_t
{ kReady=0, kRunning=1, kStopping=2, kHolding=3, kFault=4 };
// 域D 模块计划错误 (原 PlanStatus.error_code 0..5 原值, 不增不改)
enum class PlanError : uint8_t
{ kNone=0, kPlanner=1, kControl=2, kStopped=3, kSuperseded=4, kShutdown=5 };

struct Uuid   { uint8_t bytes[16]; };   // ROS: uint8[16]
struct Digest { uint8_t bytes[32]; };   // SHA-256 原字节
// 摘要表示 (全文档唯一): C++ = Digest(32B); ROS IDL = string 64 字符小写 hex;
// 转换唯一点=宿主序列化层; 禁止 uint64 截断。旧稿三处不一致已统一。

struct EventOut                    // 通告非账本 (权威在 state/receipt, ROS API §5)
{
	uint8_t  code;                 // E_* (ROS API §6)
	uint8_t  severity;             // 0 info/1 warn/2 error/3 safety
	uint64_t subject_seq;          // 关联计划 sequence 或参考序号; 无=0
	char     detail[64];
};

enum class CommandType : uint8_t   // R01: 12 值 (规划与取消穿过唯一 submit)
{ kJointServo=0, kCartesianServo, kLinearServo, kBodyTwist, kEndEffector, kSetMode,
  kStop, kResume, kJointPlan, kCartesianPlan, kCartesianPlanOffset, kCancelPlan };

enum class FieldKind : uint8_t { kPosition=0, kVelocity, kEffort, kDiscrete, kRaw };
enum class Unit : uint8_t
{ kRad=0, kRadPerS, kNm, kMetre, kMetrePerS, kNewton, kCount, kRawUnit };
// kNewton = 平移关节力 [N] (R03: 直线关节 effort 若为关节力用 N; 仅电机力矩可得时
// 该绑定 declared unsupported, 禁止 Nm 伪装 N)
```

### 4.2 绑定终表（R03 修订：配置期字段绑定）

```cpp
struct ObservationBinding        // configure 期定序; 运行期数组按下标一一对应
{
	ResourceName resource;       // 关节/设备组名 (如 body_joint / left_hand)
	FieldKind    kind;           // 该字段是什么
	Unit         unit;           // 该字段的单位 (rad/m/N/Nm/count)
	uint16_t     source_id;      // 装配期分配的观测来源索引 (总线段)
	bool         required_for_anchor;   // 首份有效锚定要求该字段 valid
	bool         optional;              // S 修订: optional+硬件不支持 → 绑定保留 supported=false
	                                    // (合法); 非 optional (必需) + 不支持 → configure 拒绝。
	                                    // 例: prismatic effort 无关节力换算 → optional 绑定。
};

struct EndEffectorBinding        // R01: 姿态目标按名绑定 (去左右硬编码)
{
	ResourceName frame;          // 末端帧名 (MOS: left_end_link/right_end_link)
	ResourceName reference_frame; // 姿态参考系 (缺省 base)
	uint16_t discrete_element_count; // S5: 离散组维度 (六通道手=6; 连续末端=0)——
	                                 // 输入目标数组按此维度校验, 非仅输出侧 element
};
```

宿主装配校验：**必需（optional=false）**绑定必须解析到观测来源实际字段且 `supported=true`，否则 configure 拒绝（`Status::kInvalid`）；**optional** 绑定解析不到 → 保留绑定并标 `supported=false`（合法，如 prismatic effort 无关节力换算）——运行期该字段 valid 恒 false，插件按能力声明绕过。

### 4.3 配置与能力（非 RT）

```cpp
struct AlgorithmConfig
{
	uint32_t abi_version;
	ResourceName command_resources[kMaxResources]; std::size_t command_resource_count;
	EndEffectorBinding end_effectors[kMaxEndEffectors]; std::size_t end_effector_count;
	ObservationBinding observation_bindings[kMaxObsFields]; std::size_t observation_binding_count;
	double dt_s;                          // 执行器节拍 (与 vendor 配置对齐, D2 校验)
	char model_path[kMaxNameLen];         // 模型/标定资产 (绝对路径)
	char private_config_path[kMaxNameLen];// 原维护仓私有配置 (原解析器消费)
	Digest config_digest;
};

struct ConfigureResult { Status code; char reason[128]; AlgorithmCapabilities capabilities; };

struct AtomicGroup { ResourceName resources[kMaxResources]; std::size_t count; bool splittable; };

struct AlgorithmCapabilities
{
	uint16_t semantic_version;
	bool supports[12];                    // CommandType 逐位 (R01)
	AtomicGroup atomic_groups[kMaxAtomicGroups]; std::size_t atomic_group_count;
	bool frozen_non_commanded_joints;     // MOS 双臂 = false (R-09)
	ResourceName observation_dependencies[kMaxObsFields]; std::size_t observation_dependency_count;
	double min_dt_s, max_dt_s;
	bool produces_reference_sequence;     // false = 无真实序号出口, 禁轮询制造 (ALG-04)
	uint32_t max_plan_horizon_steps;      // 计划类命令的能力上界 (0=不支持计划)
};
```

### 4.4 观测与命令（RT 载荷）

```cpp
struct ObservationField           // 下标 ↔ ObservationBinding 下标一一对应
{
	double   value;
	bool     supported;           // 与optional绑定声明一致；不支持不同于暂时失效
	bool     valid;               // 失鲜/未支持=false; 数值保留供诊断 (R2 契约)
	uint64_t stamp_ns;            // 该来源接收时刻 (单调)
	uint64_t sample_id;           // R03: 来源侧全宽样本身份 (总线层维护, 不回绕)
};

struct ObservationView
{
	uint16_t schema_minor;
	ObservationField fields[kMaxObsFields]; std::size_t field_count;
	uint64_t snapshot_id;         // R03: 宿主每次装配分配的单调观测快照号
	uint16_t freshest_source_id; uint64_t freshest_sample_id;  // 最幼样本指认
	int64_t  max_source_skew_ns;  // 本快照内跨源时间差上界 (装配约束值, 超=InputInvalid 素材)
	uint8_t  clock_domain_id;     // 装配期时钟域表索引 (同域才可比 stamp; 域表住宿主)
	Digest   config_digest;
	bool     anchor_valid;        // 执行线程写, RT 读原子快照 (§3)
};

struct InterfaceReference         // 输出: 资源 × 通道 × 元素 (R01: 离散可定位)
{
	uint16_t resource_index;      // command_resources 下标
	uint8_t  channel;             // 0 position / 1 velocity / 2 effort / 3 discrete_group
	uint16_t element;             // channel=3 时组内元素序 (六通道手=0..5); 其余 0
	double   value;               // 单位按绑定声明 (joint-side; 传动在硬件层)
	bool     feedforward;
};

struct EndEffectorTarget           // R01: 姿态目标按名 (替代固定 pose[14])
{
	uint16_t end_effector_index;  // end_effectors 绑定下标
	double   position[3];         // 参考系内 [m]
	double   quaternion[4];       // x,y,z,w
};

struct EndEffectorOffset           // S5: 相对目标 (CartesianPlanOffset 同义)
{
	uint16_t end_effector_index;
	double   xyz[3];              // 平移偏移 [m] (参考系见 tcp_frame)
	double   rpy[3];              // 旋转偏移 [rad]
};

struct AlgorithmCommand           // 与 ROS Command 同语义 (宿主翻译)
{
	CommandType type;
	Uuid request_id;  Uuid session_id;
	uint64_t source_sequence; uint64_t mode_epoch;
	int64_t generated_ns; uint8_t clock_domain_id;
	uint64_t valid_for_ns;         // R03: 0 = **拒绝** (kInputInvalid)——TTL 必须显式;
	                                // 点流默认 TTL 由宿主配置注入, 不隐式无限寿命
	ResourceName joint_targets[kMaxResources]; std::size_t joint_target_count;
	double values[kMaxResources]; std::size_t value_count;   // 与目标序对应
	EndEffectorTarget ee_targets[kMaxEndEffectors]; std::size_t ee_target_count;
	EndEffectorOffset ee_offsets[kMaxEndEffectors]; std::size_t ee_offset_count; // S5
	bool tcp_frame;                // S5: offsets 的参考系语义 (原 SDK 同名: true=TCP 系)
	                               // 转换唯一时点=适配器 (原 TCP×offset⁻¹ 与 RPY 后乘次序
	                               // 保留原实现; 宿主与执行层不转换)
	double linear[3];              // LinearServo: **绝对高度目标承接原 setBody(height)**:
	                               // values[0]=height [m] (绝对), linear 不用于 lift;
	                               // 速率语义走 speed_rate (原 setBody(height,speed_rate) 两参
	                               // → kLinearServo{values[0]=height, speed_rate}, 非纯速度
	double twist[6];               // BodyTwist: vx vy vz wx wy wz
	double speed_rate;             // 原 SDK 语义 (规划类)
	uint8_t mode;                  // SetMode
	double plan_duration_s;        // 计划类可选时长 (0=模块默认)
	Uuid cancel_target;            // kCancelPlan: 被取消计划的 request_id
};
```

### 4.5 受理、周期与停用

```cpp
enum class AdmissionKind : uint8_t { kQueued=0, kAccepted, kRejected };
struct Admission
{
	AdmissionKind kind;
	AdmissionReason reason;        // 域B (kRejected 时)
	uint64_t module_sequence;      // **仅计划类 Accepted 非 0**; 伺服/Stop/SetMode/Cancel
	                               // 恒 0 (R04: 模块计划序号≠命令受理编号; 命令身份=request_id)
	bool     clears_receipt;       // 原 SDK 拒绝清空 receipt 语义位
};

struct CycleInput
{
	ObservationView observation;
	double actual_dt_s;
	uint64_t mode_epoch;  Digest config_digest;
	uint64_t step_deadline_ns;     // 执行预算; 超时处置归宿主看门狗 (§7), 不依赖插件合作
	uint64_t stop_transaction_id;  // R05: 当前停止事务身份 (非 0=停止中; 见生命周期 §5)
};

struct CycleOutput
{
	InterfaceReference refs[kMaxInterfaceRefs]; std::size_t ref_count;
	uint64_t reference_sequence;         // NewReference 时推进; 停增≠制动完成 (R06 修订)
	uint64_t used_snapshot_id;           // R03: 本参考实际消费的观测快照
	uint64_t used_freshest_sample_id;    // 关联最幼样本 (多源指认)
	int64_t  generated_ns; uint64_t valid_for_ns;
	AlgorithmState state;                // 域C (旧稿误用 Status, R02 修订)
	// ── S2 输出信封: 主站按字段执行"旧 Normal 参考禁止、当前 Braking/Holding 允许" ──
	uint64_t stop_transaction_id_echo;   // 本输出所属停止事务 (0=非停止事务输出)
	uint64_t output_epoch;               // 生成时 mode_epoch (宿主拒绝旧代次 Normal 参考)
	OutputClass output_class;            // kNormal/kBraking/kHolding
	bool     brake_complete;             // 仅 stop_transaction_id_echo == 宿主当前事务时
	                                       // 采纳 (迟到旧事务完成不误判新停止, S2)
	PlanResultDelivery plan_results[kMaxPlanResultsPerCycle];
	std::size_t plan_result_count;       // S1: 满载=cap, 未交付项下拍重发
	EventOut events[kMaxEvents]; std::size_t event_count;
};

// ── S1: 计划终态端口 (可靠通道, 非事件) ──
// 独立于 NewReference: 交付结果不产生/不刷新参考 (旧参考 valid_for 不变);
// 宿主收单先入账 (账本=权威), 事件只通告; 满载 (count==cap) 时插件保留未交付项
// 下拍重发——宿主按 request_id 幂等去重, 重发安全; 被替代计划 (kSuperseded) 终态
// 同样必须交付, 不得因替代丢弃。
// 同步交付约束：step返回的plan_results由同一非RT执行线程直接入账，完成后才调用
// 下一次submit/step；不经RT最新值覆盖通道。受理计划前预留结果账本容量。
// 若采用保留已返回项直至确认的实现，须另有明确确认身份；不能自行假定RT消费即确认。
struct PlanResultDelivery
{
	bool     valid;              // 本条有效
	Uuid     request_id;         // 计划身份 (回执关联)
	uint64_t module_sequence;
	PlanError error_code;        // 原值 0..5 (含 kController=2, 原枚举名显式映射)
	uint8_t  reject_code;        // 原 0..3
	bool     finished;           // 执行终态 (裁决A: 过期→kController 时 finished=true)
	bool     reference_finished; // (同上: 过期时 false, 不伪造)
	bool     target_reached;     // 模块实测判定; 无实测能力恒 false (不伪造)
};
inline constexpr std::size_t kMaxPlanResultsPerCycle = 4;

// ── S2: 输出信封 (主站按字段门控) ──
enum class OutputClass : uint8_t { kNormal=0, kBraking=1, kHolding=2 };

enum class StepResult : uint8_t { kNewReference=0, kNoNewReference, kInputInvalid, kFault };

struct DeactivateRequest { char reason[64]; uint64_t phase_deadline_ns; bool allow_brake; };
struct DeactivateResult  { Status code; char detail[128]; bool threads_stopped;
                           bool brake_state_reported; };

struct ActivateResult { Status code; char reason[128];
                        bool module_initialized;   // 见 §8 激活时序 (R07 修订) };
```

### 4.6 容量与越界规则

| 载荷 | 越界处置 |
|---|---|
| joint_targets/ee_targets/refs/events 超容量 | submit→`kInputInvalid`；step 输出超容 = Fault（插件 bug，不截断续用） |
| events 满 | 事件可丢（通告非账本）；**终态先入账本后通知**（ROS API §5），future 不因事件丢失悬挂 |
| 名长超 kMaxResourceName | configure/装配期拒绝 |
| 幂等账本 | 住宿主（ROS API §5 有界窗口），不进插件 |

## 5. 单位与特殊通道

1. 逐绑定声明 Unit；直线关节 effort：transmission 可换算电机力矩→关节力 [N] 则 `kNewton` 且换算住 transmission；不可换算则该绑定 `supported=false`（不伪装）。
2. 离散通道：`channel=3 + element + kCount`；六通道手 = 同 resource_index 六条 element 0..5。0x12 帧族未实证前 EndEffector 离散目标按 `kUnsupportedCmd` 拒绝。

## 6. ABI 产物与检查时点

**产物**：sidecar `<lib>.abi.json` 与库同装。**时点（R 修订：最终安装产物）**：sidecar 的 `library_sha256` 在**安装阶段**对最终库字节计算（strip/RPATH 修正后；D1 以 install 后复核演示——构建期先写、安装期重算覆盖，防止正确插件装后被误拒）。

```json
{ "abi_version": 1, "contract_headers_sha256": "...", "arch": "x86_64",
  "compiler": "gcc 11.4.0", "stdlib": "libstdc++ ...", "key_flags": ["-std=c++17"],
  "library_sha256": "<最终安装库摘要>" }
```

检查时点（创建对象前）：`getClassLibraryPath()` 取路径 → 读 sidecar 逐项相等 + 库摘要一致 → 不符拒创建并打印双方指纹。

## 7. 停止门控独立路径（R05 修订）

- **门控不经 submit 处理器**：宿主在 ROS 入口校验后置**宿主自有原子屏障**（stop_latch + mode_epoch）；RT 输出级与主站每拍直接读该原子——即使 submit/step 执行线程阻塞，新目标与旧代次参考照样被门控。
- 插件侧：Stop 仍经唯一 `submit(kStop)` 交给模块执行其原生制动（唯一算法路径不变）；`CycleInput.stop_transaction_id` 关联停止事务，模块 `brake_complete` 按 P3 判据申报。
- 看门狗（宿主所有）：submit 处理器心跳超时 → 算法态 Fault + 执行器标记不合作 → 保护输出走主站既定策略（不经插件）。

## 8. 激活时序（R07 修订）

```text
T0 装载: ABI sidecar 核验 → 创建对象 → configure()  [宿主非 RT 执行线程]
T1 CM on_activate: 有界只读核验 configured_ok → 提交 Ready (未锚定)
T2 首份有效观测 (anchor 所需绑定全 valid, 由执行线程判定) → 执行线程调
   activate(ObservationView)——initial 必为有效观测 (a246228 setInitJoint 语义);
   返回 module_initialized=true → anchored=true
T3 anchored 且权限通过 → submit 受理进 Running
```

- activate失败仅NotReady/明确暂态允许重试；真实模块Fault按显式recover及幂等初始化规则处理，不自动复活旧目标。与生命周期契约第4节一致。
- prepared 概念并入 `configured_ok`（configure 成功即置）；不再有"configure 成功/activate 成功/prepared=true 三时点"歧义——**两旗标**：`configured_ok`（T0 后恒真直至 deactivate）与 `anchored`（T2 后真，Fault 恢复事务可重置）。

## 9. 待测/待定（不变）

PCL limit_vel 资产（F0）；腰/头观测公开出口（维护者）；另一臂实测位冻结（维护者+D3）；step deadline 数值（D5）；手 0x12 固件（F0/D6）。
