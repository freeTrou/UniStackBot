# ControlAlgorithm 契约 v1.2：相近双臂的最小适配规范

更新：2026-11-05。用户明确新双臂与 MOS 实现差别较小，本轮采用小幅收敛方案。**§0 是给算法维护者的修改说明；保留既有五方法和载荷主体，唯一拟增公共字段是真实模式回读。** 原稿[原样存档](../history/2026-11-05_plan_cleanup/control_algorithm_contract_before_small_refinement.md)。本轮仅文档，未改契约头、运行代码或原算法；下列目标扩展尚未实现，不继承旧测试成绩。

> 文档整理说明（2026-11-05）：本文定义目标语义，不是全量开工清单。实际状态查[状态表](../plans/robot_control_execution_status.yaml)，本批步骤查[双终端执行单](../plans/d3_two_terminal_parallel_plan.md)。

2026-11-05多机型设计补充：[多自由度躯干](../design/torso_multidof_design.md)。通用torso按命名关节数组及模型绑定，支持单轴升降与3自由度折叠等形态；MOS kLinearServo绝对高度仅为兼容语义。独立或联合臂腰命令组由插件能力声明，不固定分组，不新增基类/loader或因本补充修改ABI布局。下文腰/头相关例子属于MOS，不代表所有机型。

日期：2026-11-04。修订级别：**D0-R2 收口勘误版**（含 [d0_r2 验收单](../history/plans/d0_r2_acceptance_and_d1_scope_2026-11-04.md) §2 勘误）。修订：D0-R1（首轮审核 [d0_review](../history/reviews/d0_review_2026-11-04.md) R01/R02/R03/R05/R07 关闭；修订对照见 [d0_r1_revision_notes](../history/reviews/d0_r1_revision_notes.md)）。状态：**既有契约已落位；本轮§0的小扩展为待实现目标，ABI冻结仍按D5推进**。

上游输入：[总体架构基线 v1.0](../design/robot_control_architecture_baseline_v1.0.md)、[接口语义稿](../history/reviews/robot_control_interface_spec_v0.1.md) §5、[收口评审](../history/reviews/architecture_review_r01_r12_2026-11-04.md)。

## 0. 给算法维护者的最小适配规范（本轮新增）

### 0.1 收敛范围与接口

两款双臂实现差别较小，优先复用同一控制内核、同一 `ArmControllerAdapter` 实现及同一宿主，通过各自模型和私有配置装配。是否能共用具体算法仍须以新臂模型验证，不把“接口通用”写成“算法已支持”。

保留 §3 的五个签名及已有 `AlgorithmConfig / ObservationView / AlgorithmCommand / CycleOutput` 结构，不重做 variant/vector 命令、不更换接口包、不新增 loader。`configure` 绑定机型资产；`activate` 以实测锚定；`submit` 实际受理；`step` 交付真实参考、结果和状态；`deactivate` 协调原线程退出。

| 输入/输出 | 用现有字段表达 | 算法侧责任 |
|---|---|---|
| 臂关节目标 | `joint_targets[] + values[]` | 按名对应，先校验数量/唯一性/有限值/约束，拒绝静默截断 |
| 末端目标 | `end_effectors[] / ee_targets[]` | 配置期绑定实际模型帧与参考系；不依赖左右载荷位置 |
| 躯干等外部观测 | `observation_bindings[] / fields[]` | 按名读取 q/dq、valid、stamp；不将外部关节当成新增臂命令 |
| 参考输出 | `refs[] + reference_sequence + generated_ns` | 来自真实生产点，同值可以是新帧，轮询不能刷新生产时间 |
| 计划与停止 | `plan_results[] / output_epoch / stop_transaction_id_echo` | 关联原生结果和真实生产上下文；保留既有停止屏障契约 |

公共载荷现有字段保留。会话/权限、防重、结果缓存与网络恢复由宿主管理；插件不为这些字段再建一套业务系统。每个实现只声明已支持能力，不要求臂、躯干、底盘都实现全部12类命令。模式、头部或新结构不支持时明确拒绝。

### 0.2 模式与拒绝的明确语义

`kSetMode` 使用已存在的 `command.mode`。手臂命令族约定 0=Idle、1=JointServo、2=CartesianServo、3=JointPlan、4=CartesianPlan，与原 MOS 语义对齐；这是手臂能力约定，不是所有算法必须实现的全局状态机。适配器显式映射到原库枚举，通用宿主不编写 MOS 分支。

- 显式 `kSetMode` 调原库真实切换并检查结果；目标提交检查当前模式，不再先隐式切模式。原 SDK 的模式调用继续原样转交，不返回空成功。
- 格式错、未知资源、未支持及错模式，在调用目标接口前拒绝。受理后发生的规划/执行失败，交付实际终态，不能改口为“从未受理”。
- 错模式统一 `kNotReady(19)`，detail带当前/期望模式与命令类型，不新增错误码。格式错仍为18、未支持为17、软停锁存运动/切模为13。模式由SDK的setControlMode、原模式服务/遥操作及调试调用方显式请求；宿主激活不自动选择运动模式。
- **规划目标被拒保留旧计划**；同模式新计划由原库处理替代并交付旧计划 Superseded，不重复切模式破坏该行为。
- 原 MOS **不可达笛卡尔伺服会停止继续执行旧目标**，这是基线行为。迁移时保留并在实际状态/诊断中反映；不强制回放旧目标。需要改变这一算法策略时单独说明对旧业务的影响。
- 模式设置与普通目标有不同副作用。先补齐以上调用映射，再删除由隐式切模式引出的 `ModeSnapshot / rollbackMode` 及“仅为回滚保存”的目标缓存；算法自身的在途目标保留。

不增加通用事务/回滚引擎。原库先完成无副作用校验与原锁域提交分离并验证，再在同一适配补丁中补kSetMode、改目标模式检查、删除隐式切模/回滚/补偿缓存，顺序不能反。停用、Stop、Resume、取消与状态查询不受运动目标模式限制，仍遵守各自合法状态。错模式用例不能替代同模式超限计划拒绝用例，后者必须实际覆盖原库校验。

### 0.3 唯一拟增的公共数据：真实模式回读

原 `getControlMode()` 需要真实状态，目前 `CycleOutput.state` 是运行态、`output_epoch` 是代次，两者都不能代替控制模式。在 `CycleOutput`、内部 `ControlState` 及 `SubmitCommand` 响应中贯通同语义两字段：

```cpp
bool control_mode_valid;  // 只有具备该能力且取得真实值时为 true
std::uint8_t control_mode; // 手臂模式按 §0.2 映射；无该能力时不能假报 Idle
```

算法 step 同步原模块真实模式；宿主只转发，SDK 按原枚举映射。kSetMode的受理应答须在同一worker采集真实模式快照后完成，保证原遥操作“设置后立即回读”的正常调用，不仅等待周期Topic。SDK接收实际响应及后续状态，不缓存请求值充数。其余公共载荷及原外部 SDK/消息布局不变。

**这两个字段会改变内部 C++ 类型定义和 ROS 类型，即使恰好落入填充空间、sizeof未变也不能混用新旧定义。** 仅此小扩展也须将内部 ABI 更新到新版本、重编受影响契约消费者/插件/消息，不声称 ABI=1 兼容。本文以下版本示例采用目标 ABI=2；当前生产代码仍为 ABI=1，未在本轮修改。若实现前已存在等价的真实模式字段，复用该字段并重新记录布局结论，不重复添加。

### 0.4 机型差异只在原仓资产与绑定中处理

算法维护者提交一份机型差异表：关节数/名称与模型索引、末端及肩/肘/腕帧、模型基座关系、限位/规划参数、碰撞资产、实际外部观测。两款同为双7轴且调用行为相同时，复用同一个实现，新增机型配置与模型即可；不为预想的不等长臂重写求解器。

现有源码仍有几处必须解除的“机型名字”耦合：

| 位置 | 当前事实 | 最小调整 |
|---|---|---|
| `src/arm_controller.cpp` | `kArmJointNames` 固定 MOS 14个名字 | 从同一模型/私有绑定取名序，统一初始化、FK及输出校验；已支持的14轴约束可保留 |
| `src/wbc_controller/wbc_solver.cpp` | 末端帧已可配，肩/肘/腕及camera/head帧仍有固定名字 | 复用现有 `wbc.cartesian_control_frame`；其他实际不同的角色帧配置化，必需计算帧缺项拒启，非必需相机/头能力不作为臂运行前置 |
| `adapters/robot_control/arm_controller_adapter.hpp` | `body_joint`、14轴、两末端约束 | 名字及外部依赖从模型/私有绑定读取；14轴限制属于当前实现能力，框架不写死，不在未支持时静默放宽 |
| `collision_constraints.*` | 外部腰观测固定 `body_joint` 单轴 | 按已配置外部关节集合更新，保留 MOS 原单轴入口作包装，不把三自由度压成一个高度 |

原仓可以在现有主 yaml 增加小段 `model_bindings` 存放**尚未配置化的**角色帧/外部关节名；不要重复存已有模型关节表、末端配置或让用户另填一套。若两款采用相同命名，相关代码不必为了改名而重构。参数仍由原仓维护，部署只引用选中的模型/参数组合。

### 0.5 给原 ArmController 的工程改造要求

框架公共接口仍是五方法。以下是原库内部接缝，可由算法维护者按现有类组织实现，不要求再建一套核心接口类：

1. **绑定出口**：复用 `getJointNames()` 和 `getCartesianControlFrames()`，使适配配置与实际计算名序同源，不靠第二次手写关节表。
2. **真实执行快照**：复用 `getControlResultStamped()`；补缺少的模式/停止状态一致读取。生产代次、停止归属若无法从现有数据证明，在原生产点补最小上下文元数据，不能在轮询时给旧帧重盖最新 epoch 或事务号。
3. **目标提交**：分离“无副作用校验”与“原锁域提交”，尤其 `setPlanningJoint` 在拒绝目标前不能先破坏在途规划状态。保留已确认的原保护行为及计划替代规则；算法求解与碰撞公式不重写。
4. **外部关节观测**：需要新机型多轴躯干时，提供一个按名集合更新的入口，例如下面签名。先完整校验再同版更新，缺必需观测拒绝，不部分写入或补零：

```cpp
struct ExternalJointState
{
    std::string joint;
    double position;
    double velocity;
};
bool setExternalJointState(const std::vector<ExternalJointState>& states);
```

`setWaistState(height, velocity)` 可保留为原 MOS 包装。初始化仍先喂齐必要外部观测，再初始化臂；停止期间继续同步观测。单位按真实关节型确定。

5. **停止/退出**：复用原制动与锁存；已停止后的 Stop 可确认参考停止，但不能冒充实测停稳。超时保留所有权，原线程退出与 join 不在 CM 实时回调里完成。不为本次改造重写线程调度系统。

三自由度折叠腰要额外核实：当前 `WbcSolver::setWaistState` 只转交碰撞模型，不能由此证明新躯干运动已正确影响 WBC 坐标系。维护者须用同一模型同步臂基座变换、目标参考系与碰撞几何/外部速度。腰独立控制的目标不要求重写成臂腰联合优化；若算法实际上需要联合控制，明确声明整组拥有权，框架不伪装支持独立组合。

### 0.6 交付清单与改动预算

- 原仓测试分支 `unistackbot` 交付：同一适配实现、必要原库接缝、MOS与新臂各自成套资产、构建/调用说明、实际测试记录；不复制整个仓或另建按机型区分的适配类。
- 框架侧只处理：现有接口的小扩展及映射、通用校验/状态转发、两份机型装配；不因新臂修改总线/协议或公共控制器的机型分支。
- 优先验证：MOS既有离线回归；模式真实设置/回读；按名乱序及坏输入；规划替代/取消；域内位姿；真实参考身份；停止及失效恢复；新机型模型/外部观测。新模型未提供时只列缺项，不用仿真fixture冒充新机型算法已通过。
- 本轮不做：命令载荷整体替换、全量 ABI压力、算法平台重建、所有关节数提前泛化、未要求的新控制策略或全机联合WBC。数组容量/有效性/停止边界仍要正确。

维护者判断规则：能用资产表达就改资产；同一求解逻辑能复用就补绑定；只有真实数学差异才修改/增加算法实现，并继续消费同一五方法契约。

### 0.7 已有能力、真实状态与本批承接

原ArmController是包含规划、WBC、碰撞、软停、参考生产及FK的控制内核。原库权威状态可由其API调用线程与内部执行线程在同步规则下共同推进，不称“所有变量只有执行线程一个写者”。适配器/宿主可以保存有来源的只读快照；设备反馈及整机权限不能改由臂库生成。

| 原能力/事实 | 本批承接 | 归属 |
|---|---|---|
| 伺服/规划/WBC/碰撞数学与原线程 | 保留原实现，目标与结果走唯一接口；内部复用不等于整链已验收 | A原库/适配 |
| 模式、原生软停、规划状态 | 从实际getter/快照取值，映射已有运行/停止/结果语义；模式按§0.3补齐 | A源端与宿主，B SDK投影 |
| 碰撞闩锁及部位 | 明确原getter到SDK已有collision_status的承接；不能只有上升沿文字事件就宣称完整可查询 | A/B在M1报告列出口与实际结果 |
| 参考q/dq/ddq/gravity | 当前新适配主要发q；对照原SDK读取dq/gravity与所选HAL的消费方式，逐通道记录。已有channel可表达所需输出，不另造算法入口 | A给源数据；B控制/硬件通道对账 |
| 真实反馈/valid/stamp、参考生产身份 | 来自既有硬件/算法源；清除宿主固定0序号、全true有效标志、0时间等占位，不把轮询时间当生成时间 | B硬件接缝，A宿主快照 |
| 指令FK/实测FK及相应有效性 | 明确现有FK工具/原出口及薄SDK的承接，保持坐标系、TCP和真实/参考区别；本批臂腰需要的口贯通 | A/B按已有接口复用 |
| 雅可比、相机/头等其他出口 | 保留原能力及维护说明；未进入首测配置的能力按后续里程碑接入，不塞进500Hz通用输出帧 | 原仓维护，M3/M4承接 |

release/1.0的PCL tar_vel为配置limit_vel，不能用参考dq替换；tar_tor会消费原JointCmd.torque，原SDK来源是gravity。当前只位置的新链不能据此宣称与原硬件控制等价：本批记录并修所选链必要通道，未承接项至少在M2实机前完成，不猜电控参数或擅自启用设备模式。状态字段缺失先列具体原接口映射和最小缺口，不建立新的通用遥测平台。


## 1. 文件与包归属

| 项 | 决定 |
|---|---|
| 契约头家 | `unistackbot_algorithm/control/`（契约头族独立导出 target `unistackbot_algorithm::contract`） |
| 契约 target 依赖 | **零依赖**，D1已落位独立导出；全功能algorithm包为兼容旧消费者保留FK依赖，纯契约消费不传递KDL/urdfdom |
| FK 工具 | 留 `urdf_fk` 独立 target；契约不传递 |
| 数学源码 | 原维护仓；适配包持有注册宏与原库链接 |

文件：`contract_version.hpp`（版本/指纹/公共词汇）、`types.hpp`（全部载荷）、`algorithm.hpp`（基类）、`capabilities.hpp`（能力与绑定）。

## 2. ABI 版本规则

1. `kAlgorithmAbiVersion`（uint32，现有实现=1；加入§0.3字段后的目标=2）。**任何布局/虚表变化递增并全量重编插件；无"minor 追加字段"豁免**。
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
inline constexpr uint32_t kAlgorithmAbiVersion = 2; // §0.3目标布局；现有头仍为1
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
{ kNone=0, kPlanner=1, kController=2, kStopped=3, kSuperseded=4, kShutdown=5 };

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
	bool     control_mode_valid;   // §0.3新增目标字段：真实模式有效性
	uint8_t  control_mode;         // §0.2手臂模式；不以epoch或上次请求代替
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
{ "abi_version": 2, "contract_headers_sha256": "...", "arch": "x86_64",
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
