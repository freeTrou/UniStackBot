# robot_control接口评审稿 v0.1

> 历史评审/修复记录：用于追溯，不作为当前开工或审批门槛。现行规范见[接口目录](../../interfaces/README.md)，任务见[并行执行单](../../plans/d3_two_terminal_parallel_plan.md)。

日期：2026-11-04。状态：**具体字段/布局供D0审核，未生成接口代码**。总体分层及责任已收口，见[架构定档基线v1.0](../../design/robot_control_architecture_baseline_v1.0.md)；后续以[执行计划](../plans/robot_control_execution_plan_v1.0.md)为准，不按本稿历史待审状态重新选择总体架构。

本文是本轮接口审核入口。外部兼容、单一算法接入、仓库定位和测试顺序是用户已确定的约束；内部名字、字段及方法签名是待审核设计。实现、代码迁移、部署和运动测试继续暂停。

“必须”表示审核/验收要求；标为“草案”的内容可以在审核中修改。第13节列明尚未收口的问题，不能把本文版本号解释成架构已冻结。

最新逐项意见见[R-01～R-12收口评审](architecture_review_r01_r12_2026-11-04.md)。该文修正本稿的future恢复路径等条款，并给出建议默认值；仍待用户确认及具体契约/schema收口，不构成实施批准。

## 1. 范围与已有基线

覆盖五个问题：SDK如何接控制栈；控制器/算法的统一边界；新轮式双臂机型如何最小改动接入；如何只启用部分部位；总线/协议/状态机与设备/关节如何配置绑定。

| 仓库 | 已确定上游 | 当前固定源码SHA |
|---|---|---|
| mos_sdk | SDK_V2 | c54fc1190d31de12efd4d692eb1068e4b8283b63 |
| mos_hal2.0 | release/1.0 | 1ed512abbd8215051b552aa8d1269541038989f7 |
| arm_controller | zcl/plan-status-feedback | a24622848f325c426c30ed1c99db2a9129f4515d |
| gripper_controller | main | 8f336cde4da12f64f106acd790b4ce70fc2b1b15 |
| chassis_controller | feature/liyang | f4c29ed3555b785b594fbf7218635d31696c227c |

需要改造时从正确上游基点建立/迁移各仓unistackbot测试分支。原仓、旧工作树及补丁保留；本次未迁移。实际业务使用的依赖、安装ABI和remote_hal配套版本尚需核实，不能用源码SHA冒充实机产物。

## 2. 仓库、运行域与唯一拥有者

```mermaid
flowchart TD
  B[原C++ / Python / ROS业务与VR] --> S[原mos_sdk公共面\n原绑定、teleop、监控]
  S <-->|原生ROS 2 Topic / Service / Action| N
  subgraph RC[robot_control：基于当前ros2_control实现]
    CM[ControllerManager\n资源与生命周期]
    N[控制器非实时ROS入口]
    W[统一ControlAlgorithm插件执行上下文]
    RT[控制器实时update]
    HW[RobotSystem / 总线 / 协议 / 状态机]
    CM --> N
    N <-->|请求与受理结果| W
    W -->|完整有效参考| RT
    RT --> HW
    HW -->|完整有效观测| W
  end
  W <-->|进程内适配| A[原维护算法库 / 新算法库]
  HW <--> R[机器人 / 模拟后端]
```

- **OWN-01**：robot_control就是当前ros2_control控制栈所属控制仓，不是上方另建的转发进程。包归属与搬移方式另列实施清单，当前不复制第二套实现。
- **OWN-02**：SDK可继续作为库嵌入原应用；原ROS接口程序也是原入口。无需强制新增所有业务必经的SDK守护进程。
- **OWN-03**：物理连接只有一个运行拥有者；SDK不再创建另一份原HAL。当前运行路线仍为自写UDP，原HAL/release继续作参考和独立对拍。
- **OWN-04**：相同command资源同时只有一个控制器实例拥有。规划、实测到位、驱动状态各有来源，SDK不得再实现另一套算法状态机。
- **OWN-05**：原仓全部保留；未启用模块不必加载私有运动控制代码。旧teleop_app/controller不进入当前产品运行链。

## 3. 外部接口：完整保留，不转嫁改造给业务

**EXT-01**：原业务代码、脚本、调用方式及已约定行为无需修改。保留ROS名称、消息包身份、字段/数组、QoS、坐标/单位；保留公共C++/Python类型、方法、重载、默认值、返回及结果语义；保留监控/TF、安装、配置和启动约定。

精确源码附录：[外部接口基线](../../interfaces/mos_sdk_external_baseline_c54fc11.md)；机器可核对清单：[基线JSON](../../interfaces/mos_sdk_external_baseline_c54fc11.json)。

| 外部面 | 冻结内容 | 内部适配位置 |
|---|---|---|
| 原ROS | 13命令订阅、9服务、3Action及全部状态发布；mos_sdk_msgs的7msg/9srv/3action | 原MosRosInterface继续提供，内部经SDK转控制器 |
| C++ | 已安装4个公共头、MosController及公开类型/别名、库/符号/构建入口 | MosController::Impl中的私有ROS客户端与状态缓存 |
| Python | 原模块mos_sdk、13个绑定类/枚举及其真实导出、构造/重载/属性/转换 | 原pybind继续调用同一C++实现 |
| 监控 | 15个显式ROSViz发布者、desired_robot/与real_robot/、原TF和状态来源 | 原ROSViz与兼容状态转换 |
| 其他模块 | 原teleop/remote_hal、诊断策略、感知/视频/数采等已有业务入口 | 保持原维护边界，必要适配在内部 |
| 部署 | 原SDK可执行入口、导入位置、配置/MOS_TYPE等 | 控制后端部署及默认地址由我们提供 |

- **EXT-02**：内部规划使用Action，原规划Topic仍接受原消息；不要求业务改为ActionClient。
- **EXT-03**：不以字段相同的unistackbot_interface类型替代外部mos_sdk_msgs；内部通用类型单独转换。
- **EXT-04**：原C++ bool受理、PlanReceipt/future、取消/被替代、参考结束和真实到位语义分别保留。原PythonPlanReceipt当前导出sequence，实际字段与重载以绑定原文为准，不能凭C++推测Python接口。
- **EXT-05**：私有客户端负责ROS上下文、线程、命名映射和通信异常处理；业务不新增init/spin或填写内部控制器地址。enableRosPublisher(false)不关闭内部必需通信。
- **EXT-06**：原已编译业务的ABI单独验证；公共结构布局、类型身份、符号及依赖不能因“SDK变薄”任意改动。源码/示例能重编不等于旧二进制兼容。
- **EXT-07**：原Topic回调保持异步转交；同步受理等待不能阻塞处理自身应答的执行器或饿死停止通道。

详细行为约束与其他模块列表见[外部兼容约束](../../interfaces/mos_sdk_external_compatibility_contract.md)。附录是源码基线，不是兼容测试已通过。

## 4. SDK与控制器的内部ROS接口（草案）

### 4.1 命名与传输

内部根由部署解析，形式为`<control_ns>/<controller_instance>`。示例`/robot_control/mos01/arms`仅用于审核；原业务使用的外部/sdk名称与既有CM地址不得被迫改变，实际默认命名见R-01。

| 相对接口 | ROS机制 | 语义与主要字段 |
|---|---|---|
| ~/capabilities | Service | 返回接口版本、后端代次、控制/观测绑定、有效profile、支持命令/输出与时限能力 |
| ~/open_session | Service | 请求client_instance/角色/资源；返回session_id、后端代次、能力及有效配置版本 |
| ~/claim_control | Service | 按允许集认领控制；只读连接不自动夺取控制权，旧SDK在内部完成必要认领 |
| ~/renew_session | Service | 只续约该会话；不证明VR输入、算法参考或硬件反馈仍有效 |
| ~/close_session | Service | 结束本会话拥有的运动/权限；返回受理和停止进度，不关闭其他只读客户端 |
| ~/command | Topic | 连续目标的最新值通道；不得当作规划可靠任务队列 |
| ~/submit_command | Service | 原C++ bool入口的短时受理确认，或模式/Stop/Resume等控制命令；与Topic进入同一submit处理器 |
| ~/command_receipt | Service | 按请求身份查询已有受理结果；用于应答丢失后的核对，不重新执行 |
| ~/execute_plan | Action | 长任务的Goal、受理、Feedback、Result、Cancel；包含命名目标与速度比例 |
| ~/state | Topic | 控制器、算法及实测状态的一致快照，带真实来源和有效性 |
| ~/events | Topic | 状态变化、拒绝、碰撞/停止/故障事件；不另建规划状态机，计划结果仍用Action原生机制 |
| ~/set_safety_policy / ~/get_safety_policy | Service | 统一有效策略与版本，映射原电机抑制面；精确规则字段见R-08 |

ControllerManager原生load/configure/switch等服务继续负责生命周期和资源。模式变化在同一插件内完成时，不为了区分Joint/Cartesian而必然切换控制器。

**ROS-01**：旧外部Topic、C++和Python入口可采用不同的原生通信包装，但在控制器内收敛到同一个任务/插件实例；这是多种原生通信实体，不是多套算法接入机制。

### 4.2 公共内部身份与时间字段

| 字段 | 草案类型/约定 | 用途 |
|---|---|---|
| schema_major / schema_minor | uint16 | 结构化契约版本；不兼容major拒绝 |
| backend_epoch | UUID | 控制后端本次启动代次，重启后旧命令无效 |
| session_id | UUID | 由后端授予，关联权限与续约 |
| request_id | UUID | 一次意图的幂等身份；Action关联原生GoalUUID |
| source_sequence | uint64 | 来源单调序号，非数值变化次数；按流/资源绑定明确作用域 |
| mode_epoch | uint64 | 模式、停止/恢复等命令屏障代次 |
| config_digest | string | 使用的拓扑/profile/算法配置版本 |
| generated_ns / clock_domain | int64/string | 真实生成时间及其时钟域，禁止默认为发布时刻 |
| valid_for_ns | uint64 | 命令或参考的有效期，不是续约所有其他状态 |

首个实现目标是同机lumos-dev组合；需明确主机单调时钟域。跨机部署不能直接比较各自steady时间，未有时间约定前不得默认为满足运动新鲜度要求。

### 4.3 命令/受理载荷

Command带上述身份及一种明确命令类型：JointServo、CartesianServo、LinearServo、BodyTwist、EndEffector、SetMode、Stop、Resume。规划Goal承载JointPlan/CartesianPlan；取消使用原生Action Cancel后映射插件Cancel命令。

目标按resource/joint/frame名字绑定；数值单位、数组顺序、必填项由能力及资源表约束。命令类型不对应的载荷不能混入有效请求。旧SDK的TCP、waypoint、比例/数组等产品语义保留一处转换权威，不能在SDK和插件重复转换。

Admission至少区分Queued、Accepted、Rejected：Queued仅代表排队，不能作为原bool=true。Accepted返回请求身份、实际模式/配置版本和任务关联；Rejected有结构化原因并保持原SDK对应的拒绝/清空receipt行为。

**ROS-02**：相同request_id及相同内容重试返回同一结果；相同ID不同内容拒绝。超时不代表确定未受理，由SDK内部查询/失联处置，不能让业务自己补一套重试协议。

### 4.4 规划Action与原回执

| Action部分 | 草案内容 |
|---|---|
| Goal | 身份、目标种类、命名joint/frame集合、目标、speed_rate及原语义所需选项 |
| 受理 | 必须与算法受理语义对齐；不把ROS Goal已收进来当原模块已接受 |
| Feedback | 当前任务身份、模块plan sequence、参考进度、停止/碰撞/跟踪状态、反馈年龄 |
| Result | 原模块终态、reference_finished、原错误码及独立实测到位信息 |
| Cancel | 关联正确Goal与当前所有权；Cancel被接受和制动完成分开 |

- **PLAN-01**：原外部Action GoalUUID、内部Action GoalUUID、模块sequence与原SDK uint64 sequence建立明确映射，字段与时点见R-03。共享future只存在SDK本地，由统一完成器根据原生结果回调或恢复查询核实的结果兑现一次；后端重启导致不可恢复时按原错误语义结束等待，不伪造成功。
- **PLAN-02**：kSuperseded不是成功；取消/被替代/关闭/控制错误不得合并成“到位”。reference_finished不等于target_reached或物理停稳。
- **PLAN-03**：结果缓存有上限和保留期，支持断线后原生结果查询；不能只保存最近一条计划的结果或无限积累promise。活动任务、防重账本与终态缓存分别管理；结果过期不等于模块Shutdown，不重执行原请求。具体错误映射见收口评审第6节。

## 5. 唯一算法插件接口（草案）

### 5.1 注册与宿主

**ALG-01**：最终主路径只有统一ControlAlgorithm插件基类和统一控制器执行壳。旧IkSolver/WholeBodySolver/ChassisSolver不保留为并行生产入口，也不在新适配器里再用旧基类加载器。

契约放现有算法契约包中独立导出；暂用基类名`unistackbot_algorithm::ControlAlgorithm`，不提前改包名。数学源码保持原维护仓。注册示意：

```cpp
PLUGINLIB_EXPORT_CLASS(mos_adapter::MosArmAlgorithm,
                      unistackbot_algorithm::ControlAlgorithm)
```

```xml
<library path="mos_algorithm_adapter">
  <class name="mos/MosArmAlgorithm"
         type="mos_adapter::MosArmAlgorithm"
         base_class_type="unistackbot_algorithm::ControlAlgorithm"/>
</library>
```

描述文件通过`pluginlib_export_plugin_description_file(unistackbot_algorithm ...)`导出。算法实现不包含控制器源码，不读ROS硬件接口、不自己连接驱动。注册和纯算法实现分文件。

### 5.2 五组C++方法

下面是供审核的语义签名，返回/视图类型尚未落头文件：

```cpp
class ControlAlgorithm
{
public:
    virtual ~ControlAlgorithm() = default;
    virtual ConfigureResult configure(const AlgorithmConfig & config) = 0;
    virtual ActivateResult activate(const ObservationView & initial) = 0;
    virtual Admission submit(const AlgorithmCommand & command,
                             const ObservationView & observation) = 0;
    virtual StepResult step(const CycleInput & input, CycleOutput & output) = 0;
    virtual DeactivateResult deactivate(const DeactivateRequest & request) = 0;
};
```

| 方法 | 合法上下文与必须承担的内容 |
|---|---|
| configure | 非实时；模型/资源/单位/节拍/配置校验、能力声明、预分配；不产生硬件运动 |
| activate | 非实时准备；有效实测锚定、原模块初始化与启动；默认零值不能代替观测 |
| submit | 单写者非实时执行器；受理目标、模式、规划和停止/取消/恢复；保留原模块状态机 |
| step | 同一非实时执行器；计算或读取原模块实际推进后的新参考、状态与事件 |
| deactivate | 非实时准备/收尾；约定停止阶段后结束模块、清理缓存，不留下可自动恢复的旧目标 |

**ALG-02**：插件接口统一，不要求插件内部无状态或无原生线程。框架一律使用上述调用路径；原线程由适配器私有管理，外部不得并发任意访问同一实例。

**ALG-03**：耗时configure/activate/deactivate、join、服务等待不能直接进入CM实时回调。非实时准备与实际资源激活/释放的衔接见R-06。

### 5.3 主要类型的字段语义

| 类型 | 必须覆盖的字段/内容 |
|---|---|
| AlgorithmConfig | 模型及hash、command资源绑定、observation资源绑定、接口/单位、dt/频率约定、私有资产路径、profile与契约版本 |
| AlgorithmCapabilities | 支持目标/模式、输入观测、输出接口、适用形态/维度、部分资源控制能力、必要节拍及停止能力 |
| ObservationView | 调用期只读、按固定绑定的字段数组，字段支持/有效掩码、原始诊断、实际采样/接收序号/时间/时钟域 |
| AlgorithmCommand | 同第4节的内部命令语义；插件不依赖MOS数组布局或ROS类型 |
| CycleInput | 最新有效观测、实际dt、配置/模式代次；不把无新数据等同于全零输入 |
| CycleOutput | 声明资源上的完整参考、结果身份/时间/有效期、使用的观测身份、算法状态与事件 |
| InterfaceReference | resource/interface绑定、值、单位/支持属性；覆盖position/velocity/effort等所需通道，不能静默丢弃前馈 |
| DeactivateRequest | 停用原因、停止阶段/任务身份及允许收尾期限；不隐含驱动断能 |

普通物理量用SI；原始离散设备量显式声明类型/单位，不能把手的0–255目标伪装成rad。特殊末端所需接口需在同一资源/参考体系中声明并校验，详见R-10，不能增加第二套算法入口。

视图只保证本次调用有效，插件保存数据需持有自己的快照；RT交接使用已配置容量的完整快照，禁止保留可能失效的ROS消息或接口对象指针。

### 5.4 step结果与新鲜度

| StepResult | 对output与执行的语义 |
|---|---|
| NewReference | 完整提交合法参考；reference_sequence真正推进，关联实际观测和生成时刻 |
| NoNewReference | 不修改output，不刷新原参考年龄；已有参考仅在原有效期内可用 |
| InputInvalid | 不修改output，返回结构化输入失效；宿主执行已确认的保持/停止策略 |
| Fault | 不修改output，报告算法/模块失败；宿主不可仅凭worker活着继续无限执行旧参考 |

**ALG-04**：工作线程心跳、调用step次数和原库新参考是三件事。缺真实序号/时间出口时由维护者补最小接口，适配器不能通过轮询制造新算法结果。

**ALG-05**：轨迹整形只有一个权威。原模块已有规划/制动则保留；执行层限制明显改变/拒绝参考时须反馈跟踪与执行状态，不能仍宣称按原轨迹完成。

**ALG-06**：原库异常由适配器转换为结构化配置/受理/周期失败，不越过插件边界或调用exit结束控制进程。不支持的形态、命令或资源明确拒绝，不自动换另一算法；失败不提交半份参考。

## 6. 生命周期、停止与权限

控制器ROS生命周期、算法运行状态、计划状态、驱动状态分开表达。算法运行状态建议为Ready、Running、Stopping、Holding、Fault；具体转换表审核R-06，不能把CM inactive当作制动已完成。

```mermaid
stateDiagram-v2
  [*] --> Ready: 配置与初始化完成
  Ready --> Running: 有效锚定与命令受理
  Running --> Stopping: 停止/取消/失联策略
  Stopping --> Holding: 参考制动完成
  Holding --> Running: 显式恢复、重新锚定与新命令
  Ready --> Fault: 配置后故障
  Running --> Fault: 模块或输入故障
  Stopping --> Fault: 无法完成约定停止
  Fault --> Ready: 原故障消失、恢复条件确认
```

- **LIFE-01**：Stop优先且锁存；普通命令、模式切换、任一节点enable不能顺带解除全局停止。
- **LIFE-02**：恢复推进mode_epoch，旧请求/目标/参考作废，重新取得有效状态与锚点。
- **LIFE-03**：软件软停、保持、断能与物理急停分别定义；重力负载不能统一按断能处理。
- **LIFE-04**：SDK/VR/算法/硬件反馈分别有失效处置；控制侧不依赖已退出SDK再发停止。
- **LIFE-05**：原始故障未消失不能仅凭error字段为0清锁存；复位与重新使能分开。
- **LIFE-06**：停止后普通业务授权与设备保护输出分别定义；合法制动/保持参考通过同一主站仲裁，不因普通权限撤销而一律丢弃，也不重新开放任意目标。Prepared与有效观测Anchored分开，CM active但未锚定时禁止运动；详见收口评审第6节。

## 7. 只使用部分部位：可配置插件装配

### 7.1 四种事实不能混淆

| 事实 | 拓扑/反馈 | 插件与命令权限 |
|---|---|---|
| 未安装 | 拓扑明确不存在，不生成虚假零反馈 | 不装配对应资源，原SDK接口保留并按原不可用语义拒绝 |
| 已安装但关闭控制 | 仍采集完整支持字段 | 不加载不需要的运动模块；外部不得改变目标 |
| 只读观测 | 提供算法/监控所需实际状态 | 可按显式需求加载只读观察能力，command资源为空，不额外获得运动权限 |
| 允许控制 | 仍采集完整状态 | 仅允许集内导出/认领command接口、激活相应控制实例 |

关闭控制与驱动idle策略分开：保持、制动/断能依据设备确认配置；保持力不代表允许外部目标。

### 7.2 装配流程与规则

拓扑→profile允许集→所需插件实例/观测依赖→能力校验→command资源导出与认领→最终主站门控。各层使用同一配置版本，不手工重复写不同允许集。

- **PART-01**：第一版profile启动加载、重启生效；不隐含在线修改硬件资源表。
- **PART-02**：只装配有实际控制或显式观测用途的实例；禁用部位的私有配置缺失不应阻断无依赖的手臂链。
- **PART-03**：算法所需腰/头等观测仍须存在、新鲜；缺失依赖应说明原因并拒绝相关控制，不伪造零位。
- **PART-04**：插件声明最小/原子command资源集合与是否支持所选子集。双臂耦合模块若无法锁定未授权右臂，单臂配置必须拒启或完成对应适配；不能只掐右臂输出却让算法按其将运动计算。
- **PART-05**：被禁用command资源不应被任意spawner或调试入口重新认领；SDK、Topic、模式切换、故障清除和恢复均不能绕过最终允许集。
- **PART-06**：未启用模块的外部SDK方法仍存在，按已约定语义明确不可用；teleop内部按能力跳过禁用输出，不因其主动调用禁用底盘而整体退出。
- **PART-07**：完整模块可有多个配置实例，但相同command资源只能由一个实例使用；观测可以被多个实例只读消费。

profile示意，不是已实现的参数文件：

```yaml
profile: arms_only
default_motion_enabled: false
groups:
  left_arm:  {motion_enabled: true}
  right_arm: {motion_enabled: true}
  lift:      {motion_enabled: false, idle_policy: model_default}
  base:      {motion_enabled: false, idle_policy: model_default}
  head:      {motion_enabled: false, idle_policy: model_default}
  grippers:  {motion_enabled: false, idle_policy: model_default}
observations: all_installed_supported_fields
```

model_default必须解析到已确认的设备策略，不是跳过安全配置的默认放行。

## 8. 总线、协议、状态机、设备与关节配置

### 8.1 物理绑定链

`关节/设备资源名 → 传动/单位绑定 → 设备节点 → 总线连接及地址 → 协议profile与节点状态机`。

业务按关节名使用接口，但总线、设备和关节并非始终一对一。机械耦合/多电机传动通过显式transmission适配声明，未实现的映射拒绝装配。

| 配置层 | 应配置的内容 | 不应承担的内容 |
|---|---|---|
| Bus/连接 | backend、串口/CAN接口/UDP端点、发送调度、接收预算与链路统计 | 不决定今天开放哪个部位，不按关节重复创建物理连接 |
| Protocol/profile | 帧族、地址/ID规则、编码解码、字段支持/单位域、模式及事务确认规则 | 不决定产品profile、不在纯codec内持有业务状态机 |
| Device/节点 | 在册地址、协议profile、状态机类型、设备参数、反馈能力 | 不把原始状态、在线和软件命令许可混成同一enable |
| State machine | 原始反馈→中立状态、使能/停止/复位守卫、故障锁存及确认事务 | 不自行改变profile，不从无证据的位制造状态 |
| Joint/transmission | 名字、类型、设备绑定、方向、减速/丝杆/零偏/单位换算及支持接口 | 不重复应用协议已经完成的换算 |
| Profile | 外部控制允许集、依赖与idle策略 | 不删已安装节点、不压缩物理槽位、不停止其反馈采集 |

### 8.2 必须成立的装配规则

- **BUS-01**：MOS整板帧由唯一主站收发，协议一次解码，再按槽位分发；不能每关节各建UDP socket或重复整帧解码来制造独立帧时间。
- **BUS-02**：串口/CAN等按各自地址规则调度，协议可使用总线默认值或合法设备profile覆盖；总线不被迫只有一种机械关节类型。
- **BUS-03**：查重与范围校验覆盖bus、设备地址、板槽、kind/接口、方向/数值、传动及关节绑定。已安装节点缺项拒启，不静默转kUnused；kUnused只表示明确空槽/保留槽。
- **BUS-04**：转换链必须注明输入/输出域（raw、motor-side或joint-side）和单位；TX/RX独立配置，不假定互逆，不将方向/减速比乘两次。MOS升降的偏置/系数不进入通用RobotSystem硬编码。
- **BUS-05**：设备不支持独立enable、温度或逐节点时间时，支持/有效性明确标注；不能用占位值宣称已实证。静止数值不变不等于离线，整板收到新帧也不自动证明所有子设备采样已更新。
- **BUS-06**：反馈来源、实际完整长度/截断、id及载荷对同一数据报验证；合格后整份提交。错误帧不污染旧快照，不刷新时间。
- **BUS-07**：模式/PCL等参数缺项、未确认或固件证据不足时不开放相应运动；确认粒度必须覆盖受控节点，不能凭任一槽匹配便放行全bus。
- **BUS-08**：故障影响由节点和观测/安全依赖决定；禁用节点仍可告警，影响碰撞所需观测时停止相关依赖，非相关告警不默认误停全部控制。
- **BUS-09**：最终帧执行允许集及停止/失鲜守卫。关闭底盘但开启升降时共享bus4不能整体设查询模式来代替节点门控；应配置已确认运行模式并独立限制轮端槽。

配置示意（profile名为设计逻辑名，尚非可运行文件）：

```yaml
buses:
  motor_board:
    backend: udp_board
    endpoint: ${deployment.board_endpoint}
    frame_protocol: mos_board
    protocol_config: ${assets.board_layout}

devices:
  left_shoulder_drive:
    bus: motor_board
    address: {channel: 0, slot: 0}
    protocol_profile: mos_arm_pcl
    state_machine: mos_arm
    device_config: ${assets.pcl_parameters}

joints:
  left_shoulder_pitch_joint:
    type: revolute
    device: left_shoulder_drive
    transmission: ${assets.left_shoulder_conversion}
    state_interfaces: [position, velocity, effort]
    command_interfaces: [position]
```

协议profile/state-machine选择须经后端工厂和能力校验；MOS板布局细节由具体后端解释，通用RobotSystem不解析其固定三条臂bus、PCL字或槽kind。原始诊断可走诊断面，不强塞进普通joint_states。

## 9. 新轮式双臂机器人接入与改动预算

**MODEL-01**：最小改动是可审核目标，不是任何新硬件都保证零代码。相同协议、输出能力和适用算法的新机器人，应通过模型、拓扑/标定、算法参数和profile接入，SDK及公共控制器不加机型分支。

| 新机型差异 | 预期改动 | 公共层验收 |
|---|---|---|
| 名字、尺寸、零位、方向、TCP或碰撞几何 | 机型资产/配置 | 无if(robot_type)；SDK私有配置按名映射 |
| 既有协议下节点数、地址、槽位、部位组合 | 拓扑/布局/能力绑定 | 总线/RobotSystem/控制器主逻辑不按机型改 |
| 已支持底盘类型、机械臂模型或算法参数 | 选择统一插件＋原私有配置 | 不改SDK或新增专用算法加载入口 |
| 新求解/规划能力 | 新ControlAlgorithm适配包及配置 | 仍走同一基类/宿主；超出契约的能力按版本扩展 |
| 新通信协议/新驱动状态语义 | 对应codec/主站适配或状态机插件 | 不在SDK、算法、控制器增加设备位码判断 |
| 新传动关系或特殊执行接口 | 局部transmission/设备适配 | 绑定与单位显式，不能暗改其他机型路径 |

**MODEL-02**：MOS原14轴数组是兼容边界，内部算法契约按实际命名资源。自由度、底盘能力等实质变化不能通过填零/截断伪装为旧机器人；新机型对原业务是否等价须按实际能力验证。

**MODEL-03**：架构验收要增加第二个机型配置/模型，覆盖不同关节名、部分部位缺席和至少一项拓扑/能力差异，检查公共代码diff与运行装配；当前不执行该测试，也不把硬件未到的StationPro记作实机通过。

## 10. 插件导入与兼容迁移

唯一流程：稳定契约依赖→独立算法/适配包→单一基类注册→配置algorithm_plugin及绑定→契约验收→机型profile启用。

数学核心与插件注册分开；契约头/可选FK工具分别导出，控制器不通过../相邻源码包含求解器实现。插件选择为启动配置，不默认第一版热替换。

迁移现有算法时，复用原库和现有线程/值通道/接口映射机制；内部新接口按明确版本统一构建，旧头/插件保留源码历史但不形成第二套生产加载路径。MOS公共SDK头与类型另外冻结，不跟随内部ABI改动。

原ChassisSolver在RT域运行，统一方案放非实时执行并由RT消费快照，性能需要重新验证。WB现有双目标/32轴缓存、输出仅q等限制必须明确消除或声明能力，不能把接口名称通用当成所有形态已支持。

## 11. 可追溯验收条目

| 评审/验收ID | 必须证明的内容 |
|---|---|
| AC-EXT | 原C++源码/已有二进制、Python、ROS客户端及原业务入口原样使用，消息身份/QoS/行为对齐 |
| AC-PLAN | 受理、拒绝、被替代、取消、结果/future、真实到位与重启身份不串任务 |
| AC-ALG | 一个插件入口承载现有完整臂模块和一个不同实现，无控制器按算法名分支 |
| AC-PART | 单臂/双臂/腰/底盘等profile，禁止穿透、依赖和耦合约束明确，关闭控制仍有完整反馈 |
| AC-BUS | 合法/非法配置、来源/长度/id/事务性、逐节点状态语义、TX/RX单位与完整映射 |
| AC-STALE | VR、SDK、算法、RX分别断流，心跳与有效参考不混，停止/恢复不重放旧目标 |
| AC-MODEL | 新机型差异符合第9节改动预算，公共控制器/SDK无需机型分支 |
| AC-DEPLOY | lumos-dev、源码/补丁/模型/配置/库路径可追溯，后台部署不要求业务增加内部调用 |

这些是后续验证要求，不是当前通过报告。现有R1–R11发现继续作为迁移输入，不能因新接口文档而自动关闭。

## 12. 后续测试顺序

按用户确定的**手臂→腰部→底盘→全身→全量测试**推进。每阶段使用明确profile；可先局部功能，再做已验证部位组合。全身是回归此前确认的整机功能，不凭空增加新联合算法目标；全量测试覆盖接口、故障、配置、性能和环境。

完整反馈和观测依赖贯穿各阶段；部分profile成绩不是全功能兼容发布。架构审核完成并形成新执行单前，不开始上述实现/测试。

## 13. 评审问题的收口与后续交付

原R-01～R-12的修正过程见[两轮评审](architecture_review_r01_r12_2026-11-04.md)。以下区分总体决定与尚未完成的实现/证据，不把“待实测”解释成重新选择架构。

| ID | 收口决定 | 后续交付/验证 |
|---|---|---|
| R-01 | 内部根默认空、CM私有默认/controller_manager，统一ROS通信 | D0明确解析规则；F0核对部署，多机隔离另验 |
| R-02 | 短Service确认实际受理，Topic点流同处理器，停止分段计时 | D0预算/字段，D5原生ROS压力和停止验收 |
| R-03 | Accepted后建模块映射；拒绝非Superseded；统一完成器、账本/缓存分离 | D0精确IDL/错误映射，D4～D5实现及断线恢复验收 |
| R-04 | 各来源频率、命令超时、反馈新鲜度及停止期限分字段 | D0参数表，F0设备值，D5性能实测，不混用旧数值 |
| R-05 | 独立纯契约、创建对象前核ABI、布局变化重编 | D0布局/清单，D1依赖导出，D3不兼容拒载 |
| R-06 | 非RT准备/锚定/退出，CM只做有界切换，Prepared和Anchored分开 | D0状态表，D2～D3修现役等待/线程创建/join及停用策略 |
| R-07 | 原业务二进制兼容仍为独立发布门槛 | F0取实际产物/依赖，D7验证；不阻架构定档 |
| R-08 | 按名资源求值，允许集扣除抑制，保留原归一化和域扩展 | D0策略版本/提交语义，D2/D4实现，D5故障验收 |
| R-09 | 插件声明原子组，MOS严格单臂拒启，腰/头有效观测保留 | D3维护者出口与双臂/臂腰验收，单臂能力不预先声明 |
| R-10 | 特殊离散输出纳入同一契约，原手接口不能靠丢弃完成兼容 | D0字段/能力，D4实现范围，D6对应固件实证 |
| R-11 | stationlite第二形态，协议fixture与实机证明分开 | D0样例边界，D5多形态，后续新轮式改动预算验证 |
| R-12 | 分仓配置/统一装配，后端私有校验，转换域和引用摘要明确 | D0 schema，D2双后端/完整反馈和缺项校验 |

总体定档不表示具体字段已批准或新链已通过。执行依赖见[新计划](../plans/robot_control_execution_plan_v1.0.md)，原外部基线不随内部便利修改。
