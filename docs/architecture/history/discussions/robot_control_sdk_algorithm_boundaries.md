# SDK通信与统一算法插件契约草案

> 历史设计/探测快照：保留原文和证据；下文“当前、暂停、下一步、待修”只代表成文时状态，不作现行指令。当前入口见[架构文档导航](../../README.md)。

状态：架构讨论稿，未实现、未冻结。日期：2026-11-04。

**审核汇总入口**：本稿的接口讨论已整理进[接口评审稿 v0.1](../reviews/robot_control_interface_spec_v0.1.md)，附固定外部接口基线与待审核编号；后续接口决定在该处汇总，本稿保留解释背景。

**外部兼容已是硬条件**：用户要求原业务完全无需改动，完整保留ROS、C++/Python及其他外部模块接口。内部契约仍可设计，不能把变化转嫁给业务；以[外部兼容约束](../../interfaces/mos_sdk_external_compatibility_contract.md)为准。

用户要求：robot_control就是当前ros2_control控制实现所属仓；mos_sdk保持原接口并改薄；当前IkSolver/WholeBodySolver/ChassisSolver是自定义接口，可以重新设计，最终算法接入尽量只有一种方式。本文据此设计**统一ControlAlgorithm插件＋统一执行壳**，不再提出“同步求解器一条路、完整模块另一条路”。

实施仍暂停，原仓、接口源码和补丁保留。本次仅讨论边界、兼容与迁移方向，不新建仓库、修改控制代码或运行测试。

## 1. 一张总体图、两条接口边界

```mermaid
flowchart TD
  U[原C++ / Python / ROS调用及VR] --> S[mos_sdk\n原公共接口、teleop、监控]
  S --> B[SDK私有BackendClient]
  subgraph R[robot_control：基于当前ros2_control实现]
    C[ControllerManager\n生命周期与接口资源管理]
    N[统一算法控制器的非实时入口\n提交、回执、状态、停止]
    W[统一算法工作线程\nControlAlgorithm插件]
    T[实时update\n有效参考检查、执行门控、接口写入]
    H[RobotSystem / 主站 / 安全机 / codec]
    C --> N
    N <-->|有界请求与结果| W
    W -->|参考快照| T
    H -->|完整有效观测| W
    T --> H
  end
  B <-->|ROS 2服务与状态| N
  B <-->|标准生命周期与资源服务| C
  W <-->|插件内部适配调用| A[原维护算法库 / 新算法库]
  H <--> D[硬件 / 模拟后端]
```

SDK与控制器之间使用ROS 2接口；控制器与算法之间使用进程内C++插件接口。robot_control没有位于ros2_control上方的独立中转进程。图中的非实时入口、工作线程和实时update是同一控制器实例的不同执行上下文。

## 2. mos_sdk如何接现有控制栈

保留MosController公共头、类型与Python绑定，在Impl内加入私有BackendClient。原SDK ROS接口仍调用这套公共实现，对外继续使用原mos_sdk_msgs身份；内部对robot_control的命令和状态契约转换集中在BackendClient。

SDK识别逻辑控制组和能力，不硬编码具体求解器类；算法换成哪个插件，由控制配置决定。ControllerManager管理实例、资源与生命周期，业务目标、规划回执、模块模式和软件停止由对应控制器提供。

### 2.1 第一版通信建议

采用ROS 2原生Topic、Service、Action；BackendClient只是SDK内部的rclcpp封装，不是新协议。规划/HOME优先使用原生Action，伺服点流和状态用Topic，模式/配置/软件停止用Service。对于原C++ bool提交入口，内部还必须取得对应受理结果，可使用短时Service或匹配确认，不以publish成功代替。以下为拟议内部映射，原外部Topic/Service/Action入口全部保留。

| SDK调用 | robot_control内部接口建议 | 返回/缓存语义 |
|---|---|---|
| connect/disconnect | 能力/就绪查询、会话建立/释放 | 校验控制组、profile、后端代次与有效状态；断开处理所拥有的运动 |
| setJointServo / setCartesianServo / setBody等 | 原生Topic点流；原bool入口配套短时Service或匹配受理确认 | 算法处理入口统一落到submit；不等待运动结束，不以入队或publish成功冒充受理 |
| setJointPlan / setCartesianPlan / HOME | 原生Action客户端→控制器Action服务端 | Goal受理与模块受理、UUID与原plan sequence做映射，反馈/结果/取消继续使用Action原生机制 |
| setControlMode | 控制器模式提交；涉及不同实例时配合CM资源切换 | 确认后返回，模式切换失败不更新SDK“当前模式” |
| 软件停止/取消/恢复 | 同一提交契约中的Stop/Cancel/Resume控制命令 | 停止优先；区分已受理、制动中、已停止，保持原接口明确语义 |
| getRobotState / 当前FK查询 | 订阅控制器状态、硬件状态与广播器结果 | SDK读本地一致快照；保留来源时间/有效性，不逐次RPC或重新打戳 |

SDK发送目标，算法周期与ros2_control执行周期在控制侧完成。原遥操作约50Hz的输入不要求SDK参加500Hz执行环。具体延迟与超时预算在设计冻结时登记并实测，不能预先宣称Service满足所有外部高频调用场景。

Topic点流可复用现有JointCommand等载荷，必须维持受理/拒绝和失鲜语义；原外部规划Topic由SDK内部转换成Action调用，业务不改。原外部Action wrapper继续保留，内外Action身份与结果在SDK映射到同一算法任务，避免再起一套规划器。[ROS 2 Action设计](https://design.ros2.org/articles/actions.html)支持进度、结果及取消；原PlanReceipt的future在SDK本地通过结果回调兑现。

### 2.2 兼容中必须处理的细节

- PlanReceipt中的shared_future不能直接发到另一个进程。SDK维护本地promise/future，按后端代次、请求ID和模块plan sequence匹配返回事件；拒绝保持原清空receipt规则，结果只兑现一次。
- 模块的kSuperseded、取消、软停及参考结束保留；实测到位独立判断。最后一份状态Topic不能替代所有历史计划结果，控制侧需有界结果缓存与查询。
- 请求超时可能是“已执行但应答未到”。相同请求ID重试返回同一受理结果，不重复生成规划；后端重启后的旧会话、旧结果及旧命令不得混入新会话。
- SDK内部ROS执行器与业务调用线程分开，不能在等待应答时阻塞处理该应答的执行器。控制器接收队列有界，停止处理不能被普通目标或长规划饥饿。
- SDK发布者存活、VR新帧有效、算法新参考有效、硬件反馈有效分别检查；旧缓存的重复轮询不能冒充任何一条链的新鲜度。

## 3. 算法边界：统一“有状态控制算法”

接口需要能承载状态、规划和生命周期，不能仅用“输入目标→输出q”的一次solve定义全部算法。统一入口暂名ControlAlgorithm，所有插件实现同一基类；同步数学、原库内部线程和完整状态机都属于插件私有实现。

**最终主路径只有一条**：ControllerManager加载统一控制器；控制器用一个pluginlib基类加载ControlAlgorithm；插件调用原算法库。旧三类加载器不再作为另一条并行生产入口，也不在新插件内部再动态加载旧三套基类。

### 3.1 统一契约的五组方法

以下只定义责任，具体C++签名在字段与线程约定冻结后再定：

| 方法 | 输入/输出与责任 |
|---|---|
| configure | 模型、控制资源、观测绑定、节拍、私有配置→配置结果及能力声明；装配校验、预分配，不运动 |
| activate | 新鲜、完整的初始观测→激活结果；实测锚定，初始化原模块状态；不凭默认零位起步 |
| submit | 命令＋本次观测上下文→受理/拒绝、请求和计划身份；涵盖伺服、规划、模式、Stop/Cancel/Resume |
| step | 本周期有效观测、时间和实际dt→完整执行参考、算法状态与事件；可计算新解，也可读取原模块真正推进后的结果 |
| deactivate | 在约定的停止/静止阶段后结束模块运行、清理会话与缓存；资源释放不留下恢复即重放的旧目标 |

这些方法由同一非实时执行上下文串行调用；ROS回调只提交请求和接收结果，RT update只消费完整参考快照。原库内部线程是适配器私有资源，不能并发任意访问同一实例。生命周期中的长初始化、join和销毁不得直接塞进CM实时回调，需先做非实时准备/收尾。

该统一方法表允许纯IK在step中调用原数学函数，也允许MosArm适配器在submit中调用setPlanningJoint、在step中读取原控制结果与状态。二者使用相同插件注册、配置和执行壳，框架不提供第二种接入流程。

### 3.2 三份核心数据契约

| 数据 | 至少包含 |
|---|---|
| AlgorithmObservation | 按名/固定绑定的q、dq及支持字段，完整观测关节集合、来源序号/时间/有效性、模型/时钟代次 |
| AlgorithmCommand | 请求身份、来源/会话、模式代次、目标类型、关节/任务帧名、SI单位目标、速度比例、有效期；停止/取消关联正确计划 |
| AlgorithmReference与状态 | 声明资源上的position/velocity/effort等参考、源命令身份、实际算法结果序号/时间、所用观测身份、有效期，规划/软停/碰撞/失败事件 |

控制关节与观测关节分开声明：双臂插件可以只输出14轴，却需要腰/头观测参与碰撞；不得将这些观测伪装成零值或扩大其命令权限。

关节数量、参考系、输出接口、单位和支持字段由绑定与能力定义；升降是m/m/s，旋转轴是rad/rad/s。内部不固定左右手、14轴或四个轮，具体算法可明确拒绝不支持的形态。

step被调用、工作线程有心跳、原库真正产生了新参考是三件事。原库缺少结果序号/时间或输入观测关联出口时，需要维护者补最小状态出口；适配器不能用轮询次数制造新算法帧。

### 3.3 能力声明让同一接口承载不同算法

插件声明支持的目标类型、资源/观测、模式、输出接口、有效节拍和停止能力。纯IK插件可以只支持CartesianServo；完整臂模块可支持JointServo/CartesianServo/JointPlan/CartesianPlan；底盘插件接收BodyTwist。框架在配置与受理时校验能力，不要求每个插件虚假实现所有功能。

新增能力若超出现有标准命令/参考类型，需要版本化扩展契约；这属于一种接口的演进，不重新增加专用加载通道。接口版本、编译器/标准库与公共数据布局纳入组合版本，不能靠给旧虚表追加方法就宣称ABI兼容。

## 4. 控制器与算法各自负责什么

| 内容 | 统一控制器/robot_control | 算法插件及原维护库 |
|---|---|---|
| ROS、SDK通信 | 订阅/服务/Action、回执传输、状态发布 | 核心不依赖ROS通信，不自行暴露另一套硬件命令入口 |
| 资源与状态 | CM接口认领、命名绑定、profile授权、有效观测快照 | 声明需求，消费绑定后的观测 |
| 求解/规划 | 调度插件，转发结果与事件 | 数学、模型、轨迹及内部算法状态；保留维护者实现 |
| 实时执行 | 只消费有效参考、检查有限值/维度/接口、执行门控、写command接口 | 输出完整参考和诊断，不直接写硬件 |
| 停止 | 命令优先级、失联处置、执行侧独立门控、恢复条件 | 正常受控制动与模块状态机、取消/被替代等原语义 |
| 配置 | 装配与版本校验、统一能力表 | 私有权重/求解器/碰撞/规划参数继续归算法方 |

只保留一处轨迹整形权威：完整模块已有规划与制动则使用其输出；其他插件需要整形时可在算法实现中组合现有轨迹库。执行层的最后限制若明显改变/拒绝参考，要反馈执行限制与跟踪状态，不能继续把原参考结束当作真实到位。

插件即使线程仍在运行也可能连续求解失败。控制器必须按新参考的身份、时间和结果判断可执行性，避免仅凭worker心跳长期执行旧解。

## 5. 新算法的唯一导入流程

1. 算法团队保留原独立库，新增一个薄适配类实现ControlAlgorithm；不改其数值核心，也不要求算法库本身改成ROS节点。
2. 适配包只依赖稳定算法契约、pluginlib和原算法库；数学源码与注册文件分开，使用正式导出的CMake目标，不通过../邻仓路径包含实现。
3. 使用一个插件基类、一个注册描述、同一构建导出机制。初始化声明支持能力、观测依赖、接口和节拍，不兼容则明确拒绝配置。
4. 在统一控制器实例配置中选algorithm_plugin和私有配置，绑定控制/观测关节及profile；算法切换先按停机/重新配置实施，不要求第一版热替换。
5. 按同一验收模板验证：独立算法契约、插件发现/装配、完整观测与禁止越权、受理/结果/停止、超时及无新参考、实际资源接口和目标机型回归。

拟议配置示例（尚未实现的类型和参数，非现有启动命令）：

```yaml
controller_manager:
  ros__parameters:
    arms:
      type: robot_control/AlgorithmController
    lift:
      type: robot_control/AlgorithmController

arms:
  ros__parameters:
    algorithm_plugin: mos/MosArmAlgorithm
    resource_group: arms
    observation_group: robot_state
    algorithm_config: /path/to/original/arm.yaml

lift:
  ros__parameters:
    algorithm_plugin: common/LinearAxisAlgorithm
    resource_group: lift
    observation_group: robot_state
```

同一壳可有多个实例，各自认领不重叠资源。需要联合输出的算法可以用一个实例认领相应资源；这不意味着全身测试阶段必须开发新的联合算法。不同算法如果在相同能力范围内替换，SDK与控制器主逻辑不改；新能力则按契约版本和执行接口增加适配。

## 6. 当前实现能保留什么、需要改什么

已存在IkSolver/WholeBodySolver/ChassisSolver插件发现与配置机制、非实时工作线程、参考快照、JS执行检查、RobotSystem和硬件分层。这些机制和测试可复用，接口与执行壳按统一契约整理，不从零重写整个控制栈。

当前缺口需要纳入迁移设计：

- WholeBodySolver只含init/solve，WholeBodyInput仅q/dq/goals，承载不了完整规划回执、模块线程/软停及腰头观测；Mos适配当前只重宿主WbcSolver，不能代表完整ArmController已接入。
- 现有WB壳是双目标和32轴定容实现，只下发q，未完整消费输出中的dq/ddq/gravity；统一壳必须声明并校验真正支持的输出，不能静默丢弃新算法能力。
- ChassisSolver当前约定在RT环执行，内部还允许mutex例外；统一方案转为非实时插件执行、RT消费快照，实际闭环延迟与频率需要重新验证，不能把既有成绩自动转记通过。
- 控制器CMake直接包含solvers邻目录，MOS适配依赖相邻源码路径/MOS_DEPS；归并接口和独立适配包时改为正式导出依赖，避免导入新算法还要编辑控制器构建脚本。
- 当前算法契约包仍捆绑FK/KDL依赖。统一契约头与可选FK工具应分别导出，算法团队使用自己的模型库时不被迫依赖另一套模型实现。
- 原Ik/WB头对追加虚函数/数据布局的ABI表述需修正，迁移采用明确的新接口版本和统一重编译/校验，不直接替换旧so赌兼容。

现有控制器加载与实时update约束可继续依据[Humble控制器官方说明](https://control.ros.org/humble/doc/ros2_controllers/doc/writing_new_controller.html)。当前不删除旧接口或改源码；架构确认后形成迁移批次，最终生产主路径只保留统一ControlAlgorithm接入机制。
