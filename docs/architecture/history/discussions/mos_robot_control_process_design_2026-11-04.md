# 薄mos_sdk、robot_control与独立ros2_control的边界

> 历史设计/探测快照：保留原文和证据；下文“当前、暂停、下一步、待修”只代表成文时状态，不作现行指令。当前入口见[架构文档导航](../../README.md)。

> **当前状态：讨论草案，实施已暂停。** 用户2026-11-04最新要求先确定总体架构再改动，测试顺序为手臂→腰部→底盘→全身→全量测试。本文细节是总体架构的候选方案，不表示进程数、通信协议或实施步骤已经全部冻结；当前入口见[总体架构讨论稿](robot_control_architecture.md)。

> **职责勘误**：用户已澄清robot_control就是当前ros2_control控制实现的仓库，包含控制器/RobotSystem/硬件分层。下文“robot_control中转域→独立ros2_control域”的旧建议撤回；两者不是串联的两套控制后端，实施与讨论以总体架构v0.2为准。

> **算法契约更新**：用户要求尽量一种算法接入机制，三个旧自定义求解器接口允许重设计。最新建议为统一ControlAlgorithm插件与执行壳，见[SDK与统一算法边界](robot_control_sdk_algorithm_boundaries.md)及[总体架构v0.3](robot_control_architecture.md)；同步求解与完整库内部线程是插件私有实现，不再作为两条框架入口。

日期：2026-11-04。依据：用户明确不追求单体进程；mos_sdk保留对上接口、遥操作与监控；ros2_control继续独立节点；仅新增robot_control仓。用户进一步澄清“复用”包括原仓库继续存在、不删除，不能据此推断所有旧模块都必须投入运行或变更硬件后端。

本文为设计收口及实施计划调整，未创建仓库、迁移源码、变更运行进程或测试分支。正确上游与unistackbot规则继续按[当日执行单第18节](../plans/mos_arm_lift_today_2026-11-04.md#18-用户确定的上游分支与版本冻结)。

## 1. 可行性结论

方案可行：保留原SDK接口和遥操作业务，通过内部传输与控制后端分离；现有框架和维护仓继续提供算法、控制器及硬件能力，robot_control负责组装与适配。

“只增加一个仓库”约束源码组织，不限制该仓含多少ROS包/插件或运行节点，也不要求其他仓零修改。必要改造仍在各仓正确上游基点派生的unistackbot测试分支进行。保留仓库不等于重复运行：整机只有一个硬件连接拥有者、每组关节只有一个有效命令拥有者、每个规划器只有一个生命周期真源。

用户没有决定更换硬件后端，继续既定自写UdpMaster；mos_hal2.0/release/1.0保留为协议及独立对拍参考。旧teleop_app/teleop_controller仓保留，不进入本产品运行链。

## 2. 仓库与运行边界

| 仓库/模块 | 本方案职责 | 本批改动边界 |
|---|---|---|
| mos_sdk | 原C++/Python/ROS接口、TeleopManager/ControlManager、产品状态聚合与展示 | MosController内部改为调用后端、缓存有来源的状态；不拥有原HAL，不复刻臂规划与碰撞 |
| robot_control（唯一新增仓） | 基于当前ros2_control实现形成控制仓：控制器/模块适配、RobotSystem、UDP分层、资源授权、状态与launch | 保留已有实现与模块边界，MOS映射进适配/配置，不增加中转进程或复制算法 |
| UniStackBot | 当前控制实现与支撑包的源码来源 | 架构确定后列包归属与迁移清单，保留原仓和历史；不并行维护两份相同控制实现 |
| arm/chassis/gripper_controller | 原维护者负责的算法与模块状态 | 按配置加载，完整模块优先；必要观测接口和构建适配在各自测试分支 |
| remote_hal、mos_log、lumos-dev | 输入、日志与统一环境 | 沿用原仓与已有配套工作 |
| 其余MOS仓库 | 全部保留，按原边界维护 | 感知/SLAM/视频等不因本次拆分强制改造；未启用模块不进入命令链 |

按用户澄清，SDK侧与robot_control控制侧分别运行；ros2_control属于robot_control内部：

```mermaid
flowchart TD
  U[原应用 / Python / C++ / ROS调用 / VR] <--> S[mos_sdk进程\n原接口、遥操作、监控]
  subgraph R[robot_control：现有控制实现]
    C[ros2_control_node\n现有控制器、RobotSystem、UdpMaster]
  end
  S <-->|命令 / 服务 / 回执 / 状态| C
  C <--> H[机器人控制板]
```

完整ArmController经robot_control内部现有插件/控制器及必要的非实时适配接入，继续使用原模块线程与规划/碰撞/软停实现；具体输出接缝仍需讨论。腰部仍有一处速度/加速度整形权威。控制器的实时update/read/write不执行SDK服务等待、VR解析、日志刷新或带锁算法API。

robot_control是仓库和控制栈边界，不强制只运行一个节点，也不默认新增算法服务进程。ROS 2 Humble支持ros2_control_node承载ControllerManager和控制周期，见[官方Controller Manager说明](https://control.ros.org/humble/doc/ros2_control/controller_manager/doc/userdoc.html)。

## 3. 对上“完全一致”的验收范围

1. 保留sdk::MosController类、方法签名、重载、枚举、PlanReceipt/RobotState等公共类型，以及Python模块和方法名；内部实现通过现有pimpl边界替换。薄SDK不要求删除兼容头文件的原类型依赖。
2. 原ROS话题/服务/action名、字段、消息包身份、QoS和单位均对账。mos_sdk_msgs与unistackbot_interface即使字段一致也不是同一类型；外部继续提供原包身份，内部按需转换。
3. 同名接口还须保持受理/拒绝、模式、TCP、speed_rate、规划完成/被替代/取消及软停恢复语义。publish成功不能直接解释成后端接受；跨进程超时属于结果未知，按事务查询而非盲目重发非幂等动作。
4. connect确认服务能力、profile与新鲜状态并建立控制会话；disconnect结束自己拥有的运动并释放会话。后端独立生命周期由launch管理，SDK不另外启动原HAL/另一控制栈。部署启动方式可变化，原业务调用方法保持兼容。
5. C++源码兼容、动态链接ABI、Python、ROS线协议分开核验；不能仅凭pimpl或编译通过声称所有旧二进制ABI已兼容。以实际公共头/符号对比、原样构建示例和原ROS客户端联调作为证据。
6. 今日只授权双臂和腰；禁用能力接口仍存在，按一致约定明确拒绝/不可用，teleop内部跳过禁用输出。保留接口不等于所有功能本批都能执行。

## 4. 内部通信与状态职责

| 通道 | 负责方与语义 |
|---|---|
| 规划/模式/停止 | 可靠请求与明确回执，带会话和请求身份；执行状态由算法与执行侧确认。停止优先于普通命令，解除停止不重放旧目标 |
| 周期伺服 | 有界最新值通道，携带来源、序号、会话、有效期和配置版本；接收侧拒绝旧会话、失效及乱序命令，不逐拍同步调用service |
| 完整状态 | 控制侧提供真实采样/接收序号、时间、有效性、字段支持与原始诊断；业务聚合不得重新打戳把旧观测变新 |
| 命令仲裁 | robot_control形成唯一允许集与控制会话；ros2_control资源认领与执行侧最终门控共同落实。原SDK ROS网关与旧mos_compat网关不能同时发布同一外部控制面 |
| 失联/恢复 | 控制侧独立检查命令源/算法输出失效并执行约定停留策略，不能依赖已崩溃SDK主动发停止；恢复需反馈有效、重新锚定与新会话/新命令 |

若沿用的JointStreamController不感知业务命令流，过期处理由控制侧适配入口/守护与实际执行状态转换完成，不为拆进程把所有通用JS改成同一种超时策略。必须用最终发送行为证明该停止链有作用。

SDK监控负责展示与告警，控制侧负责最后门控与生命周期。SDK崩溃后ros2_control存活只证明进程隔离，仍需验证停止；RobotSystem/驱动所在进程故障则依赖已确认的板侧处置。物理急停独立于ROS软件停止接口。

## 5. 从当前代码演进，保留已有成果

- 当前control.launch.py已经启动独立controller_manager/ros2_control_node；sdk_machine.launch.py再启动mos_compat_node，因此进程拆分已有基础。
- machine_main.cpp是另一个单进程入口，保留其源码和历史验证，不作为本产品新默认；后续不再以单进程整合为验收条件。
- 已有JS、RobotSystem、V2 codec、UDP及独立对拍继续使用；robot_control通过依赖接入和包装，不先搬走所有框架源码。
- 原mos_sdk/src/teleop继续留在原仓维护。此前“抽取teleop到主仓＋重新实现MosSdk库”的执行项被本方案替代；已完成网关中的映射/测试可复用，尚未开工的重复门面不再另写。
- mos_sdk改薄优先改MosController::Impl与硬件/算法后端连接；原业务流程、公共头与绑定尽量保留。原mainThreadLoop中混合的采集/执行/诊断按控制与监控归属拆出，不是仅把指针类型换成ROS publisher就完成。

## 6. 更新后的实施顺序

1. **界面清单先冻结**：原SDK方法、消息包身份、状态、模式、规划回执与停止行为逐项定来源。画清单一硬件连接、单一算法宿主和单一命令权；决定哪些现有网关适配复用到robot_control。
2. **控制仓边界整理**：robot_control承载当前ros2_control这套实现，先列既有控制器、硬件与支撑包的归属，再定迁移方式；维护库仍独立。从正确上游基点迁移arm测试补丁，不先复制第二套控制实现。
3. **后端先闭环**：架构冻结后完成既有状态问题和release对账、完整反馈及阶段授权；先用内部回放客户端直达robot_control内的ros2_control→FakeBoard。反馈返回同一完整状态源。
4. **SDK改薄接入**：基于SDK_V2的unistackbot分支替换内部后端，保留teleop与监控。接入远程状态、受理回执和生命周期，验证rate=0、clutch、HOME、停止/失联恢复。
5. **兼容与故障验证**：原C++/Python/ROS客户端分别回归；暂停/杀SDK、暂停算法输出、后端重启、迟到回包、旧会话重发和被禁用部位命令全部覆盖。记录端到端延迟、抖动、丢帧和停机反应时间，不能以DDS连通代替闭环性能。
6. **统一环境与现场**：lumos-dev固定源码/补丁/库路径、参数和profile；本地矩阵通过后，现场按全量反馈→单臂→双臂→腰→组合递进，既有现场配置/固件锚点仍必要。

本次结构调整减少重复SDK与进程整合工作；增加的是明确的跨进程受理、状态有效性、停止与恢复接缝。已通过的协议和维护模块测试保留原适用范围，不重新计作新产品链已通过。
