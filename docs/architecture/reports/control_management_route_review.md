# 控制管理路线复核：原 MOS 主干与 ros2_control

日期：2026-11-05。本文保留路线裁决前的源码评估；用户随后已确定ros2_control唯一管理，执行以[总计划v2](../history/2026-11-06_rc00r_migration_plans/robot_control_execution_plan_v1.1.md)为准。本文不是另一份执行计划。本轮未改控制代码、未构建或连接设备，不以历史 E2E 成绩证明本建议已实现。

## 1. 结论与适用条件

针对多形态机器人、按部位装配和复用维护者算法的既定目标，建议选择 **ros2_control 统一管理，复用原 MOS 的计算与运动执行核心**。收缩现有自建宿主的职责，不再完整托管一套能自主启动、定时运行的旧控制系统。

若目标缩小为恢复一台 MOS 的现有整机功能，直接维护原 MOS 主干更省近期工作；这一优势不能外推为多机型改造也更省。推荐 ros2_control 的依据是后续需求和现有可复用边界，不是已经投入了多少工作。

统一管理指控制器和硬件生命周期、接口认领与释放、执行入口只有一个上级权威。轨迹进度、QP 热启动、运动模式、制动阶段和设备握手状态是不同范围的必要状态，不能为了“只剩一套状态机”全部删掉或搬入 ControllerManager（CM）。

## 2. 本轮源码依据

原工程根目录：/home/work/project/git_project/mos。实际 Git HEAD 已复核：

| 仓库 | 分支 | HEAD |
|---|---|---|
| arm_controller | zcl/plan-status-feedback | a24622848f32 |
| mos_sdk | SDK_V2 | c54fc1190d31 |
| mos_hal2.0 | release/1.0 | 1ed512abbd82 |
| chassis_controller | feature/liyang | f4c29ed3555b |
| gripper_controller | main | 8f336cde4da1 |
| remote_hal | main | 83584f864f0e |
| mos_urdf | main | a7144c18fd99 |

重点通读了 ArmController、PlanningController、WbcSolver、CollisionConstraints 与 SDK 主控制实现；核对 HAL 的 MosHal、SocketNode、SocketUDP 收发实现、配置和接口；检查底盘周期更新/状态机/轨迹规划边界、夹爪实现、遥操作调用链及输入库接口。工作副本另核对 AlgorithmHost、AlgorithmRuntime、适配器、RobotSystem 和 BackendClient。这里是控制主链评估，不声称审完全部第三方源码、示例、模型网格或做过数学正确性证明。

## 3. 原工程实际上如何分工

| 位置（原工程行号） | 源码事实 | 对拆分的意义 |
|---|---|---|
| mos_sdk/src/mos_sdk.cpp:1037、474 | connect 创建并启动 HAL、手臂、底盘、夹爪；SDK 自有周期线程调度整机 | SDK 本来就是整机控制入口，薄化必须移走这部分执行 |
| 同文件:71、106、549、1572 | MOS2 固定 27 维名序与重排；14 臂轴、单腰高度及其他部位下标参与执行 | 原主干扩机型并非只换 URDF；部分装配也会碰到全量重排要求 |
| arm_controller/src/arm_controller.cpp:471、663 | start 启动独立定时线程，循环内推进头、制动、四种臂运动模式 | 最清楚的改造接缝是抽出一次推进，不另写一套算法 |
| 同文件:214、236、742、798 | 原库持有计划进度、sequence/future、模式、软停 | 运动事实应保留一个生产者；不能在宿主再次模拟同一份执行 |
| arm_controller/src/planning_controller/planning_controller.cpp:130、172、189、306 | 设置目标、逐步 Ruckig 推进、制动轨迹；自身不启动线程 | 数值实现可以复用 |
| arm_controller/src/wbc_controller/wbc_solver.cpp:103、316、578、832 | FK、重力、HQP、约束与参考输出；自身不启动线程 | 保留计算模块，不需要迁成另一个 ROS 管理节点 |
| arm_controller/src/wbc_controller/collision_constraints.cpp:594 | 腰观测更新碰撞模型和外部运动影响 | 保留几何与约束计算，区分算法拒绝与整机停止策略 |
| chassis_controller/src/four_wheel_steering_controller.cpp:394 | update(input) 接收 dt/实测舵角/Twist，输出轮端参考，无自主控制线程 | 比手臂更接近被 ros2_control 控制器周期调用的形态 |
| gripper_controller/src/gripper_controller.cpp | 比例到关节目标的映射，update(force) 为空实现 | 不应为接入它复制完整运行管理体系 |
| mos_hal2.0/src/mos_hal.cpp:89、391 | HAL 自有 I/O 线程，交替发送关节帧和手帧；SocketNode 完成板级协议 | I/O 线程可以存在，但设备所有权和启停必须归硬件组件 |

SDK 的 PlanFeedback 明确是到达观测器，不改变控制器目标/模式；参考完成和实测到达本来就不同。拆分应复用这个区分，不能把二者压成一个完成标志。

### 需要修正的历史判断

- 本次 release/1.0 的 SocketNode 构造器中，旧查询循环是注释；本次检查的 HAL 收发主链没有 std::exit 调用。“构造期 1000 次查询、失败退出进程”不能继续当作该基线不能封装的依据。SDK 中另有退出进程的硬件异常处理，不可混为一谈。
- release 的 PCL tar_vel 来自 YAML limit_vel（socket_node.cpp:462），tar_tor 来自命令 torque。SDK 主环把原算法 gravity 写入 joint_tor_desired_（mos_sdk.cpp:557）。不能只接位置就宣称原输出语义完整复用。
- HAL 配置 frequency_hz=1000，但当前循环交替关节/手部帧；不能把这个数直接等同于每类报文均为 1000Hz。
- 原目录 remote_hal 当前头文件未声明 SDK 遥操作使用的 VRData.mode、timestamp 和 MODE_1。实际依赖包/配套版本仍需绑定，不能仅凭这些分支名称宣称该源码集合可直接还原实机。这个问题两条路线都要处理。

## 4. 两条路线的实际代价

| 项目 | A：原 MOS 主干继续改造 | B：ros2_control 统一管理 |
|---|---|---|
| MOS 现有功能恢复 | 保留原调度和调用关系，近期改动较少 | 要拆 SDK 执行面、抽出臂单步推进并接全输出 |
| 维护者算法复用 | 直接复用 | 同样可复用 OTG/HQP/碰撞/制动，改变调用和所有权边界 |
| 双臂＋腰的部分装配 | 改全量名序、初始化、状态汇总、停止和遥操作无条件下发 | 使用已有装配结果导出对应接口、加载对应控制器；仍需补真实观测消费 |
| 新机型与异构总线 | SDK 调度、关节索引、故障域及 HAL 装配要通用化 | CM/RM 机制复用，差异留在模型、算法实现和硬件后端 |
| 三自由度折叠腰 | SDK 标量腰接口及模型均要调整 | 躯干按命名关节配置；算法模型仍要调整，框架不会代做 |
| 管理能力的维护 | 自己维护部位启停、互斥、资源路由和组合规则 | CM/RM 提供既有机制；自己的代码只补产品所需策略 |
| 与当前 ros2_control 关系 | 必须退出生产执行权，或仅用于非执行用途 | 成为唯一控制管理入口，旧 SDK 不再运行另一套控制 |

两条路线都能实现。A 要扩成通用多机型框架，就仍然需要抽象关节、部位、生命周期与资源所有权；不能把这些工作算作免费。B 近期也确实有拆分和回归成本，不是加一层包装就完成。尚无实施测量，本报告不承诺天数或代码改动比例。

## 5. 当前实现为什么让人感觉存在两套管理

### 5.1 自主推进被完整叠加

工作副本 AlgorithmHost 是 CM 控制器；AlgorithmRuntime::activate 启动 worker，workerMain 又按周期调用插件 step；ArmControllerAdapter::activate 在第 292 行继续调用原 ArmController::start。这样 CM 更新、worker 轮询和原库计算各有周期。线程多不直接等于管理多，但这里单步契约只是在轮询另一个自主执行器，停止、退出与输出身份都要跨层补偿。

修正方向：保留 CM 控制器；需要隔离计算时，复用 Runtime 为该控制器独占的执行工具，直接推进无自主线程的计算核心。不再同时运行原 ArmController 自有循环，也不让 Runtime 成为可绕开 CM 独立启停/认领资源的第二入口。

### 5.2 目前的 BackendClient 接在 HAL 位置，SDK 还不够薄

工作副本 mos_sources/mos_sdk/src/mos_sdk.cpp:1137 创建 BackendClient 后，第 1199 行仍无条件创建 ArmController，第 1247 行启动它，第 1311 行启动 SDK 主循环。第 699 行把算好的 joint_pos_desired_ 交给 BackendClient::setRobotCmd，再转为宿主关节目标。

这是静态调用路径发现，未声称该 SDK 路径已实际跑通：它可能出现 SDK 算法和宿主算法重复处理，公共 setControlMode/规划也仍指向 SDK 本地原库。已有宿主直连 E2E 不能证明薄 SDK 已完成。

正确边界应为公共方法直接提交业务目标、模式或停止，查询后端真值；SDK 不运行原 ArmController/底盘执行器或整机参考循环。保留输入接收、遥操作转换、ROS executor、状态缓存与外部 future 投影，这些不构成第二个控制管理者。

### 5.3 新宿主当前还有真实接线缺口

- AlgorithmHost::buildObservationView 把可读取接口标为 valid=1，未认领反馈 valid/stamp；publishState 仍有有效性/序号占位。因此硬件反馈健康通路已存在，不代表当前算法消费链已贯通。
- 适配输出当前只有 position，宿主按单一 command_interface 写值；RobotSystem::write 当前没有从算法接入 tau，speed 使用 cruise_ 候选。位置 FakeBoard 跟随不证明重力/PCL 语义完整。

这些是选 B 必须改的接缝，不是继续叠加通用协议和管理对象的理由。

## 6. 推荐的单一管理边界

```mermaid
flowchart TD
  APP[原 C++ / Python / ROS 业务与遥操作] <--> SDK[薄 mos_sdk]
  SDK <-->|原生 ROS 2：业务目标、真实状态与结果| CTRL
  subgraph RC[ros2_control 控制执行域]
    CM[唯一 ControllerManager] --> CTRL[控制器插件：臂、躯干、底盘等]
    CM --> RM[ResourceManager]
    CTRL <--> CORE[维护者计算核心：单步推进，无自主启动]
    CTRL <-->|状态与命令接口| RM
    RM <--> SYS[RobotSystem 硬件组件]
    SYS <--> HW[总线、协议、传动]
  end
  HW <--> ROBOT[机器人]
```

| 职责 | 唯一归属 |
|---|---|
| 控制器加载、激活、停用、接口互斥与释放 | CM；硬件组件生命周期与接口管理走 RM |
| 本部位运动模式、活动目标、规划推进、制动阶段 | 对应控制器拥有的执行核心，保留原算法语义；上层只读真值 |
| 轨迹插补、HQP、碰撞距离/约束、重力、FK/Jacobian | 原算法仓；既有数值状态继续留原实现 |
| ROS 受理、取消身份、结果恢复与 SDK 回执投影 | 控制器侧一份任务记录；SDK future 是该记录的投影，不再次规划 |
| 整机停止/LUT/恢复条件 | 控制侧的一份协调策略，复用现有控制仓设施；SDK 只转发，不另建总管理器 |
| 设备报文、硬件模式与局部故障保护 | 硬件后端；一个物理连接一个拥有者，受组件生命周期约束 |
| 运行状态发布 | 观测取硬件，执行状态取所属控制器；外部聚合不取得控制权 |

现有 ControlAlgorithm/AlgorithmHost 可以收缩后复用。嵌套加载计算插件本身不等于两套管理；问题是下层又能自主启动、独立调度并由多个层次分别决定同一执行状态。无需先推翻全部五方法或另建一套 ABI 设计才能改这件事。

算法周期中有动态矩阵、QP 创建、日志及锁；没有充分实时证据前，不把整个计算强塞入 CM update。第一版可由控制器拥有一个计算 worker，核心只被该 worker 推进，CM update 交接快照；失联/计算超时的输出处理仍由控制侧与硬件保护负责。调度周期须与现有 OTG/WBC 固定 dt 明确对齐。

停止请求后控制器需要继续输出合法制动/保持参考；不能立即停掉推进线程并以 CM inactive 冒充制动完成。参考制动完成、实测停稳和设备断能保持分开。

## 7. 新机型与配置边界

首次装配仍是双臂 14 轴＋腰 1 轴，均可控可反馈。一份部位选择产生 ros2_control 声明、控制器资源和反馈集合。未选部位不导出逻辑接口；已选但禁运动的部位保留观测。整板固定槽位仍由协议层保留，不因此对外伪造底盘/头等状态。

原模型若依赖未装配部位，需由模型资产和算法维护者明确其固定几何或观测来源；不能用补零 JointState 消除算法缺失观测。可视化完整模型与控制实测数据分流处理。

三自由度折叠腰不是将 double height 换成 vector 即完成：当前 WBC 把 body/head 锁在 neutral（wbc_solver.cpp:322），setWaistState 只转给碰撞对象（第 823 行）。若腰改变臂基座朝向，臂 FK/Jacobian、目标参考系与重力方向也须一致更新。这个计算改造 A/B 都需要。控制框架只提供命名状态、接口和唯一拥有权；是否联合控制臂腰由算法能力决定，不要求首测同时开发新全身求解器。

## 8. 当时建议的顺序（当前执行以总计划v2为准）

1. **先抽取原库一次推进。** 在工作区 unistackbot 分支把 loop 内单周期逻辑抽成可外部调用的核心；保留 OTG、WBC、碰撞、原生模式与制动语义。生产集成不调用 start；原仓历史和离线对照保留。
2. **收缩 CM 下的宿主。** 复用接口认领、快照和必要 worker；一个核心只有一个推进入口。生命周期由 CM 委派，慢准备/退出不在周期路径无界等待。将算法观测接到真实 valid/stamp。
3. **SDK 改提交业务目标。** 从后端路径移除本地执行器构造与主控制循环，保留公共 API/绑定/mos_sdk_msgs；模式、规划、停止和回执均指向同一控制器实例。不把 BackendClient 继续当成“远程 MosHal”。
4. **补齐 15 轴实际输出。** position 与原重力前馈等所选模式所需通道逐项映射；PCL limit_vel 按 release 参数资产消费，不以 qdot/URDF 上限替代。继续复用现有 UDP 后端，本轮不再并行重写 HAL；稳定 HAL 作为逐项参考。
5. **一次本地里程碑验收。** 有效非零锚定、关节与域内笛卡尔运动、计划拒绝/替代/终态、停止与恢复不重放、腰控制与反馈、断流失效；确认 SDK 与控制侧不重复创建执行器。随后才按手臂→腰部顺序部署。

第二机型的模型与三自由度腰观测改造另列消费者任务，不阻塞 MOS 首测。完整 ABI/卸载压力等既有后移项目不重新变为本批门槛。

CM/RM 的原生职责参见 [Humble 架构说明](https://control.ros.org/humble/doc/getting_started/getting_started.html)、[ControllerManager 文档](https://control.ros.org/humble/doc/ros2_control/controller_manager/doc/userdoc.html)与[控制器开发说明](https://control.ros.org/humble/doc/ros2_controllers/doc/writing_new_controller.html)。具体改动和测试结果仍需在实施后单独记录。

补充：本文中的工作副本行号与状态对应采集时点；编写最终计划期间SDK文件有其他终端并行修改，未由本轮文档工作覆盖。实际实现按最终HEAD/dirty和新的单一管理验收核对，不从旧行号推断改造已完成。

## 执行方案交付（2026-11-06）

用户已确定路线，完整计划已更新到原总计划路径（正文v2），同步A/B任务、总体基线、算法/ROS/生命周期/配置/迁移规范、CLAUDE和状态；旧指令只归档，不另立总计划。

本轮验证：活动文档链接/围栏、可编辑规范行尾、3个YAML示例、状态YAML及RC-00～08/SM-01～12一致性检查通过；冻结源码基线原文不改。未构建控制代码、未运行设备或仿真，未把目标ABI=2或单步核心标为已实现。两个SDK源码文件在检查期间由其他终端变更，本轮未写入这些文件。
