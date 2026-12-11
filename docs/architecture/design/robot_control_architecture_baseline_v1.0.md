# robot_control 架构基线 v2：单一管理

更新：2026-11-06。用户已确定；文件名保留现有引用。替代旧“完整 ArmController 自主线程经 Runtime 再宿主化”的运行组织，保留原算法、外部兼容和配置归属。实施只读[总计划](../history/2026-11-06_rc00r_migration_plans/robot_control_execution_plan_v1.1.md)，实际状态只查[状态表](../history/2026-11-06_rc00r_migration_plans/robot_control_execution_status.yaml)。

## 1. 不变目标

robot_control是由原UniStackBot工作树导入的新控制仓，路径为src/mos_sources/robot_control，内部包前缀robot_control_*；原 MOS 各仓继续存在并维护数学实现和参数；SDK 的 C++/Python/ROS 和 mos_sdk_msgs 身份保持。支持多形态、命名资源、选择部位和多关节 torso；用户只维护一份部署选择。

## 2. 唯一管理关系

CM/RM 唯一管理控制器与硬件生命周期、接口认领与释放、控制器切换和 read/update/write。每个 AlgorithmHost 是标准 CM 控制器，可持有一个非 RT 计算 worker；ControlAlgorithm 是其内部的唯一算法入口。原运动核心不启动线程，Runtime 不独立对外管理资源或系统生命周期。

薄 SDK 通过原生 ROS 2 向控制器提交业务目标/模式/停止，缓存真实状态并投影回执；不持 HAL 或算法实例、不产生周期参考。硬件组件持有总线连接及 I/O 线程，协议/传动/设备保护在后端。

数学状态、任务执行状态和设备握手状态允许存在；同一事实只有一个生产者。模式/计划/制动由所属控制器的原运动核心推进，SDK/宿主快照不另作同一执行裁决。CM 不实现 IK、规划、碰撞或制动数学。

## 3. 固定工程决定

| 领域 | 终态 |
|---|---|
| 运行进程 | 一台机器人一套官方 ros2_control_node；SDK可作为原业务库或原ROS门面运行，不要求第二SDK守护进程 |
| 算法接口 | 一个 ControlAlgorithm 五方法入口；插件/内核不自建执行线程；单 worker 串行调用 |
| 原ArmController | advanceOneCycle 外部推进；同版真实快照；规划/WBC/碰撞/重力/制动复用原实现 |
| 原SDK | 业务目标直达后端，不以远程 HAL 接口继续运行旧整机循环 |
| ROS接口归属 | 内部仅 robot_control_interface；外部 mos_sdk_msgs 原身份保留；无 robot_control_interfaces 重复包 |
| 内部通信 | Command Topic点流＋SubmitCommand短Service＋Receipt查询＋State；外部原三个Action投影到同一任务，不另起内部规划执行器 |
| 生命周期 | CM委派；激活/停用实时路径只做有界提交；非RT准备与回收；未锚定不运动 |
| 拥有权 | 普通控制由 CM 认领；同关节多通道归同一控制器；单物理连接单拥有者 |
| 安全 | 独立停止门控；当前制动/保持可通过；参考停止与实测停稳不同；断流恢复不重放 |
| 配置 | 用户 deploy/2 选择 parts/motion，装配生成逻辑接口和控制器名单；未选无状态，已选motion=false有反馈 |
| HAL路径 | 已有UDP生产后端；release/1.0完整参考；不并行增加第二生产HAL路径 |
| 新机型 | 同一内核优先用模型/绑定/参数复用；实际算法/协议差异在唯一扩展点增加实现，不改公共宿主的机型分支 |
| torso | 任意实际关节数的命名资源组；3自由度折叠链须由模型一致更新FK/目标系/碰撞/重力，不等同于一个高度 |
| 外部兼容 | 以固定源码基线和真实原业务验收；部分配置不能冒充整机全量兼容 |

具体内部字段变化与ABI=2见[算法规范](../interfaces/control_algorithm_contract_v1.md)。原外部布局不因内部ABI变化修改；动态反馈名字数组按所选关节，固定14维命令和27位LUT保持原语义。

## 4. 单一事实源

- 硬件观测：RobotSystem唯一消费主站SPSC完整快照，向已配置状态接口交接；valid/stamp源端更新，断流冻结。
- 算法参考：原内核真实推进点记录序号/时间，适配同拍交付；轮询心跳不是新参考。
- 执行模式/软停/碰撞/计划：同一内核实际状态，参考结果与实时跟踪/到达分开。
- CM拥有权：标准接口认领/模式切换同步至硬件门控；profile允许不等于已认领。
- 策略：一份控制侧LUT/停止/恢复策略；SDK只转发、查询和做原格式映射。
- 配置：模型/物理参数/算法参数各有唯一维护者，装配冻结实际解析值及来源；动态policy_revision独立于启动digest。

## 5. 来源与工作区

| 仓 | 稳定分支 | 固定源码基点 |
|---|---|---|
| mos_sdk | SDK_V2 | c54fc1190d31de12efd4d692eb1068e4b8283b63 |
| mos_hal2.0 | release/1.0 | 1ed512abbd8215051b552aa8d1269541038989f7 |
| arm_controller | zcl/plan-status-feedback | a24622848f325c426c30ed1c99db2a9129f4515d |
| gripper_controller | main | 8f336cde4da12f64f106acd790b4ce70fc2b1b15 |
| chassis_controller | feature/liyang | f4c29ed3555b785b594fbf7218635d31696c227c |

原 /home/work/project/git_project/mos 只读对照；先按总计划RC-00R从src/UniStackBot导入已有mos_sources/robot_control并统一前缀，随后修改只在新仓和相邻原维护仓的唯一unistackbot分支，保留现有提交及dirty。remote_hal 配套版本另按实际部署绑定，不拿当前 main 的不完整VRData冒充SDK配套版本。

## 6. 一次实现一个终态

生产清单只包含当前终态已实现能力。旧SDK整机循环、原库自主线程、吸收版SDK网关和旧三个solver loader不作为回退路径保留；未实现能力明确不可用。旧仓历史及隔离验证可以保留，不能进入生产装配。

里程碑依次 M1本地15轴→M2实机手臂/腰→M3底盘/全身及第二形态→M4全量兼容。完整压力/ABI矩阵不提前变成框架搭建门槛；直接越权、错误执行、崩溃、失效数据和公共契约破坏必须随使用处修复。

依据：[原代码路线复核](../reports/control_management_route_review.md)、[Humble CM/RM职责](https://control.ros.org/humble/doc/getting_started/getting_started.html)。旧决策前文档已[归档](../history/2026-11-05_single_manager_decision/README.md)，不再作为执行指令。

命名切换是已批准终态：unistackbot_*包、namespace/include/CMake/plugin/launch及跨仓消费者统一robot_control_*；Git分支unistackbot、工作区UniStackBot_ws及原MOS外部接口不变。执行细则和19包映射以总计划RC-00R为准，不创建旧前缀生产兼容层。
