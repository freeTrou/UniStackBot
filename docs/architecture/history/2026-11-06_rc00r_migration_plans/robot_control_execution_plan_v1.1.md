# robot_control 完整执行方案 v2：ros2_control 唯一管理

更新：2026-11-06。用户已确定本路线，直接实施最终结构，分批交付功能，不保留生产双轨。文件名沿用既有链接；本正文替代此前“整件托管原控制器线程”和“只改模式接口”的执行指令。实现状态查[状态表](robot_control_execution_status.yaml)，两个 GLM 的文件归属查[任务单](d3_two_terminal_parallel_plan.md)。

## 0. RC-00R：先复制到 robot_control 仓库并统一前缀

本补充已由用户确定：**将 src/UniStackBot 当前工作树内容导入 src/mos_sources/robot_control，内部 unistackbot_* 统一改成 robot_control_*。** 不只是改仓库目录。此步骤属于RC-00，先串行完成再按A/B分工并行；本方案文中robot_control_*均为目标名，源码尚未因本轮文档更新自动改名。

### 0.1 位置与Git边界

- 源：/home/work/project/git_project/UniStackBot_ws/src/UniStackBot。
- 唯一目标：/home/work/project/git_project/UniStackBot_ws/src/mos_sources/robot_control。
- 已核对目标不是空目录：已有独立.git、空README，分支unistackbot、HEAD=02a1740beb96、采集时clean。执行时再检查；**保留目标.git和远端，不把源.git复制覆盖，不重新git init或覆盖已有工作**。
- 复制源当前实际工作树，包括已修改/新增未提交的源码、文档、配置、必要隐藏工程文件与授权信息；保留文件模式/合法相对链接。源已删除的文件不能从旧HEAD复活。不复制build/install/log/.work缓存及旧安装软链接。
- 记录源HEAD、dirty/未跟踪/删除清单与复制前文件摘要，逐项对账目标；README等同名目标文件有内容时对照合并，目标若已开始实现就合并差异而不是整仓覆盖。源仓历史保留；新仓记录导入来源和摘要，不伪造继承了源仓全部提交历史。
- 所有仓测试分支仍为unistackbot；这是分支名字，不属于包前缀更名范围。不把UniStackBot_ws工作区改名，不改其他原维护仓名称。

### 0.2 一次改名清单

当前19个带前缀ROS包的映射如下，使用同一映射更新目录/元数据/引用，不重新设计包职责：

| 旧包名 | 目标包名 |
|---|---|
| unistackbot_algorithm | robot_control_algorithm |
| unistackbot_algorithm_solvers | robot_control_algorithm_solvers |
| unistackbot_bringup | robot_control_bringup |
| unistackbot_bus | robot_control_bus |
| unistackbot_canfd | robot_control_canfd |
| unistackbot_controller | robot_control_controller |
| unistackbot_demo | robot_control_demo |
| unistackbot_description | robot_control_description |
| unistackbot_gazebo | robot_control_gazebo |
| unistackbot_interface | robot_control_interface |
| unistackbot_moveit_config | robot_control_moveit_config |
| unistackbot_mujoco | robot_control_mujoco |
| unistackbot_protocol | robot_control_protocol |
| unistackbot_robot_system | robot_control_robot_system |
| unistackbot_serial | robot_control_serial |
| unistackbot_sim_control | robot_control_sim_control |
| unistackbot_statemachine | robot_control_statemachine |
| unistackbot_tool | robot_control_tool |
| unistackbot_udp_board | robot_control_udp_board |

同时修改：目录和include安装路径、package.xml名称/依赖、CMake project/target/Config/导出target、C++命名空间和include、ROBOT_CONTROL_*头保护/内部构建选项、库名/导出符号、pluginlib基类包与type/XML/ament索引、launch/Python导入/find_package/get_package_share_directory、yaml的type/模型包引用、xacro find、脚本/测试/容器构建路径、实际产物清单及当前文档。

原仓的跨仓消费者必须同批改：arm_controller适配/测试/RC_CONTRACT_INCLUDE与说明、mos_sdk的find_package/消息include/命名空间/后端客户端。注册名若有旧包前缀则同步；arm_controller_adapter等不带该前缀的注册名无需另改。

不改：ros2_control/controller_manager/hardware_interface等第三方名字、原mos_sdk/mos_sdk_msgs及原公开SDK类型/话题服务Action身份、/sdk/*、/joint_states和CM默认地址、机型/关节名、其他原维护仓、单词unistackbot作为既有Git分支名。mos_compat不带该前缀，暂保持包名及既定退出网关职责。没有另外要求时，不因前缀迁移顺便改类名或压缩robot_control_robot_system等机械映射结果。

历史报告、原接口冻结基线、原上游源码与Git历史保持原字面值；新运行引用不得靠别名包、双份契约头或旧prefix overlay兼容。当前文档在导入后以新仓版本为唯一维护入口。

### 0.3 发现、构建与验收

1. A临时独占迁移涉及的全部机械改名（含原A/B文件）；B在此窗口只做不改这些文件的探测/准备，避免复制期间源树继续变化。若摘要变化，合并新增差异后再交接，不用旧快照盖回新代码。
2. 迁移核对后，旧src/UniStackBot保留为来源参考并以COLCON_IGNORE退出工作区发现；不能让mos_sources的父级COLCON_IGNORE把新robot_control一并遮住。原维护库按既有独立构建安排配置各自忽略范围。
3. 全新build/install/log前缀构建，不能复用旧CMake缓存、旧ament索引、旧.so/sidecar或source旧install来补包。命名变化是既定ABI=2换装的一部分，全部跨仓消费者重编，不声称旧命名ABI兼容。
4. 输出唯一rename_map和来源/引用清单；colcon list对新仓与工作区分别检查：19个robot_control_*包各出现一次，新生产发现集中无unistackbot_*；mos_compat等原本不带前缀者按原名存在。
5. 至少验证CMake/契约独立消费、IDL生成及SDK消费、pluginlib发现/实际加载、xacro/launch包路径解析；纯文本rg只能作辅助，历史/冻结资料中的旧字样不算运行漏改。H0只验命名/引用闭合，不要求尚未实现的单步/SDK功能先通过；既有功能缺项留RC-01～05，迁名新增的缺包/符号/插件错误当场修复。
6. 发布H0：目标仓路径、目标HEAD/dirty、rename_map、候选前缀与命名验收；之后A/B都只在src/mos_sources/robot_control及相邻原仓继续RC-01～05，不再向旧UniStackBot双向同步。

这是统一命名的前置步骤，不增加一个迁移架构或额外审核轮次。移植文件/改名未执行前，只能登记todo；不能因为目标仓存在就标迁移已完成。

## 1. 已确定的终态

**一台机器人一套 ControllerManager / ResourceManager（CM/RM）；每个部位是它管理的控制器实例。** robot_control 是控制仓，不另建控制服务器、管理进程或同功能接口包。

- CM/RM 唯一管理控制器/硬件生命周期、资源认领与释放、控制器切换和 read→update→write。
- AlgorithmHost 保留为标准 ControllerInterface；ControlAlgorithm 保留为唯一计算插件接口。Runtime 收缩成该控制器持有的工作线程、快照和回执工具，不能作为另一套独立启停/资源管理系统运行。
- 原 ArmController 变为外部单步推进的运动内核，生产中无自主线程、sleep、CPU 绑定或 start 入口。规划、HQP/WBC、碰撞、重力、数值制动和必要运动状态继续用原实现。
- 薄 mos_sdk 只做原公共 API、原 MosRosInterface/pybind、遥操作输入转换、状态缓存和回执投影。它不创建 HAL、原控制器、规划器或整机参考循环。
- RobotSystem 是硬件组件；总线/协议/传动/设备状态机通过既有后端提供。总线 I/O 线程可以存在，设备所有权和启停归硬件组件。一条物理连接只有一个拥有者。
- 当前生产硬件路径继续使用已有 UDP 后端；release/1.0 为对拍与参数依据。不同时开发一条“封装 MosHal”生产路径，也不把 BackendClient 当成远程 MosHal。
- 配置只需用户选 robot、parts/motion 和连接后端。各原仓维护自己的参数，装配器生成资源与控制器配置，用户不维护多份相同开关。

```mermaid
flowchart TD
  APP[原 C++ / Python / ROS 业务及遥操作] <--> SDK[薄 mos_sdk：原外部面]
  SDK <-->|原生 ROS 2：业务目标、真实状态、结果| HOST
  subgraph RC[robot_control]
    CM[唯一 CM / RM] --> HOST[AlgorithmHost 控制器实例：arms、torso 等]
    HOST <--> CORE[ControlAlgorithm：原仓无自主线程的运动内核]
    HOST <-->|状态与命令接口| SYS[RobotSystem 硬件组件]
    CM --> SYS
    SYS <--> BUS[总线 / 协议 / 传动 / 设备保护]
  end
  BUS <--> ROBOT[机器人或 FakeBoard]
```

“一个管理体系”不等于只剩一个状态机或一个线程。运动模式、OTG 进度、QP 热启动、制动阶段、设备握手各有局部状态；它们在所属控制器/硬件组件内只有一个事实生产者。上层缓存不再次执行或裁决同一状态。

## 2. 原代码依据、保留成果与来源

原工程 /home/work/project/git_project/mos 只作对照。RC-00R完成后，工作源码统一在 /home/work/project/git_project/UniStackBot_ws/src/mos_sources/robot_control 及相邻原维护仓；旧src/UniStackBot只作来源对照。所有修改基于已有unistackbot测试分支和dirty，不reset、重拉覆盖或新建第二测试分支。

| 原仓稳定来源 | 固定基点 | 源码事实与改造接缝 |
|---|---|---|
| mos_sdk / SDK_V2 | c54fc1190d31 | src/mos_sdk.cpp:474 整机循环、1037 模块构造；公共方法直接调用算法。替换整个执行面，不只替 HAL |
| arm_controller / zcl/plan-status-feedback | a24622848f32 | src/arm_controller.cpp:471 自主循环、663 start；PlanningController/WbcSolver/CollisionConstraints 已可逐步调用 |
| mos_hal2.0 / release/1.0 | 1ed512abbd82 | socket_node.cpp:380 编码、462 PCL limit_vel、471 解码；作为已有后端的完整参考 |
| chassis_controller / feature/liyang | f4c29ed3555b | update(input) 接收 dt/反馈/Twist；保留运动学、规划、摆舵与减速状态机 |
| gripper_controller / main | 8f336cde4da1 | 比例到电机目标的映射可复用；HandController 是占位，不等于灵巧手已实现 |

现有配置装配、UDP V2、SPSC 交换、JSB/EEB 健康、原算法适配、输入边界/替代/停止修复及正式安装导出保留，按实际改动扩展。旧 M1 17/17、mock 29/4 等是旧执行链的历史证据；本路线完成后新增成绩，不能改标为已验证无自主线程的新链。

配套 remote_hal 另有版本缺口：当前原目录 main@83584f864f0e 的 VRData 没有 SDK 使用的 mode/timestamp。已读引用中 feature/trro-mode@bf0ce2ae73e3 等含这些字段，但不能据此随意改基线。RC-00 核对实际 pkg-config/安装包来源，绑定匹配源码再放入 mos_sources/remote_hal 的 unistackbot；控制主链可先行，原遥操作验收前必须关闭。源码副本清单是时点记录，不代替当前 HEAD/dirty 和实际加载库检查。

详细证据见[路线复核](../../reports/control_management_route_review.md)。release 构造器中的旧查询循环已注释，不能继续拿“构造期 1000 次查询/退出进程”否定该基线；本方案选择已有 UDP 后端是为了单一路径和复用已完成工作。

## 3. 按仓/模块的最终职责

| 修改位置 | 必须完成 | 生产中退出 |
|---|---|---|
| arm_controller/src、include | 抽取单周期、校验后提交、真实同版快照、按模型绑定与外部关节观测 | 原自主控制线程、定时器、CPU 绑定及 start 路径 |
| arm_controller/adapters/robot_control | 五方法直接调用同一内核；按名映射；输出所需通道及结果；说明/测试随仓 | 隐式切模式、快照回滚/旧目标重放、内部原库线程等待 |
| algorithm/control、interface | 复用五方法及现有命令/参考结构；一次更新所需状态、ABI 和 ROS 映射 | robot_control_interfaces 重复包、重复 C++ 契约 |
| controller/algorithm_host、runtime | CM 委派生命周期、单 worker、RT 快照与最终参考校验、状态/账本 | 可独立启动的第二管理器；worker→原库线程的双层推进 |
| RobotSystem、bus/backend/protocol/statemachine | 同版健康、CM 拥有权、position/effort 通道、后端私有解析、最终门控 | 通用层 MOS 名字/槽位/模式分支；旧 HAL 直连 |
| bringup、description | 一份 deploy 派生逻辑资源、URDF 接口、控制器名单、后端库存与引用资产 | profile/xacro/控制器手写重复权限；隐式 legacy 回退 |
| mos_sdk | 公共方法→BackendClient 业务调用；原消息/绑定/遥操作/监控保留 | 本地 ArmController/底盘/夹爪执行器、HAL 持有、500Hz 整机参考循环 |
| products/mos_compat | 只保留有用启动/部署和调试工具；生产 /sdk 由原 MosRosInterface 提供 | 吸收版消息网关、旧 JS/WBC 路由、请求值伪装状态 |
| chassis/gripper 等原仓 | 同一 ControlAlgorithm 适配；参数和算法由原维护者维护 | 另建 ChassisSolver/WholeBodySolver/IkSolver 生产接入路线 |

M1正式支持清单为MOS臂腰；未迁完的其他机型旧launch只作隔离开发验证，不作为新生产入口或回退，RC-07接入后才进入统一支持清单。

旧仓、数学源码与 Git 历史保留。旧仿真/验证工具若还需运行，放在明确隔离的开发目标，不能被生产 launch、默认装配或发布清单选中。未实现的能力明确拒绝，不自动回退旧控制链。分批交付不改变这一终态。

## 4. 必须固定的工程接口

### 4.1 原运动内核：只抽运行边界，保留算法

在原 ArmController 类中新增 advanceOneCycle()（命名在本方案中固定）：执行一次原 loop 内的头/制动/运动分支，不启动线程、不 sleep；其 dt 取 configure 时已经一致校验的固定算法周期。停止分支必须每拍继续推进。

- 将原 loop 体机械抽出再整理控制流，保留原计算次序与数值行为；不要分别复制四种模式到宿主。原测试/示例中依赖start的部分改为测试侧显式tick，保留原行为断言，不能删测试绕过编译。
- 提供同版 ExecutionSnapshot：原 ControlResultStamped、真实 Mode/SoftStopState/CollisionStatus、当前 PlanStatus；由真实推进点记录生产序号/时间。模式查询不靠上次请求值。
- 原库可保留原生 sequence/PlanReceipt 及其不可变参考结果；它们是同一任务的模块结果，不再增加第二次规划。框架账本只是关联/恢复这份结果。
- 目标完整格式、名字、限位和速度检查先于任何重锚/模式/目标变化；setPlanningJoint 的拒绝不能先破坏在途规划。先修这个原库接缝，再删除适配回滚。
- kSetMode 显式映射原模式；普通目标只检查实际当前模式。错模式=19 NotReady，格式错=18，未支持=17，软停锁存运动=13；detail 说明当前/期望值。保留原不可达笛卡尔伺服的保护行为，不重放旧目标改变基线。
- 解除名字耦合，复用现有名序/末端出口。MOS 14 轴/双臂原子组可作为当前实现能力，不能写入通用宿主。头/相机不是臂计算必需时不强制初始化；必要碰撞几何和观测不可省略。
- 生产构建移除 start/loop 线程实现及其调用者；原 SDK 公共 API 不要求保留原库内部 start API。原独立示例改为外部显式循环，历史对照直接用固定 Git 基点，不留运行时旧新选择器。

适配主体在本仓.cpp中唯一实现，头只保留声明；框架注册TU仅注册并链接该安装库，不再靠inline头在注册库生成第二份实现。随本批必要改动完成，不另起纯重构批。

算法维护者交付同一仓内构建/调用文档和测试，不新增“新架构数学副本”。

### 4.2 唯一计算插件与 ABI

configure / activate / submit / step / deactivate 五方法保留；它们是 CM 控制器委派的计算对象调用，不构成另一套资源生命周期。**插件及运动内核不得自建推进/停止管理线程**。五方法由同一非 RT worker 串行执行；插件不认识 CM、ROS 节点、总线或 LoanedInterface。

- 原适配 step 先同步有效观测，再 advanceOneCycle，再读同版快照；停止期间观测不断。activate 只用真实观测初始化，不 start 线程。
- InterfaceReference 已能表达位置、速度、力矩/前馈；按通道绑定，不能忽略 channel，也不能只按 resource_index 覆盖同一个 position；装配声明实际 command 通道，能力声明可用 reference 通道，两者校验后区分 reference-only 输出。
- CycleOutput 一次补齐真实模式、原软停和碰撞事实的最小字段；已有参考序号/时间/结果端口继续复用。与 ControlState/SubmitCommand 响应同批对齐，细项见[算法规范](../../interfaces/control_algorithm_contract_v1.md)。内部 ABI 目标=2，全部消费者重编；外部 mos_sdk_msgs/SDK 布局不变。
- 非计划命令 module_sequence=0；每次实际 Accepted 才推进命令代次。输出参考 epoch/时间只在真实新生产点绑定，NoNewReference 不刷新旧参考年龄。仅模式变化也须有真实状态/同步应答。
- PlanResultDelivery 必须在 worker 中先入账、再发布通知，不能只经“最新参考”覆盖通道。拒绝、被替代、取消、执行失败分开。

### 4.3 CM 控制器与线程

- 一台机器人一个官方 ros2_control_node。arms_host/torso_host 是同一 AlgorithmHost 类型的实例；M1 普通资源分别为 14 臂轴/1 腰轴，禁止旧 JS/WBC 同时认领它们。
- on_configure 的非 RT 准备完成参数/ABI/插件加载、预分配及 worker configure。on_activate/on_deactivate 按可能位于实时切换路径处理，只做有界检查/提交，不创建、等待、析构或 join worker。
- CM 激活后可以处于 Ready 未锚定；首份有效必需观测才由 worker activate。未锚定不受理运动。硬件初值不等于有效观测。
- 每个实例一个 worker 直接计算，原库零推进线程。沿用固定算法周期，与 CM 周期/降频规则明确一致；不得同时有原库定时和宿主定时推进，不突发补跑欠账。对超期与旧输出有可配置失效判据。
- RuntimeContext 只保存 worker/插件/快照/必要回执；无独立系统状态服务器、资源认领或 ROS 生命周期服务。实际 ControllerState/执行模式各有唯一真源，上层只是快照。
- update 只读同版观测并交接参考；ROS 定时器只读自己的快照，不能无同步读 LoanedInterface，SPSC 不能增加第二读者。
- 常规停用先请求受控制动，继续 active 直至相应完成条件，再走 CM 停用。直接 CM 停用/硬件故障必须进入设备 idle/quick_stop 策略，不能宣称完成了平滑制动或实测停稳。
- worker 未退出时禁止卸载其对象和代码；复用现有保有/回收机制，在非 RT join 后释放，不 detach、不捕获已卸载控制器 this。完整卸载压力后移；本批至少验证一次正常退出和一次超时保有，不能以裸 join 充数。

### 4.4 停止、拥有权与故障

CM 决定接口谁拥有；RobotSystem 通过标准 prepare/perform_command_mode_switch 等已有机制同步实际接口启停，不能只看 profile 允许就给 kRun。position＋effort 是同一个控制器为同一关节认领的组合，不是两个写者。

普通运动允许集 = selected_motion ∩ CM_owned ∩ healthy − policy/stop/fault_inhibit。停止入口有独立于慢 submit 的原子屏障；旧普通参考立即失效，当前事务的合法制动/保持仍可通过。失鲜参考、恢复前旧目标不可重放。

整机停止/LUT/恢复是一份控制侧策略，复用现有控制设施；SDK 只请求/查询。原 MOS 27 位 LUT/归一化故障语义保留，经名字映射到本次资源；不是拿 error_raw 直索引，也不以 15 轴裁短外部 LUT。局部依赖失效按依赖组停止，原全局急停语义仍覆盖当前运行的全部相关部位。

分别记录入口门控、模块开始制动、参考停止、实测停稳；不以 CM inactive 或参考序停增冒充停稳。设备握手、硬件模式、PCL 参数、反馈失效窗口及保持策略由后端/机型证据决定，不能用一个全局默认替代。

### 4.5 硬件与参考通道

| 通道 | MOS 首版处理 |
|---|---|
| 反馈 position/velocity/effort | 实际解码及单位映射；伴随 valid、原接收 stamp/source 身份，不给旧数据重盖时间 |
| 参考 q | 原算法输出→位置命令接口→NodeCommand.position |
| 参考 dq/ddq | 保留源值与有效性供状态/算法使用；PCL 不把 dq 当 tar_vel |
| 重力前馈 gravity | 原算法输出→同一控制器认领 effort 接口→NodeCommand.tau→PCL tar_tor；单位/方向/量化对拍 |
| PCL tar_vel | release/1.0 YAML limit_vel，不能用 URDF max_velocity 或参考 dq 冒充 |
| lift | TX/RX 独立变换；绝对高度＋speed_rate 保留，rate=0 为停止推进/保持意图；真机保持策略依现场确认 |
| 电机错误/温度/使能/控制状态及通信统计 | 硬件诊断源→控制侧策略/SDK 状态，支持与有效性明确；不由臂插件伪造 |

独立对拍参考冻结release/1.0@1ed512a的合法输入表达式，FakeBoard与新codec不能互为唯一证据；旧67a0a0c参考仅保留明确跨ref成立的历史结论。期望量化值按相同浮点类型/原算式推导，不靠十进制心算，不复刻越界或未定义行为。

URDF 声明、导出、认领和写入按 (joint, interface) 校验。M1 有 15 个关节；臂 position＋effort 的命令接口条数不是 15，不再用接口条数冒充轴数。PCL 上 effort 表达前馈，不因此切换驱动为纯力矩模式。

后端继续复用现有总线、协议、安全机工厂。MOS 槽位/kind/模式字/PCL 校验归 UDP 后端与协议；通用 RobotSystem 不解析这些字段。公共配置通过现有参数/资产引用传递后端私有值，清理 MasterConfig 中板级内容对通用消费逻辑的泄漏，不新建第二总线基类。

### 4.6 SDK、ROS 与状态

所有公共方法和原 pybind/13 命令 Topic/9 Service/3 Action/7 msg 以 c54fc11 固定基线逐项对账。框架内部类型只放 robot_control_interface；对外仍是原 mos_sdk_msgs。内部规划统一使用现有 SubmitCommand/Receipt/State；原三个外部 Action 投影到同一任务，不再另建一套内部 ExecutePlan Action。

- setControlMode 直接提交显式模式；同步应答携真实模式，保证紧接 getControlMode 读真实值。普通目标不自动选模式，宿主激活也不代选。
- setJointServo/CartesianServo/Plan 直接提交业务目标。BackendClient 不再接收算法算好的整机 JointCmd，不保留 setRobotCmd 作为后端契约。SDK构建解除HAL/arm/chassis/gripper执行库的强链接；公开core::PlanReceipt等别名所需头继续同源安装/导出，不为保留类型而启动或强载入计算栈。输入/日志依赖按实际用途保留。
- 原 C++ bool/receipt 等实际受理；ROS Topic 回调异步转交同一后端，不阻塞执行器。服务超时是“受理未确认”，不能谎报算法已拒；同 request_id 查询/恢复，不以新 ID 重发。完整断连矩阵归 M4，本地须有超时不重复执行验证。
- 模块原生 sequence 与请求 ID 在实际 Accepted 后绑定；原 future 是模块不可变参考结果的投影，宿主不二次完成/规划。Action、实时 PlanStatus 和 target_reached 按原语义分别映射，不能把实测到达改成 future 完成条件。
- SDK connect 建立客户端/能力与机型核对；disconnect/析构原有停控含义通过后端停止请求及CM/RM安全策略承接，不能只关订阅而让旧目标继续。SDK不直接拥有/销毁硬件或杀CM；MosRosInterface作为观察门面的停止仍按原语义不暗中取消运动。
- 实测/FK/模式/软停/碰撞/计划状态从所属控制器/硬件源取值；ROSViz 保留外部名字/坐标系/QoS。相对 TCP 变换只在适配唯一点执行，顺序与原实现一致。
- 原 zero_plan_guard 等兼容受理约束逐项保留：作为无状态输入校验，读取后端真实腰位与已受理腰目标快照，不在SDK重建body_pose控制状态；原WaistFeedback的速度方向/推导要对照实际解码核实，不能直接丢弃已有补偿。MOS特定约束留兼容适配，不写进公共宿主。
- 原 TeleopManager 与输入映射继续复用，显式切模→回读→目标同步；仅向本次可用部位提交。未选头/底盘/末端不发送且不伪成功，可用性来自后端装配，不再手填一个 teleop 部位开关。

**动态状态与固定载荷分开**：本次逻辑 joint_names/JointState 只包含选中的 15 轴；不能补成 27 轴假实测。原固定 14 维臂命令、27 位 LUT、枚举/消息字段保持原样。部分配置不能宣称依赖整机所有部位的旧业务已完整通过；完整配置在 M3/M4 验证其原行为。

ControlState 复用既有消息，补齐真实模式/软停/碰撞及按名参考 q/dq/前馈；ddq 留原内核用于制动，不强行增加原SDK没有的字段。实测数组与参考数组必须分别有明确名字、时间及有效性，不把参考填入真实反馈。电机诊断在硬件侧出口，不塞入计算插件契约。字段映射和未选能力必须写入 M1 报告。

## 5. 一份简单配置与多自由度腰

用户入口保留 deploy/2，典型部位选择片段如下；完整本机模板同时明确 mode 与后端连接，见配置 schema：

```yaml
schema: deploy/2
robot: mos_p20
parts:
  arms: {motion: true}
  torso: {motion: true}
```

本机的资产引用和后端端点住同一部署文件/机型默认目录；用户只改选择与必要连接值。拓扑/标定/传动和原仓私有参数由维护者提供，不要求操作者同步改 profile、xacro、controller 列表、算法数组或 HAL enable。

- 未选部位：无逻辑命令/反馈；已选 motion=false：有真实反馈、无普通命令接口和对应运动控制器。全部已选部位均motion=false也应能只读启动，不因运动允许集为空而拒绝硬件观测。
- 整板物理库存仍完整，未选不等于空槽/不存在；安全输出由设备策略决定。kUnused 只代表明确 reserved。
- 依赖观测若未选中，不偷偷补装部位或填零。模型明确为固定几何的部位按模型计算；否则拒启并指出缺失依赖。
- rviz 完整模型的显示辅助数据单独发布/命名，禁止补零回灌权威 /joint_states 或算法输入。
- 各仓参数仍各仓维护；装配解析后冻结有效配置，启动输出实际路径/摘要/周期/拥有者。现场资产不被升级包覆盖。

第二款 torso 是 3 个具名关节，不是 MOS height 的另一个别名。通用配置/接口现在就按关节组设计；新增模型接入只增加机型资产及所需后端/算法实现，不改公共宿主。原 WBC 把腰锁 neutral，setWaistState 仅影响碰撞：若折叠腰旋转臂基座，维护者还须更新 FK/Jacobian、目标参考系与重力方向。先按独立 torso 控制＋外部观测建模；只有真实算法要求联合优化时，才由一个实例认领臂腰并集，独立实例退出，绝不双写。

## 6. 工作包与依赖（最终结构，非双轨迁移）

| ID | 执行内容/交付 | 依赖 | 负责人 |
|---|---|---|---|
| RC-00 | 先完成RC-00R：导入目标robot_control并统一19包前缀、跨仓引用与发现/构建；再记录来源、匹配remote_hal和隔离前缀 | RC-00R先串行，H0后A/B并行；不触设备 | A负责迁移，B配合；各自来源A汇总 |
| RC-01 | 原 ArmController advanceOneCycle、同版快照、校验后提交、移除自主运行；适配与本仓文档/测试 | RC-00 原臂来源 | A |
| RC-02 | ABI=2/内部字段一次落位；AlgorithmHost/Runtime 委派生命周期、单 worker、真实健康/状态、命令通道、停止与退出 | 契约可先发布，最终消费 RC-01 | A |
| RC-03 | 15轴单一装配；完整硬件通道/PCL/CM拥有权；后端边界/诊断/资产引用；launch 输出配置 | RC-00；接口定义后与 RC-01 并行 | B |
| RC-04 | 真薄 SDK、原 ROS/Python/遥操作/监控接同一控制器；替换旧 /sdk 网关；生产旧入口退出 | 契约后可写；运行需 RC-02/03 | B |
| RC-05 | 干净来源集中整链、调试入口/退出、针对性回归、M1 总报告；清除生产旧链和开关 | RC-01～04 | A 汇总，B 修自己的范围 |
| RC-06 | lumos-dev 正式候选与 F0；MOS 实机手臂→腰→组合，设备参数/停止与回退证据 | M1 审核及现场条件 | A/B；现场操作者执行 |
| RC-07 | 同一接口接原底盘/头/夹爪/灵巧手；三自由度腰机型模型/装配证明；底盘→全身 | M2 对应结论；无硬件部分可离线先行 | 按模块分工 |
| RC-08 | 全外部面、真实旧业务、二进制ABI、时序/故障/持久化/升级回退、全部功能验收 | RC-07 对应能力到齐 | A/B 汇总 |

硬顺序：原库校验分离 → 无自主线程核心＋显式模式 → 删除适配回滚；契约及通道映射 → A/B 同版产物 → 最终 SDK 整链；本地通过 → 对应实机。不能先删除补偿再希望后续校验补上，也不能用临时绕过宿主的直连脚本作为交付。

原 D0～D7 ID 继续作历史范围索引：RC-01/02=D3，RC-03=D2/D5必要硬件接缝，RC-04=D4，RC-05=D5首版，RC-06=D6臂腰，RC-07=D3/D4其余及D6底盘全身，RC-08=D7。D1 仍基础收口，不重开演示插件/包归属研究。

## 7. 四个大里程碑与验收

### M1：本地单一管理的双臂＋腰调试版

当前里程碑。完成 RC-00～05 后一次审核；中间自测通过就继续，不逐项申请批准。现有 M1_report.md 保留旧成绩并追加本路线章节，不覆盖旧记录。

| 验收 ID | 最小可复验条件 |
|---|---|
| SM-01 唯一管理 | 新仓robot_control与命名验收通过、无旧prefix产物回退；一个CM、一条板连接；SDK 无原执行器；核心无自主线程；旧 JS/WBC/吸收网关不在生产装配，记录实际加载库 |
| SM-02 单步核心 | 不调用 advanceOneCycle 参考不自行推进；调用 N 拍按原 dt 推进；原 OTG/WBC/碰撞测试仍通过；停止也只随单步推进 |
| SM-03 装配 | arms＋torso=15逻辑关节；未选部位无实测条目；motion=false保留反馈且无普通命令面，全部motion=false可只读启动；同关节多通道归同一拥有者 |
| SM-04 锚定/观测 | 有效非零姿态初始化；缺必需腰观测拒绝；断流 valid撤销、源时间冻结、相关链停止，恢复不复活旧目标 |
| SM-05 模式/受理 | 显式模式同步回读；错模式19；同模式超限计划真拒绝且旧计划继续；坏长度/NaN/未知资源拒绝无副作用 |
| SM-06 运动 | 关节伺服/规划、一条域内笛卡尔成功；腰绝对高度确实变化且反馈进模型，rate=0有明确保持/停止推进证据 |
| SM-07 输出通道 | q、gravity到位置/effort接口和最终帧；PCL limit_vel来自正确资产；位级/量化对拍包含方向与非零前馈 |
| SM-08 任务结果 | 受理/拒绝/替代/取消/失败/参考完成可查；结果通知丢失可从账本获取；future完成一次且不等待实测到达 |
| SM-09 停止/停用 | 慢submit不挡门控；当前合法制动输出可通过，旧代次不能复活；重复Stop可确认；普通Resume不绕过Recover；退出无裸join阻塞RT |
| SM-10 原SDK | 原C++/Python及原mos_sdk_msgs代表性臂腰调用和disconnect停控通过；setMode后立即get真值；SDK目标只规划一次；ROS Topic异步/服务实际受理 |
| SM-11 原遥操作/显示 | 原TeleopManager经SDK实际驱动臂腰，可用有身份/时间的输入回放；未选部位不发；真值、参考和显示辅助无回环 |
| SM-12 交付 | 入库参数化脚本、一次从构建安装到启动/操作/停止/退出的演练、受影响回归、实际限制及来源总报告 |

测试入口固定交付到 test/single_manager/（新建，非声称已有）：build.sh、run_local.sh、verify_local.py，统一支持 --deploy；退出码传播失败。复用已验证工具，禁止只交 /tmp 会话脚本或靠模糊 pkill 清全机进程。

目标使用方式（RC-05 实现并实跑，发布时填充真实资产路径）：

```bash
bash test/single_manager/build.sh --deploy <deploy.yaml>
bash test/single_manager/run_local.sh --deploy <deploy.yaml> --fake-board
python3 test/single_manager/verify_local.py --deploy <deploy.yaml>
```

launch 继续复用 sdk_machine.launch.py 的 deploy 入口，启动官方 CM＋薄 SDK/原 ROS 门面＋所选硬件/广播器；machine_main 若保留只做有用业务/启动，不再构造吸收网关或另开 CM。现有 mock 29/4 仅作隔离历史回归，4 个存量失败不自动关闭，也不作为新链等价证据。

### M2：MOS 实机臂腰

RC-06。正式产物在 lumos-dev 重建并绑定镜像/库/配置；容器验证不阻塞前期源码开发，但部署候选必须在统一环境验证。F0 取得实际 HAL yaml/固件模式/PCL参数/升降方向与零偏/标定模型/设备保持与停止、原启动及业务依赖版本。

顺序固定：只读反馈与名序/单位检查 → 双臂受限运动与停止 → 腰独立控制/停止 → 臂腰组合碰撞与失效验证。配置首测仍为双臂＋腰；按阶段开放运动权，不为每步再加一套手写配置。未知真实 bus4 模式不能用 FakeBoard 的 0x04 替代。部署/启动真实设备必须按用户现场安排执行，不由本计划自动发设备运动命令。

### M3：底盘→全身与第二形态

RC-07。底盘复用原 update/轨迹/运动学/摆舵状态；将 Twist 与反馈按名绑定，超时在控制侧判定，原运动阶段不重写。头部 Ruckig及既有头碰撞判定从原臂库提取为独立无线程模块，以有效臂/腰观测更新几何；不能只搬插补丢掉保护，也不跨worker共享可变WBC对象。臂只观测必要头姿；各实例按同一CM管理。夹爪复用比例映射；灵巧手依 release 独立 0x12 帧及真实固件证据接入，离散通道不伪装 rad。

第二形态先验证命名/关节数/部位缺席和相同宿主可用；stationlite 仿真资产只能证明装配，不证明真实 CANFD。新折叠腰机型需真实模型和参数后做 FK/碰撞/重力对照。未知拓扑不预写额外算法平台。

M3 所有生产算法入口统一 ControlAlgorithm；旧三个 solver loader 消费者转为内部数学复用或退出生产构建/插件清单。全身指已确认过的功能组合，不擅自新增全身联合优化目标。

### M4：全量兼容与发布

RC-08。按固定基线逐文件核对公共头、pybind、IDL/身份、QoS/TF/状态/安装配置入口；原业务源码不改的完整启用配置回归，旧二进制 ABI/配套库单独验证。完成账本边界/断连重启/异常超时、并发与性能、配置策略持久化、安装升级/回退及全部已承诺功能。完整 ABI 指纹与卸载压力在此收齐，不提前变成 M1 的研究项目。

## 8. 执行纪律与交付

- 各小步连续实现、构建、相关测试；只在大里程碑回报审核。直接错误控制、越权、崩溃、数据竞争和外部契约破坏在本批修；无关功能/压力矩阵记账。
- 产物和实例先隔离再汇合；只清理本次创建并登记的 PID/端口，禁止按宽泛命令模式杀他人进程。两终端不同时写共享文件/前缀，详见任务单。
- RC-01 原算法测试、RC-02 协议/ABI编译、RC-03 输出对拍、RC-04公共API、RC-05整链各有直接验证，不写大量镜像实现的测试，也不重复重跑无影响的旧报告。
- 记录代码完成、本地通过、部署、实机通过四层；本计划批准的是实现路线，文档更新不代表代码已完成。未经验证不把任何目标字段写成当前事实。
- 每个里程碑报告包含：最终改动/退出入口、源码与实际产物来源、逐项验收命令/结果、未覆盖能力及下一步；现场数值不能靠猜测补齐。

接口细项分别见[算法规范](../../interfaces/control_algorithm_contract_v1.md)、[生命周期](../../interfaces/lifecycle_and_safety_contract_v1.md)、[内部ROS](../../interfaces/robot_control_ros_api_v1.md)和[迁移清单](../../interfaces/migration_change_list_v1.md)。本轮单一管理条款覆盖它们的旧“原模块自带线程/整件托管”措辞；字段语义按更新后的对应正文执行。冻结外部基线和历史证据不改。

CM/RM 职责依据 [Humble 架构](https://control.ros.org/humble/doc/getting_started/getting_started.html)；实时回调与接口声明依据[控制器开发说明](https://control.ros.org/humble/doc/ros2_controllers/doc/writing_new_controller.html)；硬件生命周期和模式切换依据[硬件组件说明](https://control.ros.org/humble/doc/ros2_control/hardware_interface/doc/writing_new_hardware_component.html)。不依赖未核实的更新版异步控制器特性。
