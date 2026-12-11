# 两个 GLM 的执行任务单：单一管理终态

更新：2026-11-06。与[总计划 v2](robot_control_execution_plan_v1.1.md)同版；替代旧“五步小幅收敛”。本文件只分工和交接，不另定义架构。两个终端并行推进到 M1，再统一审核；普通构建、补修、相关回归和交接自行完成。

## 0. H0前置：仓库导入和前缀一次切换

先按总计划RC-00R将源src/UniStackBot当前工作树导入已有src/mos_sources/robot_control；保留目标.git/unistackbot分支。统一19个unistackbot_*包为robot_control_*，并同步原arm_controller/mos_sdk跨仓消费者；旧源树退出colcon发现，工作区UniStackBot_ws名字不改。

此短窗口A独占机械改名，临时覆盖下表的文件归属；B只做不修改冲突文件的来源探测/准备，不在复制中的源/目标两头继续改代码。A合并新增差异并验收发现/独立消费/IDL/插件/launch后交H0，双方再在新仓路径按原分工并行。不覆盖目标.git/已有改动、不复制构建缓存、不引入旧前缀兼容包。

当前本任务单的robot_control_*是目标包名，直到H0有证据前不宣称源码已迁移。新仓包含本计划后，所有后续计划和状态只维护新仓版本。

## 1. 唯一生产路线

薄原 SDK → 原生 ROS 2 → CM 管理的 AlgorithmHost → 无自主线程的原运动内核 → RobotSystem/既有 UDP 后端。一台机器人一套 CM/RM；原 ArmController::start、SDK 整机算法环和旧 JS/WBC 网关不进入这条生产链。

现有数学、装配、硬件和组件成果保留。读取实际代码，不恢复旧文件快照；所有仓分支仍是 unistackbot，不新增 unistackbot-a246228 等第二测试分支，不覆盖另一个终端工作树。

## 2. 文件唯一写入者

| A：内核、契约、CM 宿主与集成 | B：硬件装配、薄 SDK 与业务 |
|---|---|
| mos_sources/arm_controller 全仓：core、adapter、测试、CMake 与说明 | mos_sources/mos_sdk 全仓：BackendClient、公共实现、ROS/pybind/teleop/ROSViz、构建 |
| robot_control_algorithm/control 与其契约/ABI导出 | robot_control_robot_system 与 hardware/*、后端/协议/传动/设备安全机 |
| robot_control_interface 的全部 IDL/CMake | robot_control_bringup、description、products/mos_compat |
| robot_control_controller/algorithm_host 与 runtime；原测试受影响部分 | algorithm_solvers 的 CMake/注册薄壳/腰插件与安装；不重写原臂实现 |
| 最终集成测试、状态表、CLAUDE 和 M1 总报告 | SDK/硬件/配置验收脚本；自己的交接记录；remote_hal 来源探测与匹配 |

B 如需 IDL 增补，把具体字段交给 A；A 如需装配/CMake 改动交给 B。禁止两人同时改适配头、solvers CMake、launch、状态表或共享安装前缀。

## 3. H0完成后开始并行

### A 第一段：RC-00/01 与契约交接

1. 记录工作区 arm HEAD/dirty 与来源，保留现有所有修复。按[算法规范](../../interfaces/control_algorithm_contract_v1.md)发布 ABI=2 目标字段及通道掩码，先让 B 获得可编译头/IDL，不先做完整卸载压力。
2. ArmController 原锁域中落实完整目标校验后提交；保留相同模式计划替代/拒绝/取消事实。
3. 抽 advanceOneCycle，生产内核移除自主线程/start/sleep/CPU 绑定；mode、soft-stop、计划状态继续由真实执行维护。实现同版 ExecutionSnapshot。
4. 适配 step 直接喂观测→推进一次→读快照。显式 kSetMode，普通目标错模式=19；删除 ensureMode/ModeSnapshot/rollback/cache 重放。
5. 适配主体归本仓.cpp唯一实现，注册TU只链接安装库；原start依赖测试改测试侧显式tick，保留断言。输出 q/dq/gravity；装配声明 command 通道、caps 声明 reference 通道并校验子集。MOS PCL 必需 position+effort、velocity 只作参考；ddq 留核心制动，不另加公共 SDK 字段。
6. 在原仓构建/离线验证：不调用单步不自走、N拍推进/停止、坏目标无副作用、同模式替代、恢复不重放；保留原核心测试，更新 docs/robot_control_integration.md。

### B 第一段：RC-00/03 与 SDK 去执行化准备

1. 匹配 remote_hal 的实际头/库/源码；main 没有 mode/timestamp，不能用它假报遥操作可构建。若尚未取到对应包，继续装配/SDK 客户端代码，报告精确缺项。
2. 一份 deploy/2 的 parts/motion 生成 15 轴状态、URDF 命令接口与控制器资源；去掉生产 profile/xacro 手写双源与 legacy 回退。
3. RobotSystem 承接 position+effort、真实 valid/stamp 和 CM 拥有权；板级解析归后端。PCL 资产、方向、换算、非零 tar_tor 对齐 release/1.0；不猜真机 bus4。
4. SDK 的 backend 路径改为唯一业务后端：移除本地 ArmController/底盘/夹爪/HAL 构造与整机主循环。公共方法直接调用 BackendClient，不转发算好的 JointCmd。
5. 原 ROS/pybind 和遥操作保持公共签名/消息/显式模式顺序；只向已选能力提交，状态来自实际后端。旧吸收版 /sdk 网关退出生产装配。

B 不必等 A 全部完成才编码；只在编译/运行消费 ABI=2、native core 产物时等待相应交接。

## 4. H0后另有三次必要交接（不是用户审核点）

| 交接 | 生产者→消费者 | 必须提供 |
|---|---|---|
| H1 契约 | A→B | ABI=2 头与IDL安装前缀、字段/通道掩码、CommandType与错模式19、提交/状态/回执端点；本次摘要与真实路径 |
| H2 可加载算法 | A→B | 无自主线程 core+adapter 成套库/头/主yaml/collision/model；实际库来源与本仓测试命令/结果 |
| H3 可集成业务与硬件 | B→A | 15轴 deploy、腰插件/注册库、硬件和SDK候选前缀、C++/Py/原ROS与遥操作回放入口、状态字段映射 |

H1 只发布一次本批完整内部布局；后续发现必要缺陷由 A 更新同版交接清单并通知 B 重建，不让双方各补一份头。契约变化必须重编全部受影响消费者，不能只用 sizeof/链接成功证明 ABI 相容。

## 5. A 第二段：RC-02 宿主收缩与持续集成

- AlgorithmHost 维持标准 CM 控制器；Runtime 只作 worker/交接/回执工具。五方法同一 worker，插件内核零自主推进线程。
- activate 仅在有效观测后执行；ROS 状态从 worker/RT 整体快照读，不裸读 loaned 接口或给旧 q 重盖有效时间。
- 按 (resource,channel) 映射命令，reference-only 通道进入参考状态。保留独立停止门和合法制动输出，支持实际 CM 接口启停；不要把 CM inactive 当制动完成。
- 终态先入账再通知，模式同步响应在真实调用后采样。正常退出和一次超时保有具备证据；完整 Finalizer/ABI 压力归 M4。
- 持续消费 B 成套产物，在新主链修所属问题；不重新改名/归仓或复制算法。

## 6. B 第二段：RC-04 与原业务闭环

- 模式、目标、停止、恢复、计划、查询均连同一个后端实例；原 future/Action 只是模块结果投影，SDK 不再计算参考。
- SDK connect 不要求未选底盘/头/夹爪配置，也不启动整机；机型/资源/版本错配拒绝运动。
- 参考与真实状态、动态名字数组与固定14维命令/27位LUT分开；缺能力不能补零冒充反馈。
- 旧 ROS Topic 回调异步，C++ bool 确认实际受理；超时不以新 ID 重发。原遥操作输入回放经过原 TeleopManager 和 SDK。
- 交付用户可运行的 launch/SDK/状态/停止说明；配合 A 跑 SM-01～12。B 自己的脚本先归仓，不交 /tmp-only 入口。

## 7. 隔离、构建与进程

双方H0后统一工作根为mos_sources/robot_control，各自使用该仓下.work/single_manager/a和b 的独立 build/install/log，不同时覆盖 mos_sources/.install 或工作区公共 install。H2/H3 提供只读候选前缀给对方；A 用独立 integration 前缀汇合后记录实际 ldd/BuildID/配置来源，禁旧 env.sh 遮蔽。

本地测试使用明确独立的 ROS_DOMAIN_ID/UDP 端口并先查空闲；建议 A 域53、板13086/本地13090，B域54、板13087/本地13091，仅为本地回环。脚本保存自己启动的 PID，退出只处理这些实例，不 broad pkill，不覆盖对方日志。硬件默认 loopback/FakeBoard，不从计划推导真机可运动。

临时宿主开发环境可以验证；统一 lumos-dev 正式构建在 M2 候选前完成，不因此反复阻断代码工作。

## 8. M1 汇合与唯一回报

RC-01～04 就绪后 A 连续完成 RC-05：[总计划 SM-01～12](robot_control_execution_plan_v1.1.md)全部满足，提交 M1_report.md 新增“single_manager_v2”章节、可执行入口、A/B来源和精确限制，状态置 review_ready。执行方不自行置 accepted，不借旧17/17分数关闭新验收。

中途只提前反馈真正影响范围的公共契约冲突、缺少真实模型/配套依赖或设备事实；其余独立工作继续。A/B不用向用户逐项询问是否进入下一小步，也不自行连实机。
