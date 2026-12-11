# CLAUDE.md

## 本仓最新口径（高于旧日志/内置模型约定）

- **日志组件**：本仓统一保持自研 `unistackbot_common/ulog`（不采用 `unistackbot_common/mos_log`），所有仓内 C++/CMake 的 `mos_log` 改动按任务单完整回退到 `ulog`。
- **模型资产**：移除本仓内置 `unistackbot_description/mobile_manipulators/mos_p20/`（含 URDF/xacro/STL meshes）及 `unistackbot_description/config/rviz_mos_p20.rviz`，后续 MOS 模型仅通过外部路径提供。
- **Codex 执行入口**：见 [Codex 本仓整理任务单](docs/architecture/plans/codex_repo_cleanup_and_ulog_task.md)。执行时**严禁**对混合修改文件做整文件 `git checkout`/`git reset`，必须保留 `AlgorithmHost`/JSB&EEB 健康/`sim_control` `initial_value`/硬件协议等既有有效 dirty 改动。

## 当前唯一入口

用户已确定：**ros2_control唯一管理，原算法复用且无自主推进线程，SDK只提交业务目标；不要过渡设计或生产双轨。**

1. 读取[完整执行方案v2](docs/architecture/plans/robot_control_execution_plan_v1.1.md)。
2. 查[状态表](docs/architecture/plans/robot_control_execution_status.yaml)，本轮任务RC-00～05；historical_tasks和旧17/17仅为历史证据。
3. 按[两个GLM任务单](docs/architecture/plans/d3_two_terminal_parallel_plan.md)的A/B文件归属连续执行，H1/H2/H3自行交接，M1的SM-01～12齐备后统一回报，不逐小步等待确认。

## 先完成仓库与命名切换

执行总计划RC-00R：把旧src/UniStackBot当前工作树导入已有src/mos_sources/robot_control，保留目标.git和unistackbot分支；19个unistackbot_*包及所有跨仓引用统一为robot_control_*，ROS外部mos_sdk_msgs等身份不变。目标存在不等于已迁完。

A先独占机械改名，B做无冲突准备；发现/独立消费/IDL/插件/launch验收并发布H0后，双方只在新仓继续。旧源树保留并退出colcon发现，不复制构建缓存，不留旧prefix别名包。总计划含完整映射。

## 固定架构

- 一台机器人一套官方CM/RM；AlgorithmHost是ControllerInterface，Runtime仅持worker/快照/回执工具。
- ControlAlgorithm五方法同一非RT线程串行；原ArmController按advanceOneCycle推进，不start、不sleep、不自建控制线程。
- 原OTG/WBC/HQP/碰撞/重力/制动复用，先原库validate-before-commit再删除适配回滚；显式kSetMode，普通目标错模式19。
- 薄mos_sdk不创建HAL/臂/底盘/夹爪执行器，不运行整机参考环，不再将已规划JointCmd发给宿主再次规划。
- 框架内部类型统一robot_control_interface；原C++/Python/ROS与mos_sdk_msgs身份保留。内部ABI目标2，全量重编，实际实现以代码为准。
- 一份deploy/2选parts/motion，用户不再同时改profile/xacro/控制器名单。首版15关节控制＋反馈，臂position+effort归同一拥有者；接口条数不是轴数。
- 未选无逻辑状态，已选motion=false仍反馈；固定14维命令/27位LUT不裁短，不补零冒充真实反馈。
- torso支持具名多关节，第二机型3DoF折叠腰涉及FK/目标系/碰撞/重力一致性，不只扩一个高度数组。
- 生产不加载旧JS/WBC/吸收版SDK网关或旧solver入口；旧仓/历史/隔离测试保留，未实现能力明确不可用，不自动回退。

## 来源与工作纪律

RC-00R完成后修改仅在UniStackBot_ws/src/mos_sources/robot_control及相邻原维护仓的已有unistackbot分支；/home/work/project/git_project/mos只作稳定源码对照。保留现有HEAD/dirty，不stash/reset/重拉覆盖或另起第二测试分支。

A独占arm仓、契约/IDL、CM宿主/runtime与最终状态；B独占SDK、硬件/RobotSystem、bringup/description/products和solvers构建/腰插件。共享文件改动交写入方，不并发覆盖前缀。具体以任务单为准。

只清理本次登记的PID/端口，不宽泛pkill、不动另一个终端进程。当前任务为本地/FakeBoard，不自行连实机或猜bus4/PCL参数。lumos-dev正式候选在部署前验证，不能反复阻断源码阶段。

直接错误控制/越权/崩溃/数据竞争/公共契约破坏随本批修；完整ABI/卸载压力、其他未选部位与全量业务矩阵按后续里程碑。已过无影响的JSB/EEB/组件不重开，新增执行链要有新证据。

## 数据与保护

RobotSystem是总线完整SPSC快照唯一读者。宿主读真实valid/stamp，不给旧值重盖时间；每通道写者/读者与组件拓扑匹配。

原q/dq/gravity分通道；PCL tar_vel用release资产limit_vel，gravity经effort/tau到tar_tor。停止屏障独立于慢submit，当期合法制动/保持可通过；恢复不重放，普通Resume不绕过Recover。

CM实时回调不等待/析构/join工作线程。常规受控制动后再CM停用；直接CM停用按设备idle/保护策略，不冒充P3/P4。线程未退出保有对象和代码，不detach。

## 构建与验证

沿用ROS 2 Humble、C++17及仓内风格。独立原仓用其CMake/CTest入口；框架从工作区根用colcon只重建受影响包。依赖和实际加载前缀要一致，旧env.sh的LD_LIBRARY_PATH不能遮蔽候选。

M1交付test/single_manager的build/run/verify脚本及原SDK/遥操作调用说明；失败传播退出码，不能只交/tmp脚本。报告分源码核对、执行方成绩/审核者重跑及代码/本地/部署/实机四层。

源码与接口细则：[算法](docs/architecture/interfaces/control_algorithm_contract_v1.md)、[ROS](docs/architecture/interfaces/robot_control_ros_api_v1.md)、[生命周期](docs/architecture/interfaces/lifecycle_and_safety_contract_v1.md)、[配置](docs/architecture/interfaces/robot_configuration_schema_v1.md)。旧详细技术说明已[归档](docs/architecture/history/2026-11-05_single_manager_decision/CLAUDE.md)，仅查既有工具/坑档，不执行旧“下一步”。
