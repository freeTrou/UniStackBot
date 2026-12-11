# 迁移与验收责任清单 v1.1

更新：2026-11-05。保留任务/AC身份，模块状态只查[状态表](../plans/robot_control_execution_status.yaml)。[整理前清单](../history/2026-11-05_plan_cleanup/migration_change_list_v1.md)保留原缺陷定位与评审过程；旧行号和“首批待修”不是当前执行命令。

## 1. 当前包与原仓责任

| 模块 | 承接职责 | 实施归属 |
|---|---|---|
| unistackbot_algorithm/control | 唯一非ROS算法契约与独立导出 | D1基础已收口；字段变更按ABI规则处理 |
| unistackbot_interface | 全部框架ROS消息、服务和Action；既有类型保留语义 | A补本批IDL及迁移旧新包定义 |
| controller/algorithm_host、runtime | 唯一宿主类型、非RT五方法、RT交接、受理/结果/停止协调 | A：D3-I1/R1/H1/L1子集 |
| algorithm_solvers/control_plugins | 原仓算法的pluginlib注册薄壳，消费安装产物 | 臂注册已在用；B新增同契约腰插件 |
| bringup、description、RobotSystem | 部位装配、资源声明、状态/命令导出及最终门控 | B：15资源新装配；硬件参数证据并行 |
| bus/protocol/statemachine/backend | 收发、raw/device换算、设备握手和后端私有校验 | 已有实现按实际消费者完善；release参考/PCL来源归D2-B1 |
| JSB/EEB | 所选关节反馈、伴生健康与FK有效性 | 最小接缝已收口，不重开旧四态验收 |
| mos_sources/arm_controller | 原规划/WBC/碰撞/软停及归仓ArmControllerAdapter | MAINT-1审阅版1acfaa8；只消费或修直接缺陷 |
| mos_sources/chassis_controller、gripper_controller | 原算法复用，经相同ControlAlgorithm体系接入 | D3-M1后续模块，不另建loader |
| mos_sources/mos_sdk | 保留公共C++/Python/ROS、原teleop及监控；私有BackendClient | D4先臂腰，完整公共面逐项承接 |
| mos_sources/mos_hal2.0 | release/1.0协议和参数来源对照 | 不与新主站同时持设备 |

所有源码工作测试分支均unistackbot；稳定来源和原公共接口基线不因整理而修改。

## 2. 旧实现退出条件

| 旧入口 | 替代 | 何时退出 |
|---|---|---|
| WholeBodySolver/WBC纯求解重宿主 | 原仓完整ArmControllerAdapter＋AlgorithmHost | 新宿主和SDK对应模式接管后撤旧MOS装配及注册 |
| CartesianMotionController/IkSolver loader | 同一ControlAlgorithm体系中的算法适配 | 保留机型转换后撤生产入口，数学实现可留内部复用 |
| BaseVelocityController/ChassisSolver loader | 底盘统一适配 | 目标、停止、反馈及里程计承接后退役 |
| mos_compat吸收版MOS消息门面 | 薄原mos_sdk＋原mos_sdk_msgs | D4逐项兼容验证及部署切换后退役，不并行争/sdk权威 |
| machine_main等重复启动编排 | 当前部署装配入口 | 确认无在用部署后移出默认构建，再整理专用配置 |

旧回归链不与新宿主争资源；迁移不是立即删整个controller/solvers/interface包。瘦身按[盘点](../reference/repository_slimming_review_2026-11-05.md)随替代完成，不阻塞D3。

## 3. 原公共面承接

| 外部面 | 承接者 | 验收 |
|---|---|---|
| 原/sdk话题、服务、Action及状态 | 原MosRosInterface→私有BackendClient→框架内部ROS接口 | AC-EXT |
| C++ bool/receipt/shared_future及计划结果 | 实际受理＋宿主账本＋SDK完成器 | AC-PLAN |
| Python绑定 | 原pybind与同一C++实现 | AC-EXT |
| 原teleop、监控、ROSViz、TF | 原模块保留，选中能力路由及真实有效性 | AC-EXT/AC-PART |
| motor_inhibit策略 | 原归一化故障位、策略资产与控制侧执行器 | AC-PART |

逐字段以[固定源码基线](mos_sdk_external_baseline_c54fc11.md)为准，不在本文另造方法计数或改公开枚举。

## 4. 验收族与ID

| 测试族（计划 §8） | 复用资产 | 验收 ID |
|---|---|---|
| 协议与后端 | udp 六段套件+HAL 双 ref 对拍+release 表达式新增 | AC-BUS |
| 权限与依赖 | A 批 E2E 模板（init_nonzero/门控）+profile 穿透新增 | AC-PART |
| 生命周期 | 两阶段/直接 CM/线程不退出/恢复不重放 新增 | AC-ALG/AC-STALE |
| 受理与规划 | 账本幂等/断连重启/缓存过期/future 一次 新增 | AC-PLAN |
| 接口兼容 | 基线 c54fc11 对照+旧二进制（F0） | AC-EXT/AC-DEPLOY |
| 性能 | DDS 受理延迟/500Hz 压力/RT 抖动/停止四段时延（UDP RTT 不入此表） | AC-DEPLOY |
| 多形态 | stationlite 装配+canfd 离线样例 | AC-MODEL |

## 5. 交付规则

报告登记实际改动与验证，不把旧缺陷自动算作已修。当前只验本批链；完整性能/ABI/缓存/多形态矩阵归D5，旧业务全量与配套二进制归D7。硬件原HAL与新主站互斥，薄SDK与旧网关互斥，加载的头/库/配置来源同时记录。
