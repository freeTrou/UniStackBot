> 历史快照：2026-11-05整理前原文，不作为当前开工指令。返回[文档总入口](../../README.md)。

# 迁移与测试清单 v1.1（D0-5，D0-R1 修订版）

> 本清单保留契约层改动面及AC映射；实施状态与批次以[执行计划v1.1](../../plans/robot_control_execution_plan_v1.1.md)及[状态表](../../plans/robot_control_execution_status.yaml)为准。下文“未写代码/待D1”等为成文时历史状态，不据此重复契约导出、arm候选或JSB接缝工作。

日期：2026-11-04。修订级别：**D0-R2 收口勘误版**（含 [d0_r2 验收单](../plans/d0_r2_acceptance_and_d1_scope_2026-11-04.md) §2 勘误）。修订：D0-R1（R10 关闭；对照见 [d0_r1_revision_notes](../reviews/d0_r1_revision_notes.md)）。状态：**供审核；控制实现未启动**。上游：[执行计划 v1.0](../plans/robot_control_execution_plan_v1.0.md)、[基线 v1.0](../../design/robot_control_architecture_baseline_v1.0.md) §5 上游表。本清单按仓列改动面、原补丁去向、原接口承接者、缺陷关闭条件与测试映射；D1 据此建分支，逐项不丢原改动。

## 1. UniStackBot（控制仓，StationPro 分支）

### 1.1 unistackbot_algorithm

| 文件/目标 | 改动 | 批次 |
|---|---|---|
| `control/`（新） | D0-1 契约头四件 + 契约导出 target（零依赖）+ ABI sidecar CMake 函数 | D1 |
| 包导出 | 契约 target 与 KDL/urdf_fk 依赖分离（现状整包导出 KDL=待改事实） | D1 |
| `ik_solver/` 契约 | 源码保留；**生产消费随 CM 迁统一宿主而退出**（见 §1.2 R10 表——旧稿"关节域链继续消费"与唯一入口矛盾，已改） | D3 |

### 1.2 unistackbot_algorithm_solvers

**R10 定稿：旧三类 ClassLoader 的最终去向**（历史源码保留 ≠ 生产入口保留）：

| 旧加载器 | 现役消费者 | 最终去向 | 替换者 | 生产装配退出点 |
|---|---|---|---|---|
| `pluginlib::ClassLoader<IkSolver>`（CM 内） | CartesianMotionController | **退出生产装配**：CM 迁统一宿主（笛卡尔伺服经 `submit(kCartesianServo)`）；IkSolver 头/xml 保留历史+离线测试 | 算法适配插件（内嵌 trac_ik 数学或 adapter 包装） | D3 末（生产 launch 移除 ik_plugins.xml 加载） |
| `pluginlib::ClassLoader<WholeBodySolver>`（WBC 壳） | whole_body_controller | **退出生产装配**：完整 ArmController 适配器承载（WbcSolver 纯计算示例不作为迁移完成） | `mos_algorithm_adapter`（D3） | D3 |
| ChassisSolver 插件缝（BVC chassis_solver） | BaseVelocityController | **退出生产装配**：chassis 适配迁统一插件（非RT step+RT 快照，性能重验） | chassis adapter | D3 |
| （迁移期隔离回归） | mock/verify 链 | 旧链仅存于隔离回归 profile，**D5 前移除**；不与新宿主同链生产共存 | — | D5 |

| 项 | 改动 | 批次 |
|---|---|---|
| `mos_algorithm_adapter/`（新） | `MosArmAlgorithm : ControlAlgorithm`（完整 ArmController 适配）；注册宏独立文件 | D3 |
| chassis/gripper 适配 | 同一 ControlAlgorithm 入口 | D3 |
| CM/BVC/WBC 壳源码 | 迁移完成后从生产 CMake 装配目标移除（源码留档+测试保留） | D3–D5 |

### 1.3 unistackbot_robot_system

| 现役位置 | 改动 | 批次/缺陷 |
|---|---|---|
| `robot_system.cpp:202` on_activate 5s 等待循环 | **首批修复**：改两阶段（非RT 准备+有界提交，生命周期 §3） | D2/D3·R-06 |
| on_deactivate 全节点 disable | **首批修复**：按设备 idle_policy（禁用≠断能；A 批 BoardSafety 软停先例推广） | D2 |
| 逐关节 slot param 解析（URDF） | **首批修复/迁移**：迁 topology.yaml→后端私有（schema §7）；PCL tar_vel 来源改 HAL 资产 limit_vel（release/1.0 :462 语义；URDF max_velocity 不冒充） | D2 |
| read() valid 消费 | 已落（A 批）；继续向 JSB/监控贯穿（见 1.4） | D2 |

### 1.4 unistackbot_controller

| 项 | 改动 | 批次 |
|---|---|---|
| `whole_body_controller.cpp` on_activate 建线程 / on_deactivate 裸 join（:264） | **首批修复**：直接按生命周期 v1.1 §7 停用协议落（exit_done 证实后 join + RuntimeContext 所有权）——**无"过渡期有界 join"捷径**（R10 修订：不存在该中间形态） | D3·R-06 |
| 反馈有效性丢失（JSB/EEB 用发布时刻打戳） | **首批修复**：观测身份（stamp/valid）从 RobotSystem 贯穿到 JSB/EEB/CM 语义（新观测才刷新；旧值标注失效）——接口加法（如 joint_states 伴生 diag 话题），/joint_states 本体字段不动 | D2 |
| 统一算法宿主 `algorithm_host/`（新） | D0-2/3 全部接口实现：会话/受理/账本/Action 映射/状态事件/权限执行点 | D3 |

### 1.5 unistackbot_hardware（protocol/statemachine/bus/udp/canfd/serial）

| 项 | 改动 | 批次 |
|---|---|---|
| `board_protocol` V2 | 保留；对拍参考**补 release/1.0@1ed512a 版**（系数同源、PCL limit_vel 语义/无群控差异成文；`hal_reference_67a0a0c.hpp` 双 ref 并列） | D2 |
| MasterConfig 板级字段（board_*） | R7 收口：迁 udp 后端配置段 | D2 |
| statemachine | 源码分置已落；**须对照生命周期 v1.1 重审** idle/恢复/停止申报契约（brake_complete 语义、~/recover 前置、P4 设备门控）——非"完全不动"（R10 修订） | D3 |

### 1.6 unistackbot_interface / robot_control_interfaces

| 项 | 改动 | 批次 |
|---|---|---|
| 吸收版 mos_sdk msgs（7msg/9srv/3action 副本） | **过渡身份**：mos_compat 现役消费；D4 切换原 mos_sdk_msgs 身份后退役（EXT-03） | D4 |
| `robot_control_interfaces`（新包） | D0-2 全部内部 IDL | D3 |

### 1.7 unistackbot_products/mos_compat

| 项 | 改动 | 批次 |
|---|---|---|
| 网关（现役 /sdk 门面） | D4 前保留为唯一 /sdk 权威；D4 后与薄 mos_sdk **互斥**（一次只一套 /sdk 权威；切换=部署选择+记录） | D4 |
| machine_main/sdk_machine.launch | 过渡入口保留；D5 起被部署配方（deploy.yaml+统一 launch）承接 | D5 |

## 2. 原维护仓（unistackbot 适配分支）

| 仓 | 基点（SHA） | 分支动作 | 原补丁去向 |
|---|---|---|---|
| mos_sdk | SDK_V2@c54fc11 | `unistackbot/thin-sdk`：只改私有 Impl/ROS 客户端/缓存（MosRosInterface、公共头、pybind 不动） | 无本地补丁 |
| arm_controller | zcl/plan-status-feedback@a246228 | `unistackbot/adapt`：重落 S1A 三补丁（CMake 直移/对称差缩减/**已含** getter）；**维护者补**：腰/头观测公开出口（setHeadState 现 private）、关节序/参考状态最小出口 | S1A 补丁=docs/mos_s1a_arm_candidate.patch（存档）+ 上游分支两补丁（组合链在用） |
| chassis_controller | feature/liyang@f4c29ed | 已在正确基点（组合链现役）；统一插件适配在主仓适配包 | 不重复移植 |
| gripper_controller | main@8f336cde | 统一入口适配（EE 自写评估 M5 同期） | — |
| mos_hal2.0 | release/1.0@1ed512a | **只读参考**（对拍/语义），不接入运行链 | 历史参考 67a0a0c 的既有成绩保留并标注来源 |

## 3. 原接口逐项承接者

| 外部面 | 承接者 | 验收 |
|---|---|---|
| /sdk 13 订阅+9 服务+3 Action+状态板 | 薄 mos_sdk MosRosInterface（原样）→ 内部 ROS API（D0-2） | AC-EXT |
| C++ bool/receipt/future/被替代/到位 | SubmitCommand+账本+完成器（D0-2 §5） | AC-PLAN |
| Python 13 绑定 | 原 pybind→同一 C++ | AC-EXT |
| teleop/监控/ROSViz | 原仓保留；能力过滤（PART-06） | AC-EXT/AC-PART |
| motor_inhibit LUT | policy 资产+控制侧求值器（D0-3 §8） | AC-PART |

## 4. 已知缺陷关闭条件（首批修复清单五项定位）

| 缺陷 | 位置 | 关闭条件 | 批次 |
|---|---|---|---|
| 反馈有效性丢失 | JSB/EEB 打戳（1.4） | 观测身份贯穿至消费者；断流后旧值显式失效（AC-STALE） | D2 |
| 硬件停用统一断能 | RobotSystem on_deactivate | idle_policy 按设备分治（重力臂保持、bus4 零占位）；E2E 断言帧面 | D2 |
| 实时回调等待/建线程/join | robot_system:202 / WBC:264+on_activate | 两阶段协议落地；CM 回调预算表通过（D0-3 §2） | D2/D3 |
| PCL 参数来源 | RobotSystem speed=max_velocity（A 批过渡） | topology 引用 HAL 资产 limit_vel；对拍含 release 表达式 | D2 |
| 原 SDK 兼容迁移 | mos_compat 用 unistackbot_interface 身份 | 薄 SDK 上线+原身份对账通过后切换；旧网关退役记录 | D4 |

存量测试挂账（不因定档关闭）：mos_p20 verify 4 FAIL（挂账链指纹）、stationlite 1 FAIL（ign 指纹）、F6（bed rclpy 投递断，非本链）——逐项列入 D5 表；涉及失效/停止/权限者先修。

## 5. 测试族 → 验收 ID 映射（D5 执行，D0 立账）

| 测试族（计划 §8） | 复用资产 | 验收 ID |
|---|---|---|
| 协议与后端 | udp 六段套件+HAL 双 ref 对拍+release 表达式新增 | AC-BUS |
| 权限与依赖 | A 批 E2E 模板（init_nonzero/门控）+profile 穿透新增 | AC-PART |
| 生命周期 | 两阶段/直接 CM/线程不退出/恢复不重放 新增 | AC-ALG/AC-STALE |
| 受理与规划 | 账本幂等/断连重启/缓存过期/future 一次 新增 | AC-PLAN |
| 接口兼容 | 基线 c54fc11 对照+旧二进制（F0） | AC-EXT/AC-DEPLOY |
| 性能 | DDS 受理延迟/500Hz 压力/RT 抖动/停止四段时延（UDP RTT 不入此表） | AC-DEPLOY |
| 多形态 | stationlite 装配+canfd 离线样例 | AC-MODEL |

## 6. 安装与旧入口共存/互斥

1. **硬件互斥**：原 mos_hal 与新主站禁止同占设备（端口/can 口属主检查入启动自检；换入/回滚记录）。
2. **/sdk 单权威**：薄 SDK 与 mos_compat 互斥部署；切换期配置与回滚包同发。
3. **入口共存**：原启动入口/MOS_TYPE/路径优先级（teleop 当前目录→上级→安装目录）原样保留；部署配方只做选择不复制参数。
4. **产物追溯**：每批报告含仓/包前后 SHA、配置与产物摘要、新增关闭验收 ID、复验命令与日志（计划 §10）。

## 7. ABI 产物核验时点（R 细则修订）

sidecar `library_sha256` 对**最终安装库**计算（strip/RPATH 修正后）；构建期先写、**安装期重算覆盖**，宿主在装载时按安装产物复核——防正确插件安装后被误拒。D1 以隔离演示验证该时点链。

## 8. D1 开工前置核对（本清单之外不展开）

- [ ] 各仓分支/SHA/dirty 文件清点（不含 stash/reset）
- [ ] lumos-dev 依赖/镜像版本固定表；arm 库隔离（env.sh 串扰坑在案）
- [ ] 契约 target 导出 + sidecar 生成演示（一个最小插件样例）
