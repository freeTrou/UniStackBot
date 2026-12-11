# robot_control总体架构定档基线 v1.0

日期：2026-11-04。评审结论：总体架构具备定档条件，采用本文件记录已收口边界。内部契约具体布局、IDL及配置schema进入详细设计，不把源码/实机验收当成已经通过。

2026-11-05整理：本文是架构规范，不登记实施进度。实施查[当前总计划](../plans/robot_control_execution_plan_v1.1.md)及[状态表](../plans/robot_control_execution_status.yaml)。最新补充：控制仓由现有UniStackBot承担；框架ROS接口统一归unistackbot_interface；算法非ROS契约独立；用户以一份部署配置选择部位/motion；工作测试分支仅unistackbot。MOS首版15轴与[多自由度torso](torso_multidof_design.md)约束共同适用。

## 1. 定档范围与文档关系

冻结仓库和运行职责、原接口完整兼容、唯一算法入口、配置归属、反馈/权限分离、生命周期与停止原则、新机型扩展边界及测试顺序。

本文是总体架构决策入口。[接口语义稿](../history/reviews/robot_control_interface_spec_v0.1.md)及[两轮评审](../history/reviews/architecture_review_r01_r12_2026-11-04.md)作为详细设计输入；[配置归属方案](../interfaces/configuration_ownership_and_composition.md)规定维护责任。D0产出的具体契约补齐字段和布局，若改变本文件边界须记录架构变更，不由实现方自行偏离。

[外部源码基线](../interfaces/mos_sdk_external_baseline_c54fc11.md)与[摘要清单](../interfaces/mos_sdk_external_baseline_c54fc11.json)保持固定；不为了迁就新实现而修改原接口基线。旧讨论、旧执行单保留为历史，以本文和新计划为当前入口。

## 2. 总体结构

```mermaid
flowchart TD
  APP[原C++ / Python / ROS业务] --> SDK[薄mos_sdk\n原公共接口、teleop、监控]
  SDK <-->|原生ROS 2 Topic / Service / Action| CTRL
  subgraph RC[robot_control：基于现有ros2_control实现]
    CM[ControllerManager\n资源和生命周期]
    CTRL[统一控制器宿主\nROS受理与实时参考消费]
    ALG[唯一ControlAlgorithm插件入口\n非实时执行上下文]
    HW[RobotSystem / 主站 / 协议 / 传动 / 状态机]
    CM --> CTRL
    CTRL <--> ALG
    CTRL <--> HW
    HW -->|完整有效观测| ALG
  end
  ALG <-->|适配原模块| LIB[维护者算法库\narm / chassis / gripper / 新算法]
  HW <--> ROBOT[机器人 / 仿真后端]
```

robot_control是控制仓，包含当前ros2_control栈，不是另加的转发服务器。默认SDK与控制执行域分进程；SDK仍可作为库嵌入原业务，不要求新增公共SDK守护进程。进程组合不产生第二套必需通信/算法接入路径。

## 3. 已收口决定

| 领域 | v1.0基线 |
|---|---|
| 外部兼容 | 原C++/Python/ROS、mos_sdk_msgs身份、QoS/TF、监控、启动/配置入口及既定行为完整保留，业务无需改代码；旧二进制ABI单独验收 |
| 内部通信 | 原生ROS 2；短Service确认实际受理，Topic承载连续目标，Action承载规划执行；入口收敛到同一算法/任务实例 |
| 名称 | control_ns默认空；CM私有默认/controller_manager；多机同域/跨机时间语义另行验证，不宣称已支持 |
| 算法接入 | 一个ControlAlgorithm基类、pluginlib加载路径和宿主；configure/activate/submit/step/deactivate的具体布局在D0确定；保留原模块状态/线程与算法归属 |
| 生命周期 | 耗时准备、线程创建/退出和join在非实时域；CM回调仅有界检查和状态切换；Prepared与有效观测Anchored分开，未锚定不运动 |
| 配置归属 | 多文件、分仓维护、统一装配；算法私有参数留原仓，机型物理事实有权威来源，profile/部署组合由控制仓维护 |
| 完整反馈 | 全部本次实际装配的节点提供支持字段及有效性/序号/时间；未选部位不创建逻辑状态，已选motion=false保留反馈；物理已安装槽不伪装空槽 |
| 运动权限 | 物理安装、只读观测、允许控制和设备保持策略分开；统一允许集贯穿资源导出、认领与最终主站门控 |
| 硬件边界 | 总线/协议/状态机/传动按职责配置；MOS槽位与模式留在后端；raw/device/joint域明确，TX/RX独立且换算不重复 |
| 运行后端 | 当前采用自写UDP；mos_hal2.0 release/1.0作正确参考，历史feature参考只保留其有来源的证据 |
| 唯一拥有者 | 一条物理连接一个拥有者；每个普通command资源一个有效写者；生产/sdk门面和状态发布不重复 |
| 新机型 | 已支持能力通过模型/配置/插件绑定接入；新协议或算法在对应扩展点增加实现，不在公共层增加机型分支 |

## 4. 不得因实施简化而改变的语义

- bool=true/有效receipt表示模块实际受理，不是ROS Goal已收或排队；拒绝清空receipt，不标成Superseded。原公共状态枚举不擅自增加字段或值。
- 请求、Action UUID、模块sequence和原uint64回执按后端代次关联；结果完成器只兑现一次。活动账本、防重记录和终态缓存分开；缓存过期不等于Shutdown，不导致重执行。
- 停止入口到门控、模块开始制动、参考制动完成、实测停稳分段计时。RT锁存阻止新目标及旧运行参考，合法制动/保持输出仍经同一主站仲裁。停用不统一等于断能。
- 普通允许集为profile、资源拥有权和健康条件的交集，再扣除故障/停止抑制。故障LUT使用原SDK归一化位，保留原执行域扩展、恢复和持久化语义。
- 反馈失鲜影响所有依赖该观测的控制链。不得给旧q/dq重新打时间冒充新观测；worker心跳不等于新参考，参考完成不等于实测到位。
- 原MOS双臂目前按原子组接入，严格单臂profile拒启。S1A链外neutral锁定不证明另一臂动态冻结。腰/头观测出口由维护者补最小契约，不重写算法。
- 原SDK私有客户端不再创建HAL/算法。旧配置中的硬件开关/模式须经过兼容映射和后端一致性校验，不能绕过统一profile。
- 插件创建前校验ABI清单与库摘要；C++布局变化产生新ABI版本并重编。契约依赖与FK工具分离，不靠“minor追加字段”宣称兼容。
- release的PCL tar_vel取自原HAL参数资产的limit_vel，不以URDF速度冒充。共同公式不代表跨ref完整链已对拍；固件行为仍须实证。
- 灵巧手等使用显式离散资源与字段有效性。阶段性禁用可以存在，静默丢弃不能算完整兼容发布。

## 5. 正确上游基点

| 仓 | 分支 | 固定源码SHA |
|---|---|---|
| mos_sdk | SDK_V2 | c54fc1190d31de12efd4d692eb1068e4b8283b63 |
| mos_hal2.0 | release/1.0 | 1ed512abbd8215051b552aa8d1269541038989f7 |
| arm_controller | zcl/plan-status-feedback | a24622848f325c426c30ed1c99db2a9129f4515d |
| gripper_controller | main | 8f336cde4da12f64f106acd790b4ce70fc2b1b15 |
| chassis_controller | feature/liyang | f4c29ed3555b785b594fbf7218635d31696c227c |

需要改造时基于正确基点整理各仓unistackbot适配分支，保留旧仓、历史及工作树改动；不是覆盖重拉。统一使用lumos-dev，构建/安装/运行库来源可追溯。

## 6. 定档不代表完成的事项

| 剩余事项 | 对架构定档的影响 | 后续限制 |
|---|---|---|
| 具体C++布局/内部IDL/schema | D0语义已收口，算法契约已落位，其他按子集实施 | 实际状态查状态表，不以旧“待D0”阻塞当前开发 |
| 原业务二进制/实际启动/remote_hal配套版本 | 不阻塞总体分层 | 未证明前不能宣称旧业务ABI兼容或完成全量发布 |
| 实机HAL yaml、模式/固件、PCL参数、升降方向/偏置 | 不阻塞总体分层 | 缺证据的设备/模式不开放运动，不以仿真占位上机 |
| stationlite第二形态 | 可用已有模型作仿真/装配样板 | 不冒充真实CANFD设备实证；新轮式接入预算另列验收 |
| 已有未修缺陷及历史失败用例 | 纳入迁移清单 | 不因定档自动关闭，不以旧测试成绩证明新链通过 |

后续运动顺序固定为**手臂→腰部→底盘→全身→全量测试**。全身指此前确认的整机功能组合回归。严格单臂能力未验证时，第一阶段使用双臂原子组授权，不假装拥有严格单臂profile。

本文不代表部署或实机通过；实际源码、提交和验证证据按批次报告登记。
