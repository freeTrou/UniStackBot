# S1A-2 · 双臂接缝评审稿（方案，未实施）

> 历史设计/探测快照：保留原文和证据；下文“当前、暂停、下一步、待修”只代表成文时状态，不作现行指令。当前入口见[架构文档导航](../../README.md)。

日期：2026-11-04。执行：GLM。任务依据：[mos_s1a_dual_arm_offline_instructions.md](../plans/mos_s1a_dual_arm_offline_instructions.md) S1A-2。
证据基线：[S1A-1 模型验证](../probes/mos_s1a_model_validation.md)（a246228 补丁②③已实证）；[S0B arm 对账](../probes/mos_s0b_arm_compatibility.md)。
**本稿不改任何框架公共契约**——所有字段/时序/归属均为提案，等评审收口后进 S1B。

## 1. 能力责任归属表（唯一责任方原则）

| 能力 | 责任方 | 位置 | 接入现状 | 接缝层 |
|---|---|---|---|---|
| 双臂速度级 HQP 求解（含限位包络/奇异阻尼） | **mos WbcSolver**（维护者） | arm_controller/src/wbc_controller/wbc_solver.cpp | ✓ 已接（WholeBodySolver 契约经 upper_body_hqp_mos 适配层） | L1 |
| 碰撞约束（球-球/球-面、排斥、腰/头观测几何） | **mos CollisionConstraints**（维护者） | 同上 collision_constraints.cpp | 部分（S1A-1 实证路径生效；**腰/头观测未路由**=盲区） | L1 |
| 速度规划/OTG/参考轨迹 | **mos PlanningController**（维护者） | arm_controller/src/planning_controller/ | ✗ 未接（WB 壳 worker 自有节拍直喂点目标） | L2 |
| 规划生命周期（sequence/PlanReceipt/kSuperseded/取消/参考完成） | **mos ArmController**（维护者） | arm_controller.cpp plan 状态机 | ✗ 未接 | L2 |
| 软停（序列守卫/kStopping→kStopped→kReset） | **mos ArmController** | commandSoftStop/getSoftStopState | ✗ 未接 | L2 |
| 实测 FK 族（getRealLeftHandPose 等） | **mos WbcSolver** | wbc_solver.h | 部分（遥测帧走命令侧位姿） | L1 |
| 求解节拍线程（500Hz + 模式机） | **mos ArmController 内部线程**（维护者） | start()/loop | ✗ 未接（现适配层把 WbcSolver 纯函数化，每拍由框架 worker 调） | L2 |
| 腰/头观测路由（读 state 接口→按名喂） | **框架 WB 壳** | whole_body_controller | ✗ 未接（**本稿核心增量**） | L1.5 |
| 全局停机协调（全机软停/恢复/模式恢复） | **产品/框架**（SDK 网关+急停域 裁1） | mos_compat / 待建 | 设计中——算法只出判定+原因（返回 false + CollisionStatus），不发全局命令 | 框架 |

**接缝分层裁决点（请评审）**：L1 已按"纯数学件"接入（solve 纯函数+worker 调用）。L2（规划/回执/软停/线程）有两个接入形态：
- **方案 α（推荐）**：整件宿主——WB 壳 worker 转为 ArmController 宿主：启动其内部线程（500Hz 自主节拍），壳只做①观测路由（每拍喂腰/头）②命令路由（goal→setServoCartesian / plan→setPlanning*+receipt）③输出路由（getControlResult→sol 通道）④状态路由（CollisionStatus/SoftStopState/PlanStatus→诊断面）。**规划/回执/软停零复刻**（对齐"不把规划器复制进框架"指令）；代价：进程内多一条算法仓线程（维护者所有，部署侧绑核，框架零改动其内部）。
- 方案 β：维持 WbcSolver 纯函数形态，框架自建规划语义——**违背指令第 1 节"优先保留原维护模块实现"**，弃。

## 2. 运行时观测快照（字段草案；只进 Input 不进 Config）

```cpp
// unistackbot_algorithm/whole_body/whole_body.hpp 增量 (源码级, 见 §7 ABI 注记)
struct JointObservation
{
	std::string joint;        // 按名对应 (body_joint / head_yaw_joint / head_pitch_joint)
	double q{0.0};
	double dq{0.0};
	bool valid{false};        // 实测有限且接口在场; false = 本拍无有效观测 (禁止零值伪装)
	int64_t stamp_ns{0};      // 采样时戳 (宿主单调钟); 新鲜度由壳判定后置 valid
};
struct WholeBodyInput
{
	// … 现有 q/dq/goals 不变 …
	std::vector<JointObservation> observations;   // 腰/头等非受控观测 (每拍最新)
};
```

**调用时序**（每 worker 拍，顺序即契约）：

```
① 读 state 接口 (按名: body_joint/head_* 的 position+velocity) → 建 JointObservation
  · 非有限/接口缺席 → valid=false (不填零冒充)
  · 新鲜度: stamp 距今 > N×dt → valid=false (N 建议 5 拍, 可配; 不与总线看门狗混)
② observations 路由进求解器: setWaistState(q,dq) / setHeadState(q,dq)  (按名, 逐拍)
③ goals / solve (现有路径不变)
④ 诊断收集: CollisionStatus / 拒绝原因 → 状态面
```

**初始化序**（S1A-1 实证的候选契约）：**首拍有效腰观测 → setInitJoint → setInitHead → start() → 模式**。壳规则：观测未就绪（无有效腰）前**不初始化、不激活**（对应候选 setInitJoint 返回 false 的失败通道——壳把它映射为"等待观测"状态而非报错重试风暴）。

**停止/故障期间**：观测路由**不中断**（停止链路需要碰撞几何持续更新——"反馈是观测，运动不安全时几何仍更新"是候选语义）；臂输出通道冻结（现有"失败不改 out"契约不变）。

## 3. 只读观测关节与接口来源

| 关节 | 观测用途 | 接口来源 | 是否认领命令接口 |
|---|---|---|---|
| body_joint | 碰撞模型腰几何+外部速度 | ros2_control state 接口（position+velocity；UDP 链=bus4 槽 8 丝杆，mock 链=state-only 关节） | **否**——观测≠认领；腰控制归 js_torso/升降通道，本接缝零新增命令接口 |
| head_yaw/pitch_joint | 碰撞模型头几何 | 同上（UDP 链=bus3 槽 0/1） | 否（归 js_head） |

声明纪律：WB 壳的 state_interface_configuration 需**按名追加这 3 个只读关节**（现有 14 臂命令接口认领不变）——这是 ros2_control 语义内"state 读 ≠ command 认领"的正常用法，不激活任何控制输出。

## 4. 失败传播语义（算法判定 → 宿主状态；全局停机归产品/框架）

| 源事件（候选行为，S1A-1/S0B 实证） | 传播到宿主 | 宿主动作（提案） |
|---|---|---|
| setWaistState false（越界/非有限/**腰运动会违反间隙**） | WB 诊断面记"腰观测拒绝"+原因 | 上报 supervisor；**是否全机软停由产品/框架裁**（SDK 语义=全机软停+闩锁 kWaist——对齐与否是 S1B 的产品裁决，算法侧已给判定） |
| 观测缺失/失鲜（valid=false） | 不喂（**禁止零值伪装**） | 首拍前=等待观测不初始化；运行中=计连续缺失拍数，超阈→按"腰观测不可用"上报（同上行的产品裁决） |
| setHeadState false | 诊断面记告警 | 头非必填（候选语义）——继续求解，头几何停在上一有效值 |
| 碰撞检出（detected 闩锁） | 状态面透传 CollisionStatus{detected,part} | 产品级停止决策输入；**算法层不断流**（排斥仍在算） |
| solve 失败（QP/层级违约） | WholeBodyResult::SOLVE_FAILED（现有） | 输出通道保持上一解（现有契约不变） |

## 5. 碰撞诊断导出面

- **层**：从适配层（L1）经 `WholeBodyOutput` 新增诊断字段导出（提案：`std::vector<TaskDiag>` 之外加 `bool collision_detected; std::string collision_part;`——或并入 TaskDiag 语义 task="collision"）；**源=候选 getCollisionStatus()**，框架不复算。
- **对应观测帧**：诊断附带"最近一拍有效腰/头观测时戳"（可追溯几何依据）。
- **锁存语义**：候选 detected 闩锁（含主动避让触发），**流式 servo 不清闩**（plan_status.h 注释）——壳透传锁存位 + 提供"重启实例"级清除（kReset 语义归 L2 软停复位）。
- **与普通失败区分**：collision（闩锁、几何原因、可复位）≠ UNREACHABLE（目标侧、逐拍重估）≠ SOLVE_FAILED（数值侧、保持上一解）≠ NOT_READY（装配错）——四类不混用，状态面分字段。

## 6. 规划生命周期（单列；归 L2，保留原实现）

- **归属**：sequence 生成/回执 future/kSuperseded 顶替/参考完成 vs 实测到位/取消——全部**留在 mos ArmController**，S2 产品 SDK 库直连消费；**WholeBody 壳与框架均不复刻**。
- **命令路由（S1B 后）**：SDK 网关的 cartesian_plan/joint_plan → 产品 SDK 库 → `setPlanningCartesian/Joint(…, PlanReceipt*)`；回执经 SDK 库面返回上层。WB 壳只在 kJointServo/kCartesianServo 模式承担点流（现路径）。
- **互斥**：planning 持有命令权期间 servo 提交被 kSuperseded 顶替——模式互斥由 ArmController 状态机自持，壳不另建锁。
- **未落地前的诚实边界**：双臂"计划模式兼容"**未完成**——本稿只是路由设计；L2 接入 + S2 SDK 库建成 + 原示例复跑三方齐才可宣称。

## 7. 兼容策略与 ABI 注记

- **公共面**（对上）：ROS 话题/服务名与类型、mos_sdk_msgs 包身份、C++/Python 门面——按"对上接口一致"裁决在产品层处理（S2），本接缝不动。
- **内部插件契约**（WholeBodySolver）：本稿增 `JointObservation`/`observations` 入参与诊断出参=**源码级破坏性变更**——所有实现（仓内 dualarm_dls、upper_body_hqp_mos + 外部算法团队件）须同批重编；**追加字段≠二进制兼容**，版本号升 v0.4 并在契约头记 breaking 变更与迁移说明（旧实现两个编译期锚点：拒绝 observations 非空的输入=不支持观测，显式 fail 而非静默）。虚函数表变化范围：WholeBodySolver 仅此一契约，无下游 ABI 依赖（pluginlib 运行期装载，重建即新表）。
- **结构补丁**（对候选仓）：补丁②③随换基进 fork `unistackbot` 分支，rebase 策略=补丁②重写为对称差块（已验证等价性）、③直移；上游演进时以 S1A-1 的 A/B 床为回归门。

## 8. 当前控制器需改的位置（S1B 预告，本批不动）

| 位置 | 改动 |
|---|---|
| whole_body_controller.cpp | ①state_interface_configuration 按名追加腰/头只读 3 关节 ②worker 增观测路由步 ③诊断面扩字段 ④（方案 α）宿主化改造：WbcSolver 直构 → ArmController 整件 + 输出路由 |
| whole_body.hpp（SDK 契约） | JointObservation/observations/诊断字段 + v0.4 breaking 注记 |
| upper_body_hqp_mos.hpp | 观测路由（按名→setWaistState/setHeadState）+ getJointNames() 名序映射（替 nq 校验）+ 诊断透传 |
| mos_p20_controllers.yaml | dt_s 0.005→0.002（对齐 500Hz）或独立验证其他频率；观测关节表显式列出 |
| dualarm_dls.hpp | 观测不支持锚点（编译期拒非空 observations） |

**最小实施批次建议**：S1B-1（观测路由+诊断面，L1.5，~0.5 天）→ S1B-2（换基 fork 迁移+适配层重接 L1，~1 天）→ S1B-3（ArmController 宿主化 L2+模式路由，~1.5 天，含候选原有测试复跑）——每批独立验收，S1B-3 前 WB 壳行为与现状逐位回归。
