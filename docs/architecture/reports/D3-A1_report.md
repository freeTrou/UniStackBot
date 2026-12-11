# D3-A1 报告：真实 ArmController 统一五方法适配（离线真实算法链）

日期：2026-11-05。批次：D3-A1。上游指令：P1 收口后按五项安排推进（用户 2026-11-05）。

## 0. 结论

| 项 | 代码完成 | 本地通过 | 已部署 | 实机通过 |
|---|---|---|---|---|
| 1 正确基点测试分支固定头库资产 | ✓ | ✓（BuildID 与 ac_install 逐位一致） | — | — |
| 2 五方法到原库真实映射 | ✓ | ✓（离线测试全断言过） | — | — |
| 3 离线真实算法链验证 | ✓ | ✓（锚定/点流/计划/停止/拒绝全链） | — | — |
| 4 臂腰边界明确化 | ✓ | ✓（适配层校验+测试驱动） | — | — |
| 5 宿主最小集同步推进 | ✗（D3-I1/R1/H1 未动） | — | — | — |

## 1. 来源与资产（第 1 项）

- 基点 = `zcl/plan-status-feedback@a246228`；新分支 **`unistackbot-a246228`**（/home/work/s1a_verify/arm_controller 本地分支，commit `271f5b9` = S1A 三结构补丁固化：getter 出口/CMake 直移）。旧 `unistackbot`@20eba4e 与工作区 dirty 原样保留未动。
- 从该分支重建 → 安装前缀 `/home/work/s1a_verify/ac_install_repro` → **BuildID `dbe3b459e9ca69b9320c2be65a50f041dbbf44e1` 与原 ac_install 逐位一致**（提交未改二进制，同源可复现）。
- 适配层链接证据：`ldd libcontrol_solvers.so → libarm_controller.so => /home/work/s1a_verify/ac_install_repro/lib/...`。

## 2. 五方法映射（第 2 项，`control_plugins/mos_arm_controller.hpp`）

| 契约方法 | 原库调用（全复用：规划/WBC/碰撞/软停） |
|---|---|
| configure | `WbcSolver` 探针（getJointNames/getCartesianControlFrames）按名校验 + 构造 `core::ArmController`（vendor urdf+yaml）+ 能力申报（supports 逐位，未接=false） |
| activate | **setWaistState 先于 setInitJoint**（vendor 硬约束，见 §4）→ `start()` → kIdle；无有效锚=kNotReady；缺任一臂轴/腰观测=kInvalid（不零值占位） |
| submit | kJointServo/kCartesianServo→setControlMode+setServo*；kJointPlan/kCartesianPlan→setControlMode(计划模式)+setPlanning*(receipt)→kAccepted+module_sequence；kStop/kResume/kCancelPlan→commandSoftStop（返回值接线，false=拒）；其余→kUnsupportedCmd |
| step | 每拍 setWaistState(腰实测只读) + getControlResult→14 轴位置参考（按名回映射）+ 计划终态入账（receipt future 轮询）+ 软停 brake_complete/echo |
| deactivate | commandSoftStop(kRequest) 等锁存（phase 预算）+ 析构停线程 |

按名置换：命令资源表/EE 绑定序与 vendor 序**故意不同**（测试右臂优先、EE 右先），输出按名对位正确——位置映射陷阱的常设防线。

## 3. 离线真实算法链（第 3 项，`run_mos_arm_test.sh` 全部断言通过）

| 断言组 | 证据 |
|---|---|
| configure 正/负例 | abi 错=kInvalid；13 资源=kUnsupported（形态选拒） |
| activate 负例 | 空锚=kNotReady；缺左肩观测=kInvalid |
| 非零锚定 | 激活后 refs=非零锚（右肩 −0.1/左肩 roll 0.5/肘 −0.3），**不零值占位** |
| 提交目标→原算法输出 | 点流 −0.1→−0.2（ruckig 限幅真动，state=kRunning） |
| 计划受理+终态回报 | kJointPlan→Accepted seq=1→PlanResultDelivery{seq,request_id,reference_finished=true,error=kNone}；"Arm plan 1 reference_finished" |
| 停止与结果回报 | kStop→kStopping→kStopped，brake_complete+echo=777；锁存期运动=kSoftStop 拒；kResume 解锁后运动可再受理 |
| 未接能力显式拒绝 | kLinearServo/kBodyTwist/kEndEffector/kCartesianPlanOffset/kSetMode→kUnsupportedCmd；TTL 0/零 UUID→kInputInvalid；远点笛卡尔计划→原库真拒（安全工作域） |

命令：`bash unistackbot_algorithm_solvers/control_plugins/run_mos_arm_test.sh`，exit=0（产物 /tmp/d3a1_offline_test）。

## 4. 探针实锤的 vendor 约束（适配层已固化）

1. **腰先行**：`setInitJoint` 前必须 `setWaistState`（碰撞模型腰态未就位时拒初始化 "Collision state rejected"）——vendor yaml 注释承诺，顺序反了实测必拒。适配层 activate/step 均腰先行。
2. **计划先切模式**：`setPlanning*` 前必须 `setControlMode(kJointPlan/kCartesianPlan)`，否则拒 "set control mode to ... planning first"。
3. **安全工作域门**：`setControlMode` 检查当前腕位（safe_wrist_reach_radius 0.84m）；本测试锚定姿态腕径 0.858m 已在域外——关节域操作不受影响，笛卡尔模式切换被诚实拒（实机锚定姿态选择需过此门）。
4. **commandSoftStop 语义**：kRequest=true 仅表示请求受理；kReset 在 kStopping 期被拒；停止需数毫秒~秒级过渡。

## 5. 臂腰边界（第 4 项）

- **写面**：仅 14 臂轴（配置期强制恰 14 命令资源，多/少拒）。
- **腰**：只读观测喂模型（setWaistState，activate 必需 + step 每拍）；腰命令面不在本适配——独立控制通道唯一写入（腰写通道 = D3 后续/原 SDK 腰路由）。
- **头**：不接入（不 setInitHead/不喂 setRealJoint/不 setHead）；mos 头通道驻默认态。**维护者确认项（待办）**：头不接入时其模型与必要观测出口的对齐（plan 头依赖头观测的场合明确拒，不填零）。

## 6. 已知映射局限（诚实记账）

- mos setServo/setPlanning 返回 bool 不分类失败原因 → 拒绝细分只有 kSoftStop（锁存期）/kInputInvalid 两档。
- PlanStatus 无实测到达出口 → target_reached 恒 false（reference_finished 才真实）。
- 观测定位 = fields[i]↔observation_bindings[i] 并行表（宿主装配假设，契约文档 §观测）。
- EE 四元数组 = [x,y,z,w]（契约文档）；kJointServo 要求全 14 轴点流（部分轴列表拒）。
- 离线测试锚定姿态触发安全域门（§4.3）——笛卡尔域真跑需先选择域内锚姿态，本批未做笛卡尔域收敛证据（关节域全链已证）。

## 7. 下一步（第 5 项 + 承接）

审核补充：本批按离线真实算法链范围接收，审核者阅读报告与源码，未独立重跑。首测要求15个普通command资源及15关节反馈：臂插件14轴，腰另一唯一拥有者1轴，不只是腰反馈。源码已集中src/mos_sources，各仓及UniStackBot统一unistackbot；本报告s1a_verify路径保留为历史验证来源，下一批先重建并确认新安装来源。

宿主接线时处理已见差异：joint_targets未参与实际命令置换；腰观测缺失/被拒后仍返回Normal新参考；output_epoch取参考序且Stopped按当前输入事务重盖echo；每次轮询递增参考序不能证明vendor有新输出。结合宿主输入归一化、依赖门控和正式信封修正对应路径。冻结能力true缺少既定证据；deactivate等待与析构交非RT生命周期协调，超时保有对象，不冒充完成。这些归集成批，不重开离线全矩阵。

- D3-I1（IDL）/D3-R1（RuntimeContext/两阶段生命周期）/D3-H1（唯一宿主最小闭环）同步推进，把本插件从直连测试接到宿主执行线程。
- 首测15资源装配（臂14普通command＋腰1普通command，15关节反馈）随D3-H1落。
- 宿主 stop 事务语义（input.stop_transaction_id 分配）与插件 echo 的端到端对账归 D3-H1。

## 8. 执行命令

| 命令 | 结果 |
|---|---|
| `colcon build --packages-select unistackbot_algorithm_solvers`（MOS_ARM_PREFIX=ac_install_repro） | 绿，含新 `control_solvers` 目标 |
| `bash control_plugins/run_mos_arm_test.sh` | 全部断言通过 exit=0 |
| `verify_robot.sh mos_p20`（solvers 重建后兜底） | 见状态表登记（执行方成绩） |
