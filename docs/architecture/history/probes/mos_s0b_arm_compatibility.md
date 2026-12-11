# S0B · arm_controller 配套候选完整对账

> 历史设计/探测快照：保留原文和证据；下文“当前、暂停、下一步、待修”只代表成文时状态，不作现行指令。当前入口见[架构文档导航](../../README.md)。

日期：2026-11-03。执行：GLM，只读（未切分支/未 stash/未构建/未启停服务；全部证据经 `git show origin/zcl/plan-status-feedback:<path>` 读取已有引用）。
任务依据：[mos_s0_review_and_next_tasks.md](../reviews/mos_s0_review_and_next_tasks.md) §3.A。
引用 SHA：HEAD = `zcl/mos-p21-release / 20eba4e`（= 我方 fork 基点）；候选 = `origin/zcl/plan-status-feedback / a246228`；SDK = `mos_sdk@SDK_V2 / c54fc11`。
状态标注：**[已确认]** 源码可证 · **[候选]** 合理推断待实机 · **[待实机]** 需实机取证。

## 1. SDK_V2 调用的 arm 公共面逐项对账（A1）

调用清单来源：`grep -n "arm_controller_->" mos_sdk/src/mos_sdk.cpp`（35 处调用点，去重后 33 方法）。

| # | SDK_V2 调用（完整签名） | 调用点 | HEAD(20eba4e) | 候选(a246228) | 备注 |
|---|---|---|---|---|---|
| 1 | `ArmController(const std::string& urdf_path, const std::string& config_path)` | :1167（try/catch 包裹，catch 即 MOS_ERROR） | ✓ | ✓ | 配置错 throw 同前 |
| 2 | `void start()` | :1215 | ✓ | ✓ | 内部起控制线程 |
| 3 | `bool setInitJoint(const std::vector<double>& q)` | :1206 | ✓ | ✓ | |
| 4 | `bool setInitHead(const std::vector<double>& q)` | :1208 | ✓ | ✓ | |
| 5 | `bool setWaistState(double position_m, double velocity_mps)` | :538, :1204 | **✗ 缺** | ✓ | **初始化序第一环**（§3） |
| 6 | `ControlResult getControlResult()` | :552 | ✓ | ✓ | |
| 7 | `ControlResult GetHeadControlResult()` | :561 | ✓ | ✓ | |
| 8 | `bool isPlanFinished()` | :806 | ✓ | ✓ | 候选另有 getPlanStatus 细化 |
| 9 | `PlanStatus getPlanStatus()` | :805,:1424,:1462,:1528,:1872 | **✗ 缺**（含 plan_status.h 整个头） | ✓ | **编译期断依赖** |
| 10 | `CollisionStatus getCollisionStatus() const` | :813 | **✗ 缺** | ✓ | |
| 11 | `bool setControlMode(Mode)` / `Mode getControlMode()` | :1217,:1348,:1362,:1548,:1852 | ✓ | ✓ | Mode 五值两代同 |
| 12 | `bool setServoJoint(const std::vector<double>&)` | :1370 | ✓ | ✓ | |
| 13 | `bool setServoCartesian(const SE3&, const SE3&)` | :1382 | ✓ | ✓ | |
| 14 | `bool setPlanningJoint(const std::vector<double>&, double, PlanReceipt*)` | :1420 | **✗ 缺重载**（仅无回执版） | ✓ | |
| 15 | `bool setPlanningCartesian(SE3, SE3, double, PlanReceipt*)` | :1456,:1522 | **✗ 缺重载** | ✓ | |
| 16 | `bool commandSoftStop(SoftStopCommand)` | —（SDK 只用带序列版） | ✓（无序列版） | ✓ | |
| 17 | `bool commandSoftStop(SoftStopCommand, uint64_t expected_sequence)` | :1853 | **✗ 缺重载** | ✓ | |
| 18 | `SoftStopState getSoftStopState() const` | :808,:1871,:1900,:1913 | ✓（枚举 HEAD 已有） | ✓ | **软停基础态 HEAD 已在**——候选增量=序列号守卫 |
| 19 | `bool setHead(double, double)` | :1599 | ✓ | ✓ | |
| 20 | `bool setRealJoint(std::vector<double>&, std::vector<double>&)` / `clearRealJoint()` | :605,:613,:616 | ✓ | ✓ | 实测重锚注入 |
| 21 | `SE3 getLeftHandPose()` / `getRightHandPose()` | :787-788,:1497-1498 | ✓ | ✓ | TCP 复合在 SDK 侧 |
| 22 | `SE3 getLeftCameraPose()` / `getRightCameraPose()` / `getHeadCameraPose()` | :789-791 | ✓ | ✓ | |
| 23 | `bool getRealLeftHandPose(SE3&)` / `getRealRightHandPose(SE3&)` | :607-608 | **✗ 缺** | ✓ | 实测 FK 族 |
| 24 | `bool getRealLeftCameraPose(SE3&)` / `getRealRightCameraPose(SE3&)` | :609-610 | **✗ 缺** | ✓ | |
| 25 | `bool getRealHeadCameraPose(int camera_id, SE3&)` | :611 | **✗ 缺**（含 int 重载） | ✓ | |
| 26 | `bool getHandJacobians(MatXd&, MatXd&)` | —（SDK 未调；liujie/wrench 分支的 SDK 在用） | **✗ 缺** | ✓ | 非本次断依赖项 |

**[已确认] 结论**：SDK_V2 编译期硬依赖候选分支的 **9 个缺口项**（#5/9/10/14/15/17/23/24/25 + plan_status.h 头）。HEAD 可满足 24/33 项——缺的恰好集中在**规划回执、碰撞、腰观测、实测 FK**四个行为簇，无法用薄补丁弥合（每个都牵 Impl 内部状态机）。

## 2. PlanReceipt / sequence / 软停语义与调用链（A2、A3）

**[已确认] 回执机制**（候选 arm_controller.cpp:214-268）：

- `plan_status_.sequence` 单调递增：新规划提交时 `plan_status_ = {seq+1, false, false, kNone}`（:246），随后 `*receipt = {seq, plan_promise_.get_future().share()}`（:250）——**回执=该序列的 shared_future**，SDK 侧轮询。
- `reference_finished=true`（:608/:644-645）= **参考轨迹输出完毕，非实测到位**（plan_status.h 注释明示"not a measured arrival/standstill guarantee"）；此后仍需轮询同序列 getPlanStatus 直到到位或失败。
- 失败族：kPlanner（:592,:619）/ kController（:601）/ kStopped（:466，软停触发）/ **kSuperseded（:244,:781——新规划顶掉旧规划时旧回执以被替代收尾）** / kShutdown（:185）。
- 被拒绝的提交清除回执（sequence=0，future 无效）。

**[已确认] 软停状态机**（:798-829）：

- `kRequest + expected_sequence`：序列不匹配或规划不持有命令权（`plan_owns_command_`）→ **拒绝**（防止停掉别人的规划）；CAS `kInactive→kStopping` 成功返回 true=**仅确认受理**（注释明示"wait for getSoftStopState()"）。
- SDK 侧调用链（mos_sdk.cpp:1852-1931）：`commandSoftStop(kRequest, seq)` → 轮询 `getSoftStopState()` 至 `kStopped`（:1900,:1913）→ `commandSoftStop(kReset)`（仅 `kStopped→kInactive` 的 CAS，顺带清碰撞状态与命令权，未停稳 reset 拒绝）→ `setControlMode(restore)`。
- `kFault` 态：kRequest 返回 false（:821）。

**[已确认] 腰反馈安全语义**（mos_sdk.cpp:535-548 + collision_constraints.cpp:594-630）——**S1 停止链路的核心样板**：

- 每拍 `setWaistState(实测高, 实测速)`：非有限/超 URDF 限位/腰运动会违反当前间隙 → 返回 false。
- SDK 收到 false 且未被急停 → **`requestEmergencyStop(0)` 全机软停** + 闩锁 `CollisionStatus{kWaist}` + 保持实测高度——"腰反馈不可用或碰撞保护激活 = 全机停"是产品级语义，必须进我们的停止链路设计。
- 反馈是**观测**：即使运动不安全，碰撞几何仍更新（"keep the new geometry even when motion is unsafe"，:613 注释）。

## 3. 腰/头观测接入碰撞的完整模型（A4）

**[已确认]**（评审 2.2 的修正已复核）：

- 臂求解 reduced model：候选 ctor 点名锁 `{body_joint, head_yaw_joint, head_pitch_joint}`（nqs[id]>0 才锁）——**比 HEAD 的只锁 head 两关节多了 body_joint**，但仍是点名表**不是**对称差通式；27 关节全机 URDF 直接喂仍会 nq≠14 拒（我方对称差补丁在候选上依然需要，见 §5）。
- 碰撞用**完整模型**：`CollisionConstraints(full_model, reduced_model, config, config_path)`（ctor 尾部）；头/腰经 `external_joint("head_yaw/head_pitch/body_joint", ...)`（collision_constraints.cpp:135-137）在碰撞模型里持有独立 q/v 索引。
- **初始化顺序契约**：`collision.model_file` 的 yaml 注释 + :368 throw `"Collision model requires setWaistState before arm initialization"`——**必须先 setWaistState 再 setInitJoint**。SDK 实证顺序（mos_sdk.cpp:1204→1206→1208→1215→1217）：`setWaistState(init_height) → setInitJoint → setInitHead → start() → setControlMode(kJointPlan)`。
- `setHeadState(q, dq, initialize=false)`（:631）：关节不在/超限 → WARN + false；**非必填**（`waist_state_required_` 只对腰）。腰在 yaml 注册了 `waist_joint` 即必填。
- **观测输入 vs 控制输出边界**（评审定调的复核）：setWaistState/setHeadState 是碰撞约束的观测输入；arm QP 输出恒 14 维（`cmd_ret.q` 14 元素 memcpy，mos_sdk.cpp:555-558）——**候选不产出腰部控制量**，腰的控制归升降通道（body_joint 走 JS/槽 9）。

## 4. 候选碰撞能力配置闭包（A5）

**[已确认]**（全部 git show 候选引用）：

| 项 | 值 |
|---|---|
| 配置文件 | 主 yaml 新增 `collision:` 节（+39 行 diff：11 键 + pairs 3 对）+ 独立几何文件 `config/mos_p20_collision.yaml`（p21 同款存在） |
| 主 yaml 键 | `enabled`(true) / `model_file`(mos_p20_collision.yaml，**相对路径=相对主 yaml 目录解析** collision_constraints.cpp:182-186) / `waist_joint`(body_joint) / `safety_margin`(0.05m，注释"实机标定时优先调这个") / `activation_distance`(0.10) / `repulsion_gain`(4.0) / `repulsion_weight`(3000, 0=仅关主动排斥) / `max_approach_velocity`(0.20) / `max_recovery_velocity`(0.05) / `pairs[]`（left_hand↔right_forearm 等 3 对） |
| 几何文件内容 | 球簇 8 组（左右前臂/左右手/头 3 球/胸 4 球/**底盘 9 球含升降立柱 6 球 mast_1-6 覆盖 0.38-1.54m 行程**）+ 地面平面（轮最低点 z=−0.063m）——**几何与 URDF 帧绑定（frame 键），立柱球把腰行程纳入避让** |
| 初始化失败条件 | `collision.model_file is required` throw / `collision.spheres must be a map` throw / `pairs must contain at least one pair` throw / 重复 pair throw / 腰未同步即初始化 throw（:368）/ 几何文件 LoadFile 失败 throw |
| 无法关闭的底线 | `enabled: false` 关的是约束生效；**构造期闭包检查仍执行**——不能以关碰撞掩盖配置缺失（`collision.enabled` 只跳过 update，构造仍要 model_file/pairs 合法） |

**[已确认] 我方部署含义**：换基后 vendor 资产 = `mos_p20.yaml`（含 collision 节）+ `mos_p20_collision.yaml` 两件成对；`vendor_config_path` 解析目录须同时含两者。帧名依赖（left_elbow_pitch_link 等 11 帧）我方 URDF 已全部具备（S0 报告 §7.1 帧核对）。

**[候选]** 主 yaml 另一增量：P1 速度帽 `max_velocity 0.015 rad/s + damping_weight 0.1 + smoothing_weight 1.0`（每轴相对 P1 解的附加速度上限）——规划器行为变化，离线对拍时须纳入。

## 5. 现有三件适配补丁落到候选的判定（A6）

我方 fork dirty 3 文件（vs 20eba4e）逐一判定：

| 补丁 | 内容 | 落到候选 | 判定 |
|---|---|---|---|
| ① CMakeLists 前缀 | install DESTINATION 去 `/opt/lumos` | 候选 CMakeLists 同构 | **直接保留**（安装段与算法零交叠） |
| ② wbc_solver.cpp 模型缩减一般化（对称差） | HEAD 的"只锁 head"→ 锁双臂链对称差之外一切关节 | 候选 ctor 已改为点名锁 {body, head_yaw, head_pitch} 并新增 collision_ 构造/nv 矩阵——**上下文已变，3-way 不干净**，但概念完全适用（候选点名表仍吃不下 27 关节全机 URDF 的底盘/夹爪） | **手工重落**（同一手术在候选 ctor 上重做，~30 行；锁集与碰撞 external_joint 查找正交不冲突） |
| ③ getCartesianControlFrames() getter | Impl 存 left/right_ee_name_ + 头文件声明 | 候选 ctor 的 ee 名读取段与 HEAD 逐字相同（局部变量同形） | **直接保留**（加法补丁，落点同址） |

**[已确认]** dt/频率不一致项（融合方案 D）与分支选择无关：候选 vendor yaml 仍 `frequency_hz: 500`（P1 帽为新行，频率未动）——统一 worker/solver 步长仍是独立待办。

**[已确认]** 契约层影响：适配层 `upper_body_hqp_mos.hpp` 在候选上需增量——`WholeBodyConfig` 需新增腰/头观测通道（`setWaistState` 每拍喂）与碰撞状态遥测（`getCollisionStatus`→诊断面）；否则候选的碰撞保护在重宿主路径上**恒为盲区**（不喂腰=碰撞几何停在构造值）。这是换基方案的**必列工作项**，不是可选。

## 6. 两条路径的账（A7）

### 路径一：换基到候选（用户倾向方向）

**工作量**（离线，零实机）：fork 基点从 20eba4e 改 a246228（rebase unistackbot 分支或重建）；补丁②手工重落 + ①③直移；适配层加腰/头观测通道 + 碰撞遥测（契约头 +5 入参级改动 + yaml 两件资产）；离线对拍重跑（零位/2cm/回零三锚 + 碰撞场景 2 例：腰高变化时手-立柱间隙变化、pairs 违例拒绝）。**估 1.5-2 天**。

**风险**：① 候选两代 WBC 数学差异（+355 行 wbc_solver.cpp）行为未对拍——但这是"真机在用的候选行为"对拍成本本来就要付；② 碰撞几何的实机标定值（safety_margin 注释自认待调）——离线只验机制不验数值；③ teleop_app 线用的是 teleop_controller legacy WBC——换基后我们与另一条生产线的 WBC 差异**扩大**（登记即可，不迁移）。

### 路径二：留 p21-release 线逐项回移

需回移四簇：plan_status 头+序列状态机（~200 行，牵 planner 线程锁语义）、碰撞引擎整件（743+54 行 + 配置闭包）、腰/头观测通道（collision 依赖）、实测 FK 族（~80 行）。**估 3-4 天且每簇都是行为级缝合**——回移版既非 20eba4e 也非 a246228，对拍真值两头都不靠。**不推荐**（与用户倾向一致）。

### 离线验收设计（两路径通用）

1. **接口断言**：编译期 static_assert 一张 SDK_V2 调用面清单（33 方法签名逐一 `std::is_same_v<decltype>(...)` 或链接期符号对拍）——"配套成立"的机器可验定义。
2. **行为锚**（对拍 a246228 原生编译产物 vs 重宿主产物，同输入同种子）：零位保持 0 误差 / ±2cm 目标收敛 <2mm / 回零亚微米 / 腰观测注入后碰撞 clearance 单调性 / kSuperseded 场景（连发两规划旧回执必收 kSuperseded）/ 软停序列（错序列拒绝→正序列 kStopping→kStopped→reset→模式恢复）。
3. **配置闭包门**：缺 collision yaml / 缺腰同步先 setInitJoint → 必须 throw 拒启（不能静默降级）。

## 7. 结论与建议（供收口，不实施）

- **arm 配套建议走路径一（换基候选）**：缺口四簇（回执/碰撞/腰观测/实测 FK）全部是行为级交织，回移=制造第三种实现；换基=对拍真值明确（a246228 可独立编译运行做 oracle）。
- **换基前置三件**：补丁②手工重落方案（§5 已给落点）、适配层腰/头观测+碰撞遥测的契约增量、vendor 资产两件套部署位。
- **[待实机]** 候选是否就是实机所装（评审 2.4 口径收紧后）：实机 dpkg/Build ID 取证前，本报告只主张"候选是**已知唯一满足 SDK_V2 接口闭包的仓内分支**"，不主张"实机=该分支"。
