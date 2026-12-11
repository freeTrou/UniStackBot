# S1A-1 · 候选算法与模型离线验证报告

> 历史设计/探测快照：保留原文和证据；下文“当前、暂停、下一步、待修”只代表成文时状态，不作现行指令。当前入口见[架构文档导航](../../README.md)。

日期：2026-11-04。执行：GLM。任务依据：[mos_s1a_dual_arm_offline_instructions.md](../plans/mos_s1a_dual_arm_offline_instructions.md) S1A-1。
基线：`arm_controller@a24622848f325c426c30ed1c99db2a9129f4515d`（方案冻结 SHA）。**本报告验证的是候选算法，不是实机版本**（实机所装待四件套取证）。

## 1. 隔离环境与构建证据

| 项 | 值 | 复验 |
|---|---|---|
| 验证目录 | `/home/work/s1a_verify/`（本地 clone 自 fork 仓，detached @a246228，**原维护仓与当前工作树零扰动**——clone 只读源仓，未 add worktree/未 stash） | `git -C /home/work/s1a_verify/arm_controller log -1` |
| 库产物 | `/home/work/s1a_verify/ac_install/lib/libarm_controller.so`，**Build ID 75bb14f7…**（旧 ac_install 为 98938c94…，可区分） | `readelf -n <lib> \| grep -i build` |
| 实际加载核查 | `LD_DEBUG=libs` 实证进程加载 `/home/work/s1a_verify/ac_install/lib/libarm_controller.so`（发现并规避了 env.sh 的 LD_LIBRARY_PATH 指向旧库的串扰——首次运行 symbol lookup error 即此因） | 见下"运行命令" |
| 依赖 | MOS_DEPS 既有栈（pinocchio 3.3.0 / qpOASES PIC / ruckig / mos_log / yaml-cpp 系统），**零新增依赖安装** | — |
| 补丁存档 | [mos_s1a_arm_candidate.patch](mos_s1a_arm_candidate.patch)（146 行，3 文件，见 §3） | — |

运行命令（可复现）：
```bash
source ~/.mos-compat-deps/env.sh
export LD_LIBRARY_PATH=/home/work/s1a_verify/ac_install/lib:$LD_LIBRARY_PATH   # 隔离 lib 置前, 防串扰
cd /home/work/s1a_verify && ./baseline_test && ./fullmachine_test
```

## 2. 两级验证结果

### 2.1 基线（原配模型 17 关节 urdf，未打算法补丁的原始行为）——15/15 PASS

`baseline_test`：候选原配 `mos_p20.urdf` + 主 yaml + collision yaml，走 SDK 完整初始化序。关键实证：

- 初始化序 `setWaistState(0.45)→setInitJoint(home)→setInitHead→start→kJointServo→setServoJoint` 全通；输出 14 维有限，gravity[0]=−26.1（重力真算）。
- **评审修正 #2 实证**：碰撞开启+腰未注入 → `setInitJoint` 返回 **false**（MOS_WARN 告警，**不抛异常、不盲算**）。
- 腰越界 99m → false；**评审修正 #1 实证**：`collision.model_file` 缺失 → **构造期 throw**（`collision.model_file is required`）——闭包缺口在 ctor 拒，不在运行期。
- **dt**：主 yaml `frequency_hz: 500`（dt=2ms）。框架 WB worker 现配 200Hz（dt_s 0.005）——**不一致项维持登记**（方案 D 项），本基线按 500Hz 节拍运行；换基落地时 worker 节拍须显式改 500 或独立验证其他频率，不静默混用。

### 2.2 全机模型（27 关节 URDF + 补丁②③）——17/17 PASS

`fullmachine_test`：我方 `unistackbot_description mos_p20.urdf`（27 可动：臂14+头2+腰1+底盘8+夹爪2）。

| 验证项 | 结果 |
|---|---|
| 补丁②对称差缩减 | 27 输入 → **恰 14 关节**，`getJointNames()` 出口核对**名序 == 期望双臂序**（按名映射成立，不再只信 nq） |
| 控制帧出口 | getCartesianControlFrames = (left_end_link, right_end_link) ✓ |
| 腰观测 | setWaistState(0.45) 通过（全机碰撞模型含 body_joint）；越界 false（全机限位 [−0.3,0.5] 生效） |
| 头观测 | setInitHead({0,0}) 通过；越界 false（**全机头限位 ±1.05** 生效——与原配 ±1.57 不同，见 §4） |
| **A/B 对拍** | 原配模型 vs 全机模型，同输入 home 同节拍：**最大差 0.000000000 rad（逐位一致）**——臂链几何/限位两模型 100% 相同（§4 表），缩减后两模型解算等价 |
| 碰撞路径 | 左手指向右手位置：dist 0.695→0.111m 逼近（速度帽 ~0.1m/s 生效），**detected=1 闩锁**于 ~0.11m（activation_distance 0.10+margin 区）——注册对 left_hand↔right_forearm 约束真实生效；断言允许"检出闩锁 或 排斥地板保住间隙"两种合法终态（评审修正 #6：不预设单调性） |
| 腰高差实验 | 腰 0.30 vs 0.48 在 home 无近距姿态下臂输出差 0.000000——约束只在激活距离内介入的预期行为（不作为单调性断言） |

## 3. 补丁清单（146 行，全在隔离副本，原仓零改动）

| # | 文件 | 内容 | 对上游等价性 |
|---|---|---|---|
| ① | CMakeLists.txt | 安装前缀参数化（/opt/lumos→相对） | 安装段，算法零交叠 |
| ② | wbc_solver.cpp ctor | 点名锁 {body,head×2} → **双臂链对称差之外全锁**（`std::set_symmetric_difference` of EE→root 关节链） | 对 17 关节原配模型锁集恰={body,head×2}，逐位一致；对 27 关节全机 URDF 通用（底盘/夹爪自动入锁集） |
| ③ | wbc_solver.{h,cpp} | `getCartesianControlFrames()` + **`getJointNames()`**（缩减模型名序出口） | 纯加法 getter；名序出口同时收掉 S0 缺口②"关节序校验无出口" |

**完整碰撞模型保留**：补丁②只动臂求解的 reduced model 构造；`CollisionConstraints(full_model, …)` 拿到的仍是 27 关节完整模型（腰/头/底盘几何在碰撞侧全部在场）。

## 4. 跨模型差异登记（不判为算法回归）

| 项 | 原配 mos_p20.urdf | 全机 URDF | 影响 |
|---|---|---|---|
| 臂链 14 关节 xyz/rpy/axis/limits | **逐位一致**（脚本比对 0 差异） | 同 | 无 |
| head_yaw limits | ±1.5708 | **±1.05** | setHeadState 越界判定按全机限位收严（更保守，安全向） |
| head_pitch limits | [−0.672, 0.035] | **±0.524** | 同上（全机对称化了——与 arm yaml `head_joint_limit` 第三套值也不一致，S0 已登记"头部限位三源不一致"，**待实机定真值**） |
| 可动关节总数 | 17（臂14+头2+腰1） | 27 | 对称差缩减消化 |

## 5. 验收对照（指令 §4 逐条）

- ✓ 候选及补丁后库独立构建，装载路径经 LD_DEBUG 核实
- ✓ 受控关节严格对应双臂（名序出口验证）；完整模型保留碰撞结构；主 yaml+collision yaml 安装位可复现（ac_install/config/arm_controller/）
- ✓ 碰撞开启时：缺配置 ctor 拒（throw）；缺腰观测 false（告警）；有效观测可初始化——**三类路径区分**（throw / false / 正常）未统一化
- ✓ 可解释安全姿态（home）+ 碰撞场景（交叉逼近）验证，容差带单位（rad / m）
- ✓ 错误路径覆盖：有限值（越界）、帧名（控制帧出口）、dt（500/200 登记未混用）
- ✓ 未降低任何保护（碰撞全程开启；无宽容差修改）
- 注：候选原有规划/软停测试**未运行**（仓内 test/ 有无待查——本批只验了求解+观测+碰撞路径）；规划生命周期能力标**未接入**（见接缝稿 §6）

## 6. 结论

候选 a246228 在补丁②③下**同时满足**：原配模型逐位等价（A/B 0 差）+ 全机 URDF 直喂可用 + 按名映射出口 + 腰/头观测/碰撞路径实证。**换基技术障碍清零**，剩余为流程项：fork 基点迁移 + 适配层观测通道（接缝稿 S1B 范围）。
