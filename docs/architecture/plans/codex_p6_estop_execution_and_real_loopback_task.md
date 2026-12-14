# Codex 任务单（P6）：内部急停执行逻辑与 `backend:=real` 虚拟总线闭环验证

> **目标仓库**：`/home/work/project/git_project/UniStackBot_ws/src/UniStackBot`  
> **目标分支**：`unistackbot_22.04`（仅在当前分支本地提交；**严禁 `git push`**，**严禁修改 `dev`/`main`**）  
> **核心目标**：
> 1. 在 `AlgorithmHost` 中落地真实、零延迟、不断使能、逐资源可配的内部急停执行逻辑（手臂默认停在当前实测位置并硬锁存拒收新控制，采用“撤除急停 → `/recover`”两步安全恢复）；
> 2. 落地仓内自包含的 `RobotSystem` + `udp` 本地环回真机参考配置与端到端闭环验收脚本，通过 `robot.launch.py config:=... backend:=real` 真正打通 `AlgorithmHost → RobotSystem → UdpMaster → 环回板端` 全链，在线路报文级验证跟踪、不断使能急停、拒收新控制与两步恢复。

---

## 0. 执行红线（必读）

1. **急停三条安全铁律（用户硬性裁决）**：
   - **绝不断使能**：急停全过程 `AlgorithmHost` 永不触发硬件 `disable()`，RT 环持续写入有限且安全的参考值以维持驱动看门狗与抗重力保持。
   - **手臂默认停在当前实测位置且拒收一切新控制**：触发急停后的下一拍 RT 周期即锁死当前实测位，之后所有新控制命令一律拒绝。
   - **逐资源差异策略与可扩展性**：保留并真实执行 `estop_policies` 四种词表（`hold_position` / `zero_velocity` / `zero_effort` / `delegate_to_algorithm`），支持后期异构部位扩展。
2. **两步安全解除（用户已拍板）**：
   - 广播 `/robot/emergency_stop` 传 `false` **永不解闩**；
   - `/<host>/emergency_stop(enable=false)` 仅撤除急停激活态，**保持原地锁存、仍不接受运动命令**；
   - 急停仍处于激活态时直接调用 `/<host>/recover` **必须拒绝**；
   - 必须先 `emergency_stop(false)` 再调用 `/<host>/recover`（校验反馈有效 + 重新锚定 + `kResume` 清保护闩），才恢复接受新控制目标。
3. **RT 纪律**：
   - `AlgorithmHost::update()` 中急停捕获与输出覆盖**零堆分配、零互斥锁、零字符串比较、零 syscall**；全部策略枚举与状态接口索引在 `on_init()` / `on_activate()` 预解析完毕。
4. **既有架构红线不变**：
   - 零跨包 `../`、零 ROS `unistackbot_common` 与 `unistackbot_algorithm/control/`、保持 `ulog`、`robot.launch.py` 零机型硬编码、**严禁删减 `README.md` 中的环境安装/ARM64/CycloneDDS 章节**。

---

## 1. 阶段一：`AlgorithmHost` 内部急停执行逻辑

修改 `unistackbot_controller/algorithm_host/algorithm_host_controller.{hpp,cpp}`（以及必要的运行时接口）：

### 1.1 策略预解析与参数校验（`on_init` / `on_activate`）
1. 新增轻量枚举：
   ```cpp
   enum class EstopPolicy : std::uint8_t {
     kHoldPosition = 0,
     kZeroVelocity = 1,
     kZeroEffort = 2,
     kDelegateToAlgorithm = 3
   };
   ```
2. 若配置了 `estop_policies`：
   - 长度必须等于去重后的命令资源数 `joints_.size()`，元素仅允许四种词表；
   - 强校验通道匹配：`hold_position` 要求该资源认领了 `position` 通道，`zero_velocity` 要求认领了 `velocity` 通道，`zero_effort` 要求认领了 `effort` 通道（不匹配直接 `on_init()` 返回 `ERROR` 拒启）。
3. 若未配置 `estop_policies`（为空）：
   - 按每资源认领通道自动推导默认策略：含 `position` → `kHoldPosition`（手臂默认行为）；否则含 `velocity` → `kZeroVelocity`；否则含 `effort` → `kZeroEffort`。
4. 在 `on_activate()` 中：
   - 预分配 `estop_hold_refs_`（大小等于 `cmd_iface_names_.size()`）；
   - 预解析 `joint_pos_state_idx_`（大小等于 `joints_.size()`），记录每个认领了 `position` 通道的资源对应的 `state_refs_` 中 `<joint>/position` 索引（无则为 `-1`）；
   - 重置急停内部标志（避免停用后再激活残留旧锁存目标）。

### 1.2 原子状态机与 RT 零延迟捕获（`update`）
使用无锁原子状态衔接非 RT 回调与 RT `update()`：
- `std::atomic<bool> estop_active_{false}`：当前急停是否处于激活态（`emergency_stop(true)` 或 `/robot/emergency_stop(true)` 置 `true`；仅 `emergency_stop(false)` 置 `false`）。
- `std::atomic<bool> estop_latched_{false}`：急停保护闩（触发急停时置 `true`；仅在 `estop_active_ == false` 且 `/recover` 成功时清 `false`）。
- `std::atomic<bool> estop_captured_{false}`：RT 首拍是否已完成停位捕获（触发急停前沿由 `false -> true` 时清 `false`）。
- `std::atomic<std::uint8_t> stop_phase_state_{0}`：`0=NotStarted`，`1=Active`（触发中/算法托管制动中），`2=Complete`（已捕获锁稳或算法进入 `kHolding`）。

RT 路径 `AlgorithmHost::update()` 行为：
1. 若 `estop_latched_.load(std::memory_order_acquire)` 为 `true`：
   - 若 `!estop_captured_.load(std::memory_order_relaxed)`（急停后首拍 RT 周期）：
     - 逐资源 `j` 按 `estop_policy_enums_[j]` 生成 `estop_hold_refs_`：
       - `kHoldPosition`：读取 `state_refs_[joint_pos_state_idx_[j]]` 的当前实测位置（若有效且有限则采用，否则回退 `last_refs_[pos_slot]`）锁入位置槽；若该资源还认领了速度/力矩槽则一并写 `0.0`；
       - `kZeroVelocity`：速度槽写 `0.0`（若同时认领力矩槽写 `0.0`，若同时认领位置槽则锁当前实测位防跳零）；
       - `kZeroEffort`：力矩槽写 `0.0`（若同时认领速度槽写 `0.0`）；
       - `kDelegateToAlgorithm`：该资源不强制覆写静态保持值，继续接收来自插件的 `kBraking`/`kHolding` 参考（忽略 `kNormal`），并在收到首次非 `kNormal` 或 `kHolding` 前维持 `last_refs_`。
     - 将非托管资源的 `last_refs_` 同步为 `estop_hold_refs_`，置 `estop_captured_ = true`，若不存在托管资源则立即置 `stop_phase_state_ = 2 (Complete)`，否则置 `1 (Active)` 并在插件进入 `AlgorithmState::kHolding` 时升为 `2 (Complete)`。
   - 在后续所有 RT 周期中（只要 `estop_latched_` 仍为 `true`）：
     - 仍调用 `buildObservationView()` 与 `runtime_->rtPublishObservation()`，保持观测遥测刷新与插件状态同步；
     - `rtTakeOutput(out)` 若取到帧：对非托管资源**完全忽略**（绝不被任何在途/旧算法帧覆写 `estop_hold_refs_`）；对 `kDelegateToAlgorithm` 资源仅采纳 `out.output_class != OutputClass::kNormal` 的安全帧（同样校验通道与有限性）；
     - 将 `last_refs_` 持续写入全部 `command_interfaces_`（**不断使能，驱动看门狗持续有帧**）。

### 1.3 非 RT 回调：急停触发、命令拒收、两步解除与遥测
1. `handleEmergencyStop(bool enable, std::string & message)`（返回 `bool success`）：
   - `enable == true`：
     - 置 `estop_captured_ = false`（仅在从非锁存进入锁存时，若已锁存则保持已锁定的位置不漂移！），置 `estop_active_ = true`、`estop_latched_ = true`、`stop_phase_state_ = 1`；
     - 若 `runtime_` 已激活，立即置 `runtime_->latchProtection()` 并向插件派发一次 `CommandType::kStop`（异步/停止快路径，不阻塞急停响应），让插件内部轨迹器同步停住；
     - 返回 `success = true`，`message` 说明已激活急停并保持当前状态。
   - `enable == false`：
     - 若此前 `estop_active_ == true`：仅置 `estop_active_ = false`，**保持 `estop_latched_ = true` 与 `runtime_->protectionLatched()` 不清**，返回 `success = true`，`message = "emergency stop cleared; holding current state until /recover"`；
     - 若此前本就不在激活态：返回 `success = true`，`message = "emergency stop already cleared"`（若仍处于 `estop_latched_`，在 message 中注明仍需 `/recover`）。
   - `onEmergencyStopTopic(bool active)`：仅 `active == true` 触发 `handleEmergencyStop(true, ...)`；`active == false` **直接忽略**。
2. `handleSubmit()`（同时覆盖 `/<host>/command` 与 `/<host>/submit_command`）：
   - 在时间与负载校验之前检查 `estop_latched_.load(std::memory_order_acquire)`：一旦为 `true`，**一律拒绝所有控制命令**（含 `kJointServo`、`kDirectReference`、`kResume`、规划命令等），返回 `admission = 2 (kRejected)`、`reason_code = 13 (kSoftStop)`、`detail = "emergency stop latched"`。
3. `/<host>/recover` 服务：
   - 若 `estop_active_.load(std::memory_order_acquire)` 为 `true`：直接拒绝，`accepted = false`，`reason = "emergency stop active; clear emergency_stop first"`；
   - 既有有效反馈检查保持不变；
   - 发送 `kResume` 被插件受理后：先用当前锁定的 `last_refs_` / 实测位确认无跳变，随后清除 `estop_latched_ = false`、`estop_captured_ = false`、`stop_phase_state_ = 0`、`runtime_->clearProtection()`，返回 `accepted = true`。
4. `publishState()`（`/<host>/state`）：
   - `protection_latched = (runtime_ && runtime_->protectionLatched()) || estop_latched_.load(std::memory_order_acquire)`；
   - `protection_reason`：急停激活态填 `"emergency_stop_active"`；已撤除急停待 recover 填 `"emergency_stop_latched"`；普通保护填 `"algorithm host protection"`；否则为空；
   - `stop_phase_state = stop_phase_state_.load(std::memory_order_acquire)`。

### 1.4 宿主单测补强（`unistackbot_controller/algorithm_host/test/`）
在现有 `test_host_bindings.cpp`（或新增 `test_host_estop.cpp`）中覆盖：
- `hold_position`：运动中触发急停 → RT 立即锁死当前实测位置 → 后续新命令一律被拒（`reason_code=13`）→ 广播 `false` 不解闩 → 未撤除急停时 `recover` 被拒 → `emergency_stop(false)` 仍保持且拒新命令 → `recover` 成功后恢复跟踪；
- 多通道混合策略（`hold_position` + `zero_velocity` + `zero_effort` + `delegate_to_algorithm`）：同宿主内各关节按各自策略独立生效；
- 非法 `estop_policies`（长度不符、未知策略、通道与策略不匹配）在 `on_init()` 明确拒启。

---

## 2. 阶段二：`backend:=real` 虚拟总线（UDP Loopback）参考配置与端到端闭环验证

在不依赖任何外部专有模型的前提下，用仓内已有 `RobotSystem` + `udp`（`UdpMaster` + `board_protocol` V2）跑通真正的 `robot.launch.py backend:=real` 闭环：

1. **提供轻量可复用的真机环回描述与配置示例**（放于 `test/fixtures/real_udp_loopback/`，零污染仓内 3 款机型默认配置）：
   - 最小 6 轴通用臂 URDF/xacro（或复用 `piper` 运动学 + 单独的 `RobotSystem` `<ros2_control>` 块，指定 `bus=udp`、`endpoint=127.0.0.1:<port>`、`board_ctrl_words=0x04,0x00,0x00,0x00`、6 个 `slot_kind=arm_head` 关节与 `motion=true`）；
   - 对应的 `robot.yaml`（`schema: unistackbot.robot/1`，`description.real` 指向上述真机描述，`runtime.default_backend: real`）、`controllers.yaml`（含显式 `estop_policies: [hold_position, ...]`）与 `joint_algorithm.yaml` / `external_algorithm.yaml`。
2. **新增本地 UDP 环回板端模拟器**（C++ 小工具或 Python 脚本，严格按 `unistackbot_protocol` V2 帧格式解码 `ControlFrameBits` 并回发 `ResponseFrameBits`，模拟 6 轴一阶跟随位置更新，并实时记录/断言在线路层收到的 `enable` 位与 `tar_pos`）。
3. **新增端到端验收脚本 `test/verify_real_estop_loopback.sh`**：
   - 拉起本地 UDP 环回板端模拟器（随机/隔离端口，退出时自动清理进程组）；
   - 使用标准统一入口启动：`ros2 launch unistackbot_bringup robot.launch.py config:=<...> backend:=real`；
   - 端到端断言全部 7 步：
     1. 确认活跃硬件插件确为 `unistackbot_robot_system/RobotSystem`，宿主 `anchored=true` 且反馈有效；
     2. 发送运动目标，确认机械臂跟踪到位；
     3. 运动途中触发急停（覆盖服务 `/<host>/emergency_stop(true)` 与广播 `/robot/emergency_stop(true)`），确认：
        - **线路报文上所有关节 `enable` 始终为 `1`（绝不断使能）**；
        - 机械臂立即停在触发瞬间实测位置附近且保持不动；
        - `/<host>/state` 上报 `protection_latched=true`、`protection_reason="emergency_stop_active"`、`stop_phase_state=2`；
     4. 急停期间向 `/<host>/command` 与 `/<host>/submit_command` 下发新目标，确认全部被拒（`reason_code=13`），且机械臂位置无漂移；
     5. 广播 `/robot/emergency_stop(false)`，确认急停未被解除；直接调用 `/<host>/recover`，确认被拒；
     6. 调用 `/<host>/emergency_stop(false)`，确认返回 `success=true`、`protection_reason="emergency_stop_latched"`，且继续下发目标仍被拒、位置仍锁定；
     7. 调用 `/<host>/recover`，确认 `accepted=true`、`protection_latched=false`、`stop_phase_state=0`，随后下发新目标跟踪到位。
4. **同步更新既有回归与文档**：
   - 检查并同步更新 `test/verify_unified_access.sh` / `test/unified_access.py` 中对 `/<host>/emergency_stop` 的预期断言（此前 P4 断言 `success=false` 预留态，现升级为断言真实急停、拒收新目标与两步恢复！）；
   - 同步更新 `docs/architecture/interfaces/external_ros_api.md`（将 `/<host>/emergency_stop`、`stop_phase_state`、`protection_reason` 及两步解除语义从“预留”更新为“已实现”，并核对全部字段描述）与 `docs/guides/sim2real_backend_guide.md`（补充 `backend:=real` 环回参考配置与验证命令）。

---

## 3. 阶段三：本地分批提交与全维度验收（严禁 `git push`，严禁动 `dev`/`main`）

建议拆为 2~3 笔本地提交（在 `unistackbot_22.04`，顺带纳入工作区已更新的 `docs/architecture/plans/README.md` 与本任务单）：
1. `feat(controller): 落地 AlgorithmHost 逐资源急停执行与两步安全恢复`
2. `test(real): 新增 RobotSystem UDP 环回配置与急停端到端闭环验收`
3. `docs(interfaces): 同步急停正式执行语义、两步恢复及真机环回文档`

### 必跑验收命令

```bash
# 1. 静态检查（零跨包 ../、robot.launch.py 零硬编码、README 环境搭建章节完整）
! grep -rn '\.\./' --include='CMakeLists.txt' --exclude-dir=.git .
! grep -nE 'piper|stationlite|arm7_test|dual_arm_host|piper_external_host|/arms/' unistackbot_bringup/launch/robot.launch.py

# 2. 双档独立前缀构建（20 纯框架包 & 21 全量包）
source /opt/ros/humble/setup.bash
rm -rf /tmp/unistackbot_p6_pure /tmp/unistackbot_p6_full
colcon --log-base /tmp/unistackbot_p6_pure/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --packages-skip mos_compat \
  --build-base /tmp/unistackbot_p6_pure/build \
  --install-base /tmp/unistackbot_p6_pure/install

colcon --log-base /tmp/unistackbot_p6_full/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --build-base /tmp/unistackbot_p6_full/build \
  --install-base /tmp/unistackbot_p6_full/install

# 3. 单元测试（宿主急停/绑定 + bringup 配置单测 + 离线算法单测）
source /tmp/unistackbot_p6_full/install/setup.bash
ctest --test-dir /tmp/unistackbot_p6_full/build/unistackbot_controller --output-on-failure
python3 -m unittest discover -s unistackbot_bringup/test -v
bash unistackbot_algorithm_solvers/control_plugins/test/run_external_algorithm_test.sh

# 4. 全部端到端回归（含新增真机 UDP 环回急停闭环）
bash test/verify_real_estop_loopback.sh
bash test/verify_unified_access.sh
bash test/verify_host_sim2real.sh
bash test/verify_host_morphology_switch.sh
bash test/smoke_sim_control.sh
```

完成后汇报：本地提交清单、`git status --short`（期望空）、静态与单测结果、双档 20/21 包构建结果，以及全部 5 条端到端脚本结果（重点列出 UDP 环回线路 `enable` 保持与急停停位/拒收/两步恢复实测数据）。
