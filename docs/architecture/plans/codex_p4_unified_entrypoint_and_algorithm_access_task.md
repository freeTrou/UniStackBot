# Codex 任务单（P4）：唯一入口 `robot.launch.py`、内外对等算法接入与原生急停接口

> **目标仓库**：`/home/work/project/git_project/UniStackBot_ws/src/UniStackBot`  
> **目标分支**：`unistackbot_22.04`（仅在当前分支本地提交；**严禁 `git push`**，**严禁修改 `dev`/`main`**）  
> **设计依据**：[p4_unified_entrypoint_and_algorithm_access_design.md](../design/p4_unified_entrypoint_and_algorithm_access_design.md)  
> **核心目标**：
> 1. 用唯一官方入口 `unistackbot_bringup/launch/robot.launch.py` 取代 `host.launch.py`（直接删除 `host.launch.py`，不留转发壳）；
> 2. 落地内部插件与外部 Topic 算法的 1:1 能力对等（`ControlState.observation_values` + 可配频率、`InterfaceReference.msg` + `kDirectReference` ABI v4、内置 `external_algorithm_adapter`）；
> 3. 为 `AlgorithmHost` 落地原生急停接口（整机话题 `/robot/emergency_stop` + 单宿主服务 `/<host>/emergency_stop`，`false` 话题绝不自动解闩）。

---

## 0. 执行红线（必读）

1. **只有一个新 launch**：删除 `unistackbot_bringup/launch/host.launch.py`，所有引用（含 `test/host_test_common.sh`、`test/verify_host_*.sh`、`README.md`、`docs/`）直接切到 `robot.launch.py`。
2. **严守全仓红线**：
   - `unistackbot_common` 与 `unistackbot_algorithm/control/` 严格零 ROS、零 `std::vector` 跨 ABI；
   - 全仓 `CMakeLists.txt` 保持 **零跨包 `../`**；
   - 保持 20 通用框架包 + 1 产品示范包 `mos_compat` 边界与 `ulog` 日志；
   - **严禁删减 `README.md` 中的环境安装、ARM64 板卡部署与 CycloneDDS 章节**。
3. **同步 ABI 说明**：`mos_compat/README.md` 注明外部 `arm_controller` 需同步适配 ABI v4。

---

## 1. 阶段一：接口与契约最小增量（ABI v4）

1. **`unistackbot_interface`**：
   - 新增 `msg/InterfaceReference.msg`（`string resource`, `uint8 channel`, `uint16 element`, `float64 value`, `bool feedforward`）并在 `CMakeLists.txt` 注册；
   - `msg/Command.msg` 新增 `unistackbot_interface/InterfaceReference[] direct_refs`（`cmd_type = 12`）；
   - `msg/ControlState.msg` 新增 `float64[] observation_values`（与 `observation_names[]`、`observation_valid[]`、`observation_stamps_ns[]` 一一对应，保留既有 `joint_*` 字段兼容）。
2. **`unistackbot_algorithm/control/`**：
   - `contract_version.hpp`：`kAlgorithmAbiVersion = 4`，`CommandType` 增加 `kDirectReference = 12`，新增 `kCommandTypeCount = 13`；
   - `types.hpp`：`AlgorithmCommand` 新增 `Span<InterfaceReference> direct_refs;`，`AlgorithmCapabilities::supports` 改为 `bool supports[kCommandTypeCount];`，保持全部 `is_standard_layout_v && is_trivially_copyable_v` 断言通过；
   - 同步适配 `joint_position_adapter.hpp` 与单测到 ABI v4（对 `kDirectReference` 返回 `kRejected / kUnsupportedCmd`）。

---

## 2. 阶段二：`AlgorithmHost` 对等观测/输出与原生急停接口

1. **`slot_arena.hpp` & `runtime_context.cpp`**：
   - `CommandSlot` 预分配 `std::vector<InterfaceReference> direct_refs`（`configure()` 按 `interface_ref_capacity` 一次预分配，ACTIVE 期零 `malloc`）。
2. **`AlgorithmHost` 观测与输出对等**：
   - 新增参数 `state_publish_rate_hz`（默认 `50.0`，校验 `> 0 && <= 500.0`），发布 `ControlState` 时填充 `observation_values[]`（涵盖关节与非关节观测）；
   - `buildAlgorithmCommand()` 将 `msg.direct_refs[i].resource` 名称解析为 `resource_index`（对照 `joints_`，未知资源名或未认领通道明确拒绝）；
   - `~/command` 流式回调支持省去 `valid_for_ns`/`generated_ns` 时自动补默认 TTL（参数 `stream_default_ttl_ms`，默认 `500`）与单调时间戳（`~/submit_command` 服务仍严格校验显式身份与 TTL）。
3. **原生急停接口（对外接口就位，内部急停处理先预留可扩展钩子）**：
   - 在 `AlgorithmHost` 对外暴露两个原生急停接口（零新增 `.srv`）：
     - 单宿主服务：`/<host>/emergency_stop`（复用 `unistackbot_interface/srv/EmergencyStop`）；
     - 整机广播话题订阅：参数 `estop_topic`（默认 `/robot/emergency_stop`，类型 `std_msgs/msg/Bool`）。
   - **内部处理与扩展位预留（严格遵守三铁律）**：
     - 宿主预留可选参数 `estop_policies[]`（与命令资源对齐，词表预留 `hold_position` / `zero_velocity` / `zero_effort` / `delegate_to_algorithm`，满足不同关节差异化处理与后期新部位扩展）；
     - 宿主抽离独立预留钩子（如 `handleEmergencyStop(bool enable, std::string & message)` 与 `onEmergencyStopTopic(bool active)`），在注释与实现中明确约束**不得断使能**；本轮钩子内仅做日志记录、更新预留状态标志并返回明确预留响应，不提前耦合复杂急停动作。
4. 扩展 `unistackbot_controller/algorithm_host/test/` 单测，覆盖 `kDirectReference`、`observation_values`、高频发布，以及 `/<host>/emergency_stop` 服务与 `/robot/emergency_stop` 话题预留入口可正常发现与调用。

---

## 3. 阶段三：内置外部算法桥接插件 `external_algorithm_adapter`

在 `unistackbot_algorithm_solvers/control_plugins/` 新增 `external_algorithm_adapter.hpp` 并注册 pluginlib 名 **`external_algorithm_adapter`**：
- 零 ROS，标准 `ControlAlgorithm` ABI v4 插件，支持任意 N 轴；
- 受理 `kDirectReference`（多通道 `pos`/`vel`/`eff` + `feedforward`）、`kJointServo`、`kStop`、`kResume`；
- 私有 YAML 配置：`min_pos` / `max_pos`、`max_vel`、`max_effort`、`max_step_delta`（单拍最大增量）、`cmd_timeout_s`（默认 `0.25`）；
- 安全护栏：NaN/Inf 立即拒绝，超限幅值与步长安全钳位；
- **外部断流看门狗**：收到外部有效命令进入 `kRunning` 后，超过 `cmd_timeout_s` 未收到新命令 → 自动转入 `kHolding`（位置保持最后合法位，速度/力矩置 0.0）并上报断流事件；
- 新增独立离线测试 `test/test_external_algorithm_adapter.cpp` + `test/run_external_algorithm_test.sh`（覆盖 60 轴零堆分配、多通道 `pos/vel/eff`、NaN 拦截、步长限幅、断流超时保持/归零与恢复、观测失鲜保护）。

---

## 4. 阶段四：唯一入口 `robot.launch.py`、外部示例与端到端验收

1. **删除 `unistackbot_bringup/launch/host.launch.py`，落地唯一入口 `unistackbot_bringup/launch/robot.launch.py`**：
   - 参数：`robot`（必填）、`backend`（`mock|mujoco|gz|real`）、`algorithm_mode`（`internal|external`，默认 `internal`）、`mode`（`single|split`）、`algorithm`（可选覆盖）、`state_publish_rate_hz`（可选）、`real_description`、`use_rviz`；
   - `piper` 宿主配置支持内部宿主 `piper_host`（`joint_position_adapter`）与外部宿主 `piper_external_host`（`external_algorithm_adapter`），按 `algorithm_mode` 激活对应宿主、另一个 `--inactive` 待命，支持运行期热切；
   - 同步更新 `test/host_test_common.sh` 等既有引用 `host.launch.py` 的文件直接调用 `robot.launch.py`。
2. **外部算法示例与验收**：
   - 更新 `unistackbot_demo/scripts/demo_host_client.py` 补 `direct` 与 `estop` 子命令；
   - 新增极简外部闭环算法节点 `unistackbot_demo/scripts/demo_external_algorithm.py`（订阅 `/<host>/state` 读 `observation_values` → 外部计算闭环参考 → 发 `kDirectReference` 回 `/<host>/command`）；
   - 新增 **`test/verify_unified_access.sh`**：
     1. 启动 `robot.launch.py robot:=piper backend:=mock algorithm_mode:=external`，运行 `demo_external_algorithm.py` 验证外部闭环跟踪到位；
     2. 停止外部算法发流，验证 `cmd_timeout_s` 外部断流看门狗触发安全保持不发飞；
     3. 验证原生急停预留接口 `/<host>/emergency_stop` 服务与 `/robot/emergency_stop` 话题均存在且可正常调用/订阅不报错；
     4. 通过 `ros2 control switch_controllers` 从 `piper_external_host` 热切至 `piper_host`（内部插件），跟踪到位后再切回 `piper_external_host`，验证外部↔内部无缝原子热切。
3. **同步更新文档**：
   - 更新 `README.md`（Quickstart 切换为 `robot.launch.py` + 简明内部/外部接入与急停接口表，**完整保留环境安装、板卡部署与 CycloneDDS 章节**）、`docs/guides/writing_control_algorithm_plugin.md` 与 `CLAUDE.md`。

---

## 5. 阶段五：本地提交与验收（严禁 `git push`，严禁动 `dev`/`main`）

拆为 3–4 笔本地提交（在 `unistackbot_22.04`，包含本批设计文档、任务单与索引更新），并实跑以下全部验收：

```bash
# 1. 静态检查：零跨包 ../、唯一 robot.launch.py（host.launch.py 已删除）、ABI=4
! grep -rn '\.\./' --include='CMakeLists.txt' --exclude-dir=.git .
test ! -e unistackbot_bringup/launch/host.launch.py
test -f unistackbot_bringup/launch/robot.launch.py
grep -n "kAlgorithmAbiVersion = 4" unistackbot_algorithm/control/contract_version.hpp

# 2. 离线单测（含 ABI v4 / 60 轴 / external_algorithm_adapter / TSan）
bash unistackbot_algorithm_solvers/control_plugins/test/run_joint_position_test.sh
bash unistackbot_algorithm_solvers/control_plugins/test/run_external_algorithm_test.sh
bash unistackbot_controller/algorithm_host/test/run_slot_runtime_test.sh

# 3. 双档独立前缀构建（20 纯框架包 & 21 全量包）
source /opt/ros/humble/setup.bash
rm -rf /tmp/unistackbot_p4_pure /tmp/unistackbot_p4_full
colcon --log-base /tmp/unistackbot_p4_pure/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --packages-skip mos_compat \
  --build-base /tmp/unistackbot_p4_pure/build \
  --install-base /tmp/unistackbot_p4_pure/install

colcon --log-base /tmp/unistackbot_p4_full/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --build-base /tmp/unistackbot_p4_full/build \
  --install-base /tmp/unistackbot_p4_full/install

# 4. 全部端到端验收（新验收 + 既有防回归）
source /tmp/unistackbot_p4_full/install/setup.bash
bash test/verify_unified_access.sh
bash test/verify_host_sim2real.sh
bash test/verify_host_morphology_switch.sh
bash test/smoke_sim_control.sh
```

完成后汇报：提交清单、`git status --short`、离线单测与 TSan 结果、双档 20/21 包构建结果及 4 条端到端验收脚本的实际退出码与关键断言摘要。
