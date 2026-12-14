# Codex 任务单（P10）：整机健康监控 `supervisor` 升级与统一入口接入

> **目标仓库**：`/home/work/project/git_project/UniStackBot_ws/src/UniStackBot`  
> **目标分支**：`unistackbot_22.04`（仅在当前分支本地提交；**严禁 `git push`**，**严禁修改 `dev`/`main`**）  
> **核心目标**：
> 1. 升级 `unistackbot_interface/error_codes.hpp` 与 `unistackbot_bringup/supervisor_node`，使 `supervisor` 从旧单链观察窗演进为**多宿主整机健康聚合板**（支持任意数量 `AlgorithmHost` 的 `/<host>/state`、逐资源 `DEVICE` 反馈失鲜定位、以及可选 `BUS` 域状态汇总，统一发布至 `/supervisor/alerts` @ 50Hz）；
> 2. 在 `robot.launch.py` 与 `robot_config.py` 中以零硬编码方式接入 `use_supervisor`（命令行优先 > `robot.yaml` `runtime.supervisor` > 默认 `false`），自动传入当前模式宿主列表；
> 3. 在多宿主（`r1_pro` 4 宿主并发 + 热切）与失鲜注入（`piper` mock）及可选 `RobotSystem` 总线状态上完成端到端验收 `test/verify_supervisor.sh`。

---

## 0. 执行红线（必读）

1. **零机型硬编码红线**：
   - `robot.launch.py` 与 `supervisor_node` 严禁硬编码任何机型名或宿主名（`piper`、`stationlite`、`r1_pro`、`left_arm_host` 等），监控宿主列表完全由参数 `hosts` 驱动。
2. **热切不误报纪律**：
   - `inactive`（待命、`anchored == false`）的宿主不得被误判为 `HOST_SILENT`；只有曾进入 `anchored == true` 且在保持活跃期间消息静默超阈值才触发 `HOST_SILENT`；宿主切换去激活后（`anchored == false`）不产生误报。
3. **向后兼容红线**：
   - `use_supervisor` 默认 `false`，不影响既有 7 条端到端回归的启动拓扑；
   - `RobotSystem` 的可选总线状态导出默认关闭（`export_bus_state` 缺省 `false`），确保既有 `write_gate_test`（`26*5`）与 `test_robot_system_multichannel`（`35`）状态接口数断言 100% 兼容；
   - 零跨包 `../`、零 ROS `unistackbot_common`、保持 `ulog`、严禁删减 `README.md` 环境搭建/ARM64/CycloneDDS 章节。

---

## 1. 阶段一：扩展机器可读错误码表与 `RobotSystem` 可选总线健康导出

### 1.1 扩展 `unistackbot_interface/include/unistackbot_interface/error_codes.hpp`
按既有段位规划加性扩展 `ErrCode`（并同步补全 `err_code_message()` 与 `err_code_severity()`）：
- `SYSTEM` 域（1–9）：
  - `HOST_ESTOP = 5`（宿主急停激活/锁存，severity = `3` FAULT）
  - `HOST_PROTECTION = 6`（宿主保护闩锁，severity = `3` FAULT）
  - `HOST_SILENT = 7`（活跃宿主状态话题静默，severity = `3` FAULT）
  - `HOST_FAULT = 8`（算法运行态 `kFault`，severity = `3` FAULT）
- `DEVICE` 域（20–29）：
  - `FEEDBACK_INVALID = 20`（关节/传感器实测反馈无效或失鲜，severity = `3` FAULT）
- `BUS` 域（既有 `BUS_TIMEOUT = 10` severity = `1` DEGRADED，`BUS_LINK_DOWN = 11` severity = `3` FAULT，保持不变）。

### 1.2 `RobotSystem` 可选导出总线粗态（`unistackbot_robot_system`）
在 `RobotSystem` 中新增可选硬件参数 `<param name="export_bus_state">true</param>`（缺省 `false`）：
- 当为 `true` 时：
  - `export_state_interfaces()` 额外导出一个只读接口：`StateInterface(bus_name_, "bus_state", &bus_state_value_)`；
  - `read()` 中无锁更新 `bus_state_value_ = static_cast<double>(master_->state())`（对应 `NeutralState`: `0=kUnknown, 1=kDisabled, 2=kReady, 3=kEnabled, 4=kFault`）；
  - `joint_state_broadcaster` 自动将其纳入 `/dynamic_joint_states`，零额外 ROS 节点、零额外线程、零 RT 阻塞；
- 在 `test_robot_system_multichannel.cpp` 中补一条断言：开启 `export_bus_state=true` 时导出 `<bus>/bus_state` 并随 `master_->state()` 更新；默认关闭时接口数不变。

---

## 2. 阶段二：升级 `SupervisorRunner` 为多宿主整机健康聚合板

修改 `unistackbot_bringup/include/unistackbot_bringup/supervisor_node.hpp`（及必要参数声明/CMake 依赖）：

### 2.1 参数化配置（支持 `hosts` 列表）
- 声明节点参数：
  - `hosts`（`string[]`，默认空）：待监控的 `AlgorithmHost` 实例名列表（如 `["left_arm_host", "right_arm_host", "torso_host", "chassis_host", "whole_body_host"]`）；
  - `host_silent_timeout_s`（`double`，默认 `1.0`）：活跃宿主 `/<host>/state` 静默判据秒数；
  - `js_dropout_timeout_s`（`double`，默认 `1.0`）；
  - `publish_hz`（`double`，默认 `50.0`）。
- 若 `hosts` 非空：
  - 为每个 `<host>` 订阅 `/<host>/state`（`unistackbot_interface/msg/ControlState`，QoS KeepLast(1) Reliable）；
  - 同步订阅 `/dynamic_joint_states`（`control_msgs/msg/DynamicJointState`，QoS KeepLast(1) Reliable）以采集可选 `<bus>/bus_state` 接口（如开启 `export_bus_state`）。
- 保留 `/joint_states`、`/sim_control/paused` 及旧 `/cartesian_motion_controller/status`、`/ee_state` 订阅兼容（当 `hosts` 非空且从未收到旧 `cm`/`ee_state` 时，不把缺失的旧源当故障）。

### 2.2 三错误域聚合规则（50Hz 发布 `/supervisor/alerts`）
每次 `publish()` 按以下确定性规则填充 `SystemAlert`：
1. **操作态挂起（`STATE_PAUSED`）**：延续既有 `/sim_control/paused` 挂起与恢复重锚逻辑。
2. **`SYSTEM` 域**：
   - 必含 `joint_states`（`JS_DROPOUT`）；旧链有数据时保留 `cm` / `ee_state`；
   - 对 `hosts` 中的每个 `<host>` 推入一条定位记录（`system_locations = <host>`）：
     - 判定优先级（仅取最严重单码）：
       1. 若该宿主曾收到消息且上次 `anchored == true`、距今超过 `host_silent_timeout_s` → `HOST_SILENT (7)`；
       2. 否则若上次 `protection_reason` 为 `"emergency_stop_active"` 或 `"emergency_stop_latched"` → `HOST_ESTOP (5)`；
       3. 否则若 `controller_state == 4 (Fault)` → `HOST_FAULT (8)`；
       4. 否则若 `protection_latched == true` → `HOST_PROTECTION (6)`；
       5. 否则 → `NONE (0)`（含待命 `anchored == false` 的正常宿主）。
3. **`DEVICE` 域**：
   - 遍历当前活跃（`seen && anchored`）宿主的最近一帧 `ControlState`：
     - 按 `observation_names[i]` 去重归并每个资源（同资源多行观测取 AND：`valid = all rows valid`）；
     - 将资源名按稳定顺序填入 `device_locations`：若无效则填入 `FEEDBACK_INVALID (20)`，有效则填入 `NONE (0)`，并维护每资源累计异常拍数 `device_counts`。
4. **`BUS` 域**：
   - 来源一（显式总线状态）：若 `/dynamic_joint_states` 中存在接口名为 `"bus_state"` 的条目（`joint_names[k]` 为总线名），将其填入 `bus_locations`：
     - `kFault (4)` → `BUS_LINK_DOWN (11)`；
     - 曾进入 `Ready/Enabled` 后跌回 `kUnknown (0)` → `BUS_TIMEOUT (10)`；
     - 否则 → `NONE (0)`；
   - 来源二（无显式 `bus_state` 时的保守聚合）：当某活跃宿主观测非空且**全部观测行同时 `valid == false`** 时，记录 `<host>:bus` → `BUS_TIMEOUT (10)`（避免真机整条总线断链时 `BUS` 域空白）。
5. **整机聚合态 `msg.state`（worst-of）**：
   - 未收到 `/joint_states`（且 `hosts` 均未收到任何状态）→ `STATE_UNKNOWN (0)`；
   - 否则若三域任一错误码 `err_code_severity(code) >= 3` → `STATE_FAULT (3)`；
   - 否则若任一错误码 `err_code_severity(code) >= 1` → `STATE_DEGRADED (2)`；
   - 否则 → `STATE_OK (1)`。

### 2.3 接入 `robot_config.py` 与 `robot.launch.py`
1. `unistackbot_bringup/unistackbot_bringup/robot_config.py`：
   - 在 `RobotConfig` 中增加 `use_supervisor: bool` 字段；
   - 支持 `robot.yaml` 的 `runtime.supervisor`（bool，缺省 `false`），命令行 `use_supervisor` 显式传入时覆盖清单值（优先级：**CLI > `robot.yaml` > `false`**）；
   - 在 `test_robot_config.py` 中补充 `supervisor` 默认值、清单启用、CLI 覆写与非法类型拒启测试。
2. `unistackbot_bringup/launch/robot.launch.py`：
   - 新增 LaunchArgument `use_supervisor`（`default_value=''`, `choices=['', 'true', 'false']`）；
   - 当 `selected.use_supervisor` 为 `true` 时，自动拉起 `Node(package='unistackbot_bringup', executable='supervisor_node', parameters=[{'use_sim_time': common['use_sim_time'], 'hosts': selected.active + selected.inactive}])`；
   - 保持 `robot.launch.py` **零机型/宿主硬编码**！

---

## 3. 阶段三：端到端验收、文档同步与本地分批提交（严禁 `git push`，严禁动 `dev`/`main`）

### 3.1 新增端到端验收脚本 `test/verify_supervisor.sh`（及辅助脚本 `test/supervisor_check.py`）
1. **场景 A（R1 Pro 4 宿主多形态 + 急停 + 热切）**：
   - 启动 `ros2 launch unistackbot_bringup robot.launch.py robot:=r1_pro backend:=mock mode:=split use_supervisor:=true`；
   - 断言 `/supervisor/alerts` 达到 `STATE_OK (1)`，`system_locations` 含全部 5 个宿主名且全 `NONE (0)`；
   - 广播 `/robot/emergency_stop(true)` → 断言 `/supervisor/alerts` 在 1s 内切为 `STATE_FAULT (3)`，且 4 个活跃宿主均报 `HOST_ESTOP (5)`；
   - 两步恢复 4 宿主后 → 断言恢复 `STATE_OK (1)`；
   - 严格热切 4 宿主 → `whole_body_host`（并两步解除其待机继承急停）→ 断言整机保持 `STATE_OK (1)`，被停用的 4 个宿主不会误报 `HOST_SILENT`！
2. **场景 B（Piper 失鲜注入：`DEVICE` 域精准点名 + 保护）**：
   - 启动 `ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=mock use_supervisor:=true`；
   - 调用 `/sim_control/set_feedback_valid(joint1=false)` → 断言 `/supervisor/alerts` 切为 `STATE_FAULT (3)`，`device_locations` 中 `joint1` 精确报 `FEEDBACK_INVALID (20)`，`system_locations` 中 `piper_host` 报 `HOST_PROTECTION (6)`；
   - 恢复 `joint1=true` 并调用 `/piper_host/recover` → 断言 `/supervisor/alerts` 回到 `STATE_OK (1)`，`joint1` 回到 `NONE (0)`。

### 3.2 同步文档
- 更新 `docs/architecture/interfaces/external_ros_api.md`：
  - 启动参数表新增 `use_supervisor`；
  - `SystemAlert` 章节同步新增错误码 `5..8`、`20` 及多宿主 / `DEVICE` / `BUS` 聚合语义；
  - `unistackbot.robot/1` 清单说明补充 `runtime.supervisor`。
- 保持 `README.md` 环境搭建/ARM64/CycloneDDS 章节完整无删减。

### 3.3 建议分批提交（在 `unistackbot_22.04`，顺带纳入已更新的 `docs/architecture/plans/README.md` 与本任务单）
1. `feat(interface,robot_system): 扩展多宿主/设备错误码并支持 RobotSystem 可选总线状态导出`
2. `feat(bringup): 升级 supervisor 聚合多宿主/设备/总线健康并接入 robot.launch.py`
3. `test(supervisor): 新增整机健康聚合端到端验收并同步对外接口文档`

### 3.4 必跑验收命令

```bash
# 1. 静态检查：零跨包 ../、robot.launch.py 零机型硬编码、RobotSystem 零 UDP 符号
! grep -rn '\.\./' --include='CMakeLists.txt' --exclude-dir=.git .
! grep -nE 'piper|stationlite|arm7_test|r1_pro|dual_arm_host|whole_body_host|/arms/|/mobile_manipulators/' unistackbot_bringup/launch/robot.launch.py
! grep -nE 'board_assembly|board_protocol|SlotKind|board_layout|board_ctrl_word|parseJointSlot|parseBoardParams|validateBoardLayout|arm_kind_' \
  unistackbot_robot_system/include/unistackbot_robot_system/robot_system.hpp \
  unistackbot_robot_system/src/robot_system.cpp

# 2. 双档独立前缀构建（20 纯框架包 & 21 全量包）
source /opt/ros/humble/setup.bash
rm -rf /tmp/unistackbot_p10_pure /tmp/unistackbot_p10_full
colcon --log-base /tmp/unistackbot_p10_pure/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --packages-skip mos_compat \
  --build-base /tmp/unistackbot_p10_pure/build \
  --install-base /tmp/unistackbot_p10_pure/install

colcon --log-base /tmp/unistackbot_p10_full/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --build-base /tmp/unistackbot_p10_full/build \
  --install-base /tmp/unistackbot_p10_full/install

# 3. 单测 + 新增 supervisor 验收 + 全量既有回归
source /tmp/unistackbot_p10_full/install/setup.bash
ctest --test-dir /tmp/unistackbot_p10_full/build/unistackbot_robot_system -R 'bus_registry|multichannel' --output-on-failure
ctest --test-dir /tmp/unistackbot_p10_full/build/unistackbot_controller -R 'universal_host_bindings' --output-on-failure
python3 -m unittest discover -s unistackbot_bringup/test -v
bash test/verify_supervisor.sh
bash test/verify_r1_pro_multimorphology.sh
bash test/verify_flight_recorder.sh
bash test/verify_real_estop_loopback.sh
bash test/verify_unified_access.sh
bash test/verify_host_sim2real.sh
bash test/verify_host_morphology_switch.sh
bash test/smoke_sim_control.sh
```

完成后汇报：本地提交清单、`git status --short`（期望空）、静态与单测结果、双档 20/21 包构建结果，以及 `verify_supervisor.sh`（R1 Pro 4 宿主急停/热切 + Piper `DEVICE` 失鲜点名）和全部 7 条既有端到端回归结果。
