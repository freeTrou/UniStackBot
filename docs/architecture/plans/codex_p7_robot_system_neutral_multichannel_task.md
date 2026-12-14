# Codex 任务单（P7）：`RobotSystem` 协议中立化与多通道命令接口

> **目标仓库**：`/home/work/project/git_project/UniStackBot_ws/src/UniStackBot`  
> **目标分支**：`unistackbot_22.04`（仅在当前分支本地提交；**严禁 `git push`**，**严禁修改 `dev`/`main`**）  
> **核心目标**：
> 1. 消除 `RobotSystem` 对 UDP 聚合板私有协议（`board_layout_file`、`slot_kind`、`board_ctrl_words`、`arm_kind_`）的硬耦合，将其通过总线装配扩展点下沉回 `unistackbot_hardware/udp_board_master`，使 `RobotSystem` 成为真正协议中立的通用组合根；
> 2. 打破 `RobotSystem` 仅导出 `position` 的纯机械臂限制，支持按 URDF 真实声明导出 `position` / `velocity` / `effort` 任意单通道与多通道组合，实现与 `SimControlHardware` 及 `AlgorithmHost` ABI v4 的真机侧多形态同构；
> 3. 保持既有 UDP 板卡能力（26 物理槽/14 逻辑轴子集、双源对账、`motion_profile_file` 门控、P6 UDP 环回急停闭环 `verify_real_estop_loopback.sh`）100% 兼容，并补齐多通道门控单测与非 UDP 总线（`canfd` / 通用默认装配）经 `RobotSystem` 装配验证。

---

## 0. 执行红线（必读）

1. **`RobotSystem` 协议净度红线**：
   - 重构后的 `unistackbot_robot_system/src/robot_system.cpp` 与 `robot_system.hpp` 除 `registerKnownBuses()` 集中注册各已知总线工厂外，**严禁出现** `board_assembly.hpp`、`board_protocol.hpp`、`SlotKind`、`board_layout`、`board_ctrl_word`、`parseJointSlot`、`parseBoardParams`、`validateBoardLayout`、`arm_kind_` 等任何 UDP 板卡私有符号。
2. **零 ROS 硬件层红线不变**：
   - `unistackbot_hardware/{bus,protocol,statemachine,udp_board_master,serial_master,canfd_master}` 必须保持 **100% 零 ROS 依赖**（下沉 `loadBoardLayoutFile()` 到 `udp_board_master` 仅引入纯 C++ `yaml-cpp`）。
3. **既有安全与兼容红线**：
   - `motion_profile_file` 权限门控（缺 profile 且未显式 `allow_legacy_motion_params=true` 在主站 `start` 前拒启）、反向未知关节校验、首帧实测位防零跳播种、禁用轴按策略保持/停机、以及 P6 的 `verify_real_estop_loopback.sh` 全部等价保留；
   - 零跨包 `../`、保持 `ulog`、`robot.launch.py` 零机型硬编码、严禁删减 `README.md` 环境搭建/ARM64/CycloneDDS 章节。

---

## 1. 阶段一：在 `unistackbot_hardware/bus` 定义协议无关的装配扩展点

修改 `unistackbot_hardware/bus/include/unistackbot_bus/{master_base.hpp,master_factory.hpp}` 及对应 `.cpp`：

### 1.1 扩展通用数据结构（向后兼容既有测试）
1. 在 `master_base.hpp` 中新增轻量中立类型：
   ```cpp
   // 禁动轴 (motion=false) 的通用安全保持策略（不再硬编码 arm_kind_）
   enum class DisabledHoldPolicy : std::uint8_t
   {
     kStop = 0,         // 发 NodeMode::kStop，零载荷
     kHoldPosition = 1, // 发 NodeMode::kRun + 实测位锚定，speed=0, tau=0（不断使能）
   };

   // 组合根交给总线装配器的原始输入（协议无关，不含任何 ROS 类型）
   struct RawJointSpec
   {
     std::string name;
     std::unordered_map<std::string, std::string> params;
   };

   struct RawBusSpec
   {
     std::string bus;
     std::string endpoint;
     double rate_hz = 500.0;
     std::string protocol;
     std::string statemachine;
     std::unordered_map<std::string, std::string> bus_params;
     std::vector<RawJointSpec> joints;
   };

   // 装配器产出：物理节点表 + 逻辑关节到物理槽映射 + 每物理槽默认禁动策略
   struct ResolvedBusTopology
   {
     MasterConfig config;
     std::vector<std::string> physical_names;         // 物理节点名（长度 == config.nodes.size()）
     std::vector<std::size_t> logical_to_physical;    // 长度 == raw.joints.size()
     std::vector<DisabledHoldPolicy> disabled_policy; // 长度 == config.nodes.size()
   };
   ```
2. 在 `NodeSpec` 中补充通用字段（不影响既有聚合初始化/单测）：
   - `std::string name;`
   - `std::unordered_map<std::string, std::string> params;`
3. 在 `MasterConfig` 中补充通用段级透传字段：
   - `std::unordered_map<std::string, std::string> bus_params;`
   - 保留既有 `board_ctrl_word` / `board_layout` / `board_pcl` / `board_feedback_timeout_s` 字段，确保 `test_udp_master_v2` 等离线主站测试零破坏。

### 1.2 在 `MasterFactory` 注册可选 `BusConfigurator`
在 `master_factory.hpp` 增加：
```cpp
using BusConfigurator = bool (*)(
  const RawBusSpec & raw, ResolvedBusTopology & out, std::string & error);

bool registerBusConfigurator(const std::string & name, BusConfigurator fn);

// 查找已注册的总线装配器；未注册则返回 nullptr（调用方走通用默认装配）
[[nodiscard]] BusConfigurator findBusConfigurator(const std::string & name);

// 通用协议中立默认装配：URDF joint 1:1 映射为 NodeSpec，解析 node_id/protocol/
// statemachine/ratio/can_send_id/can_recv_id/baudrate/stale_cycles/disabled_policy
// 并透传 bus_params 与 node.params
[[nodiscard]] bool defaultConfigureBus(
  const RawBusSpec & raw, ResolvedBusTopology & out, std::string & error);
```
- `defaultConfigureBus` 面向所有标准总线（`canfd`、`serial`、未来 `ethercat`、测试桩）：
  - 段级解析可选 `baudrate`、`thread_priority`、`cpu_affinity`、`stale_cycles`；
  - 逐关节解析可选 `node_id`（缺省为索引）、`protocol`、`statemachine`、`ratio`、`can_send_id`、`can_recv_id`（均支持 `0x` 十六进制与十进制）、`disabled_policy`（`hold_position` | `stop`，缺省 `stop`，非法值报错拒绝）；
  - 将全部 `raw.bus_params` 写入 `out.config.bus_params`，全部 `joint.params` 写入 `spec.params`；
  - `logical_to_physical` 为恒等映射 `0..N-1`。

---

## 2. 阶段二：将 UDP 板卡装配逻辑完整下沉回 `udp_board_master`

修改 `unistackbot_hardware/udp_board_master/`：

1. 在 `CMakeLists.txt` 与 `package.xml` 引入 `yaml-cpp`（纯 C++ 零 ROS 依赖），同时确保头文件与库导出正确。
2. 将原位于 `robot_system.cpp` 的三块 UDP 私有逻辑迁入 `udp_board_master/src/board_assembly.cpp`（并暴露 `configureUdpBoard(const RawBusSpec &, ResolvedBusTopology &, std::string &)`）：
   - `loadBoardLayoutFile()`（`board_layout_file` 物理整板库存解析）；
   - `slotParamsMatch()`（URDF `slot_*` 参数与库存逐字段双源对账）；
   - 缺省模式与库存模式下的 `parseJointSlot()`、`parseBoardParams()`、`validateBoardLayout()`、`board_ctrl_words` 与 `board_feedback_timeout_s` 解析；
   - 按槽位类型设置默认 `disabled_policy`：`SlotKind::kArmHead` → `DisabledHoldPolicy::kHoldPosition`（若 URDF 节点显式指定了 `disabled_policy` 则以显式为准），其余 → `DisabledHoldPolicy::kStop`。
3. 在 `UdpMaster::registerToMasterFactory()` 中同时调用：
   - `unistackbot_bus::registerMaster("udp", ...)`
   - `unistackbot_bus::registerBusConfigurator("udp", &configureUdpBoard)`
4. 同步适配 `unistackbot_robot_system/test/write_gate_test.cpp`：其使用 `"p1_stub"` 桩主站测 UDP 配方，注册 `"p1_stub"` 时一并挂接 `configureUdpBoard`，保证既有 write-gate 测试契约零回归。

---

## 3. 阶段三：`RobotSystem` 净化与多通道（`position`/`velocity`/`effort`）改造

修改 `unistackbot_robot_system/{include/unistackbot_robot_system/robot_system.hpp,src/robot_system.cpp}`：

### 3.1 协议中立的 `on_init()`
1. 组装 `RawBusSpec`（从 `info_.hardware_parameters` 与 `info_.joints` 提取纯键值，不解析任何协议专有键）；
2. 调用 `registerKnownBuses()`；
3. 查找 `findBusConfigurator(bus)`：有则调用，无则调用 `defaultConfigureBus()` → 得到 `ResolvedBusTopology`；
4. 独立于总线完成**通用运动权限与命令通道解析**：
   - 保留 `motion_profile_file` + `topology_file` 权威校验及 `allow_legacy_motion_params` 显式回退（双向校验未知关节名，主站 `start` 前拒启）；
   - 遍历 `info_.joints`，读取每个逻辑关节的 `<command_interface name="..."/>`：
     - 仅允许 `"position"`、`"velocity"`、`"effort"`；遇到未知接口名直接 `ERROR` 拒启；
     - 记录每物理槽的通道掩码：`has_cmd_pos_`、`has_cmd_vel_`、`has_cmd_eff_`；
   - 读取逐关节可选参数：`max_velocity`（→ `cruise_`）、`kp`（→ `default_kp_`，缺省 `0.0`）、`kd`（→ `default_kd_`，缺省 `0.0`）、`disabled_policy`（若显式声明 `hold_position`/`stop` 则覆写装配器默认，非法值拒启）；
5. 分配三通道缓冲 `cmd_pos_`、`cmd_vel_`、`cmd_eff_`（长度 = `physical_names.size()`），创建并 `start()` `MasterBase`。

### 3.2 多通道 `export_command_interfaces()`、`read()` 与 `write()`
1. **`export_command_interfaces()`**：
   - 遍历所有逻辑关节 `i`（对应物理槽 `p = logical_phys_[i]`）：仅当 `motion_[p]` 为 `true` 时，按 URDF 声明顺序导出该关节的命令接口：
     - `position` → `&cmd_pos_[p]`
     - `velocity` → `&cmd_vel_[p]`
     - `effort` → `&cmd_eff_[p]`
2. **`on_configure()`**：
   - 清零 `cmd_pos_`、`cmd_vel_`、`cmd_eff_`、`state_pos_`、`state_vel_`、`state_eff_`、`valid_`、`stamp_` 与 `anchor_ok_` / `seeded_`。
3. **`read()` 首帧安全播种**：
   - 首次收到某节点 `valid == true` 快照时：
     - 若 `has_cmd_pos_[i]`：`cmd_pos_[i] = state_pos_[i]`（实测位锚定，防回零）；
     - `cmd_vel_[i] = 0.0`；
     - `cmd_eff_[i] = 0.0`；
     - `seeded_[i] = true`。
4. **`write()` 形态无关门控**：
   - 若 `motion_[i]` 为 `true`：
     - `cmd_tx_[i].mode = NodeMode::kRun;`
     - `cmd_tx_[i].position = has_cmd_pos_[i] ? cmd_pos_[i] : (anchor_ok_[i] ? state_pos_[i] : 0.0);`
     - `cmd_tx_[i].speed = has_cmd_vel_[i] ? cmd_vel_[i] : cruise_[i];`
     - `cmd_tx_[i].tau = has_cmd_eff_[i] ? cmd_eff_[i] : 0.0;`
     - `cmd_tx_[i].kp = default_kp_[i];`
     - `cmd_tx_[i].kd = default_kd_[i];`
   - 若 `motion_[i]` 为 `false`：
     - 若 `disabled_policy_[i] == DisabledHoldPolicy::kHoldPosition && anchor_ok_[i]`：
       - `cmd_tx_[i].mode = NodeMode::kRun;`
       - `cmd_tx_[i].position = state_pos_[i];`
       - `cmd_tx_[i].speed = 0.0;`
       - `cmd_tx_[i].tau = 0.0;`
     - 否则：
       - `cmd_tx_[i].mode = NodeMode::kStop;`
       - `cmd_tx_[i].position = 0.0;`
       - `cmd_tx_[i].speed = 0.0;`
       - `cmd_tx_[i].tau = 0.0;`

---

## 4. 阶段四：测试补强、本地分批提交与全维度验收

### 4.1 新增测试（`unistackbot_robot_system/test/`）
新增 `test_robot_system_multichannel.cpp` 并注册进 `unistackbot_robot_system/CMakeLists.txt` CTest：
1. **多通道导出与门控测试**（使用 stub `MasterBase`）：
   - 构造混合形态 URDF：1 位置臂轴（`position`）+ 1 速度轮轴（`velocity`）+ 1 力矩轴（`effort`）+ 1 全通道混控轴（`position`+`velocity`+`effort`+`kp`/`kd`）+ 1 禁用保持轴（`motion=false, disabled_policy=hold_position`）+ 1 禁用停机轴（`motion=false, disabled_policy=stop`）+ 1 只读被动轴；
   - 断言导出接口名与数量精确一致；
   - 断言非法命令接口名（如 `"bogus"`）与非法 `disabled_policy` 在 `on_init()` 拒启；
   - 断言首帧播种：`position` 锚定非零实测位、`velocity`/`effort` 归零；
   - 断言 `write()` 逐通道准确写入 `NodeCommand.{position,speed,tau,kp,kd}`，且禁用保持轴发 `kRun@state_pos`、禁用停机轴发 `kStop@0`。
2. **UDP 装配下沉单测**：
   - 验证 `configureUdpBoard` 独立处理 `board_layout_file`（物理多槽→逻辑子集）、双源槽位不一致拒启、非法 `slot_kind` 拒启与 `arm_head` 默认 `kHoldPosition` 推导。
3. **通用/CAN FD 装配经 `RobotSystem` 验证**：
   - 验证通过 URDF `<param name="can_send_id">` / `can_recv_id` / `ratio` / `protocol` / `statemachine` 经 `defaultConfigureBus` 正确组装 `MasterConfig` 并传入 `MasterBase::start()`（若环境具备 `vcan` 可补充真实 `canfd` 虚拟总线测试）。

### 4.2 建议分批提交（在 `unistackbot_22.04`，顺带纳入已更新的 `docs/architecture/plans/README.md` 与本任务单；严禁 `git push`，严禁动 `dev`/`main`）
1. `feat(hardware): 在 bus 层新增协议无关装配钩子并将 UDP 板卡装配下沉回 udp_board_master`
2. `feat(robot_system): 净化 RobotSystem 并支持多通道命令导出与形态无关门控`
3. `test(robot_system): 新增多通道真机抽象、UDP 下沉与通用总线装配测试并同步文档`

### 4.3 必跑验收命令

```bash
# 1. 静态红线：零跨包 ../、robot_system 零 UDP 私有耦合符号、robot.launch.py 零硬编码
! grep -rn '\.\./' --include='CMakeLists.txt' --exclude-dir=.git .
! grep -nE 'board_assembly|board_protocol|SlotKind|board_layout|board_ctrl_word|parseJointSlot|parseBoardParams|validateBoardLayout|arm_kind_' \
  unistackbot_robot_system/include/unistackbot_robot_system/robot_system.hpp \
  unistackbot_robot_system/src/robot_system.cpp
! grep -nE 'piper|stationlite|arm7_test|dual_arm_host|piper_external_host|/arms/' unistackbot_bringup/launch/robot.launch.py

# 2. 双档独立前缀构建（20 纯框架包 & 21 全量包）
source /opt/ros/humble/setup.bash
rm -rf /tmp/unistackbot_p7_pure /tmp/unistackbot_p7_full
colcon --log-base /tmp/unistackbot_p7_pure/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --packages-skip mos_compat \
  --build-base /tmp/unistackbot_p7_pure/build \
  --install-base /tmp/unistackbot_p7_pure/install

colcon --log-base /tmp/unistackbot_p7_full/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --build-base /tmp/unistackbot_p7_full/build \
  --install-base /tmp/unistackbot_p7_full/install

# 3. 硬件层与 RobotSystem 单测
source /tmp/unistackbot_p7_full/install/setup.bash
ctest --test-dir /tmp/unistackbot_p7_full/build/unistackbot_robot_system -R 'bus_registry|multichannel' --output-on-failure
ctest --test-dir /tmp/unistackbot_p7_full/build/unistackbot_controller -R 'universal_host_bindings' --output-on-failure
bash unistackbot_hardware/udp_board_master/test/run_test_udp_v2.sh
bash unistackbot_hardware/canfd_master/test/run_test_canfd.sh || true
python3 -m unittest discover -s unistackbot_bringup/test -v

# 4. 全部端到端回归（含 P6 的 UDP 环回真机急停闭环）
bash test/verify_real_estop_loopback.sh
bash test/verify_unified_access.sh
bash test/verify_host_sim2real.sh
bash test/verify_host_morphology_switch.sh
bash test/smoke_sim_control.sh
```

完成后汇报：本地提交清单、`git status --short`（期望空）、静态净度扫描结果、双档 20/21 包构建结果、多通道/UDP 下沉/通用装配单测结果，以及全部 5 条端到端回归脚本结果。
