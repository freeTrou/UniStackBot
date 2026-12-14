# Codex 任务单（P2-B + P3）：真机三主站收口、基础组件增强、MCAP 适配与开发者主文档重写

> **目标仓库**：`/home/work/project/git_project/UniStackBot_ws/src/UniStackBot`  
> **目标分支**：`unistackbot_22.04`（仅在当前分支本地提交；**严禁 `git push`**，**严禁修改 `dev`/`main`**，待最终审核通过后由用户统一合入 `dev`/`main`）  
> **核心目标**：完成本轮演进的最后收口——打通 `RobotSystem` 三主站全量注册、修复并补强 `unistackbot_common` 组件、让 MCAP 录制原生覆盖 `AlgorithmHost`，并重写面向外部开发者的精简主文档与两篇实战指南。

---

## 0. 执行红线（必读）

1. **保留 `unistackbot_hardware/ethercat_master/` 空占位目录不动**（用户既定裁决）。
2. **严守架构红线**：
   - `unistackbot_common` 保持**严格零 ROS 依赖**（纯 CMake，不引入 `ament_cmake`/`rclcpp`）；
   - 全仓 `CMakeLists.txt` 保持 **零跨包 `../`**；
   - 保持 19 框架包 + `unistackbot_common` + 1 产品示范包 `mos_compat` 的严格单向边界与 `ulog` 日志统一。
3. **不要破坏 P2-A1 / P2-A2 已通过的双闭环回归**：`verify_host_sim2real.sh`、`verify_host_morphology_switch.sh` 与 `smoke_sim_control.sh` 必须保持全绿。

---

## 1. 阶段一（P2-B）：`RobotSystem` 三主站注册收口与硬件单测验证

1. **补齐三主站全量工厂注册（`unistackbot_robot_system`）**：
   - 在 `unistackbot_robot_system/package.xml` 与 `CMakeLists.txt` 中增加对 `unistackbot_serial` 与 `unistackbot_canfd` 的依赖与链接（与现有 `unistackbot_udp_board` 同方式，同步加进 `ament_export_dependencies`）。
   - 在 `unistackbot_robot_system/src/robot_system.cpp` 的 `RobotSystem::registerKnownBuses()` 中补齐：
     - `unistackbot_udp_board::UdpMaster::registerToMasterFactory()`（已有）
     - `unistackbot_serial::registerToMasterFactory()`（新增）
     - `unistackbot_canfd::registerToMasterFactory()`（新增）
   - 核对三套主站在工厂中的注册键名（如 `udp_board` / `serial` / `canfd`，以各包源码实际注册名为准，勿篡改既有键名）。
2. **新增三主站注册验证测试**：
   - 在 `unistackbot_robot_system/test/` 下新增轻量测试（如 `test_bus_registry.cpp`），调用 `RobotSystem::registerKnownBuses()` 后断言 `serial`、`canfd`、`udp_board`（按实际注册名）均已被 `MasterFactory` 识别，且未知总线名返回失败/空。
3. **验证硬件层零 ROS 测试套件**：
   - 运行 `unistackbot_hardware` 既有离线测试（`canfd_master/test/run_canfd_test.sh`、`udp_board_master/test/run_udp_board_test.sh`、`serial_master/test/test_serial_master.cpp`、`protocol/test/test_board_protocol_v2.cpp`、`statemachine/test/test_board_safety.cpp` 等，注意不留下编译产生的临时二进制在源码树中！）。

---

## 2. 阶段二（P3-1）：`unistackbot_common` 缺陷修复与轻量组件补强

1. **修复 `unistackbot_common/rt_tune/rt_tune.hpp`**：
   - 修复第 106–116 行 `char cores[256]` 无边界 `std::strcat` 在高核数（64/128 核）主机未绑核时可能触发栈溢出的缺陷（改用剩余空间追踪的安全 `std::snprintf`）。
   - 新增可选接口 `rt_tune::lock_memory()`（封装 `mlockall(MCL_CURRENT | MCL_FUTURE)`，失败仅返回 errno/错误位不抛不崩）。
2. **增强 `unistackbot_common/ulog/ulog.hpp`**：
   - 将单条消息缓冲从 `char msg[128]` 扩至 `char msg[256]`（同步更新 `static_assert(sizeof(ULogRecord) == ...)`，保持 trivially copyable）。
   - 新增内置限流宏 `ULOG_INFO_THROTTLE_MS(ms, fmt, ...)`、`ULOG_WARN_THROTTLE_MS(ms, fmt, ...)`、`ULOG_ERROR_THROTTLE_MS(ms, fmt, ...)`（使用无锁 `std::atomic<uint64_t>` 单调时间戳比较，RT 热路径零锁零 malloc）。
   - 在 `test_ulog.cpp` 补充长消息（>128B 不截断）与限流宏（高频循环调用仅按窗口放行）断言。
3. **新增两个极轻零 ROS 头文件组件（并纳入 `unistackbot_common/CMakeLists.txt` 安装面）**：
   - **`unistackbot_common/rt_stats/rt_stats.hpp` + `test_rt_stats.cpp`**：
     - 零 malloc 在线周期/耗时统计器（记录 `count`、`min_ns`、`max_ns`、`mean_ns`、`overrun_count`、`jitter_max_ns` + 定长分桶直方图近似 `p99_ns`），供 RT 环与基准复用。
   - **`unistackbot_common/rt_filter/rt_filter.hpp` + `test_rt_filter.cpp`**：
     - 一阶低通滤波器 `LowPassFilter`（含有限值防 NaN 保护）与斜率/幅值限幅器 `SlewRateLimiter`（Sim/Real 同口径）。
   - 更新 `unistackbot_common/CMakeLists.txt` 安装 `rt_stats/` 与 `rt_filter/` 头文件，更新 `unistackbot_common/README.md` 组件表。

---

## 3. 阶段三（P3-2）：MCAP 录制工具适配 `AlgorithmHost`

升级 `unistackbot_tool/scripts/record_verify.sh`（v1.2）：
1. 保持对既有参数（`<task> [--robot r] [--chain c] [--extra topic]... [--duration s] [--out dir]`）和旧控制链话题 100% 向后兼容。
2. 新增可选参数 `--host <name>`（可重复指定多个宿主，如 `--host left_arm_host --host right_arm_host`）；未显式传 `--host` 时，从 `ros2 topic list` 自动发现当前活跃的 `AlgorithmHost` 话题（匹配 `^/[^/]+/(state|command)$` 且类型为 `unistackbot_interface/msg/ControlState` 或 `Command`，或按命名后缀 `_host` 自动纳入），把 `/<host>/command` 与 `/<host>/state` 自动加入 MCAP 录制列表。
3. 在 `metadata.yaml` sidecar 中补充 `hosts:` 字段记录本次采集的宿主实例列表。
4. 同步更新 `unistackbot_tool/README.md` 说明 v1.2 变更。

---

## 4. 阶段四（P3-3）：面向外部开发者的主文档重写与两篇实战指南

1. **重写根目录 `README.md`**（面向首次接触本框架的外部工程师/开源用户，精简清晰、**零内部批次暗语**如 `D2-R4`/`B批`/`SM-01`）：
   - 清晰定位：ROS 2 Humble 通用多形态实时控制框架（**Sim-to-Real 双后端同构** + **分开多宿主 ↔ 合一单宿主统一机制** + **零 ROS 硬实时基础设施**）；
   - 一张清晰架构图与 21 包精简总表（`unistackbot_common` + 19 纯框架包 + 1 产品示范包 `mos_compat`）；
   - **5 分钟 Quickstart**：
     - 纯框架构建：`colcon build --packages-skip mos_compat`
     - 一参切后端运行：`ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=mock`（及 `backend:=mujoco`）
     - 上层控制与双闭环验证：`demo_host_client.py`、`test/verify_host_sim2real.sh`、`test/verify_host_morphology_switch.sh`；
   - 清晰文档导航链接。
2. **新增 2 篇开发者实战指南（零内部暗语，可直接照抄落地）**：
   - `docs/guides/writing_control_algorithm_plugin.md`：《如何编写一个 `ControlAlgorithm` 算法插件》（最小零 ROS C++17 插件模板、ABI v3 `Span`/`MutableSpan` 约定、多通道 `pos/vel/eff` 与 IMU 非关节观测绑定、离线单测与 `pluginlib` 注册三步走）。
   - `docs/guides/sim2real_backend_guide.md`：《Sim-to-Real 双后端切换与验证指南》（`backend:=mock|mujoco|gz|real` 一参切换、`health_source_mode`、`cmd_delay_cycles`/`state_delay_cycles`/`/sim_control/set_feedback_valid` 压测、分开↔合一热切换、MCAP 录制对拍）。
3. 同步更新 `docs/README.md` 与 `docs/architecture/plans/README.md` 索引。

---

## 5. 阶段五：本地分批提交与全量验收（严禁 `git push`，严禁动 `dev`/`main`）

拆为 4 笔清晰提交（在 `unistackbot_22.04`，顺带包含本任务单与 `plans/README.md` 更新）：
1. `feat(robot_system): 注册 serial/canfd/udp 三主站并补齐硬件注册测试`
2. `feat(common): 修复 rt_tune 边界、增强 ulog 限流并新增 rt_stats 与 rt_filter`
3. `feat(tool): 升级 record_verify.sh MCAP 录制以原生覆盖 AlgorithmHost 话题`
4. `docs: 重写面向开发者的主 README 并新增算法插件与 Sim2Real 实战指南`

### 必跑验收命令

```bash
# 1. 静态红线检查
! grep -rn '\.\./' --include='CMakeLists.txt' --exclude-dir=.git .
! grep -rnE 'ament_cmake|rclcpp|rosidl' unistackbot_common/CMakeLists.txt unistackbot_common/package.xml
test -d unistackbot_hardware/ethercat_master
bash -n unistackbot_tool/scripts/record_verify.sh

# 2. 纯净无 ROS 验证 unistackbot_common 独立构建 + 全部组件单测
env -i PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin" HOME="$HOME" \
  cmake -S unistackbot_common -B /tmp/p3_common_noros/build -DCMAKE_INSTALL_PREFIX=/tmp/p3_common_noros/install
env -i PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin" HOME="$HOME" \
  cmake --build /tmp/p3_common_noros/build -j && \
env -i PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin" HOME="$HOME" \
  cmake --install /tmp/p3_common_noros/build

g++ -std=c++17 -O2 -pthread -Wall -Wextra -Wconversion -Iunistackbot_common \
  unistackbot_common/ulog/test_ulog.cpp -o /tmp/test_ulog && /tmp/test_ulog | tail -n 5 && rm -f /tmp/test_ulog
g++ -std=c++17 -O2 -Wall -Wextra -Wconversion -Iunistackbot_common \
  unistackbot_common/rt_stats/test_rt_stats.cpp -o /tmp/test_rt_stats && /tmp/test_rt_stats && rm -f /tmp/test_rt_stats
g++ -std=c++17 -O2 -Wall -Wextra -Wconversion -Iunistackbot_common \
  unistackbot_common/rt_filter/test_rt_filter.cpp -o /tmp/test_rt_filter && /tmp/test_rt_filter && rm -f /tmp/test_rt_filter

# 3. 硬件层零 ROS 测试套件
bash unistackbot_hardware/canfd_master/test/run_canfd_test.sh
bash unistackbot_hardware/udp_board_master/test/run_udp_board_test.sh
# 以及编译运行 serial_master/test/test_serial_master.cpp 与三主站注册测试（二进制均放 /tmp）

# 4. 双档独立前缀 colcon build（20 纯框架包 & 21 全量包）
source /opt/ros/humble/setup.bash
rm -rf /tmp/unistackbot_p3_pure /tmp/unistackbot_p3_full
colcon --log-base /tmp/unistackbot_p3_pure/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --packages-skip mos_compat \
  --build-base /tmp/unistackbot_p3_pure/build \
  --install-base /tmp/unistackbot_p3_pure/install

colcon --log-base /tmp/unistackbot_p3_full/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --build-base /tmp/unistackbot_p3_full/build \
  --install-base /tmp/unistackbot_p3_full/install

# 5. 双闭环与既有冒烟最终回归
source /tmp/unistackbot_p3_full/install/setup.bash
bash test/verify_host_sim2real.sh
bash test/verify_host_morphology_switch.sh
```

完成后汇报：4 笔提交清单、`git status --short`（期望空）、零 ROS 单测与三主站注册测试结果、双档 20/21 包构建结果，以及 `verify_host_sim2real.sh` 与 `verify_host_morphology_switch.sh` 回归退出码。
