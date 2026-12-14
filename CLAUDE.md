# CLAUDE.md — UniStackBot 唯一权威开发入口

统一宿主配置维护于 `unistackbot_bringup/config/robots/<robot>/`。接入新机型时用 `unistackbot.robot/1` 声明模型、模式和运行默认值。对外 ROS 行为以[现役接口手册](docs/architecture/interfaces/external_ros_api.md)为准。

> 后续新会话只需先读本文件，即可掌握全仓架构、边界铁律、构建测试命令、分支状态与协作方式。

---

## 1. 项目定位与核心目标

- **UniStackBot** 是面向 **ROS 2 Humble / C++17 / `ros2_control`** 的通用多形态实时控制框架。
- **核心理念**：
  1. **形态盲、流派盲**：框架不包办所有算法，而是定义标准契约（`ControlAlgorithm` ABI v5）与通用运行宿主（`UnifiedController`）。
  2. **分开与合一统一机制**：分开的部位算法（臂 / 腰 / 底盘 / 末端）= 多个 `UnifiedController` 实例认领互斥资源；全身协同 / VLA / RL 策略 = 单个 `UnifiedController` 实例认领整机资源；运行期通过 `ros2_control` 原生 `switch_controllers` 原子热切换。
  3. **Sim-to-Real 双后端同构**：同一套上层算法/客户端通过同一套 `UnifiedController` 与同构硬件接口流向 **仿真后端（Mock / MuJoCo / Gazebo）** 或 **真机后端（`RobotSystem`）**，通过一参切换 `backend:=mock|mujoco|gz|real`，上层代码零 `if (is_sim)`。

---

## 2. 一仓两域与 21 包架构（严格单向依赖）

`colcon list` 共发现 **21 个包**，且**全仓所有 `CMakeLists.txt` 严格零跨包 `../` 相对路径直引**，统一经标准 `find_package` 消费导出 target：

### A. 零 ROS 纯 CMake 基础层（1 包）
- **`unistackbot_common`**（`<build_type>cmake</build_type>`，**严禁引入任何 ROS 依赖**；导出 `unistackbot_common::unistackbot_common` 与 `unistackbot_common::ruckig`）：
  - `ulog/`：全仓统一异步无锁日志（256B 定长 POD、无锁限流宏 `ULOG_*_THROTTLE_MS`、跨 `.so` 单例导出）——**本仓统一保持 `ulog`，不使用 `mos_log`**；
  - `sp_latest/`：`SpscExchangeBuffer`（三槽 CAS 所有权交换，推荐首选；旧 `DynamicSpLatest` 待逐步退役）；
  - `sp_ring/`、`mpsc_ring/`：无锁环形队列；
  - `ruckig/`：vendored ruckig + 防御式封装 `otg_stream.hpp` / `cartesian_shaper.hpp`（一次编译共享，无下游重复 GLOB）；
  - `rt_tune/`：绑核 / `SCHED_FIFO` / 优雅降级 / 可选 `lock_memory()`；
  - `rt_stats/`：零 malloc 在线周期/抖动/p99/overrun 统计；
  - `rt_filter/`：一阶低通 LPF + 斜率/幅值限幅；
  - `stale_watch/`：三态周期陈旧看门狗。

### B. 纯通用框架域（19 包，`colcon build --packages-skip mos_compat` 独立构建）
- **契约与算法**：
  - `unistackbot_interface`：ROS 2 消息 / 服务 / Action 单一事实源；
  - `unistackbot_algorithm`：轻契约 SDK（`ControlAlgorithm` **ABI v5**、`IkSolver`、`urdf_fk`、`WholeBodySolver`、`ChassisSolver`；`control/` 严格零 ROS、零 `std::vector`）；
  - `unistackbot_algorithm_solvers`：纯通用/开源实现（`joint_position_adapter`、`analytic_piper`、`analytic_stationlite`、`trac_ik_solver`、`dualarm_dls`、`n_steer`）。
- **控制、描述与编排**：
  - `unistackbot_controller`：`UnifiedController` + `AlgorithmRuntime`（独立零 ROS 目标 `unistackbot_algorithm_runtime`，支持异步三槽交接与同步步进）、只读末端广播器 `ee_state_broadcaster` 与插件准入工具 `qualify_algorithm_plugin`。关节反馈使用标准 `joint_state_broadcaster`；
  - `unistackbot_description`：仓内参考机型 `arms/{piper,stationlite,arm7_test}` 与 `mobile_manipulators/r1_pro`。**本仓不内置 MOS URDF/mesh**；
  - `unistackbot_bringup`：整机唯一入口 `robot.launch.py`，按 `config/robots/<robot>/` 或仓外 `config:=` 装配。保留 `supervisor_node` 与通用 `deploy/2` 装配器 `recipe_assembly.py` / `deploy_assemble.py`；
  - `unistackbot_moveit_config`（历史试点，尚未接入统一宿主）、`unistackbot_demo`（提供 `demo_host_client.py`、`demo_joint_stream.py` 与 `demo_external_algorithm.py`）、`unistackbot_tool`（MCAP 录制 `record_verify.sh` v1.3，自动发现活跃 `UnifiedController` 话题）。
- **真机总线与硬件抽象（零 ROS 底层 + 单一 ROS 组合根）**：
  - `unistackbot_protocol`、`unistackbot_statemachine`、`unistackbot_bus`（`MasterBase` + 工厂）；
  - `unistackbot_serial`（RS-485）、`unistackbot_canfd`（SocketCAN）、`unistackbot_udp_board`（聚合板 UDP）；`unistackbot_hardware/ethercat_master/` 保留为设计占位目录；
  - `unistackbot_robot_system`：真机唯一碰 ROS 的 `SystemInterface` 组合根，`registerKnownBuses()` 已注册 `serial`、`canfd`、`udp` 三主站。
- **仿真后端（3 包）**：
  - `unistackbot_sim_control`（`SimControlHardware`：已对齐 `feedback_valid`/`feedback_stamp`、多通道 `pos/vel/eff`、可选 `cmd_delay_cycles`/`state_delay_cycles`、`/sim_control/set_feedback_valid` 失鲜注入与 `motion` 门控）、`unistackbot_mujoco`、`unistackbot_gazebo`。

### C. 产品域唯一示范包（1 包，单向依赖框架）
- **`unistackbot_products/mos_compat`**：收拢全部 MOS 专属配置（`mos_p20_*.yaml`）、启动脚本（`sdk_machine.launch.py`、`d3_b_debug.launch.py`、`d3_chain_start.sh`、`m1_e2e_verify.py`）、`/sdk` 兼容门面及 MOS 专属 `pluginlib` 插件（`mos_control_solvers`、`mos_chassis_solvers`、`mos_whole_body_solvers`）。框架域 20 包对 `mos_compat` **严格零反向依赖**；MOS URDF/mesh 及外部厂商库由部署方外部提供。

---

## 3. 核心契约与实时安全红线

1. **单一管理**：一台机器人一套官方 `controller_manager` / `resource_manager`；`RobotSystem` 是总线整机快照唯一读者。
2. **ABI v5 运行期可配置容量**：`ObservationView`、`CycleOutput`、`AlgorithmCommand`、`AlgorithmCapabilities` 使用标准布局、平凡可复制的 `Span<T>` / `MutableSpan<T>`（无 `32/128/96` 硬编码天花板）；所有槽池由 `AlgorithmRuntime` 在非 RT `configure()` 按实际配置（或 YAML `capacity.*`）一次性预分配，进入 `ACTIVE` 后零 `malloc`、零数组拷贝、零竞争。
3. **RT / 非 RT 严格隔离**：
   - `AlgorithmRuntime` 串行调用插件。默认 `async_worker` 由独立工作线程执行命令和步进。只有声明 `capabilities.rt_safe=true` 的插件可使用 `inline_rt`，在调用线程内本拍输入、本拍输出。
   - ABI v5 以 `command_channel_masks` 和 `interface_name` 描述资源通道和传感器分量。插件只在 configure 分配，实时插件的 activate（含恢复重锚）、submit 和 step 禁止分配、锁等待、阻塞 I/O 和日志。
   - RT `update()` 只做无锁交接或同步步进，严禁等待、`join`、析构或动态分配。回执由执行线程原子发布，内联模式拒绝依赖互斥账本的规划命令。
   - `deactivate()` 有界等待，超时保留插件与槽池所有权直至在途调用退出，绝不 `detach`。
   - 同步步进超时分为计数、非实时限流告警、连续超限锁存保持。默认 `latch_hold` 按逐资源策略保持使能并触发已开启的黑匣子，`warn_only` 仅计数告警。禁止在 RT 线程打印日志。
4. **多通道与传感器通用性**：
   - 支持逐资源多通道 `command_bindings.{resource, channel}[]`（`position`/`velocity`/`effort` 及同轴组合，向后兼容 `command_resources`）；
   - 支持 `observation_bindings.interface[]` 绑定任意非关节传感器（IMU / 里程计 / 六维力）；
   - 支持 `health_source_mode`：`strict`（真机 `RobotSystem` 与 `SimControlHardware` 默认）与 `derived_from_host_clock`（第三方 `mujoco`/`gz` 插件由宿主合成标准健康视图）。
5. **安全防线**：
   - 反馈保留真实 `valid` / `stamp`，失鲜时冻结时间戳不伪造新鲜度；
   - 保护锁存期间拒收普通命令（仅允许 `kStop`），反馈未恢复前拒收 `/recover`；
   - `motion: false` 禁用轴锚定实测位保持并继续上报反馈，不发零目标。
6. **数据与黑匣子**：统一采用 **MCAP + `metadata.yaml` sidecar**（`record_verify.sh` v1.3）；1kHz RT 黑匣子遵循“每 RT 线程独占独立 SPSC 锁页内存环 + 异常非 RT 后台汇流写同一 `.mcap`”原则。

---

### 实时线程交换原语统一归口 unistackbot_common（永久红线）

全仓业务包（包括 controller、hardware 和 robot_system）严禁私写无锁双缓冲、三缓冲或环形队列。已有组件有缺陷就在 common 修复。语义不匹配时在 common 增补同族标准组件，并配独立零 ROS、TSan、ASan/UBSan 并发单测。
最新值选 `SpscExchangeBuffer` 或复合槽 `SpscSlotExchange`，有序命令选 `SpscRing` 或动态复合槽 `SpscSlotQueue`。多写者使用 `mpsc_ring` 或在非实时侧串行化。各组件在装配期定容，持有槽位期间不得跨越下一次所有权交接。

## 4. 常用构建与验证命令

```bash
# 1. 纯通用框架构建（20 包，跳过 mos_compat）
source /opt/ros/humble/setup.bash
colcon build --packages-skip mos_compat

# 2. 全量构建（21 包，含产品示范包 mos_compat）
colcon build

# 3. 零 ROS 验证 unistackbot_common 独立构建与单测
cmake -S unistackbot_common -B /tmp/common_build -DCMAKE_INSTALL_PREFIX=/tmp/common_install
cmake --build /tmp/common_build -j && cmake --install /tmp/common_build
bash unistackbot_algorithm_solvers/control_plugins/test/run_joint_position_test.sh
bash unistackbot_controller/unified_controller/test/run_slot_runtime_test.sh

# 4. 一参切后端运行与双官方闭环验收（需先 source install/setup.bash）
ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=mock   # 或 backend:=mujoco
bash test/run_all.sh                          # 独立 ROS 域串行执行 10 条 E2E，以下命令供单项复测
bash test/e2e/verify_host_sim2real.sh              # Piper mock + MuJoCo 同构 + 失鲜保护恢复
bash test/e2e/verify_host_morphology_switch.sh     # StationLite 分开双宿主 ↔ 合一单宿主热切
bash test/e2e/smoke_sim_control.sh                 # /sim_control 冒烟回归
```

---

## 5. 分支模型与协作工作流

- **分支模型（3 条）**：
  - `main`：稳定发布主干（当前旧基线 `d225c39`，待整体发版时推进）；
  - `dev`：集成主干；
  - `unistackbot_22.04`：当前 Humble 主力开发分支（P0–P3 已全部在此分支闭环）。
- **归档标签（2 个）**：`archive/v0.1-main-d225c39`、`archive/v0.2-multirobot-dev`（保留早期四台开源机型资产可回溯）。
- **固定协作纪律**：
  1. **讨论定案 → 落盘计划**：与用户讨论技术方案后，将可执行任务单写入 `docs/architecture/plans/` 并登记至 [docs/architecture/plans/README.md](docs/architecture/plans/README.md)；
  2. **Codex 执行**：Codex 严格按任务单本地实现、验证并分批提交（严禁擅自 `git push`）；
  3. **独立审核**：由本助手逐项独立核查代码、静态红线、单测与构建日志，审核通过后回报用户并由用户手动同步远端。

## 6. 核心文档入口

- [上手手册](docs/guides/getting_started.md) · [宿主配置](docs/guides/controller_config_guide.md) · [ROS API](docs/architecture/interfaces/external_ros_api.md)
- [测试索引](test/README.md) 覆盖 test/e2e/ 现役验收、共享库及夹具。test/bench/rt_tune_boot.sh 与 test/bench/cpu_load.py 只用于专门的调优与压测。
- 总览与 5 分钟上手：[README.md](README.md)
- 通用多形态与 Sim2Real 架构设计：[docs/architecture/design/p2a_universal_host_sim2real_design.md](docs/architecture/design/p2a_universal_host_sim2real_design.md)
- 算法插件编写指南：[docs/guides/writing_control_algorithm_plugin.md](docs/guides/writing_control_algorithm_plugin.md)
- Sim-to-Real 双后端与 MCAP 指南：[docs/guides/sim2real_backend_guide.md](docs/guides/sim2real_backend_guide.md)
- 执行任务单索引：[docs/architecture/plans/README.md](docs/architecture/plans/README.md)
- 全部专题资料：[docs/README.md](docs/README.md)

### 宿主入口和急停扩展

内置机型与 UDP 环回夹具统一使用 `*_controller` 实例名。切换实例时同步更新 active、inactive、overrides 与客户端话题。保留 supervisor 的 `hosts` 参数和 MCAP 元数据键。

`robot.launch.py` 用 `algorithm_mode:=internal|external` 选择首个激活的宿主。ABI v5 的 `direct_refs` 由队列槽持有。流式 TTL 缺省仅用于 command 话题。单宿主 emergency_stop(true) 与广播 true 触发急停，RT 首拍捕获，锁存期间拒收所有控制命令（原因码 13）。广播 false 不解闩，必须逐宿主 emergency_stop(false) 后再 recover。急停必须保持驱动使能，按命令资源装配 `hold_position`、`zero_velocity`、`zero_effort` 或 `delegate_to_algorithm`。
