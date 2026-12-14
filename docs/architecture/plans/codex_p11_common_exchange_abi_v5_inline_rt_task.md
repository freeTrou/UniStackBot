# Codex 任务单（P11）：实时交换组件归口 `common`、ABI v5 受控演进、零 ROS `AlgorithmRuntime` 与 `inline_rt` 模式

> **目标仓库**：`/home/work/project/git_project/UniStackBot_ws/src/UniStackBot`  
> **目标分支**：`unistackbot_22.04`（仅在当前分支本地提交；**严禁 `git push`**，**严禁修改 `dev`/`main`**）  
> **核心目标**：
> 1. **实时线程交换原语全仓统一归口 `unistackbot_common`**：在 `unistackbot_common/sp_latest/` 补齐复合槽零拷贝三槽交换组件 `SpscSlotExchange<Slot>`，在 `unistackbot_common/sp_ring/` 补齐动态容量复合槽 FIFO `SpscSlotQueue<Slot>`；删除 `unistackbot_controller/runtime` 中私造的 `SlotArena` 与手写 `head_`/`tail_` 命令环，让整个框架 100% 复用 `unistackbot_common` 同一套无锁交换组件；
> 2. **ABI v5 受控演进（解决外部算法工程师 5 项真实接口痛点）**：新增 `AlgorithmCapabilities::rt_safe`、`AlgorithmConfig::command_channel_masks`、`ObservationBinding::interface_name`，真实填充 `CycleInput::actual_dt_s` 与 `step_deadline_ns`，写清 `activate()` 恢复重锚零分配与 `kStop` 握手契约；
> 3. **零 ROS `AlgorithmRuntime` 核心目标 + `execution_mode: async_worker | inline_rt`**：将 `AlgorithmRuntime` 编译为独立零 ROS 纯 C++ 库目标（清空 ROS 环境可独立编跑 Standalone 闭环），支持 0 拍延迟 `inline_rt` 同步步进模式（强制校验 `rt_safe == true` + 无锁命令回执 + 三级超时看门狗）。

---

## 0. 执行红线（必读）

1. **实时线程交换组件唯一源红线（新增永久架构红线，同步写入 `CLAUDE.md`）**：
   - 全仓禁止任何业务包（`unistackbot_controller`、`unistackbot_hardware`、`unistackbot_robot_system` 等）私自手写无锁双/三缓冲或环形队列；
   - 组件有缺陷则修 `unistackbot_common`，语义不匹配则在 `unistackbot_common` 增补同族标准组件并配独立 TSan/ASan 单测，全框架统一复用。
2. **RT 热路径与安全红线**：
   - `inline_rt` 模式下，**严禁**将未声明 `capabilities.rt_safe == true` 的插件放行启动（`on_configure()` 必须 fail-fast 拒启）；
   - `inline_rt` 模式下 `rtStepInline()` 热路径 **0 堆分配、0 互斥锁、0 syscall、0 日志打印**；
   - 连续超时触发 `latch_hold` 时**绝不断使能**，按每资源 `estop_policies` 执行不断使能安全保持，上报 `protection_reason="inline_rt_overrun"` 并自动触发黑匣子抓窗。
3. **既有架构红线不变**：
   - `unistackbot_common`、`unistackbot_algorithm/control/`、`unistackbot_algorithm_runtime` 保持 **100% 零 ROS 依赖**；
   - 零跨包 `../`、保持 `ulog`、`robot.launch.py` 零机型硬编码、`RobotSystem` 零 UDP 私有符号、严禁删减 `README.md` 环境搭建/ARM64/CycloneDDS 章节。

---

## 1. 阶段一：实时线程交换组件统一归口 `unistackbot_common`

### 1.1 `unistackbot_common/sp_latest/spsc_exchange_buffer.hpp` 新增 `SpscSlotExchange<Slot>`
- 保留既有 `SpscExchangeBuffer<T>`（同质 POD 数组版，总线层零破坏兼容）；
- 同文件（或同目录 `spsc_slot_exchange.hpp` 并由 `spsc_exchange_buffer.hpp` 导出）新增面向**装配期动态定容异构复合槽**的零拷贝 3 槽无锁交换组件 `unistackbot_common::SpscSlotExchange<Slot>`：
  - `template<class Init> void init(Init init)`：装配期一次性初始化 3 个槽（`front_` 读者独占、`back_` 写者独占、`middle_` 原子交换槽，与 `SpscExchangeBuffer` 同族无竞争保证）；
  - `Slot & writeSlot() noexcept`：写者原地填槽；
  - `void publishSlot() noexcept`：1 次 `atomic::exchange(..., memory_order_acq_rel)` 零拷贝交权；
  - `const Slot * takeSlot() noexcept`：有新帧则 1 次 `atomic::exchange(..., memory_order_acq_rel)` 取回独占只读槽指针，无新帧返回 `nullptr`；
  - `static_assert(std::atomic<unsigned>::is_always_lock_free)`。

### 1.2 `unistackbot_common/sp_ring/sp_ring.hpp` 新增 `SpscSlotQueue<Slot>`
- 保留既有编译期定容 POD `SpscRing<T, Capacity>`；
- 同目录新增装配期定容的复合槽 FIFO `unistackbot_common::SpscSlotQueue<Slot>`（供命令队列等需动态容量复合适配场景复用）：
  - `template<class Init> void init(std::size_t capacity, Init init)`（`capacity > 0`）；
  - `Slot * tryReserveWrite() noexcept` + `void commitWrite() noexcept`（零拷贝原地写入命令槽再 `release` 发布 `tail_`）；
  - `const Slot * peekRead() const noexcept` + `void consumeRead() noexcept`（`acquire` 读取槽再 `release` 推进 `head_`）；
  - `std::size_t size() const noexcept`、`std::size_t capacity() const noexcept`、`void reset() noexcept`；
  - `head_` / `tail_` `alignas(64)` 防伪共享。

### 1.3 零 ROS 独立单测
- 为 `SpscSlotExchange<Slot>` 与 `SpscSlotQueue<Slot>` 补齐独立零 ROS 单测（含复合含 `std::vector` 槽、清空 ROS 环境普通 + TSan + ASan/UBSan 并发锤测零告警）；
- 更新 `unistackbot_common/CMakeLists.txt` 安装头与 `unistackbot_common/sp_latest/README.md`、`sp_ring/README.md`，明确全仓实时交换组件选型表。

---

## 2. 阶段二：ABI v5 受控契约演进（`unistackbot_algorithm/control/`）

1. `contract_version.hpp`：
   - `inline constexpr std::uint32_t kAlgorithmAbiVersion = 5;`
   - 新增通道位掩码常量：
     ```cpp
     inline constexpr std::uint8_t kChannelMaskPosition = 1u << 0;
     inline constexpr std::uint8_t kChannelMaskVelocity = 1u << 1;
     inline constexpr std::uint8_t kChannelMaskEffort   = 1u << 2;
     ```
2. `algorithm.hpp`：
   - `inline namespace abi_v5`（防止加载旧 ABI v4 插件二进制）；
   - 更新契约注释，明确说明：
     - 支持 `async_worker`（默认）与 `inline_rt`（仅当 `capabilities.rt_safe == true`）；
     - `configure()` 是唯一允许动态分配的阶段；对 `rt_safe` 插件，`activate()`（含 `/recover` 重锚）、`submit()`、`step()` 均不得进行堆分配、锁等待或阻塞 I/O；
     - 清晰写明 `kStop` / `delegate_to_algorithm` 握手要求（置 `output_class = kBraking/kHolding`、`state = kStopping/kHolding`）。
3. `types.hpp`（全部维持 `standard_layout` + `trivially_copyable` `static_assert`）：
   - `ObservationBinding` 增加 `ResourceName interface_name;`（宿主填入 `obs_interfaces_[i]`，如 `"angular_velocity.x"`，让非关节传感器完全自描述）；
   - `AlgorithmConfig` 增加 `Span<std::uint8_t> command_channel_masks;`（长度与 `command_resources` 一致，告诉插件每个资源已认领 `pos`/`vel`/`eff` 哪些通道）；
   - `AlgorithmCapabilities` 增加 `bool rt_safe;`（默认 `false`）。
4. 同步升级仓内所有插件适配 ABI v5：
   - `joint_position_adapter.hpp`：校验 `kAlgorithmAbiVersion`、声明 `capabilities.rt_safe = true`（确保 `activate`/`submit`/`step` 全程零堆分配）、校验认领通道含 `kChannelMaskPosition`；
   - `external_algorithm_adapter.hpp`：校验 `kAlgorithmAbiVersion`、声明 `capabilities.rt_safe = true`（确保零堆分配），校验输入引用通道匹配 `command_channel_masks`；
   - `unistackbot_controller/algorithm_host/test/host_probe_plugin.cpp`：适配 ABI v5，支持测试配置 `rt_safe=true/false` 及注入可控 `step()` 耗时模拟超时；
   - 核查 `mos_compat`（如有引用 ABI v4 契约的适配器同步按 ABI v5 适配，确保 21 包全量构建通过）。

---

## 3. 阶段三：零 ROS `AlgorithmRuntime` 核心与 `inline_rt` 模式

### 3.1 剥离零 ROS 库目标 `unistackbot_algorithm_runtime`
1. `unistackbot_controller/runtime/slot_arena.hpp`：
   - **彻底删除私造的 `SlotArena` 类**，改为 `#include "sp_latest/spsc_exchange_buffer.hpp"` 与 `#include "sp_ring/sp_ring.hpp"`，直接复用 `unistackbot_common::SpscSlotExchange` 与 `unistackbot_common::SpscSlotQueue`；
2. 在 `unistackbot_controller/CMakeLists.txt` 中将 `runtime/runtime_context.cpp` 编为**纯 C++ 零 ROS 库目标 `unistackbot_algorithm_runtime`**（仅链接 `unistackbot_common::unistackbot_common` + `unistackbot_algorithm` 纯头文件 + `Threads::Threads`，严禁链接 `rclcpp`/`pluginlib`/`controller_interface`）；
3. `runtime/plugin_loader.cpp` 仅链接入 ROS 适配层 `algorithm_host_controller`，通过工厂/所有权注入调用 `AlgorithmRuntime::configureOwned(...)`（兼容既有 `configureDirect`）。

### 3.2 `AlgorithmRuntime` 双执行模式与真实 `CycleInput` 填充
1. 新增枚举与配置：
   ```cpp
   enum class ExecutionMode : std::uint8_t { kAsyncWorker = 0, kInlineRt = 1 };
   ```
   并在 `RuntimeCapacityConfig` 中补充 `ExecutionMode execution_mode = ExecutionMode::kAsyncWorker;` 与 `std::uint64_t inline_rt_budget_ns = 0;`。
2. 能力门控：
   - `configureCommon()` 中调用 `plugin_raw_->configure(config)` 后保存 `capabilities_ = r.capabilities`；
   - 若 `execution_mode == kInlineRt && !capabilities_.rt_safe` → 清理插件并返回 `false`（`why = "plugin is not rt_safe for inline_rt"`）。
3. 提炼共享单拍内核 `stepCycle(...)`：
   - **真实填充 `CycleInput`**：
     - `actual_dt_s`：由单调时钟实测相邻两拍间隔（首拍或异常非正时回退 `dt_s_`）；
     - `step_deadline_ns`：若 `inline_rt_budget_ns > 0` 则设为 `cycle_start_ns + inline_rt_budget_ns`，否则设为 `0`；
     - `mode_epoch`：填入当前 `last_epoch_`。
   - **无锁命令队列 + 无锁回执发布**：
     - 队列改用 `unistackbot_common::SpscSlotQueue<CommandSlot>`；
     - 每个 `Receipt` 槽的 `ready` 改为 `std::atomic<bool>`；消费命令后写入结果并以 `r.ready.store(true, std::memory_order_release)` 发布——**`stepCycle()` 全程不碰 `mailbox_mu_`**！
     - `waitAdmission` 用极轻原子轮询（如 `sleep_for(200us)`）等待 `r.ready.load(acquire)`，绝不阻塞 RT 线程！
     - `inline_rt` 模式下若收到需写 `ledger_mu_` 的规划类命令，直接安全拒收或无锁预留（确保 RT 热路径零互斥锁）。
   - `async_worker` 模式：`activate()` 启动 worker 线程循环调用 `stepCycle()`，经 `SpscSlotExchange` 交接观测与输出（与原行为 100% 等价）；
   - `inline_rt` 模式：`activate()` **不启 worker 线程**；提供 `bool rtStepInline(const ObservationView & obs, CycleOutput & out, std::uint64_t * stop_generation, std::uint64_t * step_exec_ns)` 在调用线程直接同步执行 `stepCycle()` 并返回本次输出（0 拍延迟！）；`deactivate()` 使用原子停机门控确保不会与 `rtStepInline()` 并发。

### 3.3 `AlgorithmHost` 集成 `inline_rt` 与三级超时看门狗
1. 新增可选宿主参数（同步支持 `robot.yaml` `runtime` / `overrides` 透传并在 `robot_config.py` 做参数校验）：
   - `execution_mode`（`"async_worker"` | `"inline_rt"`，默认 `"async_worker"`，非法值 `on_init()` 拒启）；
   - `inline_rt_budget_us`（int，默认 `0`；`< 0` 拒启）；
   - `inline_rt_max_consecutive_overruns`（int，默认 `3`；`<= 0` 拒启）；
   - `inline_rt_overrun_policy`（`"latch_hold"` | `"warn_only"`，默认 `"latch_hold"`，非法值拒启）。
2. `AlgorithmHost::update()` 在 `inline_rt` 模式下：
   - 直接调用 `runtime_->rtStepInline(view, out, &frame_generation, &step_exec_ns)`，**本拍输入本拍输出（0 拍延迟）**；
   - 若 `inline_rt_budget_ns_ > 0`：
     - `step_exec_ns > inline_rt_budget_ns_` 时累加 `overrun_count_` 与 `consecutive_overruns_`（未超则清零 `consecutive_overruns_`）；
     - 达到 `inline_rt_max_consecutive_overruns_` 且策略为 `latch_hold` 时：
       - 置 `overrun_latched_ = true` + `runtime_->latchProtection()`；
       - 立即复用 `captureStop` 同源策略按每资源 `estop_policies` 执行**不断使能安全保持**（臂锁实测位、轮零速、力矩零力矩）；
       - `/<host>/state` 上报 `protection_latched = true`、`protection_reason = "inline_rt_overrun"`；
       - 自动触发 P8 黑匣子抓窗（`protection_latched`）；
       - 非 RT 侧（如 `publishState()` 中）限流告警（**RT 侧绝不打日志**）；
       - `/recover` 成功后清零 `overrun_latched_` 与 `consecutive_overruns_`。

---

## 4. 阶段四：全维度验证、文档同步与本地分批提交（严禁 `git push`，严禁动 `dev`/`main`）

### 4.1 必补测试与文档
1. **清空 ROS 环境独立验证（零 ROS Standalone Runtime + 交换组件）**：
   - `SpscSlotExchange` & `SpscSlotQueue` 普通 + TSan + ASan/UBSan；
   - 独立编译链接 `runtime_context.cpp` + `joint_position_adapter.hpp` + `external_algorithm_adapter.hpp`（完全不 source ROS），跑通：
     - `async_worker` 与 `inline_rt` 双模式 60 轴闭环；
     - `inline_rt` 热路径 **`heap_calls == 0`**（重载 `operator new` 计数）；
     - TSan + ASan/UBSan 并发提交/急停/两步恢复锤测零告警。
2. **宿主集成测试（`test_host_bindings.cpp`）**：
   - `rt_safe=false` 插件配 `execution_mode=inline_rt` → `on_configure()` 明确拒启；
   - `AlgorithmConfig::command_channel_masks` 与 `ObservationBinding::interface_name`（含 IMU 多维观测）精确传递断言；
   - `CycleInput::actual_dt_s > 0` 与 `step_deadline_ns > 0` 断言；
   - `inline_rt` 超时模拟：单拍偶发超时仅计数不锁存；连续 `max_consecutive_overruns` 拍超时触发 `latch_hold`（`protection_reason="inline_rt_overrun"` + 按策略不断使能保持 + 拒新命令 + `/recover` 恢复）。
3. **新增端到端脚本 `test/verify_inline_rt.sh`**：
   - 启动 `piper`（mock + `execution_mode:=inline_rt` + 开启黑匣子 + `use_supervisor:=true`），验证 0 拍延迟跟踪、急停两步恢复、黑匣子 `exec_ns` 实录与 `supervisor` 整机监控全通过。
4. **文档同步**：
   - 更新 `CLAUDE.md`（写入“实时线程交换原语统一归口 `unistackbot_common`”永久红线与 ABI v5 状态）；
   - 更新 `docs/guides/writing_control_algorithm_plugin.md` 与 `docs/architecture/interfaces/external_ros_api.md`（ABI v5 字段表、`rt_safe`、`kStop` 握手对照表、`execution_mode` 与超时看门狗参数）。

### 4.2 建议分批提交（在 `unistackbot_22.04`，顺带纳入已更新的 `docs/architecture/plans/README.md` 与本任务单）
1. `feat(common): 新增 SpscSlotExchange 与 SpscSlotQueue 统一全仓实时线程交换原语`
2. `feat(algorithm,runtime): 受控演进 ABI v5、剥离零 ROS AlgorithmRuntime 并落地 inline_rt 与三级超时保护`
3. `test(runtime): 新增 Standalone 零 ROS 与 inline_rt 端到端验收并同步文档与架构红线`

### 4.3 必跑验收命令

```bash
# 0. 先清理历史已通过审核的 /tmp/unistackbot_p{0..9}_* 旧构建目录释放磁盘空间（仅保留 p10 或清理后重建）
rm -rf /tmp/unistackbot_p0_* /tmp/unistackbot_p1a_* /tmp/unistackbot_p2a1_* /tmp/unistackbot_p2a2_* \
       /tmp/unistackbot_p3_* /tmp/unistackbot_p4_* /tmp/unistackbot_p5_* /tmp/unistackbot_p6_* \
       /tmp/unistackbot_p7_* /tmp/unistackbot_p8_* /tmp/unistackbot_p9_*

# 1. 静态检查：零跨包 ../、controller/runtime 零私有 SlotArena、零 ROS 依赖、robot.launch.py 零硬编码
! grep -rn '\.\./' --include='CMakeLists.txt' --exclude-dir=.git .
! grep -rn 'class SlotArena' unistackbot_controller/
! grep -rnE 'rclcpp|pluginlib|controller_interface|ament_' unistackbot_controller/runtime/runtime_context.* unistackbot_controller/runtime/slot_arena.hpp unistackbot_algorithm/control/ unistackbot_common/
! grep -nE 'piper|stationlite|arm7_test|r1_pro|dual_arm_host|whole_body_host|/arms/|/mobile_manipulators/' unistackbot_bringup/launch/robot.launch.py

# 2. 清空 ROS 环境的零依赖单测（common 新交换组件 + 60 轴适配器 + Standalone 零 ROS Runtime，普通 + TSan + ASan/UBSan）
env -i PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin HOME="$HOME" \
  bash unistackbot_controller/algorithm_host/test/run_slot_runtime_test.sh
bash unistackbot_algorithm_solvers/control_plugins/test/run_external_algorithm_test.sh
bash unistackbot_algorithm_solvers/control_plugins/test/run_joint_position_test.sh

# 3. 双档独立前缀构建（20 纯框架包 & 21 全量包）
source /opt/ros/humble/setup.bash
rm -rf /tmp/unistackbot_p11_pure /tmp/unistackbot_p11_full
colcon --log-base /tmp/unistackbot_p11_pure/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --packages-skip mos_compat \
  --build-base /tmp/unistackbot_p11_pure/build \
  --install-base /tmp/unistackbot_p11_pure/install

colcon --log-base /tmp/unistackbot_p11_full/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --build-base /tmp/unistackbot_p11_full/build \
  --install-base /tmp/unistackbot_p11_full/install

# 4. 全部单测 + 新增 inline_rt 验收 + 全量既有回归（9/9）
source /tmp/unistackbot_p11_full/install/setup.bash
ctest --test-dir /tmp/unistackbot_p11_full/build/unistackbot_controller -R 'universal_host_bindings' --output-on-failure
ctest --test-dir /tmp/unistackbot_p11_full/build/unistackbot_robot_system -R 'bus_registry|multichannel' --output-on-failure
python3 -m unittest discover -s unistackbot_bringup/test -v
bash test/verify_inline_rt.sh
bash test/verify_supervisor.sh
bash test/verify_r1_pro_multimorphology.sh
bash test/verify_flight_recorder.sh
bash test/verify_real_estop_loopback.sh
bash test/verify_unified_access.sh
bash test/verify_host_sim2real.sh
bash test/verify_host_morphology_switch.sh
bash test/smoke_sim_control.sh
```

完成后汇报：本地提交清单、`git status --short`（期望空）、`common` 交换组件与 Standalone 零 ROS Runtime 测试（含 `inline_rt` 60 轴 `heap_calls = 0`、TSan、ASan/UBSan）、双档 20/21 包构建结果，以及 `verify_inline_rt.sh` 和全部 8 条既有端到端回归结果。
