# Codex 任务单（P2-A1）：ABI v3 可配置容量契约与多形态通用 `AlgorithmHost`

> **目标仓库**：`/home/work/project/git_project/UniStackBot_ws/src/UniStackBot`  
> **目标分支**：`unistackbot_22.04`（仅在当前分支本地提交；**严禁 `git push`**，**严禁修改 `dev`/`main`**）  
> **设计依据**：[p2a_universal_host_sim2real_design.md](../design/p2a_universal_host_sim2real_design.md)  
> **核心目标**：将 `ControlAlgorithm` 契约升至 ABI v3（Host-Owned Slot Arena + Non-Owning POD Span，彻底去除 `32/128/96` 硬编码上限），并在 `AlgorithmHost` 落地逐资源多通道命令认领（`pos`/`vel`/`eff`/组合）、非关节传感器观测绑定与 `health_source_mode`。

---

## 0. 执行红线（必读）

1. **严守纯 C++ 零 ROS 契约**：`unistackbot_algorithm/control/` 下所有头文件必须保持零 ROS 依赖、零 `std::vector` 跨 ABI、全部视图类型平凡可复制（`static_assert(std::is_trivially_copyable_v<...>)`）。
2. **严守 RT 零分配与零竞争**：`AlgorithmRuntime` 的所有槽池（`ObsArena` / `OutputArena` / `CommandRingArena`）必须在非 RT `configure()` 一次性预分配，进入 `ACTIVE` 后 `update()` 与 `step()` 严禁任何堆分配或 `resize`；`deactivate` 超时场景必须继续保有 Arena 与插件所有权直至工作线程退出，绝无悬垂指针。
3. **保持旧控制链与 P0/P1-A 成果不被破坏**：不删旧 `JS`/`CM`/`WBC`/`BaseVelocity`，保持零跨包 `../`、`ulog` 日志、19+1 框架纯净边界。
4. **注意 `mos_compat` 兼容**：`mos_compat/plugins/mos_arm_plugins.cpp` 未设置外部 `MOS_ARM_PREFIX` 时为空注册壳，必须保持纯仓内全量 21 包编译通过，并在 `mos_compat/README.md` 注明外部 `arm_controller` 需同步升至 ABI v3。

---

## 1. 阶段一：契约升级至 ABI v3（`unistackbot_algorithm/control/`）

1. **`contract_version.hpp`**：
   - 将 `kAlgorithmAbiVersion` 从 `2` 升为 `3`。
   - 移除硬编码 RT 载荷容量天花板 `kMaxResources` / `kMaxEndEffectors` / `kMaxObsFields` / `kMaxInterfaceRefs` / `kMaxAtomicGroups` / `kMaxPlanResultsPerCycle` / `kMaxEvents`（仅保留字段名定长常量 `kMaxResourceName = 48`、`kMaxNameLen = 256` 及默认建议常量如 `kDefaultCommandQueueDepth = 16`、`kDefaultSafetyResourceGuard = 256`）。
   - 新增 `HealthSourceMode` 或在宿主配置侧清晰约定，不破坏契约纯粹性。
2. **`types.hpp`**：
   - 新增标准布局模板 `Span<T>`（`const T * data; std::size_t count;`）与 `MutableSpan<T>`（`T * data; std::size_t count; std::size_t capacity;`）。
   - 改造核心载荷为非拥有视图：
     - `ObservationView`：`Span<ObservationField> fields;`
     - `CycleOutput`：`MutableSpan<InterfaceReference> refs; MutableSpan<PlanResultDelivery> plan_results; MutableSpan<EventOut> events;`
     - `AlgorithmCommand`：`Span<ResourceName> joint_targets; Span<double> values; Span<EndEffectorTarget> ee_targets; Span<EndEffectorOffset> ee_offsets;`
     - `AtomicGroup` / `AlgorithmCapabilities`：将 `AtomicGroup` 改为 `Span<ResourceName> resources`（或在 `ConfigureResult` 中使用定容/宿主分配视图），解除 4 组/32 轴硬限制；更新 `capabilities.hpp` 中的 `validateAtomicGroups` 同步适配。
   - 在头文件或独立编译断言测试中对 `Span<T>`、`MutableSpan<T>`、`ObservationView`、`CycleOutput`、`AlgorithmCommand` 加 `static_assert(std::is_trivially_copyable_v<...>)`。
3. 核对 `unistackbot_algorithm/cmake/unistackbot_algorithm_abi_manifest.cmake` 与 `unistackbot_interface/test_contract.cpp`（如有引用旧字段）同步更新。

---

## 2. 阶段二：`AlgorithmRuntime` 预分配槽池与零拷贝交接（`unistackbot_controller/runtime/`）

1. 在 `runtime_context.hpp/.cpp` 新增 `RuntimeCapacityConfig`：
   - `resource_capacity`、`interface_ref_capacity`、`observation_capacity`、`end_effector_capacity`（由宿主 `on_configure` 自动派生）
   - `command_queue_depth`（默认 16）、`max_plan_results_per_cycle`（默认 8）、`max_events_per_cycle`（默认 16）、`safety_resource_guard`（默认 256）
   - `configure()` 时校验各维度不超 `safety_resource_guard`（超限明确返回失败，fail-fast）。
2. 实现宿主私有的 3 槽 Arena 交换机制（基于 `SpscExchangeBuffer` 同款 3 槽 CAS 状态机，绝不暴露 `std::vector` 跨 ABI）：
   - `ObsSlot`：含 `ObservationView meta` + 预分配 `std::vector<ObservationField> fields`（`resize(observation_capacity)` 一次完成）；写者填完后绑定 `meta.fields = {fields.data(), count}` 原子发布，读者直接消费 `const ObservationView &`（零拷贝）。
   - `OutputSlot`：含 `CycleOutput meta` + 预分配 `refs` / `plan_results` / `events` 三缓冲；Worker `step()` 前由 Runtime 绑定好 `MutableSpan{buf.data(), 0, buf.size()}`，返回后严格校验 `count <= capacity`（越界视为插件违约转保护锁存），再同步消费 `plan_results`/`events` 并发布给 RT。
   - `CommandSlot` 环形缓冲：预分配 `command_queue_depth` 个槽，每槽预分配 `joint_targets`/`values`/`ee_targets`/`ee_offsets`，入队填槽、出队构造 `AlgorithmCommand` Span 交付 `submit()`。
3. 生命周期安全：`deactivate()` 超时保留对象时，Arena 随 Runtime 持有直至 Worker 线程实际退出。

---

## 3. 阶段三：`AlgorithmHost` 多通道命令、通用传感器观测与 `health_source_mode`（`unistackbot_controller/algorithm_host/`）

1. **逐资源多通道命令认领**：
   - 支持新参数平行数组 `command_bindings.resource[]` + `command_bindings.channel[]`（允许 `position` / `velocity` / `effort`；同一 `resource` 可出现多次以认领组合通道，如 `position` + `effort`）。
   - 保持 100% 向后兼容：若未提供 `command_bindings.resource`，继续按既有 `command_resources[]` + `command_interface`（默认 `position`）展开。
   - `command_interface_configuration()` 按 `(resource, channel)` 导出全部命令接口；`update()` 按 `InterfaceReference{resource_index, channel, value}` 精确写入目标 `LoanedCommandInterface`（非法索引或未认领通道触发保护锁存，不静默忽略）。
2. **通用非关节传感器观测绑定**：
   - 新增可选平行数组参数 `observation_bindings.interface[]`：
     - 缺省空或未提供时，按 `kind` 映射关节接口（`position`/`velocity`/`effort`）；
     - 非空时直接拼接 `<resource>/<interface>` 认领对应 `StateInterface`（支持 IMU、里程计、六维力传感器）。
3. **`health_source_mode` 后端健康策略（Sim2Real 同构核心）**：
   - 新增参数 `health_source_mode`：`strict`（默认，要求每个观测资源导出 `feedback_valid` + `feedback_stamp`，适用于真机 `RobotSystem` 与升级后的 `SimControlHardware`） | `derived_from_host_clock`（显式用于不导出伴生健康接口的第三方仿真插件如 Gazebo/MuJoCo：由宿主基于 `std::isfinite(value)` + 当前单调时钟合成 `valid` 与 `stamp_ns`）。
   - 未知 `health_source_mode` 值在 `on_configure` fail-fast 拒启。
4. **容量覆盖参数**：
   - 读取可选 `capacity.command_queue_depth`、`capacity.max_plan_results_per_cycle`、`capacity.max_events_per_cycle`、`capacity.safety_resource_guard`，透传给 `AlgorithmRuntime`。

---

## 4. 阶段四：仓内插件适配与高强度单测

1. **同步升级 `unistackbot_algorithm_solvers/control_plugins/joint_position_adapter.hpp` 及测试**：
   - 适配 ABI v3（`Span`/`MutableSpan`、`kAlgorithmAbiVersion == 3`、去掉 32 轴上限限制，验证可运行 60 轴关节装配！）。
   - 同步更新 `unistackbot_algorithm_solvers/control_plugins/test/test_joint_position_adapter.cpp`，新增 **60 轴（超原 32 轴上限）测试场景**。
2. **新增/扩展 `AlgorithmRuntime` 与 `AlgorithmHost` 单元测试**（在 `unistackbot_controller/algorithm_host/test/`）：
   - 构造一个轻量测试用 `ControlAlgorithm` 桩插件，验证：
     1. **60 轴配置**（60 command resources、120+ observation fields、120+ interface refs）全链路 `configure → activate → submit → step → deactivate` 零越界；
     2. **多通道混合输出**（同一实例同时输出 `position` + `velocity` + `effort`）；
     3. **非关节传感器观测绑定**（如 `imu/angular_velocity.z`）与 `health_source_mode`（`strict` 缺健康口拒启 vs `derived_from_host_clock` 正常合成）；
     4. 插件越界写 `refs.count > refs.capacity` 被宿主拦截转保护；
     5. 开启 **TSan (`-fsanitize=thread`)** 并发压测 RT/Worker/I/O 三线程交换零数据竞争！
3. 更新 `unistackbot_products/mos_compat/README.md`，记录本仓已升至 ABI v3，外部 `arm_controller` 消费方需同步适配。

---

## 5. 阶段五：本地提交与验收（严禁 `git push`，严禁动 `dev`/`main`）

建议拆为 3 笔本地提交（在 `unistackbot_22.04`）：
1. `feat(algorithm): 升级 ControlAlgorithm 契约至 ABI v3（非拥有 POD Span 可配置容量）`
2. `feat(controller): 落地 AlgorithmRuntime 预分配槽池与 AlgorithmHost 多通道/传感器/健康策略`
3. `feat(solvers,test): 适配 joint_position_adapter 至 ABI v3 并补齐 60 轴多通道与 TSan 单测`

### 必跑验收命令

```bash
# 1. 静态检查：ABI=3、无跨包 ../、无 mos_log
grep -n "kAlgorithmAbiVersion = 3" unistackbot_algorithm/control/contract_version.hpp
! grep -rn '\.\./' --include='CMakeLists.txt' --exclude-dir=.git .

# 2. 离线单测（含 60 轴 + TSan 并发无竞争）
bash unistackbot_algorithm_solvers/control_plugins/test/run_joint_position_test.sh
# 以及运行新增/扩展的 runtime/host 单测（含 -fsanitize=thread）

# 3. 双档全量 colcon build（独立临时前缀）
source /opt/ros/humble/setup.bash
rm -rf /tmp/unistackbot_p2a1_pure /tmp/unistackbot_p2a1_full
colcon --log-base /tmp/unistackbot_p2a1_pure/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --packages-skip mos_compat \
  --build-base /tmp/unistackbot_p2a1_pure/build \
  --install-base /tmp/unistackbot_p2a1_pure/install

colcon --log-base /tmp/unistackbot_p2a1_full/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --build-base /tmp/unistackbot_p2a1_full/build \
  --install-base /tmp/unistackbot_p2a1_full/install
```

完成后按标准汇报格式回报：3 笔提交清单、`git status`、全部单测（含 60 轴与 TSan）原始结果及双档 20/21 包构建结果。
