# P2-A 架构设计：通用多形态 `UnifiedController`、运行期可配置容量（ABI v3）与 Sim-to-Real 双后端同构

> **定位**：面向通用多形态机器人（单臂 / 双臂 / 轮式操作 / 四足 / 双足人形 + 灵巧手）的统一控制插槽与 Sim-to-Real 同构底座。  
> **核心理念**：框架不包办所有算法，而是定义标准接口与宿主机制；“分开的部位算法”与“不分开的全身/VLA/RL 算法”共用同一宿主与契约；同一套算法流向仿真与真机双后端时实现接口、健康度、安全与节拍同构，最小化 Sim-to-Real 落差。

---

## 1. 核心架构：一宿主两维度统一

```text
          [同一套算法 / VLA / RL 策略]   ← 零 if(is_sim)，不感知后端是仿真还是真机
                        │
        同一套话题 / 服务 / 频率 / 坐标系 / ABI v3
                        ▼
      [同一套 UnifiedController + AlgorithmRuntime]
   • 分开模式 = 多个 UnifiedController 实例认领互斥资源子集（臂 / 腰 / 底盘 / 末端）
   • 合一模式 = 单个 UnifiedController 实例认领全身协同资源（WBC / RL / VLA）
   • 运行期热切 = ros2_control 原生 switch_controllers 原子交接硬件接口
                        │
         ros2_control 严格同构接口面 (pos/vel/eff + valid/stamp + 传感器)
          ┌─────────────┴─────────────┐
          ▼                           ▼
   [仿真后端 (Sim)]             [真机后端 (Real)]
 SimControlHardware(mock)      RobotSystem + MasterBase
 Gazebo / MuJoCo              (Serial / CAN FD / UDP / EC)
```

---

## 2. 运行期可配置容量（ABI v3：Host-Owned Arena + Non-Owning POD Span）

### 2.1 设计原则

- **零编译期容量宏**：禁止用 `-DKMAX_RESOURCES=...` 改变契约结构体大小，避免宿主与外部插件 `.so` 静默 ABI 错位。
- **零 `std::vector` 跨 ABI**：跨 `.so` 边界只传递标准布局、平凡可复制（trivially copyable）的指针+长度视图。
- **RT 环零分配、零数组拷贝、零竞争**：内存全部由宿主 `AlgorithmRuntime` 在非 RT `on_configure()` 阶段按实际配置一次性预分配到 3 槽 Arena 中；RT `update()` 与 Worker `step()` 通过 3 槽 CAS 所有权交接，读者持有 `kHeld` 槽期间写者绝不触碰该槽，直接传递只读/可写 Span 视图。

### 2.2 契约视图与载荷升级（`kAlgorithmAbiVersion = 3`）

```cpp
template <typename T>
struct Span {
	const T * data = nullptr;
	std::size_t count = 0;
};

template <typename T>
struct MutableSpan {
	T * data = nullptr;
	std::size_t count = 0;      // 插件实际写入条数
	std::size_t capacity = 0;   // 宿主预分配容量上限，插件不得越界
};
```

- **`ObservationView`**：`Span<ObservationField> fields`（取代定长 `fields[128]`）。
- **`CycleOutput`**：
  - `MutableSpan<InterfaceReference> refs`（取代 `refs[96]`）
  - `MutableSpan<PlanResultDelivery> plan_results`（取代 `plan_results[4]`）
  - `MutableSpan<EventOut> events`（取代 `events[8]`）
- **`AlgorithmCommand`**：
  - `Span<ResourceName> joint_targets`、`Span<double> values`（取代 `[32]`）
  - `Span<EndEffectorTarget> ee_targets`、`Span<EndEffectorOffset> ee_offsets`（取代 `[4]`）
- **`AlgorithmCapabilities`**：支持按配置期缓冲声明任意数量与维度的 `AtomicGroup`，不再硬编码 4 组上限。

### 2.3 自动派生与显式 YAML 覆盖

- **默认零配置**：`UnifiedController::on_configure()` 根据 `command_bindings` / `observation_bindings` / `end_frames` 精确推导各槽容量（6 轴臂占 6 轴内存，60 轴人形自动占 60 轴内存）。
- **可选 YAML 参数覆盖**：
  - `capacity.command_queue_depth`（默认 `16`）
  - `capacity.max_plan_results_per_cycle`（默认 `8`）
  - `capacity.max_events_per_cycle`（默认 `16`）
  - `capacity.safety_resource_guard`（防错配 OOM 防呆上限，默认 `256`，可显式调大）

---

## 3. 多形态宿主能力：`UnifiedController` 多通道命令与通用传感器观测

### 3.1 逐资源多通道命令认领（兼容 ROS 2 Humble 参数模型）

ROS 2 Humble 参数系统不支持 `list of dicts`，采用平行数组并完全向后兼容原有单通道简写：

```yaml
# 写法 A（向后兼容）：
command_resources: [joint1, joint2, joint3, joint4, joint5, joint6]
command_interface: position

# 写法 B（多通道：舵轮底盘 / MIT 力控臂 / 全身 WBC）：
command_bindings:
  resource: [fl_steer_joint, fl_wheel_joint, left_j1, left_j1]
  channel:  [position,       velocity,       position, effort]
```

- `UnifiedController` 按 `(resource, channel)` 认领 `LoanedCommandInterface`（同一关节支持同时认领 `position` + `effort` 归同一拥有者）。
- `update()` 按 `InterfaceReference{resource_index, channel, value}` 精确写入目标接口，非法索引/未授权通道触发保护锁存。

### 3.2 通用非关节传感器观测绑定

在 `observation_bindings.{resource, kind, unit}[]` 旁新增可选平行数组 `observation_bindings.interface[]`：
- 缺省空字符串时：按 `kind` 映射到传统关节接口（`position`/`velocity`/`effort`）；
- 显式指定接口名时（如 `resource: imu_sensor`, `interface: angular_velocity.z`, `kind: velocity`, `unit: rad_per_s`）：直接绑定 `ros2_control` 导出的任意非关节 `StateInterface`（IMU、基座里程计、六维力传感器均可直接进入 `ObservationView`）。

---

## 4. Sim-to-Real 双后端同构契约（Backend Parity）

| 同构维度 | 真机后端（`RobotSystem`） | 仿真后端（`SimControlHardware` / Gazebo / MuJoCo） | 宿主与算法侧效果 |
| --- | --- | --- | --- |
| **健康度伴生接口** | 原生导出 `feedback_valid` / `feedback_stamp` | `SimControlHardware` 补齐同名 `feedback_valid` / `feedback_stamp`；第三方 `gz`/`mujoco` 插件走 `UnifiedController` 的 `health_source_mode: derived_from_host_clock` | 算法收到的 `ObservationView` 在 4 种后端下结构与 `valid/stamp` 语义完全一致 |
| **多通道命令** | 支持 `pos`/`vel`/`eff` 及组合 | `SimControlHardware` 放开 URDF 声明的 `pos`/`vel`/`eff` 及组合（`vel` 积分位置、`eff` 透传回状态） | 舵轮底盘、力控臂、RL 策略在 Sim 与 Real 共用同一份 `UnifiedController` 配置 |
| **延迟与断流注入** | 物理总线自带延迟与偶发断流 | `SimControlHardware` 提供默认关闭（0）的 `cmd_delay_cycles`、`state_delay_cycles` 与按关节失鲜注入服务 `/sim_control/set_feedback_valid` | 在纯仿真阶段即可提前压测 VLA/RL 延迟鲁棒性与断流保护锁存/恢复 |
| **运动权限门控** | `motion: false` 禁用轴锚定实测位保持 | `SimControlHardware` 对齐 `<param name="motion">` 语义（未显式声明时默认 `true` 兼容现有 URDF） | 半机使能调试在仿真与真机语义一致 |
| **一参切后端** | `backend:=real` | `backend:=mock \| mujoco \| gz` | 通用 `robot.launch.py`：同一配置、同一插件、同一上层脚本零改动切换 |

---

## 5. 分批执行计划

- **P2-A1**（[codex_p2a1_abi_v3_and_universal_host_task.md](../plans/codex_p2a1_abi_v3_and_universal_host_task.md)）：ABI v3 可配置容量契约 + `AlgorithmRuntime` Arena + `UnifiedController` 多通道/非关节观测/`health_source_mode` + `joint_position_adapter` 同步升级 + 60 轴/多通道/IMU 离线 TSan 单测。
- **P2-A2**（[codex_p2a2_sim2real_parity_and_demos_task.md](../plans/codex_p2a2_sim2real_parity_and_demos_task.md)）：`SimControlHardware` Sim2Real 同构升级 + 通用 `robot.launch.py` + `piper`（mock/MuJoCo 同构 + 失鲜保护恢复）与 `stationlite`（分开双宿主 ↔ 合一单宿主热切）两条零外部依赖官方闭环验证。
