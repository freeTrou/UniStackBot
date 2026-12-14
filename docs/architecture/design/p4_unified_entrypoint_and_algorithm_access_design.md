# P4 架构设计：唯一对外入口 `robot.launch.py`、内外对等算法接入与原生急停接口

> **定位**：确立 UniStackBot 唯一的对外启动入口、唯一的对外控制/观测/急停接口面，以及**内部 C++ 插件与外部 Topic 算法 1:1 能力对等**的极简接入体系。

---

## 1. 唯一对外启动入口：`robot.launch.py`

- **删除 `host.launch.py`（不留转发壳）**，直接确立唯一官方入口 **`unistackbot_bringup/launch/robot.launch.py`**（同步更新既有验收脚本引用；旧 `sim`/`control`/`ign`/`mujoco` launch 退为 legacy 回归用）。
- **核心参数面板**：
  - `robot`：机型（必填，如 `piper`、`stationlite`）
  - `backend`：`mock` | `mujoco` | `gz` | `real`（默认 `mock`）
  - `algorithm_mode`：`internal`（内部 C++ 插件）| `external`（外部 Topic 算法，默认 `internal`）
  - `mode`：`single` | `split`（分开多宿主 / 合一单宿主，默认 `single`）
  - 可选：`algorithm`（显式指定插件名覆盖）、`state_publish_rate_hz`、`real_description`、`use_rviz`

---

## 2. 对外统一接口面（含原生急停）

无论接入的是内部插件还是外部 Topic 算法、后端是仿真还是真机，外部只面对同一套接口：

| 方向 / 类别 | 接口 | 类型 | 语义 |
| --- | --- | --- | --- |
| **状态观测** | `/<host>/state` | `unistackbot_interface/msg/ControlState` | 新增 `observation_values[]`，与 `observation_names[]`/`observation_valid[]`/`observation_stamps_ns[]` 1:1 对位（关节 + IMU/FT 等任意观测）；频率可配 `state_publish_rate_hz`（默认 50Hz） |
| **流式控制** | `/<host>/command` | `unistackbot_interface/msg/Command` | 新增 `InterfaceReference[] direct_refs`（`cmd_type = 12`），支持任意资源 × `pos/vel/eff/discrete` + `feedforward`；流式省略 TTL/时间戳时宿主自动补默认值 |
| **事务控制** | `/<host>/submit_command` · `/<host>/command_receipt` | `SubmitCommand.srv` · `CommandReceipt.srv` | 严格校验身份与 TTL，适合规划/模式切换等可靠调用 |
| **原生急停（整机话题，接口预留）** | `/robot/emergency_stop`（参数 `estop_topic` 可配） | `std_msgs/msg/Bool` | 预留整机急停广播订阅口，内部急停处理钩子先预留（本轮仅接收与日志记录） |
| **原生急停（单宿主服务，接口预留）** | `/<host>/emergency_stop` | `unistackbot_interface/srv/EmergencyStop` | 预留单宿主急停服务口，内部急停处理钩子先预留（本轮响应可调用并返回明确预留说明） |
| **安全恢复** | `/<host>/recover` | `unistackbot_interface/srv/Recover` | 清除保护锁存并恢复控制（观测无效时拒绝） |

### 2.1 原生急停架构约束（内部逻辑先预留，扩展口提前定死）

后续落地内部急停处理必须遵循以下 3 条铁律，P4 阶段先在宿主侧预留钩子与配置扩展位：
1. **急停不断使能**：急停期间保持驱动器使能（防止机械臂、升降腰等受重力砸落），只下发安全控制参考，不触发硬件 `disable()`；
2. **逐关节差异化处理**：支持按关节/通道配置不同的急停策略（预留基础策略词表：`hold_position` 用于臂/升降腰/舵向，`zero_velocity` 用于底盘驱动轮，`zero_effort` 用于力控泄力关节）；
3. **新部位可扩展**：预留 `delegate_to_algorithm`（交由当前 `ControlAlgorithm` 插件执行部位专属急停，如双足平衡站立、灵巧手保压/泄力、阻尼缓停等）及独立策略钩子扩展点，未来接入新机器人部位时无需修改框架主干。

---

## 3. 内部插件 vs 外部 Topic 算法：1:1 能力对等

- **内部接入（`algorithm_mode:=internal`）**：C++ 算法实现零 ROS 的 `ControlAlgorithm`（**ABI v4**），经 `pluginlib` 同进程加载进 `UnifiedController`。
- **外部 Topic 接入（`algorithm_mode:=external`）**：外部独立进程算法（Python / C++ / VLA / RL）订阅 `/<host>/state`（读 `observation_values`）、发布 `/<host>/command`（发 `direct_refs`），由宿主加载内置标准插件 **`external_algorithm_adapter`** 承接：
  - **输出对等**：支持 `kDirectReference` 多通道 `pos`/`vel`/`eff` + `feedforward` 与 `kJointServo`；
  - **硬安全护栏**：NaN/Inf 拦截、逐通道幅值限幅、位置单拍最大步长 `max_step_delta` 限幅；
  - **外部断流看门狗**：收到外部有效命令后超过 `cmd_timeout_s`（默认 `0.25s`）无新帧 → 自动进入安全保持态（位置保持最后合法位，速度与力矩归零），绝不飞车；
  - **热切与 Sim2Real 同构**：支持 **外部 Topic ↔ 内部 C++ 插件** 及 **分开 ↔ 合一** 运行期原子热切。
