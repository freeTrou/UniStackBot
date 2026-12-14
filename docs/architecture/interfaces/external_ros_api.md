# UniStackBot 对外 ROS 2 接口

本文记录 Humble 统一入口的实际行为，供外部算法、测试和部署程序使用。下文以默认根命名空间为例，`<controller>` 是机型配置中的控制器实例名。宿主私有名 `~/state` 会展开为 `/<controller>/state`。待命宿主配置完成即可暴露端点，运动前须确认控制器 active 且状态中的 `anchored` 为真。[启动实现](../../../unistackbot_bringup/launch/robot.launch.py) · [宿主实现](../../../unistackbot_controller/unified_controller/unified_controller.cpp)

## 控制器实例与命令路由

控制器类型统一为 `unistackbot_controller/UnifiedController`。迁移自定义配置时，同步更新 controller_manager 类型、实例参数块、active、inactive、overrides 和客户端话题前缀。启动时选择 algorithm_mode，切换后用 `ros2 control list_controllers` 确认实际激活项。

| 配置 | 实例名 |
|---|---|
| Piper | piper_controller、piper_external_controller |
| arm7_test | arm7_test_controller、arm7_test_external_controller |
| StationLite | left_arm_controller、right_arm_controller、dual_arm_controller |
| R1 Pro | left_arm_controller、right_arm_controller、torso_controller、chassis_controller、whole_body_controller |
| UDP 本机夹具 | arm_controller |

[连续弧度流](../../../unistackbot_demo/README.md)通过 command 和 state 验证类型 0 与 12。录包可用 `record_verify.sh` 的 `--controller`，保留 `--host`、sidecar 的 `hosts` 及 supervisor 的同名参数。

## 启动参数

| 参数 | 缺省值与选择 |
|---|---|
| `robot` | 空。选择 bringup 安装目录中的 `config/robots/<robot>/robot.yaml`。 |
| `config` | 空。显式配置文件优先于 robot，支持本地路径及 package URI。两者都省略时列出可用机型。 |
| `backend` | 空时读 runtime.default_backend，再缺省为 mock。可选 mock、mujoco、gz、real，具体能力取决于模型与已装硬件插件。 |
| `mode` | single，可选 split。须在机型模式矩阵中定义。 |
| `execution_mode` | 可选 async_worker 或 inline_rt。省略时沿用各宿主配置，显式传入时覆盖本次全部活跃和待命宿主。 |
| `algorithm_mode` | internal，可选 external。与 mode 共同选择 active、inactive 及宿主参数。 |
| `algorithm` | 空时保留配置值；显式值覆盖当前 active 宿主的 pluginlib 名。 |
| `state_publish_rate_hz` | 空时取配置，宿主缺省 50 Hz。范围 (0, 500]，作用于选中模式的所有宿主。 |
| `real_description` | 空时取 description.real。real 必须展开出 RobotSystem；仓内清单留空，部署方提供实机描述。 |
| `use_supervisor` | 可选 true 或 false。显式参数优先于 `runtime.supervisor`，均未指定时关闭。 |
| `use_rviz` | false；true 时启动 rviz2。 |

## 话题

方向以生产者 → 消费者表示。R/V 表示 reliable、volatile，TL 表示 transient local；数字为 KeepLast 队列深度。频率是配置目标或触发条件，订阅程序应检查时间戳与有效位。ROS 自带广播器和仿真时钟由安装环境提供，可用 `ros2 topic info -v <topic>` 查询部署端点实际 QoS。

| 话题 | 完整类型 | 方向 | QoS、默认频率和语义 |
|---|---|---|---|
| `/<controller>/command` | `unistackbot_interface/msg/Command` | 外部算法 → 宿主 | R/V 1；按命令到达。点流无同步回执。 |
| `/<controller>/state` | `unistackbot_interface/msg/ControlState` | 宿主 → 客户端 | R/V 1；墙钟定时器默认 50 Hz，提供最近观测与保护状态。 |
| `/robot/emergency_stop` | `std_msgs/msg/Bool` | 广播方 → 各订阅宿主 | R/V 10；事件触发，名称由 estop_topic 配置。true 触发各宿主急停，false 不撤除、不解闩。 |
| `/joint_states` | `sensor_msgs/msg/JointState` | joint_state_broadcaster → 客户端、robot_state_publisher | 本机 Humble 标准广播器 R/V 1，随控制更新，仓内 mock 目标 500 Hz；根命名空间下发布关节实测值。 |
| `/dynamic_joint_states` | `control_msgs/msg/DynamicJointState` | 同一广播器 → 接口监视器 | 本机 R/V 1，与 joint_states 同一更新源；按关节列出接口名和值。两条话题的 QoS 由安装的广播器提供。 |
| `/ee_state` | `geometry_msgs/msg/PoseStamped` | 可选 EeStateBroadcaster → 末端状态消费者 | R/V 10；publish_hz 默认 50，输出基座到末端的位姿。需装配并激活该广播器。 |
| `/supervisor/alerts` | `unistackbot_interface/msg/SystemAlert` | 可选 supervisor → 监控 | R/V 10，默认墙钟 50 Hz，发布三域告警板。统一入口默认不启动 supervisor。 |
| `/tf` | `tf2_msgs/msg/TFMessage` | robot_state_publisher → TF 监听器 | 动态广播默认 R/V 100；随关节更新并受 publish_frequency 限频，Humble 缺省 20 Hz。 |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | robot_state_publisher → TF 监听器 | 静态广播默认 reliable/TL 1；发布固定变换，无固定周期。 |
| `/clock` | `rosgraph_msgs/msg/Clock` | 仿真器或 gz 桥 → 启用 use_sim_time 的节点 | 仿真推进驱动；本机 Piper/MuJoCo 发布端 R/V 1，实测每 2 ms 仿真时间一帧。gz 的 parameter_bridge 实测 R/V 10，发布节拍取决于仿真推进。mock/real 入口默认用系统时间。 |

关节反馈使用标准广播器，客户端按 name 匹配位置和速度。仿真适配器另可发布 `/sim_control/paused`（std_msgs/msg/Bool，队列 10），用于暂停心跳；mock 不发布该心跳。[EE 广播器](../../../unistackbot_controller/ee_state_broadcaster/ee_state_broadcaster.cpp) · [supervisor](../../../unistackbot_bringup/include/unistackbot_bringup/supervisor_node.hpp) · [仿真契约](../../../unistackbot_sim_control/core/include/unistackbot_sim_control/sim_control_contract.hpp)

## 服务

以下均为按请求调用，使用 ROS 服务默认 QoS（reliable、volatile、KeepLast 10）。成功入队、插件受理及运动完成是不同的时点。

| 服务 | 完整类型 | 提供方、请求与结果 |
|---|---|---|
| `/<controller>/submit_command` | `unistackbot_interface/srv/SubmitCommand` | 客户端 → 宿主；检查身份和 TTL，同步返回准入。 |
| `/<controller>/command_receipt` | `unistackbot_interface/srv/CommandReceipt` | 客户端 → 宿主计划账本；按 request_id 查询。流式伺服一般没有计划回执。 |
| `/<controller>/dump_flight_recorder` | `std_srvs/srv/Trigger` | 空请求。活动宿主在下一拍冻结当前记录，服务最多等待 5 秒。成功时 `message` 为 `path=<绝对路径> frames=<帧数>`，未启用时返回 `success=false` 和 `flight recorder disabled`。 |
| `/<controller>/recover` | `unistackbot_interface/srv/Recover` | 客户端 → 宿主；急停仍激活或停位未完成时拒绝。检查有效反馈，插件受理 Resume 并完成急停后重新锚定才清保护。运动须发送新目标。 |
| `/<controller>/emergency_stop` | `unistackbot_interface/srv/EmergencyStop` | enable=true 触发本宿主急停，保持驱动使能。false 仅撤除激活态，仍须 recover。 |
| `/controller_manager/list_controllers` | `controller_manager_msgs/srv/ListControllers` | 客户端 → CM；查询实例、生命周期状态和 claimed_interfaces。 |
| `/controller_manager/switch_controllers` | `controller_manager_msgs/srv/SwitchController` | 客户端 → CM；一次请求传 activate_controllers、deactivate_controllers；交接使用 STRICT=2，检查 ok 并复查认领。 |
| `/sim_control/reset` | `std_srvs/srv/Trigger` | 仿真适配器；重置仿真状态。 |
| `/sim_control/pause` | `std_srvs/srv/Trigger` | 仿真适配器；请求暂停推进。 |
| `/sim_control/resume` | `std_srvs/srv/Trigger` | 仿真适配器；请求继续推进。 |
| `/sim_control/step` | `std_srvs/srv/Trigger` | 仿真适配器；请求单步。 |
| `/sim_control/set_joint_state` | `unistackbot_sim_control/srv/SetJointState` | 仿真适配器；校验后提交状态设置。 |
| `/sim_control/set_feedback_valid` | `unistackbot_sim_control/srv/SetFeedbackValid` | mock SimControlHardware；按关节注入与恢复失鲜。恢复有效位后仍须按宿主状态执行 recover。 |

Trigger 请求为空，响应含 success、message。mock 自带上述仿真服务；gz、MuJoCo 的共享服务依赖相应 sim_control 适配节点及后端支持，启动统一宿主不保证这两个适配节点在图中。真机不提供仿真注入。[服务注册](../../../unistackbot_sim_control/core/include/unistackbot_sim_control/sim_control_contract.hpp) · [mock 注入实现](../../../unistackbot_sim_control/core/src/sim_control_hardware.cpp)

## 消息字段

下表中的自定义消息均位于 unistackbot_interface/msg，Header 位于 std_msgs/msg。未填充的 ROS 字段保留其类型默认值，不能用默认零值推断反馈有效、计划完成或故障解除。[消息定义](../../../unistackbot_interface/msg) · [宿主序列化](../../../unistackbot_controller/unified_controller/unified_controller.cpp)

### Command 与 ControlIdentity

| Command 字段 | 类型 | 使用方式 |
|---|---|---|
| identity | ControlIdentity | 每条消息仅一份身份信封。 |
| cmd_type | uint8 | 见命令枚举。各插件独立声明支持的子集。 |
| joint_targets | string[] | 命名关节；位置伺服要求已认领 position。内部关节插件按名称匹配整组。 |
| values | float64[] | 命名目标值；位置按关节使用 rad 或 m。单轴直线伺服使用 values[0] 表示绝对高度（m）。 |
| ee_targets | EndEffectorTarget[] | 按已配置末端帧解析绝对目标。 |
| ee_offsets | EndEffectorOffset[] | 按已配置末端帧解析相对位移和转角。 |
| tcp_frame | bool | 偏移按 TCP 局部系或参考系解释，交给适配器。 |
| linear | float64[3] | 线性命令向量，宿主原样传递，按具体命令约定解释。 |
| twist | float64[6] | 机体速度向量，线速度 m/s、角速度 rad/s；插件解释。 |
| speed_rate | float64 | 无量纲速率比例；内部关节伺服要求有限且为正，最大按 1 使用。 |
| mode | uint8 | 插件模式选择值。 |
| plan_duration_s | float64 | 规划时长，秒。 |
| cancel_target | uint8[16] | 取消计划时指定原计划 request_id。 |
| direct_refs | InterfaceReference[] | 类型 12 的逐接口直接参考；数量不得超过认领容量。 |

| ControlIdentity 字段 | 类型 | 语义与当前校验 |
|---|---|---|
| schema_major、schema_minor | 各 uint16 | 协议主、次版本；当前宿主未据此协商。 |
| backend_epoch | uint8[16] | 后端实例标识，保留。 |
| session_id、request_id | 各 uint8[16] | 会话、单请求标识；事务入口拒绝任一全零。 |
| source_sequence | uint64 | 发送方序号，事务入口要求非零。 |
| mode_epoch | uint64 | 命令所属模式代次，交给算法。 |
| config_digest | string | 约定为 64 字符小写十六进制配置摘要；当前入口不比较摘要。 |
| generated_ns | int64 | 单调时钟生成时刻，ns。必须能与宿主 steady_clock 比较；未来或过期时间戳会被拒。 |
| clock_domain | string | 时钟域标识；宿主不会据此转换远端时钟。 |
| valid_for_ns | uint64 | 从 generated_ns 起计的有效期，ns；达到或超过即过期。 |

流式 command 仅在对应时间字段为 0 时分别填入宿主接收时刻和 `stream_default_ttl_ms`（默认 500 ms）。事务 submit_command 要求显式时间字段。TTL 防止执行过期命令；外部适配器的 `cmd_timeout_s` 单独监测已受理命令的断流，默认 0.25 秒，触发后维持最后位置参考并将速度、力矩参考归零。[宿主入口](../../../unistackbot_controller/unified_controller/unified_controller.cpp) · [外部适配器](../../../unistackbot_algorithm_solvers/control_plugins/external_algorithm_adapter.hpp)

### InterfaceReference、EndEffectorTarget 与 EndEffectorOffset

| 消息 | 字段 | 类型 | 语义 |
|---|---|---|---|
| InterfaceReference | resource | string | 命令资源名，宿主解析为资源索引。 |
| 同上 | channel | uint8 | 0 位置、1 速度、2 力矩/力、3 离散组。当前宿主只认领 0–2。 |
| 同上 | element | uint16 | 组内序号；当前标量接口必须为 0。 |
| 同上 | value | float64 | 有限参考值。转动轴分别用 rad、rad/s、N·m，移动轴用 m、m/s、N，具体看绑定。 |
| 同上 | feedforward | bool | 前馈标志随参考传递；当前宿主向认领接口写入 value。 |
| EndEffectorTarget | frame、reference_frame | 各 string | 末端名和参考坐标系名。宿主用 frame 匹配 end_frames；当前转换不按 reference_frame 做 TF 查询。 |
| 同上 | position | float64[3] | xyz，m。 |
| 同上 | quaternion | float64[4] | 四元数，顺序 x、y、z、w。 |
| EndEffectorOffset | frame | string | 要偏移的末端帧。 |
| 同上 | xyz、rpy | 各 float64[3] | 平移 m，滚转、俯仰、偏航 rad。 |

### ControlState

| 字段 | 类型 | 读取规则 |
|---|---|---|
| schema_major、schema_minor、backend_epoch | uint16、uint16、uint8[16] | 协议与后端实例字段，当前发布器保留默认值。 |
| controller_state | uint8 | 算法运行态；与 CM 的 active/inactive 生命周期分开读取。 |
| configured_ok、anchored | 各 bool | 运行时已配置、宿主已取得激活锚点。 |
| mode_epoch | uint64 | 运行时最近输出代次。 |
| policy_revision、config_digest | uint64、string | 策略版本与配置摘要，当前保留。 |
| reference_sequence、observation_snapshot_id | 各 uint64 | 参考序号、观测快照编号；当前话题不提供递增计数。 |
| stop_phase、stop_phase_state | 各 uint8 | stop_phase 未填充。stop_phase_state 为 0 未触发、1 捕获中或托管制动中、2 已捕获或托管已保持。 |
| observation_names、observation_values | string[]、float64[] | 按观测绑定行排列，可有同名多行；单位取该行的 unit。包含非关节传感器。 |
| observation_valid、observation_stamps_ns | bool[]、uint64[] | 与上述两数组同序；有效位与采样时间 ns。strict 取硬件健康接口，derived_from_host_clock 使用宿主单调时钟。 |
| joint_positions、joint_velocities、joint_efforts | 各 float64[] | 分别收集 position、velocity、effort 接口行。长度各自由绑定决定；不要用全观测数组下标访问这三组。 |
| module_telemetry_mask | uint8 | 模块遥测位图，当前保留。 |
| protection_latched、protection_reason | bool、string | 运行时保护或急停锁存。原因依次优先报告 emergency_stop_active、emergency_stop_latched、inline_rt_overrun、algorithm host protection，无保护时为空。 |

### PlanFinalState 与 SystemAlert

| PlanFinalState 字段 | 类型 | 含义 |
|---|---|---|
| sequence | uint64 | 模块计划序号。 |
| error_code、plan_cmd_reject_code | 各 uint8 | 计划终态错误与原模块命令拒因。后者为原值 0–3，独立于准入 reason_code。 |
| finished、reference_finished、target_reached | 各 bool | 计划结束、参考轨迹结束、实测到位三个独立标志。 |
| feedback_valid、feedback_age_s | bool、float64 | 实测反馈有效性、年龄（秒）。 |
| joint_error_rad、position_error_m、rotation_error_rad | 各 float64 | 关节角误差 rad、位置误差 m、旋转误差 rad。当前宿主回执仅填 sequence、error_code 和三个结束/到位标志。 |

| SystemAlert 字段 | 类型 | 含义 |
|---|---|---|
| header | std_msgs/Header | 状态板采样时间。 |
| device_locations、device_codes、device_counts | string[]、uint16[]、uint64[] | 同序资源名、反馈错误码、异常累计拍数。 |
| bus_locations、bus_codes、bus_counts | string[]、uint16[]、uint64[] | 同序总线端点、通信错误码、异常累计拍数。 |
| system_locations、system_codes、system_counts | string[]、uint16[]、uint64[] | 同序组件源、软件错误码、异常累计拍数。包含 joint_states、配置的宿主和已接入的旧链源。 |
| state | uint8 | 0 STATE_UNKNOWN、1 STATE_OK、2 STATE_DEGRADED、3 STATE_FAULT、4 STATE_PAUSED。 |

每个域的三个数组等长。按定位名关联，数组下标可能随宿主切换改变。计数表示该定位在本进程内出现非零码的发布拍数，恢复后保留。告警板只发布诊断，恢复操作仍由对应宿主处理。

```bash
ros2 launch unistackbot_bringup robot.launch.py robot:=r1_pro mode:=split backend:=mock use_supervisor:=true
# 另一终端
ros2 topic echo /supervisor/alerts --once
```

统一入口将所选模式的 active 和 inactive 列表依次传入 `hosts`。节点对每个 `/<controller>/state` 和 `/dynamic_joint_states` 使用 R/V 1。独立启动时 `hosts` 默认为空，保留 cm、joint_states、ee_state 三个定位。多宿主模式始终列出 joint_states，仅在收到旧链数据后列出 cm 和 ee_state。

| 定位码 | 名称 | 级别与判据 |
|---|---|---|
| 0 | NONE | 正常 |
| 1、2、3 | CM_DEGRADED、CM_SILENT、EE_DROPOUT | 降级。旧链求解降级、活跃后静默超过 2 秒或末端状态断流超过 1 秒 |
| 4 | JS_DROPOUT | 故障。关节状态曾到达后静默超过 `js_dropout_timeout_s`，默认 1 秒 |
| 5 | HOST_ESTOP | 故障。宿主报告 emergency_stop_active 或 emergency_stop_latched |
| 6 | HOST_PROTECTION | 故障。宿主保护锁存 |
| 7 | HOST_SILENT | 故障。最后一帧 anchored 为真且静默超过 `host_silent_timeout_s`，默认 1 秒 |
| 8 | HOST_FAULT | 故障。controller_state 为 4 |
| 10 | BUS_TIMEOUT | 降级。已就绪或使能的总线回到 Unknown，或全量失鲜推断 |
| 11 | BUS_LINK_DOWN | 故障。总线报告 Fault |
| 20 | FEEDBACK_INVALID | 故障。资源至少一行观测无效 |
| 0xFFFE | DOMAIN_STALE | 保留的域静默故障码 |

- **SYSTEM** 每个活跃宿主按 7、5、8、6 的优先顺序只报一个码。尚未发帧或已解除锚定的宿主保留定位并报 0。待命期间收到的广播急停仍由宿主锁存，接管后按实际状态报 5，需执行两步恢复。
- **DEVICE** 仅汇总当前已锚定的宿主。按 observation_names 合并同名资源，对所有对应 observation_valid 取逻辑与，按资源名排序。
- **BUS** 在 RobotSystem 的硬件描述中加入 `<param name="export_bus_state">true</param>` 后，标准关节状态广播器会在动态接口中发布 `<bus>/bus_state`。默认关闭。数值跟随 [NeutralState](../../../unistackbot_hardware/statemachine/include/unistackbot_statemachine/neutral_state.hpp)，依次为 0 Unknown、1 Ready、2 Enabled、3 QuickStop、4 Fault。没有显式总线接口时，若某活跃宿主的非空观测全部无效，增加 `<controller>:bus` 定位并报 10。单个资源失鲜不会将其他有效资源所在的总线判为超时。
- **整机状态** 有效暂停心跳优先，暂停时发布 PAUSED、各码清零且计数冻结，恢复时重置静默计时起点。尚未收到任何宿主或关节状态时发布 UNKNOWN。其余情况取三域最高严重度，依次为 FAULT、DEGRADED、OK。节点参数 `publish_hz` 默认 50.0，静默按单调时钟计时，消息头使用节点时钟。

[错误码定义](../../../unistackbot_interface/include/unistackbot_interface/error_codes.hpp) · [整机监控验收](../../../test/e2e/verify_supervisor.sh)

## 服务字段

自定义控制服务位于 unistackbot_interface/srv；最后两项位于 unistackbot_sim_control/srv。[控制服务 IDL](../../../unistackbot_interface/srv) · [仿真服务 IDL](../../../unistackbot_sim_control/core/srv)

| 服务 | 请求字段 | 应答字段与实现语义 |
|---|---|---|
| SubmitCommand | `Command command`，含唯一身份信封 | `uint8 admission` 准入结果；`uint8 reason_code` 拒因；`uint64 module_sequence` 计划模块序号；`bool clears_receipt` 当前保留默认；`uint64 mode_epoch` 代次；`string detail` 说明。 |
| CommandReceipt | `uint8[16] backend_epoch`，`uint8[16] request_id`；当前查账键为 request_id | `uint8 state` 账本状态；`uint8 admission_reason` 准入拒因；`PlanFinalState final_state` 终态；`string detail` 说明；`builtin_interfaces/Duration completed_age` 完成后经过的时间。当前未填 admission_reason、completed_age；未命中返回 state=6。 |
| Recover | `uint8[16] session_id`、`uint8[16] request_id`、`string intent`（约定 recover_from_stop、recover_from_fault）；当前服务按运行态与反馈处理 | `bool accepted`、`string reason`；`uint64 mode_epoch` 返回代次；`uint8 checklist_mask`，当前成功时为 1，bit 0 表示有效反馈。 |
| EmergencyStop | `bool enable` | `bool success` 为 true 表示请求已处理。查看 `string message` 获取激活、撤除或重复撤除说明。停位进度见 state。 |
| SetJointState | `string[] joint_names` 非空，`float64[] positions` 等长，`float64[] velocities` 等长或为空。位置和速度按关节 SI 单位；空速度按零处理。 | `bool success`、`string message`。mock 拒绝未知、mimic 关节及越界位置。 |
| SetFeedbackValid | `string[] joint_names`、`bool[] valid` 非空等长，关节名有效且唯一。 | `bool success`、`string message`。mock 将有效位修改送入命令队列。 |

## 枚举、准入及保护

| 字段 | 整数与含义 |
|---|---|
| Command.cmd_type | 0 kJointServo，1 kCartesianServo，2 kLinearServo，3 kBodyTwist，4 kEndEffector，5 kSetMode，6 kStop，7 kResume，8 kJointPlan，9 kCartesianPlan，10 kCartesianPlanOffset，11 kCancelPlan，12 kDirectReference |
| InterfaceReference.channel | 0 position，1 velocity，2 effort，3 discrete_group（契约预留；当前宿主拒绝 3） |
| ControlState.controller_state | 0 Ready，1 Running，2 Stopping，3 Holding，4 Fault |
| ControlState.stop_phase_state | 0 NotStarted，1 Active，2 Complete，3 Timeout，4 Failed |
| SubmitCommand.admission | 0 Queued，1 Accepted，2 Rejected |
| SubmitCommand.reason_code | 0 None；11 Workspace，12 JointLimit，13 SoftStop，14 NotAuthorized，15 IdConflict，16 StaleEpoch，17 UnsupportedCmd，18 InputInvalid，19 NotReady，20 Expired，21 Capacity |
| CommandReceipt.state | 0 Pending，1 Queued，2 Accepted-Active，3 Rejected，4 Completed，5 Expired，6 UnknownEpoch |
| PlanFinalState.error_code | 0 None，1 Planner，2 Controller，3 Stopped，4 Superseded，5 Shutdown |

外部适配器受理 0、6、7、12；内部关节位置适配器受理 0、6、7，单轴 metre 配置额外受理 2。

### 执行模式与超时保护

```bash
ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=mock execution_mode:=inline_rt use_supervisor:=true
```

下列字段可写在 controllers.yaml 的宿主参数、robot.yaml 的 runtime 或模式 overrides 中，后者优先。显式 execution_mode 启动参数优先级最高。algorithm_mode 决定插件组合，execution_mode 决定在哪个线程步进。

| 参数 | 默认值 | 约束与行为 |
|---|---|---|
| execution_mode | async_worker | async_worker 用独立线程交换最新快照。inline_rt 在同一次 update 读取观测并写入参考，只接受 rt_safe 为真的插件 |
| inline_rt_budget_us | inline_rt 下取 floor(0.5 × dt_s × 10⁶) | 整数 µs。显式 0 只统计，关闭超时判定。负值或超过宿主周期时拒启 |
| inline_rt_max_consecutive_overruns | 3 | 正整数。一次未超时即清空连续计数 |
| inline_rt_overrun_policy | latch_hold | warn_only 仅计数告警。latch_hold 达阈值后锁存保护 |

启动时按覆盖后的配置汇总所选模式的活跃 inline_rt 宿主。多个宿主串行共享同一控制周期，非零预算总和必须 ≤ 0.5 × 10⁶ / update_rate µs。待命宿主不计入启动总和，运行期热切前应另行核对目标组合。500 Hz 时单宿主默认 1000 µs，双宿主可各配 500 µs，也可将重计算宿主切回 async_worker。

inline_rt 配置时尝试进程级 mlockall，失败告警并继续。框架只读内核节流配额。墙钟耗时决定超时，非实时侧同时报告 wall_us 和 CLOCK_THREAD_CPUTIME_ID 的 cpu_us。两者差值有助于排查抢占或等待，不能单独证明具体原因。

内联每拍测量命令消费和插件步进耗时。超时先累计次数，再由非实时状态发布回调限流告警。连续超限且策略为 latch_hold 时，当拍拦截迟到输出，按资源保持实测位置、归零速度和力矩，保持驱动使能。委托资源先执行静态保持，再接收匹配停止代次的制动输出。状态报告 `inline_rt_overrun`，启用飞行记录时自动触发 `protection_latched`。命令被拒，原因码 13。确认反馈有效、保持完成后调用 recover 清锁并重锚。若同时有急停，先按下文解除急停。超时检测依赖插件返回，不能中断未返回的调用。

| ABI v5 字段 | 语义 |
|---|---|
| AlgorithmCapabilities.rt_safe | 默认 false。实时插件仅在 configure 分配，恢复重锚也必须符合实时约束 |
| AlgorithmConfig.command_channel_masks | 按资源逐项编码，位置为 1、速度为 2、力矩为 4，可按位组合 |
| ObservationBinding.interface_name | 与资源名配对的原始接口名，可区分传感器分量 |
| CycleInput.actual_dt_s、step_deadline_ns、mode_epoch | 实测周期间隔（秒）、绝对单调截止时间（纳秒，0 表示未设置）、上一有效输出代次 |

插件收到 kStop 后须报告 kStopping / kBraking，稳定后报告 kHolding / kHolding。已静止可直接保持。详见[插件握手表](../../guides/writing_control_algorithm_plugin.md#abi-v5-的输入与实时承诺)。内联模式不支持需要规划账本的命令。

### RobotSystem 非关节传感器

`ros2_control` 中的 `<sensor>` 使用独立于关节的状态接口，不导出命令。传感器名须非空且与全部关节及其他传感器名不同。每个传感器至少包含一个非空且不重复的业务接口。显式声明的健康接口会被过滤并由框架统一追加。

导出顺序为原有关节状态、可选 `<bus>/bus_state`，再按声明顺序逐个导出传感器的全部业务标量、`<sensor>/feedback_valid`、`<sensor>/feedback_stamp`。没有传感器时，接口数量与顺序保持原样。初始值及重新配置后的值为零。

主站按独立节拍馈送快照。有效帧更新数值与单调源时间（纳秒转秒），有效位为 1。失鲜帧仅清零有效位，保留上一有效值和时间戳。无新帧时状态保持。将 `observation_bindings.resource` 与 `interface` 分别设置为传感器名和分量名，strict 模式读取伴生健康接口，宿主通过 ABI v5 的 `interface_name` 区分分量。参见[非关节传感器接入示例](../../guides/sim2real_backend_guide.md#接入非关节传感器)。

### RT 飞行记录

每个宿主独立记录，默认关闭。可在 `controllers.yaml` 的宿主参数中配置，也可以将下列字段并入 `robot.yaml` 的 `runtime`。配置按字段合并，公共 runtime 覆盖控制器参数，所选模式中的宿主 overrides 优先级最高。

```yaml
runtime:
  flight_recorder:
    enabled: true
    capacity: 2048
    post_trigger_frames: 150
    output_dir: /tmp/unistackbot_flight_recorder
    lock_memory: false
```

| 宿主参数 | 默认值 | 约束和用途 |
| --- | --- | --- |
| `flight_recorder.enabled` | false | 开启双环和后台写盘线程 |
| `flight_recorder.capacity` | 4096 | 每环帧数，正整数 |
| `flight_recorder.post_trigger_frames` | 250 | 非负整数，最多为半环。计数不含触发帧 |
| `flight_recorder.output_dir` | /tmp/unistackbot_flight_recorder | 非空目录，须可写 |
| `flight_recorder.lock_memory` | false | 尝试锁定双环内存，权限不足时告警并继续 |

```bash
ros2 service call /piper_controller/dump_flight_recorder std_srvs/srv/Trigger '{}'
```

内联时 `exec_ns` 记录该拍同步运行时执行耗时，异步时记录宿主 update 到采样点的耗时。采样跟随控制器管理器的 update 周期，与状态发布频率独立。500 Hz 时上例的后置窗口为 300 ms，1 kHz 时为 150 ms。急停和普通保护分别在前沿自动抓取 `emergency_stop`、`protection_latched`。手动请求标记为 `manual`，无后置窗口。前一个请求正在收集后置帧或写盘时，新请求会被拒绝并计入 `dropped_dumps`。调用超时不会取消已提交的请求。停用时会完成已冻结的文件，尚未录满的后置窗口不生成文件。

每次翻转后从空环继续采样。文件只保留本环最近的 capacity 帧，刚启动或刚翻转时前置历史可能不足一整环。文件内 `/<controller>/rt_flight` 仅为 MCAP 通道，宿主不为此发布 ROS 话题。回读方法见[工具说明](../../../unistackbot_tool/README.md)。

### 急停与恢复

1. 调用 `/<controller>/emergency_stop(enable=true)` 或广播 `/robot/emergency_stop=true`。服务确认请求后，监测 `protection_latched=true`、`protection_reason=emergency_stop_active` 和 `stop_phase_state=2`。阶段 2 表示宿主已锁定参考或插件进入保持态，不能单凭它判断机械运动已完全停止。
2. 锁存期间，重复触发不会移动停点。宿主丢弃 command 流，submit_command 对所有类型（含 Resume）均返回 `admission=2`、`reason_code=13`、`detail="emergency stop latched"`。广播 false 无效，直接 recover 返回 accepted=false。
3. 确认允许恢复后，逐宿主调用 `emergency_stop(enable=false)`。原因变为 `emergency_stop_latched`，保持和拒收继续生效。待反馈有效且停位完成，调用 `/<controller>/recover`。插件受理 Resume 并重新锚定后，确认 `accepted=true`、保护解除、阶段回到 0，再发送新目标。待机宿主也会收到广播，激活时重新捕获当前位，未恢复前继续拒收命令。

可选 `estop_policies` 按去重后的命令资源顺序配置，每资源一项。省略时按 position、velocity、effort 的优先级选择前三种策略。长度、名称或所需通道不匹配会导致初始化失败。

| 策略 | 所需通道 | 急停输出 |
| --- | --- | --- |
| hold_position | position | 首拍锁定实测位，反馈无效时保持上次有限参考 |
| zero_velocity | velocity | 速度归零 |
| zero_effort | effort | 力矩归零 |
| delegate_to_algorithm | 任一 | 保留最后参考，随后仅采用本次 Stop 的制动或保持输出，等待插件进入 Holding |

前三种策略均保持已认领的位置通道，速度和力矩通道全部归零。宿主持续写参考，不调用驱动 disable。

[契约枚举](../../../unistackbot_algorithm/control/contract_version.hpp) · [宿主转换](../../../unistackbot_controller/unified_controller/unified_controller.cpp)

## 机型清单 unistackbot.robot/1

下面的独立清单直接复用安装包内的模型和控制器文件。控制器文件内的私有算法路径**相对本清单**，此例用 package URI 覆盖这些路径，因此只需保存一个文件即可从仓外运行。

```yaml
schema: unistackbot.robot/1
robot: lab_arm
description:
  sim: package://unistackbot_description/arms/piper/urdf/piper.urdf.xacro
  real: ""
controllers_file: package://unistackbot_bringup/config/robots/piper/controllers.yaml
modes:
  single:
    internal:
      active: [piper_controller]
      inactive: [piper_external_controller]
      overrides:
        piper_controller:
          private_config_path: package://unistackbot_bringup/config/robots/piper/joint_algorithm.yaml
        piper_external_controller:
          private_config_path: package://unistackbot_bringup/config/robots/piper/external_algorithm.yaml
runtime:
  default_backend: mock
  supervisor: false
  update_rate_hz: 500
  state_publish_rate_hz: 50.0
  estop_topic: /robot/emergency_stop
```

保存为 `/tmp/lab_robot.yaml` 并运行：

```bash
ros2 launch unistackbot_bringup robot.launch.py config:=/tmp/lab_robot.yaml
```

- robot 是机型标识；description.sim 和 description.real 是后端各自使用的 URDF/xacro。模型目录可为 arms、mobile_manipulators、humanoids 或自定义目录。外部包须已安装并 source。
- controllers_file 指向 ROS 参数文件，定义 controller_manager 的 joint_state_broadcaster、UnifiedController 实例类型及各宿主的 ros__parameters。配置路径支持绝对路径、相对清单的路径和 package URI。
- modes 选择 active 和 inactive 列表。active 至少一个，两表内及表间名称均须唯一，且在控制器文件有注册和参数。overrides 仅可指向本组合列出的宿主。StationLite 定义 single、split 两种形态，每种均支持 internal、external。
- `runtime.supervisor` 是可选布尔值，缺省为 false。字符串和数字会被拒绝。启动时可用 `use_supervisor:=true` 或 `use_supervisor:=false` 覆盖。
- 同名宿主参数从低到高依次取 controllers.yaml、runtime 的公共宿主参数、所选组合的 overrides、显式 launch 参数。update_rate_hz 设置 CM 控制频率；state_publish_rate_hz 单独设置宿主遥测。algorithm 的命令行覆盖只用于 active 实例。
- 整套仓外搬迁也可将 robot.yaml、controllers.yaml 和私有算法 YAML 放在同目录，以相对路径互引。arm7_test 的七轴位置界限来自 CAD 模型和 ros2_control 声明；仓内 mock 已配置，MuJoCo 需另备匹配模型。

内置机型 `piper`、`stationlite`、`arm7_test` 和 `r1_pro` 均支持 `mock` 和 `mujoco` 双后端。

```bash
ros2 launch unistackbot_bringup robot.launch.py robot:=r1_pro backend:=mock mode:=split algorithm_mode:=external
```

| R1 Pro 模式 | 活跃宿主 | 输入 |
|---|---|---|
| split / internal | left_arm_controller、right_arm_controller、torso_controller、chassis_controller | 双臂和躯干使用关节目标，底盘使用直通参考 |
| split / external | 同上 | 四个宿主分别接收直通参考 |
| single / internal 或 external | whole_body_controller | 全身始终使用 external_algorithm_adapter |

向 `/chassis_controller/command` 发送 `cmd_type=12`，在 `direct_refs` 中为
`steer_motor_joint1..3` 设置 channel 0（±3.14 rad），为 `wheel_motor_joint1..3`
设置 channel 1（±30 rad/s）。驱动轮连续旋转，配置中的 ±1e12 仅用于有限数值检查。
全身模式改发 `/whole_body_controller/command`，再加入左右臂各 7 个和躯干 4 个 channel 0 参考。
外部看门狗为 0.25 s。广播急停时，21 个位置轴保持实测位，3 个驱动轴归零速度。

[四款机型清单](../../../unistackbot_bringup/config/robots) · [解析器](../../../unistackbot_bringup/unistackbot_bringup/robot_config.py)

## 附录：旧控制链与产品兼容接口

旧控制器已从框架退役。JointCommand、CartesianControl 和 CartesianMotionStatus 仅保留兼容定义。RobotStatus、MotorStatus、CollisionStatus、WrenchStatus、WheelTwist、PlanStatus 和 MotorInhibitPolicy 属于旧链或产品兼容消息。规划 Action 为 JointPlan、CartesianPlan、CartesianPlanOffset。接入统一宿主请使用上文的 Command、ControlState 和计划回执。[消息目录](../../../unistackbot_interface/msg) · [Action 定义](../../../unistackbot_interface/action)

mos_compat 的 SDK 服务有 `/sdk/set_control_mode`、`/sdk/emergency_stop`、`/sdk/set_tcp_offset`、`/sdk/lookup_transform`、`/sdk/lookup_current_transform`、`/sdk/transform_pose`、`/sdk/transform_current_pose`、`/sdk/set_motor_inhibit_policy`、`/sdk/get_motor_inhibit_policy`。同前缀下还有 status 和各部位命令话题；这些端点由兼容节点装配，宿主自己的 emergency_stop 按本文的两步恢复流程处理。[兼容节点注册](../../../unistackbot_products/mos_compat/include/mos_compat/mos_compat_node.hpp)
