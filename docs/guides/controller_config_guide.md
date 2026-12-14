# 配置 UnifiedController

完整字段、默认值与错误码见[对外 ROS API](../architecture/interfaces/external_ros_api.md)。直接跑通一份仓外配置请看[上手手册](getting_started.md)。

## 三层配置

| 文件 | 职责 |
|---|---|
| robot.yaml | 机型、描述文件、后端、模式、活动和待命宿主、共享运行参数 |
| controllers.yaml | controller_manager 注册、每个宿主的资源、观测、算法和保护参数 |
| algorithms/*.yaml | 插件私有参数。内置样例也可直接放在机型目录中 |

路径以 robot.yaml 所在目录为基准，也可使用绝对路径或 package://。下例为单宿主清单，需要匹配的模型和控制器文件。

```yaml
schema: unistackbot.robot/1
robot: my_robot
description:
  sim: urdf/robot.xacro
controllers_file: controllers.yaml
modes:
  single:
    internal:
      active: [arm_controller]
      inactive: []
runtime:
  default_backend: mock
  update_rate_hz: 500
  state_publish_rate_hz: 50.0
  execution_mode: async_worker
  supervisor: true
  flight_recorder:
    enabled: true
    capacity: 4096
    post_trigger_frames: 250
    output_dir: /tmp/my_robot_flights
```

启动时按 mode 和 algorithm_mode 选择 modes 下的组合。使用 split 或 external 前必须声明对应组合。active 和 inactive 中名称必须唯一，均须在 controller_manager 注册。模式内 overrides 只能覆盖已列出的宿主。支持覆盖的参数按控制器默认值、runtime、模式内宿主 overrides、显式 CLI 的顺序生效。flight_recorder 按字段合并。use_supervisor 覆盖 runtime.supervisor，默认关闭。

## 从单关节核对通道

以下片段假设实际模型提供 joint1 的位置命令与位置、速度反馈。完整多轴配置见 [Piper](../../unistackbot_bringup/config/robots/piper/controllers.yaml)。

```yaml
controller_manager:
  ros__parameters:
    update_rate: 500
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    arm_controller:
      type: unistackbot_controller/UnifiedController
arm_controller:
  ros__parameters:
    algorithm: joint_position_adapter
    private_config_path: algorithms/joint_algorithm.yaml
    dt_s: 0.002
    command_bindings:
      resource: [joint1]
      channel: [position]
    observation_bindings:
      resource: [joint1, joint1]
      kind: [position, velocity]
      unit: [rad, rad_per_s]
    estop_policies: [hold_position]
```

- 命令 resource、channel 等长，按索引配对。可重复资源名来绑定不同通道，同一资源与通道组合只能出现一次。单通道可参考 Piper 的 command_resources 简写。
- 观测 resource、kind、unit 等长。可选 interface 指定实际接口名，省略时使用 kind。非关节分量见[传感器示例](sim2real_backend_guide.md#接入非关节传感器)。mock 和 real 默认 strict，物理仿真默认 derived_from_host_clock。
- 实际参数名为 `estop_policies`。按命令资源首次出现的顺序去重，每资源一个策略。hold_position、zero_velocity、zero_effort 分别要求对应通道，省略时依上述顺序选择可用项。delegate_to_algorithm 要求插件提供停止和保持行为。参见 [R1 Pro 混合通道](../../unistackbot_bringup/config/robots/r1_pro/controllers.yaml)。
- joint_position_adapter 的 [joints 表](../../unistackbot_bringup/config/robots/piper/joint_algorithm.yaml)按关节配置单位、范围及最大速度。external_algorithm_adapter 的[私有配置](../../unistackbot_bringup/config/robots/piper/external_algorithm.yaml)还要核对 cmd_timeout_s、通道幅值和 max_step_delta。替换插件时同步更换配置文件。

## 周期与保护预算

500 Hz 的 dt_s 为 0.002 s。update_rate_hz 会覆盖管理器频率，变更后须同步核对每个宿主的 dt_s。state_publish_rate_hz 独立控制状态发布，范围为大于 0 且不超过 500 Hz。

默认 async_worker。通过[插件准入](writing_control_algorithm_plugin.md)后可设置 execution_mode 为 inline_rt。inline_rt_budget_us 默认为半个 dt_s 取整，显式 0 会关闭超时判定。500 Hz 下单个宿主默认 1000 µs，两个同时活跃的宿主可各分 500 µs。总和超过管理器周期的 50% 将拒绝启动。切换前也要核算目标组合。连续超时阈值由 inline_rt_max_consecutive_overruns 控制，inline_rt_overrun_policy 可选 latch_hold 或 warn_only，后者仅告警。

开启 flight_recorder 后每个宿主预分配双环。post_trigger_frames 不超过单环容量的一半。确保输出目录可写，按实际周期换算窗口长度。启用 supervisor 后检查 /supervisor/alerts 和宿主 state，区分反馈失鲜、宿主超时和总线状态。急停解除必须先逐宿主撤除激活态，再 recover。
