# UniStackBot

UniStackBot 是面向 ROS 2 Humble 的多形态实时控制框架。上层程序把关节目标发给 `AlgorithmHost`，宿主通过 ABI v3 加载 C++ 算法插件，再把参考值写入 ros2_control 接口。Piper 的运动学仿真和 MuJoCo 共用同一个客户端；StationLite 可以把左右臂分别交给两个宿主，也可以在运行时把 12 个位置接口原子交接给一个宿主。

```mermaid
flowchart TD
  Client[Python / C++ 客户端] -->|command / submit_command| Host[AlgorithmHost]
  Host -->|state| Client
  Host <-->|观测 / 参考值| Plugin[ControlAlgorithm 插件]
  Host <-->|ros2_control 接口| HW[ResourceManager]
  HW --> Mock[运动学仿真]
  HW --> Physics[MuJoCo / Gazebo]
  HW --> Real[RobotSystem]
  Real --> Bus[Serial / CAN FD / UDP]
```

依赖准备：在已配置 rosdep 的 Humble 环境中，从仓库根目录执行 `rosdep install --from-paths . --ignore-src -y`。命令行控制器工具由 `ros-humble-ros2controlcli` 提供。

## 5 分钟 Quickstart

适用于已装好 ROS 2 Humble、colcon、ros2_control 和项目依赖的 Ubuntu 22.04 开发机。以下从仓库根目录运行。首次下载依赖和编译的耗时取决于机器；MuJoCo 和 Gazebo 还需要各自的 ros2_control 插件。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-skip mos_compat
source install/setup.bash
ros2 launch unistackbot_bringup host.launch.py robot:=piper backend:=mock
```

在第二个终端进入同一目录并加载安装环境。下面的目标依次控制六个转动关节（rad）和夹爪（m）。

```bash
source install/setup.bash
ros2 run unistackbot_demo demo_host_client.py piper_host stream \
  joint1=0.18 joint2=0.18 joint3=-0.18 joint4=0.14 joint5=0.13 joint6=0.14 gripper=0.04
ros2 run unistackbot_demo demo_host_client.py piper_host state
ros2 run unistackbot_demo demo_host_client.py piper_host stop
ros2 run unistackbot_demo demo_host_client.py piper_host recover
```

停止第一个 launch，改用 `backend:=mujoco` 即可在物理仿真中复用上述命令。自动验收脚本各自启动和关闭测试实例；先退出手工启动的实例，再运行：

```bash
bash test/verify_host_sim2real.sh
bash test/verify_host_morphology_switch.sh
```

第一条验证双后端跟踪、制动及模拟失鲜恢复。第二条验证左右臂独立运动、双向热切、接口所有权与交接处的位置连续性。真机入口需要已标定的 RobotSystem 配方。见[后端切换指南](docs/guides/sim2real_backend_guide.md)。

## 包导航

colcon 共发现 21 个包。下表使用完整包名；硬件和仿真目录分别容纳多个包。

| 包 | 职责 |
|---|---|
| `unistackbot_common` | 零 ROS 的 C++17 实时基础设施，包括无锁队列、异步日志、实时统计、滤波和轨迹整形 |
| `unistackbot_interface` | ROS 消息、服务及共享数据类型 |
| `unistackbot_algorithm` | 算法契约 SDK、运动学接口 |
| `unistackbot_algorithm_solvers` | 关节位置插件和通用求解器 |
| `unistackbot_controller` | 算法宿主、关节和笛卡尔控制器、状态广播 |
| `unistackbot_description` | 机型 URDF、网格、MJCF |
| `unistackbot_bringup` | 启动、机型装配、诊断 |
| `unistackbot_robot_system` | 真机 ros2_control 硬件插件、总线装配 |
| `unistackbot_bus` | 总线主站接口及工厂 |
| `unistackbot_protocol` | 帧编解码 |
| `unistackbot_statemachine` | 设备状态与命令门控 |
| `unistackbot_serial` | 串口主站 |
| `unistackbot_canfd` | SocketCAN 主站 |
| `unistackbot_udp_board` | 聚合板 UDP 主站 |
| `unistackbot_sim_control` | 运动学后端与仿真服务 |
| `unistackbot_mujoco` | MuJoCo 集成 |
| `unistackbot_gazebo` | Gazebo 集成 |
| `unistackbot_moveit_config` | MoveIt 配置 |
| `unistackbot_demo` | 客户端与运动示例 |
| `unistackbot_tool` | MCAP 录制与数据分析工具 |
| `mos_compat` | 可选产品示范包，单向依赖框架；产品模型、厂商库由部署方提供 |

## 开发文档

- 实现、测试并加载算法插件，见[算法插件实战指南](docs/guides/writing_control_algorithm_plugin.md)。
- 切换后端、注入失鲜、交接双臂及录制 MCAP，见[Sim-to-Real 指南](docs/guides/sim2real_backend_guide.md)。
- 独立使用实时组件，见[纯 CMake 组件库](unistackbot_common/README.md)。更多机型接入和硬件资料见[文档索引](docs/README.md)。
