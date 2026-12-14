# UniStackBot

**[外部开发者上手手册](docs/guides/getting_started.md)** · [测试脚本索引](test/README.md) · [对外 ROS API](docs/architecture/interfaces/external_ros_api.md)

环境安装章节中的启动调优脚本现位于 [test/bench/rt_tune_boot.sh](test/bench/rt_tune_boot.sh)。

UniStackBot 是面向 ROS 2 Humble 的多形态实时控制框架。上层程序把关节目标发给 `UnifiedController`，宿主通过 ABI v5 加载 C++ 算法插件，再把参考值写入 ros2_control 接口。Piper 的运动学仿真和 MuJoCo 共用同一个客户端；StationLite 可以把左右臂分别交给两个宿主，也可以在运行时把 12 个位置接口原子交接给一个宿主。

```mermaid
flowchart TD
  Client[Python / C++ 客户端] -->|command / submit_command| Host[UnifiedController]
  Host -->|state| Client
  Host <-->|观测 / 参考值| Plugin[ControlAlgorithm 插件]
  Host <-->|ros2_control 接口| HW[ResourceManager]
  HW --> Mock[运动学仿真]
  HW --> Physics[MuJoCo / Gazebo]
  HW --> Real[RobotSystem]
  Real --> Bus[Serial / CAN FD / UDP]
```

## 环境安装（Ubuntu 22.04 + ROS 2 Humble）

### 1. ROS 2 Humble 基础（小鱼一键安装）

```bash
wget http://fishros.com/install -O fishros && bash fishros
# 菜单 [1] 一键安装ROS → 选 humble + desktop 版 (含 rviz2/robot_state_publisher/xacro)
# 再跑一次 fishros → [3] 一键配置 rosdep (国内源, 免手动 rosdep init/update)
sudo apt install python3-colcon-common-extensions   # colcon 构建
```

### 2. 工作区依赖（rosdep 一把梭，**必跑，不可跳**）

```bash
cd <path-to>/UniStackBot_ws/src/UniStackBot
rosdep install --from-paths . --ignore-src -y -r
```

覆盖 ros2_control 套件（`controller_manager` / `joint_state_broadcaster` 等）、`tf2`、`realtime_tools`、`rosbag2` + `mcap`（录制）、`tinyxml2_vendor`、`interactive_markers`、`xacro` 等全部 ROS 依赖。

> **部署提示**：跳过此步会导致大量**运行时依赖**潜伏到 launch/spawner 才报错（编译通过不代表运行时依赖齐全）：缺 `xacro` 会报 `executable not found on PATH`，缺 `joint_state_broadcaster` 会报 `Loader for controller not found`。跑完确认无 ERROR 再进入构建。

### 3. rosdep 覆盖外的系统包（手动安装）

| 包 | 参考验收版本 | 说明 |
|---|---|---|
| `ros-humble-mujoco-ros2-control` | 0.1.2 | MuJoCo 链宿主，内嵌 MuJoCo 3.12.0；`headless` / `sim_speed_factor` 走 URDF 硬件参数 |
| `ros-humble-gz-ros2-control` | 0.7.21 | Gazebo 链 `ros2_control` 插件 |
| `ros-humble-ros-gz-bridge` / `-interfaces` / `-sim` | — | Gazebo 链桥接/消息/启停套件（`unistackbot_gazebo` 构建必需） |
| `ignition-fortress` | 1.0.3 | Gazebo Sim 发行版（launch/世界 API 按 Fortress 编写） |
| `libnlopt-cxx-dev` | 2.7.1 | TRAC-IK 外部依赖（求解器本体已 vendored 随仓：`unistackbot_algorithm_solvers/trac_ik_solver/vendor/`；开关 `UNISTACKBOT_BUILD_TRAC_IK` 默认 ON） |
| `libeigen3-dev` / `liborocos-kdl-dev` | — | Eigen / KDL（算法库系统头文件） |
| `ros-humble-rmw-cyclonedds-cpp` | 1.3.5 | CycloneDDS RMW（desktop 默认 Fast DDS，不带此包） |
| `ros-humble-ros2controlcli` | — | `ros2 control` CLI（独立 deb，rosdep 不自动安装；缺失会导致 `ros2 control` 报 `invalid choice`） |
| `ros-humble-xacro` / `joint-state-broadcaster` / `joint-trajectory-controller` | — | 防御性纳入手动安装命令，确保运行时不缺 |

**一键安装全部系统依赖（开发机全链版）**：

```bash
sudo apt install ros-humble-mujoco-ros2-control ros-humble-gz-ros2-control \
    ros-humble-ros-gz-bridge ros-humble-ros-gz-interfaces ros-humble-ros-gz-sim \
    ignition-fortress libnlopt-cxx-dev libeigen3-dev liborocos-kdl-dev \
    ros-humble-rmw-cyclonedds-cpp ros-humble-ros2controlcli \
    ros-humble-xacro ros-humble-joint-state-broadcaster ros-humble-joint-trajectory-controller
```

> 上表版本为验收基线，命令不锁 apt 版本串；换源后若行为异常可用 `apt-cache policy <包>` 对照。

### 3b. 板卡部署差异（arm64，如 RK3576 / Jetson）

ROS 2 Humble 官方源完整支持 arm64，上述流程原样适用，仅三处差异：

1. **装机变体**：板端推荐 `ros-base`（RViz 放 PC 端调试）；确认厂商镜像 `sources.list` 含 `universe` 组件（`libnlopt-cxx-dev` 在其中）。
2. **精简依赖与构建**（板端跳过仿真与 MoveIt 包：`colcon build --packages-skip unistackbot_gazebo unistackbot_mujoco unistackbot_moveit_config mos_compat`）：
   ```bash
   sudo apt install libnlopt-cxx-dev libeigen3-dev liborocos-kdl-dev \
       ros-humble-rmw-cyclonedds-cpp ros-humble-ros2controlcli \
       ros-humble-xacro ros-humble-joint-state-broadcaster ros-humble-joint-trajectory-controller
   ```
3. **DDS 与实时调优**：
   - 不要照抄下方单机 `lo` 绑定版 `~/cyclonedds.xml`（否则 PC 端 RViz 看不到板卡）；板端不设 `CYCLONEDDS_URI` 用默认发现，或绑定板卡实际网卡；
   - 在 `/etc/security/limits.conf` 配置 `rtprio 99` 与 `memlock unlimited`（否则 `SCHED_FIFO` 降级、`mlockall` 告警）；
   - big.LITTLE 架构板卡请先查 `/sys/devices/system/cpu/cpu*/cpufreq/cpuinfo_max_freq` 实测定大核，再调整 `cpu_affinity`。

### 4. 可选组件

- **MoveIt 2**（`unistackbot_moveit_config`）：`sudo apt install ros-humble-moveit`
- **joint_state_publisher_gui**（纯模型拖动可视化）：`sudo apt install ros-humble-joint-state-publisher-gui`

### 5. DDS：切换 CycloneDDS（全链验证 RMW，勿与 Fast DDS 混跑）

```bash
# ① 写入 ~/.bashrc
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$HOME/cyclonedds.xml

# ② 开发机单机版 ~/cyclonedds.xml（绑定 lo + 单播 Peers 兜底）
cat > ~/cyclonedds.xml <<'EOF'
<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config"
            xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance"
            xsi:schemaLocation="https://cdds.io/config https://raw.githubusercontent.com/eclipse-cyclonedds/master/etc/cyclonedds.xsd">
  <Domain id="any">
    <General>
      <Interfaces>
        <NetworkInterface name="lo" />
      </Interfaces>
      <AllowMulticast>true</AllowMulticast>
      <MaxMessageSize>65500B</MaxMessageSize>
    </General>
    <Discovery>
      <Peers>
        <Peer address="127.0.0.1" />
      </Peers>
    </Discovery>
  </Domain>
</CycloneDDS>
EOF

# ③ 开启 lo 组播标志（重启后会重置，已并入 test/rt_tune_boot.sh）
sudo ip link set lo multicast on
```

## 5 分钟 Quickstart

适用于已装好 ROS 2 Humble、colcon、ros2_control 和项目依赖的 Ubuntu 22.04 开发机。以下从仓库根目录运行。首次下载依赖和编译的耗时取决于机器；MuJoCo 和 Gazebo 还需要各自的 ros2_control 插件。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-skip mos_compat
source install/setup.bash
ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=mock
```

在第二个终端进入同一目录并加载安装环境。下面的目标依次控制六个转动关节（rad）和夹爪（m）。

```bash
source install/setup.bash
ros2 run unistackbot_demo demo_host_client.py piper_controller stream \
  joint1=0.18 joint2=0.18 joint3=-0.18 joint4=0.14 joint5=0.13 joint6=0.14 gripper=0.04
ros2 run unistackbot_demo demo_host_client.py piper_controller state
ros2 run unistackbot_demo demo_host_client.py piper_controller stop
ros2 run unistackbot_demo demo_host_client.py piper_controller recover
```

保持 Piper mock 运行并等待关节静止，在第二个终端执行连续弧度往返。程序读取位置资源、单位与限位，米制夹爪保持起点。外部模式直推示例见[三种客户端用法](unistackbot_demo/README.md)。

```bash
ros2 run unistackbot_demo demo_joint_stream.py --controller piper_controller --cmd-type joint_servo --hz 50 --duration 4.0 --amplitude 0.15
```

停止第一个 launch，改用 `backend:=mujoco` 即可在物理仿真中复用上述命令。自动验收脚本各自启动和关闭测试实例；先退出手工启动的实例，再运行：

```bash
bash test/e2e/verify_host_sim2real.sh
bash test/e2e/verify_host_morphology_switch.sh
```

第一条验证双后端跟踪、制动及模拟失鲜恢复。第二条验证左右臂独立运动、双向热切、接口所有权与交接处的位置连续性。真机入口需要已标定的 RobotSystem 配方。见[后端切换指南](docs/guides/sim2real_backend_guide.md)。

### R1 Pro 轮式双臂

启动四个宿主，分别控制左臂、右臂、躯干和底盘。

```bash
ros2 launch unistackbot_bringup robot.launch.py robot:=r1_pro backend:=mock mode:=split
```

切换为 `mode:=single` 后，`whole_body_controller` 通过一个话题接收 21 个位置和 3 个轮速参考。
停止当前实例后，运行 `bash test/e2e/verify_r1_pro_multimorphology.sh`，检查 mock 混合急停、
双向热切、MCAP 自动录制、MuJoCo 闭环和 Gazebo 模型展开。

### 外部算法接入

在第一个终端启动外部宿主，在第二个终端运行闭环示例。示例读取实测位置，连续发送直通参考，跟踪到位后退出。

```bash
ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=mock algorithm_mode:=external state_publish_rate_hz:=200
# 第二个终端，先 source install/setup.bash
ros2 run unistackbot_demo demo_external_algorithm.py --controller piper_external_controller --target 0.15
```

| 接口 | 行为 |
|---|---|
| `/<controller>/state` | `observation_values` 与名称、有效位和时间戳按绑定行对齐，发布频率默认 50 Hz，最高 500 Hz |
| `/<controller>/command` | 外部适配器受理 `cmd_type=12` 及命名 `direct_refs`。断流默认 0.25 秒后保持最后位置参考，速度、力矩参考归零 |
| `/<controller>/submit_command` | 事务请求须携带身份、单调时间戳及有效期 |
| `/<controller>/emergency_stop` 服务 | `enable=true` 触发逐资源急停，保持驱动使能。手臂默认在下一控制周期锁定实测位 |
| `/robot/emergency_stop` 话题 | `true` 触发各订阅宿主急停，`false` 不解闩 |

锁存期间宿主拒收全部控制命令（原因码 13）。确认现场允许恢复后，逐宿主调用 `emergency_stop(enable=false)`，再调用 `recover`。只有恢复成功后才能发送新目标。详见[急停与恢复](docs/architecture/interfaces/external_ros_api.md#急停与恢复)。

`bash test/e2e/verify_unified_access.sh` 可复测外部断流、急停恢复和 Piper 内外宿主的双向热切。`bash test/e2e/verify_real_estop_loopback.sh` 使用本机 UDP 模拟板检查六轴使能位及停位。

## 包导航

colcon 共发现 21 个包。下表使用完整包名；硬件和仿真目录分别容纳多个包。

| 包 | 职责 |
|---|---|
| `unistackbot_common` | 零 ROS 的 C++17 实时基础设施，包括无锁队列、异步日志、实时统计、滤波和轨迹整形 |
| `unistackbot_interface` | ROS 消息、服务及共享数据类型 |
| `unistackbot_algorithm` | 算法契约 SDK、运动学接口 |
| `unistackbot_algorithm_solvers` | 关节位置插件和通用求解器 |
| `unistackbot_controller` | UnifiedController、零 ROS AlgorithmRuntime、末端反馈广播与插件准入 |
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
| `unistackbot_moveit_config` | MoveIt 2 与 JTC 历史试点参考配置 |
| `unistackbot_demo` | 单次命令、连续弧度流与外部闭环示例 |
| `unistackbot_tool` | MCAP 录制与数据分析工具 |
| `mos_compat` | 可选产品示范包，单向依赖框架；产品模型、厂商库由部署方提供 |

仓内四款机型（`piper`、`stationlite`、`arm7_test`、`r1_pro`）各自维护一份 `robots/<robot>/robot.yaml`。仓外产品可用 `ros2 launch unistackbot_bringup robot.launch.py config:=/path/to/robot.yaml` 加载自有模型与宿主配置。完整字段、QoS、错误码及可运行的配置示例见[对外 ROS 接口手册](docs/architecture/interfaces/external_ros_api.md)。

## 开发文档

- [外部开发者上手手册](docs/guides/getting_started.md) · [测试脚本索引](test/README.md)。退出控制实例后运行 `bash test/run_all.sh` 串行验收。

- 实现、测试并加载算法插件，见[算法插件实战指南](docs/guides/writing_control_algorithm_plugin.md)。
- 切换后端、注入失鲜、交接双臂及录制 MCAP，见[Sim-to-Real 指南](docs/guides/sim2real_backend_guide.md)。
- 独立使用实时组件，见[纯 CMake 组件库](unistackbot_common/README.md)。更多机型接入和硬件资料见[文档索引](docs/README.md)。

## 常见问题

- **臂不动 / `Controller already loaded`**：残留进程冲突，先单独执行 `ros2 run unistackbot_bringup chain_clean.sh` 清场后重启；同一时间只跑一套控制栈。
- **`Failed to find a free participant index`**：杀链后立即起链所致——清进程等待租约释放再起，并确认 `lo` 已开启 `MULTICAST`（`sudo ip link set lo multicast on`，或运行 `sudo bash test/bench/rt_tune_boot.sh`）。

## 许可证

见 [LICENSE](LICENSE)。
