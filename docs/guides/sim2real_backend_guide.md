# Sim-to-Real 后端切换与验证

仓内提供 `piper`、`stationlite`、`arm7_test` 和 `r1_pro`，四款机型均支持 `mock` 与 `mujoco`。通过 `robot:=<机型>` 选择清单。仓外使用 `config:=/path/to/robot.yaml`，在 description 指定模型，在 modes 指定每组待激活和待命的宿主。见[配置规范与接口手册](../architecture/interfaces/external_ros_api.md)。

从仓库根目录构建并加载环境，见[Quickstart](../../README.md)。每次启动一套 controller manager。替换 `backend` 时，先退出上一实例。

| backend | 硬件层 | 宿主如何取得反馈健康度 |
|---|---|---|
| mock | SimControlHardware | strict，逐资源读取 feedback_valid、feedback_stamp |
| mujoco | MuJoCo 动力学插件 | derived_from_host_clock，根据观测是否有限和宿主单调时钟派生 |
| gz | Gazebo Sim 插件 | derived_from_host_clock |
| real | RobotSystem | strict，读取真实反馈的有效位和源时间 |

```bash
ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=mock
# 退出上一实例后切换
ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=mujoco
```

Gazebo 使用同一入口和 `backend:=gz`。对已完成硬件标定的机器人使用 `backend:=real real_description:=/absolute/path/to/robot_real.urdf.xacro`。该描述须选择 RobotSystem 并提供实际的总线、端点、节点映射和运动权限；宿主绑定的关节名与命令通道须与硬件导出一致。总线工厂键为 `serial`、`canfd`、`udp`。上层话题、服务和目标单位由同一份宿主配置决定。

## 七轴测试臂

运行 `ros2 launch unistackbot_bringup robot.launch.py robot:=arm7_test backend:=mujoco`。模型保留七轴安装位姿、转轴和关节限位，使用简化几何、理想重力补偿和位置伺服。适合验证接口与闭环跟踪，不能用于标定负载、接触或真实制动距离。

退出已有控制实例后，运行 `bash test/e2e/verify_arm7_mujoco.sh`。脚本核对硬件插件和七轴位置接口归属，检查运动中急停、激活及解除后锁存期间的保持与拒控，再验证恢复跟踪。

## 在 mock 中复现延迟与失鲜

在机型 Xacro 中，选择 SimControlHardware 的 `<hardware>` 内可设置以下参数，重新生成描述并重启实例后生效：

```xml
<param name="cmd_delay_cycles">2</param>
<param name="state_delay_cycles">1</param>
```

数值是控制周期数，默认均为 0。示例会使发出的目标延后两拍，观测再延后一拍。单轴使用 `<param name="motion">false</param>` 时保持激活锚点并继续提供反馈。

在 Piper mock 已接收运动目标后，在第二个终端执行：

```bash
ros2 service call /sim_control/set_feedback_valid unistackbot_sim_control/srv/SetFeedbackValid \
  "{joint_names: [joint1], valid: [false]}"
ros2 run unistackbot_demo demo_host_client.py piper_controller state
ros2 service call /sim_control/set_feedback_valid unistackbot_sim_control/srv/SetFeedbackValid \
  "{joint_names: [joint1], valid: [true]}"
ros2 run unistackbot_demo demo_host_client.py piper_controller recover
```

检查 `observation_valid`、`observation_stamps_ns` 和 `protection_latched`。失鲜期间时间戳冻结，普通目标会被拒绝。反馈恢复且制动完成后执行 recover，再发新目标。完整断言见 [Piper 双后端测试](../../test/e2e/verify_host_sim2real.sh)。

## 双臂交接

```bash
ros2 launch unistackbot_bringup robot.launch.py robot:=stationlite backend:=mock mode:=split
```

在第二个终端依次执行。每次 switch 同时指定释放方和接管方：

```bash
ros2 control switch_controllers --strict --deactivate left_arm_controller right_arm_controller --activate dual_arm_controller
ros2 control list_controllers --claimed-interfaces
ros2 control switch_controllers --strict --deactivate dual_arm_controller --activate left_arm_controller right_arm_controller
```

合一时 dual_arm_controller 独占 12 个位置接口，分开时每个宿主各占 6 个。自动验收还测量切换前后实际关节位置的变化。见[双向切换测试](../../test/e2e/verify_host_morphology_switch.sh)。

## R1 Pro 轮式双臂

以下示例每次只启动一个实例。第一条将双臂和躯干交给三个关节位置算法，底盘接收外部参考。
第二条将 24 个命令接口交给全身宿主。第三条选择 Gazebo，需安装相应的仿真插件。

```bash
ros2 launch unistackbot_bringup robot.launch.py robot:=r1_pro backend:=mock mode:=split
ros2 launch unistackbot_bringup robot.launch.py robot:=r1_pro backend:=mujoco mode:=single
ros2 launch unistackbot_bringup robot.launch.py robot:=r1_pro backend:=gz mode:=split
```

在第一种配置下，先将轮速设为零并确认整机静止，再用第二个终端执行双向切换。
如果广播急停曾覆盖待命宿主，接管后仍须对它执行两步恢复。

```bash
ros2 control switch_controllers --strict --deactivate left_arm_controller right_arm_controller torso_controller chassis_controller --activate whole_body_controller
ros2 control list_controllers --claimed-interfaces
ros2 control switch_controllers --strict --deactivate whole_body_controller --activate left_arm_controller right_arm_controller torso_controller chassis_controller
```

[端到端测试](../../test/e2e/verify_r1_pro_multimorphology.sh)验证 mock 和 MuJoCo 的实测关节状态。
MuJoCo 使用浮动基座、轮地接触和上身理想重力补偿。Gazebo 验收范围为模型展开和插件声明。
当前清单只提供仿真描述。

## 录制和比较

```bash
ros2 run unistackbot_tool record_verify.sh reach --robot piper --chain mock --duration 20 --out /tmp/runs
```

在录制窗口内发出同一组目标；换 MuJoCo 后重复，标签改为 `--chain mujoco`。用 `ros2 bag info <记录目录>/verify` 核对 command/state 计数，按关节名对齐目标、实际位置、停止与恢复时刻，并核对父目录 sidecar 的 hosts、bus_hz 和 sim_time。仿真时间与墙钟分别计算持续时间。要记录热切全过程，可追加 `--controller left_arm_controller --controller right_arm_controller --controller dual_arm_controller`。见[录制说明](../../unistackbot_tool/README.md)。

## 为 real 后端配置多通道关节

在 `ros2_control` 中为每个关节声明所需命令通道。例如，下列关节同时接收位置、速度和力矩参考：

```xml
<joint name="axis">
  <command_interface name="position"/>
  <command_interface name="velocity"/>
  <command_interface name="effort"/>
  <state_interface name="position"/>
  <state_interface name="velocity"/>
  <state_interface name="effort"/>
  <state_interface name="feedback_valid"/>
  <state_interface name="feedback_stamp"/>
  <param name="kp">12</param>
  <param name="kd">0.5</param>
  <param name="disabled_policy">hold_position</param>
</joint>
```

将关节加入 `topology_file` 的相应组，并在 `motion_profile_file` 的 `motion_allow.groups` 中授权。只有显式设置段参数 `allow_legacy_motion_params=true` 且未指定 profile 时，才按各关节的 `motion=true` 授权。未知组、允许集内未声明的关节、重复或未知命令通道会在主站启动前被拒绝。只读轴不声明命令通道。

| 命令通道 | 首次有效反馈 | 未声明该通道时的写入值 |
| --- | --- | --- |
| position | 实测位置 | 最近有效位置，无锚点时为 0 |
| velocity | 0 | 关节参数 `max_velocity`，默认 0 |
| effort | 0 | 0 |

有权限的关节按 URDF 顺序导出通道。增益 `kp`、`kd` 默认均为 0。通道值进入通用 NodeCommand 后，由具体总线协议决定线上编码，部署前应核对目标设备支持的模式和单位。

禁动节点不导出命令。策略 `stop` 发送零载荷停止命令，`hold_position` 在首帧有效反馈前停止，之后保持最近有效位置并将速度和力矩置零。默认装配器使用 `stop`。UDP 装配器对 arm_head 默认采用 `hold_position`，其余节点默认停止。关节可用 `disabled_policy` 显式覆盖。详见[总线装配](../../unistackbot_hardware/bus/README.md)和[UDP 库存](../../unistackbot_hardware/udp_board_master/README.md)。

## 接入非关节传感器

在已有的 `ros2_control` 系统内，与关节并列声明传感器。例如 IMU 的两个角速度分量可以这样填写。

```xml
<sensor name="imu_chassis">
  <state_interface name="angular_velocity.x"/>
  <state_interface name="angular_velocity.z"/>
</sensor>
```

在宿主的 `observation_bindings` 中，将以下分量追加到已有观测行，保持四个数组等长。已有行若原先省略 `interface`，先按其 `kind` 补齐。

```yaml
observation_bindings:
  resource: [imu_chassis, imu_chassis]
  kind: [velocity, velocity]
  unit: [rad_per_s, rad_per_s]
  interface: [angular_velocity.x, angular_velocity.z]
```

`RobotSystem` 自动导出每个传感器的 `feedback_valid` 和 `feedback_stamp`，可直接使用 `health_source_mode: strict`。主站从 `MasterConfig.sensors` 读取顺序与参数，在 `take_sensors()` 中就地填充预分配的快照。没有更新时返回 false，检测到失鲜时必须发布 valid=false 的新帧。默认实现不产生数据，接入实物仍需相应主站实现采集。

## 用本机 UDP 环回检查 real 后端

加载全量或纯框架构建的 install/setup.bash 后，在仓库根目录运行：

```bash
bash test/e2e/verify_real_estop_loopback.sh
```

脚本编译并启动[六轴 V2 模拟板](../../test/fixtures/real_udp_loopback/board.cpp)，将[参考配置](../../test/fixtures/real_udp_loopback/robot.yaml)和 URDF 复制到临时目录，替换为本机动态端口，再执行 `ros2 launch unistackbot_bringup robot.launch.py config:=<临时目录>/robot.yaml backend:=real`。请使用脚本启动完整链路，单独启动宿主不会产生板端反馈。

检查输出中的 RobotSystem 激活状态、六轴反馈和服务、广播两轮急停结果。`Wire capture` 指向解码记录，首行是板端端口，后续每行依次为单调时间戳（ns）和六组 enable、tar_pos、cur_pos。脚本检查使能持续为 1、停点不漂移、锁存拒收、两步恢复及新目标跟踪，退出时关闭宿主和模拟板。该测试覆盖本机通信和控制逻辑，未验证实体制动距离、负载保持能力或硬件安全回路。
