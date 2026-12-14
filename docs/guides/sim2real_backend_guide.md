# Sim-to-Real 后端切换与验证

仓内通过 `robot:=<机型>` 选择清单。仓外使用 `config:=/path/to/robot.yaml`，在 description 指定模型，在 modes 指定每组待激活和待命的宿主。见[配置规范与接口手册](../architecture/interfaces/external_ros_api.md)。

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
ros2 run unistackbot_demo demo_host_client.py piper_host state
ros2 service call /sim_control/set_feedback_valid unistackbot_sim_control/srv/SetFeedbackValid \
  "{joint_names: [joint1], valid: [true]}"
ros2 run unistackbot_demo demo_host_client.py piper_host recover
```

检查 `observation_valid`、`observation_stamps_ns` 和 `protection_latched`。失鲜期间时间戳冻结，普通目标会被拒绝。反馈恢复且制动完成后执行 recover，再发新目标。完整断言见 [Piper 双后端测试](../../test/verify_host_sim2real.sh)。

## 双臂交接

```bash
ros2 launch unistackbot_bringup robot.launch.py robot:=stationlite backend:=mock mode:=split
```

在第二个终端依次执行。每次 switch 同时指定释放方和接管方：

```bash
ros2 control switch_controllers --strict --deactivate left_arm_host right_arm_host --activate dual_arm_host
ros2 control list_controllers --claimed-interfaces
ros2 control switch_controllers --strict --deactivate dual_arm_host --activate left_arm_host right_arm_host
```

合一时 dual_arm_host 独占 12 个位置接口，分开时每个宿主各占 6 个。自动验收还测量切换前后实际关节位置的变化。见[双向切换测试](../../test/verify_host_morphology_switch.sh)。

## 录制和比较

```bash
ros2 run unistackbot_tool record_verify.sh reach --robot piper --chain mock --duration 20 --out /tmp/runs
```

在录制窗口内发出同一组目标；换 MuJoCo 后重复，标签改为 `--chain mujoco`。用 `ros2 bag info <记录目录>/verify` 核对 command/state 计数，按关节名对齐目标、实际位置、停止与恢复时刻，并核对父目录 sidecar 的 hosts、bus_hz 和 sim_time。仿真时间与墙钟分别计算持续时间。要记录热切全过程，可追加 `--host left_arm_host --host right_arm_host --host dual_arm_host`。见[录制说明](../../unistackbot_tool/README.md)。

## 用本机 UDP 环回检查 real 后端

加载全量或纯框架构建的 install/setup.bash 后，在仓库根目录运行：

```bash
bash test/verify_real_estop_loopback.sh
```

脚本编译并启动[六轴 V2 模拟板](../../test/fixtures/real_udp_loopback/board.cpp)，将[参考配置](../../test/fixtures/real_udp_loopback/robot.yaml)和 URDF 复制到临时目录，替换为本机动态端口，再执行 `ros2 launch unistackbot_bringup robot.launch.py config:=<临时目录>/robot.yaml backend:=real`。请使用脚本启动完整链路，单独启动宿主不会产生板端反馈。

检查输出中的 RobotSystem 激活状态、六轴反馈和服务、广播两轮急停结果。`Wire capture` 指向解码记录，首行是板端端口，后续每行依次为单调时间戳（ns）和六组 enable、tar_pos、cur_pos。脚本检查使能持续为 1、停点不漂移、锁存拒收、两步恢复及新目标跟踪，退出时关闭宿主和模拟板。该测试覆盖本机通信和控制逻辑，未验证实体制动距离、负载保持能力或硬件安全回路。
