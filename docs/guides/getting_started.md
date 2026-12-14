# 从第一次仿真到接入机器人

第一次使用，先在 mock 里让一个关节到位，再替换配置、算法或后端。每次只换一项，便于用同一条命令定位差异。已安装依赖的开发机可先完成前两节。

## 1. 看懂命令去向并构建

| 层 | 你提供什么 | 框架负责什么 |
|---|---|---|
| 外部控制 | Python、PyTorch、VLA 或 RL 进程发 ROS 消息 | UnifiedController 解析资源，外部适配器限制参考并监测断流 |
| 内部控制 | C++ ControlAlgorithm 插件，ABI v5 | 零 ROS AlgorithmRuntime 在工作线程或控制线程调用插件 |
| 宿主 | 通道、观测与保护配置 | UnifiedController 认领 ros2_control 接口，发布状态、处理停止与恢复 |
| 后端 | 模型及硬件描述 | mock 用 SimControlHardware，MuJoCo 和 Gazebo 用物理后端，真机用 RobotSystem |

按[根目录环境安装](../../README.md)准备 Ubuntu 22.04、ROS 2 Humble 和依赖。ARM64 板端与 CycloneDDS 配置也在该页。以下从仓库根目录运行。选一种构建方式，每个新终端加载对应的 setup.bash。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-skip mos_compat
source install/setup.bash
```

需要产品示范包时，在新终端使用独立目录构建全部 21 包。上面的 20 包已包含本指南的全部示例。

```bash
source /opt/ros/humble/setup.bash
colcon build --build-base /tmp/usb-all/build --install-base /tmp/usb-all/install
source /tmp/usb-all/install/setup.bash
```

只验证零 ROS 组件时，下面的命令安装 common 并独立编译运行时静态库。应用还需链接自己的插件和依赖。完整离线链接示例见[运行时测试](../../unistackbot_controller/unified_controller/test/run_slot_runtime_test.sh)。

```bash
out=$(mktemp -d)
cmake -S unistackbot_common -B "$out/build" -DCMAKE_INSTALL_PREFIX="$out/prefix"
cmake --build "$out/build" -j2
cmake --install "$out/build"
g++ -std=c++17 -pthread -I. -Iunistackbot_controller -Iunistackbot_common \
  -c unistackbot_controller/runtime/runtime_context.cpp -o "$out/runtime_context.o"
ar rcs "$out/libunistackbot_algorithm_runtime.a" "$out/runtime_context.o"
```

## 2. 从 Piper 开始

终端 A 启动模拟，终端 B 发命令。两个终端使用相同的 ROS 域与安装环境。所有示例只用于隔离的仿真环境。

```bash
ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=mock
```

```bash
ros2 control list_controllers --claimed-interfaces
ros2 run unistackbot_demo demo_host_client.py piper_controller stream joint1=0.18 joint2=0.18 joint3=-0.18 joint4=0.14 joint5=0.13 joint6=0.14 gripper=0.04
ros2 run unistackbot_demo demo_host_client.py piper_controller state
ros2 topic echo /joint_states --once
```

想直接观察往返运动，等上一次目标到位后在 B 中运行下列命令。示例从实测位置锚定，自动排除米制夹爪，也可追加 `--joints joint1,joint4`。joint_servo 通过 Ruckig 平滑完整目标向量。

```bash
ros2 run unistackbot_demo demo_joint_stream.py --controller piper_controller --cmd-type joint_servo --hz 50 --duration 4.0 --amplitude 0.15
```

确认 piper_controller 为 active，关节按名称读数。六个关节用弧度，夹爪用米。目标被接收和实测到位要分别核对。停止终端 A 后再切换实例。以下命令每次只选一行，物理仿真须先装对应插件。

```bash
ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=mujoco
ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=gz
ros2 launch unistackbot_bringup robot.launch.py robot:=arm7_test backend:=mock
ros2 launch unistackbot_bringup robot.launch.py robot:=arm7_test backend:=mujoco
ros2 launch unistackbot_bringup robot.launch.py robot:=stationlite backend:=mock mode:=split
ros2 launch unistackbot_bringup robot.launch.py robot:=r1_pro backend:=mock mode:=split
```

arm7_test 的七个位置接口归 arm7_test_controller。StationLite 分开时左右各 6 轴。R1 Pro 的双臂、躯干、底盘共 24 轴，转向使用位置，驱动轮使用速度。两款多宿主机型都可用 `mode:=single` 直接合一启动。运行中先停止发送目标，在终端 B 只执行对应机型的命令，以同一个严格切换请求交接资源。

```bash
# StationLite
ros2 control switch_controllers --strict --deactivate left_arm_controller right_arm_controller --activate dual_arm_controller
ros2 control list_controllers --claimed-interfaces
ros2 control switch_controllers --strict --deactivate dual_arm_controller --activate left_arm_controller right_arm_controller
```

```bash
# R1 Pro
ros2 control switch_controllers --strict --deactivate left_arm_controller right_arm_controller torso_controller chassis_controller --activate whole_body_controller
ros2 control list_controllers --claimed-interfaces
ros2 control switch_controllers --strict --deactivate whole_body_controller --activate left_arm_controller right_arm_controller torso_controller chassis_controller
```

退出启动实例后执行 `bash test/run_all.sh`。成功时汇总为 10 PASS / 0 FAIL。可用 `bash test/run_all.sh --only arm7` 单独验证七轴。详见[测试索引](../../test/README.md)。

## 3. 在仓库外启动自己的配置

先复用 Piper 几何与关节映射，给配置改名，确认外部加载路径。示例会生成独立目录，内含 robot.yaml、controllers.yaml、algorithms/*.yaml 和 urdf/robot.xacro。模型宏和网格仍由已安装的 description 包提供。

```bash
cfg=$(mktemp -d /tmp/my_robot.XXXXXXXX)
base=$(ros2 pkg prefix --share unistackbot_bringup)/config/robots/piper
model=$(ros2 pkg prefix --share unistackbot_description)/arms/piper/urdf
mkdir "$cfg/algorithms" "$cfg/urdf"
cp "$base"/*_algorithm.yaml "$cfg/algorithms/"
cp "$model/piper.urdf.xacro" "$cfg/urdf/robot.xacro"
sed 's|private_config_path: |private_config_path: algorithms/|' "$base/controllers.yaml" > "$cfg/controllers.yaml"
sed -e 's/^robot: piper$/robot: my_robot/' -e 's|^  sim: .*|  sim: urdf/robot.xacro|' "$base/robot.yaml" > "$cfg/robot.yaml"
cat >>"$cfg/robot.yaml" <<'YAML'
  supervisor: true
  flight_recorder:
    enabled: true
    capacity: 4096
    post_trigger_frames: 250
    output_dir: /tmp/my_robot_flights
YAML
echo "$cfg/robot.yaml"
ros2 launch unistackbot_bringup robot.launch.py config:="$cfg/robot.yaml" backend:=mock
```

保留打印出的绝对路径，换终端时可直接传给 `config:=`。此时宿主仍叫 piper_controller。下一步按[机器人导入流程](robot_import_sop.md)换模型，再按[宿主配置指南](controller_config_guide.md)替换资源和限位。命令行显式参数优先于 robot.yaml，缺省项使用控制器配置或框架默认值。活动宿主的命令接口不能重叠，待命宿主可预先配置同一批接口供热切。

## 4. 选择算法接入方式

### 独立进程与模型推理

停止上一实例，在 A 中启动外部模式，在 B 中运行示例。

```bash
ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=mock algorithm_mode:=external state_publish_rate_hz:=200
```
```bash
ros2 run unistackbot_demo demo_external_algorithm.py --controller piper_external_controller --resource joint1 --target 0.15
```

保持外部模式，等上一示例退出后可改用连续直推参考。direct_ref 绕过 Ruckig，保留外部适配器的幅值与单拍限幅。两种流的输出与判据见[示例手册](../../unistackbot_demo/README.md)。

```bash
ros2 run unistackbot_demo demo_joint_stream.py --controller piper_external_controller --cmd-type direct_ref --hz 100 --duration 4.0 --amplitude 0.12
```

从 `/<controller>/state` 读取 observation_values、有效位和时间戳，向 `/<controller>/command` 发送 Command。direct_refs 按资源名和通道传位置、速度、力矩及前馈。流式 TTL 缺省为 500 ms，限制单条命令的有效期。外部适配器另用 cmd_timeout_s 监视断流，默认 0.25 s 后保持最后位置参考，速度与力矩归零。核对[消息字段与准入码](../architecture/interfaces/external_ros_api.md)。

### 同进程 C++ 插件

按 [ABI v5 头文件](../../unistackbot_algorithm/control/algorithm.hpp)实现 configure、activate、submit、step、deactivate 五个纯虚方法。基类还提供默认虚析构。默认 async_worker 隔离计算耗时。只有已证明实时安全且要求同拍输出的插件才选 inline_rt。其默认预算为 0.5 × dt_s，同周期活跃内联宿主总预算不得超过控制周期的一半。

```bash
ros2 run unistackbot_controller qualify_algorithm_plugin \
  --plugin joint_position_adapter --config unistackbot_bringup/config/robots/piper/controllers.yaml \
  --host piper_controller --cycles 5000 --budget-us 1000 --check-rt-safe
```

三关依次检查契约与异常输入、生命周期与失鲜、实时分配和双时钟耗时。要求 heap_calls=0 且最大墙钟耗时小于预算的一半。计数只覆盖测量线程的 C++ new，直接 malloc 和其他线程需另查。准入应在目标机重复。见[插件开发指南](writing_control_algorithm_plugin.md)。

## 5. 从模拟验证到机台排障

先在开发机验证[本机 UDP 环回](../../test/e2e/verify_real_estop_loopback.sh)。内置机型未提供现场总线装配。切换 real 前须单独提供 description.real、RobotSystem 设备映射、传感器与标定数据，按[后端指南](sim2real_backend_guide.md)逐项核对。模拟通过不能替代现场安全验收。

### 机台体检

```bash
ros2 run unistackbot_tool rt_machine_check.py --preflight --cpus 0,1,2
```

按实际允许的 CPU 列表调整参数。将控制线程放到规划的 isolcpus 核，给系统任务、IRQ 和后台写盘保留其他核。运行 [rt_tune_boot.sh](../../test/bench/rt_tune_boot.sh) 前检查脚本和[调优指南](linux_rt_guide.md)。关闭 sched_rt_runtime_us 节流需要显式选择 --disable-rt-throttle，失控的实时线程可能饿死普通任务。--restore-rt-throttle 写回固定值 950000，请预先记录站点原值。

### 验证保护和诊断

重新启动第 3 节的 mock 配置。它已启用 supervisor 和双环记录。也可用 `use_supervisor:=true` 覆盖启动配置。用另一终端观察 `ros2 topic echo /supervisor/alerts`，分别检查 HOST 宿主、DEVICE 关节反馈和 BUS 总线告警。总线状态需后端提供。

```bash
ros2 run unistackbot_demo demo_host_client.py piper_controller estop
ros2 run unistackbot_demo demo_host_client.py piper_controller state
```

宿主急停保持驱动使能，按资源执行 hold_position、zero_velocity、zero_effort 或 delegate_to_algorithm。R1 Pro 同时锁定位置、归零驱动轮速度。锁存期间拒绝新目标，原因码 13。广播 false 不解闩。确认反馈有效、停位完成且允许恢复后，逐宿主执行两步操作。

```bash
ros2 service call /piper_controller/emergency_stop unistackbot_interface/srv/EmergencyStop '{enable: false}'
ros2 run unistackbot_demo demo_host_client.py piper_controller recover
```

第一步只撤除激活态。第二步确认 accepted=true、锁存解除后才能重新发目标。此软件保护不能替代独立硬件安全回路。

黑匣子按实际控制频率采样，1 kHz 时每帧 1 ms，第 3 节的 Piper 为 500 Hz。急停或保护锁存会自动抓窗。也可手动冻结并读取最新文件。

```bash
ros2 service call /piper_controller/dump_flight_recorder std_srvs/srv/Trigger '{}'
file=$(ls -t /tmp/my_robot_flights/*.mcap | head -1)
ros2 run unistackbot_tool inspect_flight_mcap.py "$file" --assert-monotonic
```

多宿主同时写盘时以服务返回的 path 为准。用 Foxglove 查看 MCAP，PlotJuggler 需匹配 MCAP 及消息编码的加载插件。若工具不能解码自定义记录，先用仓内解析器核对帧，另用 record_verify.sh 录制 ROS 话题作对照。

| 症状 | 先检查 |
|---|---|
| 找不到包或宿主 | 两个终端的 setup.bash、ROS_DOMAIN_ID、当前 active 名称 |
| 命令被拒 | protection_reason、反馈有效位、TTL、接口归属 |
| 启动报预算超限 | 汇总当前 active 中所有 inline_rt 预算，核对 dt_s 和控制频率 |
| 控制器重复加载 | 先 Ctrl+C 退出旧实例。仅在独占开发机确认允许停止相关进程后，单独运行 `ros2 run unistackbot_bringup chain_clean.sh`。它会终止其他终端的相关进程和 ROS daemon |
