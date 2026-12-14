# Codex 任务单（P13）：`RobotSystem` 非关节传感器导出、`arm7_test` MuJoCo 闭环与硬件层零告警收口

> **目标仓库**：`/home/work/project/git_project/UniStackBot_ws/src/UniStackBot`  
> **目标分支**：`unistackbot_22.04`（仅在当前分支本地提交；**严禁 `git push`**，**严禁修改 `dev`/`main`**）  
> **核心目标**：
> 1. 补齐 `RobotSystem` 对标准 `ros2_control` `<sensor>`（IMU、六维力等非关节传感器）的状态接口导出与可选总线传感器馈送接口，打通“真机非关节传感器 → `RobotSystem` → `AlgorithmHost`（ABI v5 `interface_name`）”全链路；
> 2. 补齐 `arm7_test` MuJoCo 模型（`arm7_test.xml`）及 `arm7_test_ros2_control.xacro` 的 `mujoco` 分支，使全部 4 款仓内机型（`piper`、`stationlite`、`arm7_test`、`r1_pro`）均实现 `mock` + `mujoco` 双闭环；
> 3. 清零硬件主站层的 `[[nodiscard]]` 编译告警与过时 `DynamicSpLatest` 残留引用/注释，统一对齐 `SpscExchangeBuffer`。

---

## 0. 执行红线（必读）

1. **零向后破坏红线**：
   - URDF 未声明 `<sensor>` 时，`RobotSystem::export_state_interfaces()` 的接口数量与顺序必须与既有测试（`35`、`26*5`、`+1 export_bus_state`）100% 一致；
   - `MasterBase` 新增的传感器读取方法必须提供默认空实现（返回 `false`），确保既有 `UdpMaster` / `SerialMaster` / `CanfdMaster` 与全部测试桩零破坏；
2. **既有架构红线不变**：
   - 硬件层（`bus`、`protocol`、`statemachine`、`udp_board_master`、`serial_master`、`canfd_master`）与 `unistackbot_common`、`unistackbot_algorithm/control/`、`unistackbot_algorithm_runtime` 保持 **100% 零 ROS 依赖**；
   - 实时线程交换原语统一复用 `unistackbot_common`（禁止业务包私造无锁缓冲/队列）；
   - `RobotSystem` 零 UDP 私有符号、`robot.launch.py` 零机型硬编码、零跨包 `../`、保留 `README.md` 环境搭建/ARM64/CycloneDDS 章节。

---

## 1. 阶段一：`RobotSystem` 非关节 `<sensor>` 导出与总线传感器馈送

### 1.1 `MasterBase` 扩展协议中立的非关节传感器读口（`unistackbot_hardware/bus`）
1. 在 `unistackbot_hardware/bus/include/unistackbot_bus/master_base.hpp` 新增轻量结构：
   ```cpp
   struct RawSensorSpec
   {
     std::string name;
     std::vector<std::string> state_interfaces;
     std::unordered_map<std::string, std::string> params;
   };

   struct SensorSnapshot
   {
     std::vector<double> values;  // 按声明顺序对应传感器各 state_interface 标量值
     bool valid = false;
     std::uint64_t stamp_ns = 0;
   };
   ```
   - 在 `RawBusSpec` 与 `MasterConfig` 中增加 `std::vector<RawSensorSpec> sensors;`（`defaultConfigureBus` 原样透传）；
   - 在 `MasterBase` 增加可选虚方法（默认返回 `false`，不破坏任何现有子类）：
     ```cpp
     [[nodiscard]] virtual bool take_sensors(std::vector<SensorSnapshot> & out)
     {
       (void)out;
       return false;
     }
     ```

### 1.2 `RobotSystem` 解析并导出 URDF `<sensor>` 状态接口（`unistackbot_robot_system`）
修改 `unistackbot_robot_system/{include/unistackbot_robot_system/robot_system.hpp,src/robot_system.cpp}`：
1. `on_init()`：
   - 遍历 `info_.sensors`：
     - 校验传感器名非空且不与关节名或其他传感器重名；
     - 过滤显式重复声明的 `feedback_valid` / `feedback_stamp`，提取该传感器的业务状态接口列表（如 `orientation.x/y/z/w`、`angular_velocity.x/y/z`、`force.x/y/z`），要求非空且接口名无重复；
     - 填入 `raw.sensors` 传给总线装配器；
     - 预分配 `sensor_values_`（按传感器逐接口存储）、`sensor_valid_`、`sensor_stamp_` 与 `sensor_snap_`（长度等于传感器数，每个 `sensor_snap_[k].values` 在 `on_init()` 一次性 `assign(iface_count, 0.0)` 定容，**`read()` 期间零堆分配**！）。
2. `export_state_interfaces()`：
   - 保持关节状态接口与可选 `<bus>/bus_state` 顺序不变；
   - 追加每个传感器声明的业务状态接口 `StateInterface(sensor.name, iface_name, &sensor_values_[k][m])`，并自动追加伴生健康接口 `StateInterface(sensor.name, "feedback_valid", &sensor_valid_[k])` 与 `StateInterface(sensor.name, "feedback_stamp", &sensor_stamp_[k])`（与 `AlgorithmHost` `health_source_mode: strict` 100% 对齐！）。
3. `on_configure()`：清零 `sensor_values_`、`sensor_valid_`、`sensor_stamp_`。
4. `read()`：
   - 调用 `master_->take_sensors(sensor_snap_)`；
   - 若返回 `true`：逐传感器更新——当 `valid == false` 时仅置 `sensor_valid_[k] = 0.0`（保留旧数值不冒充当前观测，与关节新鲜度契约一致）；当 `valid == true` 时置 `sensor_valid_[k] = 1.0`、`sensor_stamp_[k] = stamp_ns * 1e-9` 并拷贝各接口标量值至 `sensor_values_[k]`。

### 1.3 单测补强（`unistackbot_robot_system/test/test_robot_system_multichannel.cpp`）
- 扩展 `CaptureMaster` 支持可编程喂入 `SensorSnapshot`；
- 新增传感器端到端单测用例：
  - URDF 同时声明关节与 `<sensor name="imu_chassis">`（含 `angular_velocity.x/y/z`、`linear_acceleration.z`）+ `<sensor name="ft_wrist">`（含 `force.z`）；
  - 断言 `export_state_interfaces()` 精确导出全部业务接口 + `feedback_valid` + `feedback_stamp`；
  - 断言 `read()` 正常刷新数值/有效位/单调时间戳，失鲜时 `feedback_valid=0` 且历史数值保留不覆写；
  - 断言传感器与关节重名或重复接口名在 `on_init()` 明确拒启；
  - 保持既有无 `<sensor>` 的 `35` 与 `26*5` 接口数断言 100% 通过。

---

## 2. 阶段二：补齐 `arm7_test` MuJoCo 模型与闭环验收

### 2.1 新增 `unistackbot_description/arms/arm7_test/mujoco/arm7_test.xml`
1. 精确读取 `arm7_test_macro.xacro` 与 `arm7_test_ros2_control.xacro` 中的 7 个关节名（`joint1..joint7`）、父子连杆相对位姿、转轴方向及 7 轴精确限位（`min`/`max`）；
2. 构建稳定可运行的 MuJoCo XML（`arm7_test/mujoco/arm7_test.xml`）：
   - 7 个铰链关节严格匹配 `arm7_test_ros2_control.xacro` 限位；
   - 7 个 `<position>` 执行器（合理 `kp`、`dampratio="1.0"` 与 `ctrlrange`，配合理想重力补偿或合理阻尼保证静止不塌陷、运动响应干净无极限环抖振）；
   - 参考 `piper/mujoco/piper.xml` 与 `stationlite/mujoco/` 结构，避免缺失不存在的外部网格路径（可用精简几何或直接引用已安装的 `arm7_test/meshes/`）。
3. 更新 `unistackbot_description/arms/arm7_test/urdf/arm7_test_ros2_control.xacro`：
   - 补齐 `${use_gazebo == 'mujoco'}` 分支，指向 `$(find unistackbot_description)/arms/arm7_test/mujoco/arm7_test.xml`（含 `sim_speed_factor=1.0` 与 `headless` 小写归一化）；
   - 核查 `unistackbot_description/CMakeLists.txt` 确认 `arms/arm7_test/mujoco` 自动随 `arms` 目录安装。
4. 更新 `unistackbot_bringup/test/test_robot_config.py`：
   - 在 `test_arm7_limits_match_both_models` 中同步增加与 `arm7_test/mujoco/arm7_test.xml` 7 轴 `range`/`ctrlrange` 的逐轴限位对账！

### 2.2 `arm7_test` MuJoCo 端到端闭环验证
- 新增或扩展端到端验收（如 `test/verify_arm7_mujoco.sh`）：
  - 通过唯一入口 `ros2 launch unistackbot_bringup robot.launch.py robot:=arm7_test backend:=mujoco` 启动；
  - 确认实际加载 `mujoco_ros2_control/MujocoSystemInterface` 且 `arm7_test_host` 认领 7 个位置接口；
  - 发送 7 轴非零目标跟踪到位；
  - 运动途中触发急停（确认锁位不漂移、拒收新控原因码 13），两步恢复后重新跟踪到位。

---

## 3. 阶段三：硬件层编译零告警与 `DynamicSpLatest` 遗留清理

1. 修复三主站 `[[nodiscard]]` 返回值忽略告警：
   - `unistackbot_hardware/serial_master/src/serial_master.cpp`（line 512 附近）
   - `unistackbot_hardware/udp_board_master/src/udp_master.cpp`（line 488 附近）
   - `unistackbot_hardware/canfd_master/src/canfd_master.cpp`（line 664 附近）
   - 以及 `canfd_master/test/fake_motor.hpp` 中 `::write` 忽略返回值告警（如有其他硬件包编译警告顺手核查清理，确保 6 个硬件子包构建零警告）。
2. 清理硬件包中已过时的 `DynamicSpLatest` 残留引用与注释：
   - 移除 `canfd_master/src/canfd_master.cpp` 中未使用的 `using unistackbot_common::DynamicSpLatest;`；
   - 更新 `bus/`、`serial_master/`、`canfd_master/`、`udp_board_master/` 源码注释与 README 中仍把交换通道称为 `DynamicSpLatest` 的过时描述，统一改为真实使用的 `SpscExchangeBuffer`。

---

## 4. 阶段四：文档同步、本地分批提交与全维度验收（严禁 `git push`，严禁动 `dev`/`main`）

同步更新 `docs/guides/sim2real_backend_guide.md` 与 `docs/architecture/interfaces/external_ros_api.md`（注明全部 4 款仓内机型已支持 `mock` + `mujoco`，并补充 `RobotSystem` 非关节 `<sensor>` 导出说明）。

建议拆 3 笔本地提交（在 `unistackbot_22.04`，顺带纳入已更新的 `docs/architecture/plans/README.md` 与本任务单）：
1. `feat(hardware,robot_system): 支持 RobotSystem 导出非关节 sensor 接口并清零硬件层编译告警与过时引用`
2. `feat(description): 补齐 arm7_test MuJoCo 7 轴模型及 ros2_control 分支并补充限位对账`
3. `test(sim2real): 新增 arm7_test MuJoCo 闭环验收并同步文档`

### 必跑验收命令

```bash
# 1. 静态检查：零跨包 ../、硬件层零 DynamicSpLatest 源码引用、RobotSystem 零 UDP 符号、robot.launch.py 零硬编码
! grep -rn '\.\./' --include='CMakeLists.txt' --exclude-dir=.git .
! grep -rn 'DynamicSpLatest' unistackbot_hardware/
! grep -nE 'board_assembly|board_protocol|SlotKind|board_layout|board_ctrl_word|parseJointSlot|parseBoardParams|validateBoardLayout|arm_kind_' \
  unistackbot_robot_system/include/unistackbot_robot_system/robot_system.hpp \
  unistackbot_robot_system/src/robot_system.cpp
! grep -nE 'piper|stationlite|arm7_test|r1_pro|dual_arm_host|whole_body_host|/arms/|/mobile_manipulators/' unistackbot_bringup/launch/robot.launch.py
xacro unistackbot_description/arms/arm7_test/urdf/arm7_test.urdf.xacro use_ros2_control:=true use_gazebo:=mujoco > /dev/null

# 2. 双档独立前缀构建（20 纯框架包 & 21 全量包，核查 6 个硬件包与 robot_system 零编译警告）
source /opt/ros/humble/setup.bash
rm -rf /tmp/unistackbot_p13_pure /tmp/unistackbot_p13_full
colcon --log-base /tmp/unistackbot_p13_pure/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --packages-skip mos_compat \
  --build-base /tmp/unistackbot_p13_pure/build \
  --install-base /tmp/unistackbot_p13_pure/install

colcon --log-base /tmp/unistackbot_p13_full/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --build-base /tmp/unistackbot_p13_full/build \
  --install-base /tmp/unistackbot_p13_full/install

# 3. 全部单测 + 新增 arm7_test MuJoCo 验收 + 全部 9 条既有回归（10/10）
source /tmp/unistackbot_p13_full/install/setup.bash
ctest --test-dir /tmp/unistackbot_p13_full/build/unistackbot_robot_system -R 'bus_registry|multichannel' --output-on-failure
ctest --test-dir /tmp/unistackbot_p13_full/build/unistackbot_controller -R 'universal_host_bindings' --output-on-failure
python3 -m unittest discover -s unistackbot_bringup/test -v
bash unistackbot_hardware/udp_board_master/test/run_test_udp_v2.sh
bash test/verify_arm7_mujoco.sh
bash test/verify_inline_rt.sh
bash test/verify_supervisor.sh
bash test/verify_r1_pro_multimorphology.sh
bash test/verify_flight_recorder.sh
bash test/verify_real_estop_loopback.sh
bash test/verify_unified_access.sh
bash test/verify_host_sim2real.sh
bash test/verify_host_morphology_switch.sh
bash test/smoke_sim_control.sh
```

完成后汇报：本地提交清单、`git status --short`（期望空）、硬件包编译警告核查结果、传感器导出与 `arm7_test` 限位对账单测结果、双档 20/21 包构建结果，以及 `verify_arm7_mujoco.sh` 与全部 9 条既有端到端回归结果（10/10）。
