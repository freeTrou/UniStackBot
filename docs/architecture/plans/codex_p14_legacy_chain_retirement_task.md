# Codex 任务单（P14）：旧控制链做减法与双轨收口

> **目标仓库**：`/home/work/project/git_project/UniStackBot_ws/src/UniStackBot`  
> **目标分支**：`unistackbot_22.04`（仅在当前分支本地提交；**严禁 `git push`**，**严禁修改 `dev`/`main`**）  
> **核心目标**：
> 1. 彻底结束 `unistackbot_bringup` 与 `unistackbot_controller` 的“新旧两套控制链并存”双轨状态：`unistackbot_bringup/launch/` 收口为唯一入口 `robot.launch.py`，`unistackbot_bringup/config/` 收口为唯一分层目录 `robots/`；
> 2. 退役并删除 `unistackbot_controller/` 中 4 个按旧流派写死的控制器（`joint_stream_controller`、`cartesian_motion_controller`、`whole_body_controller`、`base_velocity_controller`）及 `uni_joint_state_broadcaster`、`controller_common` 和空壳目录，精简 `CMakeLists.txt` 与依赖，仅保留通用核心 `AlgorithmHost` + 零 ROS `AlgorithmRuntime` + `ee_state_broadcaster` + `qualify_algorithm_plugin`；
> 3. 将 `test/smoke_sim_control.sh` 迁移到统一入口 `robot.launch.py robot:=piper backend:=mock` 跑通全部 10 项 `/sim_control/*` 冒烟断言，并保证全量 21 包（含 `mos_compat`）构建零破坏与全部 10 条端到端回归全绿。

---

## 0. 执行红线（必读）

1. **全量 21 包构建零破坏**：
   - `unistackbot_products/mos_compat` 必须继续在 21 包全量构建中 0 失败通过；若 `mos_compat/launch/sdk_machine.launch.py` 引用了旧 `control.launch.py`，将该遗留 launch 迁入 `unistackbot_products/mos_compat/launch/` 并修正引用，绝不在纯通用框架 `unistackbot_bringup/launch/` 保留第二份启动文件。
2. **保留 `ee_state_broadcaster` 与全部现役资产**：
   - `ee_state_broadcaster`（现役只读末端广播器）、`algorithm_host`、`runtime`、`tools/qualify_algorithm_plugin.cpp`、`unistackbot_bringup/config/robots/{piper,stationlite,arm7_test,r1_pro}/` 全部保留完好。
3. **既有架构红线不变**：
   - 零跨包 `../`、零 ROS `unistackbot_common`/`unistackbot_algorithm/control/`/`unistackbot_algorithm_runtime`/硬件 6 包、硬件 6 包与 `RobotSystem` 编译零警告、实时交换原语统一归口 `unistackbot_common`、`robot.launch.py` 零机型硬编码、严禁删减 `README.md` 环境搭建/ARM64/CycloneDDS 章节。

---

## 1. 阶段一：收口 `unistackbot_bringup`（唯一 launch + 唯一 `config/robots/`）

1. **统一 `launch/` 目录**：
   - 删除 `unistackbot_bringup/launch/sim.launch.py`；
   - 将 `unistackbot_bringup/launch/control.launch.py` 迁入 `unistackbot_products/mos_compat/launch/control.launch.py`（同步更新 `mos_compat/launch/sdk_machine.launch.py` 指向 `mos_compat` 自身 share，确保 `unistackbot_bringup/launch/` 下仅剩唯一文件 `robot.launch.py`！）。
2. **清理 6 份旧平铺配置 YAML**：
   - 删除 `unistackbot_bringup/config/{piper,stationlite,arm7_test}_{controllers,acceptance}.yaml`；
   - 同步更新以下 4 份模型 xacro 中 Gazebo `<parameters>` 默认路径，指向新的 `$(find unistackbot_bringup)/config/robots/<robot>/controllers.yaml`（避免残余指向已删旧 YAML 的断链）：
     - `unistackbot_description/arms/piper/urdf/piper_ros2_control.xacro`（如有）
     - `unistackbot_description/arms/stationlite/urdf/stationlite_ros2_control.xacro`（如有）
     - `unistackbot_description/arms/arm7_test/urdf/arm7_test_ros2_control.xacro`
     - `unistackbot_description/mobile_manipulators/r1_pro/urdf/r1_pro.ros2_control.xacro`
3. **迁移 `test/smoke_sim_control.sh` 至统一入口**：
   - 改为通过 `ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=mock use_rviz:=false` 启动；
   - 完整保留全部 10 项 `/sim_control/*` 冒烟断言（控制器激活 → `pause` 下 `set_joint_state` 保持 → `gripper` 与 `mimic` 手指推导 → 超限拒绝 → `mimic` 关节拒绝 → `reset` 回零与 `mimic` 同步 → `resume` 维持零位 → 通过统一宿主客户端 `demo_host_client.py` 驱动轨迹跟踪到位！）。
4. 更新 `unistackbot_bringup/README.md`，移除过时的 `sim.launch.py` / `control.launch.py` 说明，统一指向 `robot.launch.py`。

---

## 2. 阶段二：退役 `unistackbot_controller` 旧流派控制器与空壳目录

1. **删除 5 个已退役旧控制器与过时辅助目录**：
   - `unistackbot_controller/joint_stream_controller/`
   - `unistackbot_controller/cartesian_motion_controller/`
   - `unistackbot_controller/whole_body_controller/`
   - `unistackbot_controller/base_velocity_controller/`
   - `unistackbot_controller/uni_joint_state_broadcaster/`
   - `unistackbot_controller/controller_common/`（确认 `algorithm_host`/`runtime`/`ee_state_broadcaster`/`tools` 零引用后删除）
   - `unistackbot_controller/scripts/`（空目录）
   - `unistackbot_controller/launch/` 与 `unistackbot_controller/config/`（如仅属于已退役旧控制器则一并删除）
2. **精简 `unistackbot_controller/CMakeLists.txt` 与 `package.xml`**：
   - 删除已退役控制器的 `add_library`、`pluginlib_export_plugin_description_file` 及不再需要的依赖（如 `TinyXML2`、`nav_msgs`、`tf2_msgs` 等仅旧控制器使用的项；核查保留 `ee_state_broadcaster`、`algorithm_host`、`unistackbot_algorithm_runtime`、`qualify_algorithm_plugin` 以及测试目标 `universal_host_bindings` 所需全部依赖）；
   - 核查 `unistackbot_controller/tools/` 中若有依赖已删旧控制器的死代码则一并清理，保留活跃工具（`qualify_algorithm_plugin.cpp` 及若仍独立可编的 `ik_demo_node.cpp`）。
3. **清理残留空壳目录**：
   - 删除 `unistackbot_demo/scripts/r1_7a_arm/` 与 `unistackbot_demo/scripts/r1_pro_arm/`（仅剩 `__pycache__` 的空壳目录）。
4. 更新 `unistackbot_controller/README.md` 与 `CLAUDE.md` 中对 `unistackbot_controller` 的包内组件清单说明（移除已退役的 4 个旧控制器与 `uni_joint_state_broadcaster`）。

---

## 3. 阶段三：本地分批提交与全维度验收（严禁 `git push`，严禁动 `dev`/`main`）

建议拆为 2 笔本地提交（在 `unistackbot_22.04`，顺带纳入已更新的 `docs/architecture/plans/README.md` 与本任务单）：
1. `refactor(bringup): 收口唯一入口 robot.launch.py 与分层 config/robots 并迁移 smoke_sim_control.sh`
2. `refactor(controller): 退役旧流派控制器与残留空壳目录并精简依赖与文档`

### 必跑验收命令

```bash
# 1. 静态检查：bringup 仅 1 个 launch、config 仅 robots/、旧控制器已移除、零跨包 ../、robot.launch.py 零硬编码
test "$(ls -1 unistackbot_bringup/launch/*.launch.py | wc -l)" -eq 1
test -f unistackbot_bringup/launch/robot.launch.py
test ! -e unistackbot_bringup/config/piper_controllers.yaml
test ! -e unistackbot_controller/joint_stream_controller
test ! -e unistackbot_controller/cartesian_motion_controller
test ! -e unistackbot_controller/whole_body_controller
test ! -e unistackbot_controller/base_velocity_controller
test ! -e unistackbot_demo/scripts/r1_7a_arm
test ! -e unistackbot_demo/scripts/r1_pro_arm
! grep -rn '\.\./' --include='CMakeLists.txt' --exclude-dir=.git .
! grep -nE 'piper|stationlite|arm7_test|r1_pro|dual_arm_host|whole_body_host|/arms/|/mobile_manipulators/' unistackbot_bringup/launch/robot.launch.py

# 2. 双档独立前缀构建（20 纯框架包 & 21 全量包，验证硬件包依然零警告）
source /opt/ros/humble/setup.bash
rm -rf /tmp/unistackbot_p14_pure /tmp/unistackbot_p14_full
colcon --log-base /tmp/unistackbot_p14_pure/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --packages-skip mos_compat \
  --build-base /tmp/unistackbot_p14_pure/build \
  --install-base /tmp/unistackbot_p14_pure/install

colcon --log-base /tmp/unistackbot_p14_full/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --build-base /tmp/unistackbot_p14_full/build \
  --install-base /tmp/unistackbot_p14_full/install

# 3. 全部单测 + 全部 10 条端到端回归（含已迁移到 robot.launch.py 的 smoke_sim_control.sh）
source /tmp/unistackbot_p14_full/install/setup.bash
ctest --test-dir /tmp/unistackbot_p14_full/build/unistackbot_controller -R 'universal_host_bindings' --output-on-failure
ctest --test-dir /tmp/unistackbot_p14_full/build/unistackbot_robot_system -R 'bus_registry|multichannel' --output-on-failure
python3 -m unittest discover -s unistackbot_bringup/test -v
bash test/smoke_sim_control.sh
bash test/verify_arm7_mujoco.sh
bash test/verify_inline_rt.sh
bash test/verify_supervisor.sh
bash test/verify_r1_pro_multimorphology.sh
bash test/verify_flight_recorder.sh
bash test/verify_real_estop_loopback.sh
bash test/verify_unified_access.sh
bash test/verify_host_sim2real.sh
bash test/verify_host_morphology_switch.sh
```

完成后汇报：本地提交清单、`git status --short`（期望空）、清理与静态核验结果、双档 20/21 包构建耗时对比（精简后构建应明显提速），以及全部单测与 10/10 端到端回归结果。
