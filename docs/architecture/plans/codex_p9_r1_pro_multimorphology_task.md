# Codex 任务单（P9）：导入 XHT R1 Pro（24 轴轮式双臂）完成多形态全栈闭环验证

> **目标仓库**：`/home/work/project/git_project/UniStackBot_ws/src/UniStackBot`  
> **目标分支**：`unistackbot_22.04`（仅在当前分支本地提交；**严禁 `git push`**，**严禁修改 `dev`/`main`**）  
> **核心目标**：
> 1. 从本仓历史提交 `b170bc2~1` 恢复精简版 `unistackbot_description/mobile_manipulators/r1_pro/`（`urdf/`、`meshes/`、`mujoco/`，**跳过 47 MB 冗余 `original/`**），并补齐 **全 24 轴**（14 双臂 `position` + 4 躯干 `position` + 3 舵轮转向 `position` + 3 驱动轮 `velocity`）在 `mock`、`mujoco`、`gz` 三仿真后端的完整声明与执行器；
> 2. 在 `unistackbot_bringup/config/robots/r1_pro/` 落地标准化 `unistackbot.robot/1` 清单（支持 `mode:=split` 4 宿主并发与 `mode:=single` 24 轴全身合一，以及 `internal`/`external` 组合）；
> 3. 在**零修改框架核心代码**（`robot.launch.py`、`AlgorithmHost`、`robot_config.py`、`RobotSystem` 一行不改）前提下，端到端验证：`mobile_manipulators/` 原生启动、24 轴多通道（`position` + `velocity`）并发跟踪、整机广播混合急停分策略（21 轴 `hold_position` + 3 驱动轮 `zero_velocity`）、4 宿主分开 ↔ 24 轴全身合一严格无跳变热切、P8 黑匣子自动落盘，以及 MuJoCo 24 轴闭环。

---

## 0. 执行红线（必读）

1. **零核心入侵红线（验证 6.20.3 架构验收标准）**：
   - 严禁修改 `unistackbot_bringup/launch/robot.launch.py`、`unistackbot_bringup/unistackbot_bringup/robot_config.py`、`unistackbot_controller/`、`unistackbot_robot_system/` 或 `unistackbot_algorithm/` 核心源码（若确实发现框架契约 bug 才允许最小受控修复并在报告中单独说明原因）；
   - 接入 `r1_pro` 的全部变更应严格落在：`unistackbot_description/mobile_manipulators/r1_pro/`、`unistackbot_bringup/config/robots/r1_pro/`、`unistackbot_bringup/test/test_robot_config.py`（列表适配）、`test/verify_r1_pro_multimorphology.sh`（及辅助脚本）与文档。
2. **禁止恢复冗余 `original/` 备份**：
   - 从 `b170bc2~1` 仅检出 `urdf/`、`meshes/`、`mujoco/`，严禁检出 `original/`（47.4 MB 冗余备份）。
3. **既有架构红线不变**：
   - 零跨包 `../`、零 ROS `unistackbot_common`、保持 `ulog`、`RobotSystem` 零 UDP 私有符号、严禁删减 `README.md` 环境搭建/ARM64/CycloneDDS 章节。

---

## 1. 阶段一：恢复并补齐 `r1_pro` 24 轴模型（`mock` / `mujoco` / `gz` 全后端）

### 1.1 历史检出
从 `b170bc2~1` 检出：
- `unistackbot_description/mobile_manipulators/r1_pro/urdf/`
- `unistackbot_description/mobile_manipulators/r1_pro/meshes/`
- `unistackbot_description/mobile_manipulators/r1_pro/mujoco/`

检查 `unistackbot_description/CMakeLists.txt` 确认 `mobile_manipulators` 已正确安装。

### 1.2 升级 URDF / `ros2_control` 支持全 24 轴
修改 `unistackbot_description/mobile_manipulators/r1_pro/urdf/r1_pro.urdf.xacro` 与 `r1_pro.ros2_control.xacro`：
1. **去掉 `r1_pro_wheels` 与 `r1_wheel_joint` 仅在 `ign`/`mujoco` 才声明的条件限制**：
   - 在 `mock`、`mujoco`、`gz` 全后端均导出全部 24 个关节：
     - 双臂 14 轴：`left_arm_joint1..7`、`right_arm_joint1..7`（`command_interface: position`）
     - 躯干 4 轴：`torso_joint1..4`（`command_interface: position`）
     - 3 舵轮转向：`steer_motor_joint1..3`（`command_interface: position`，限位 `[-3.14, 3.14]`）
     - 3 驱动轮：`wheel_motor_joint1..3`（`command_interface: velocity`，连续旋转）
   - 保留 `use_world` 对 `mobile_chain`（`ign`/`mujoco`）的浮动基座逻辑；
   - 确保 `wheel_motor_joint1..3` 与 `steer_motor_joint1..3` 声明完整 `state_interface`（`position`/`velocity`/`effort`），并与 `SimControlHardware` 的 `feedback_valid`/`feedback_stamp` 健康接口兼容。
2. 检查 Gazebo `<plugin filename="gz_ros2_control-system">` 块与 `robot.launch.py` 自动覆写 `<parameters>` 的兼容性。

### 1.3 补齐 `r1_pro/mujoco/r1_pro.xml` 底盘 6 轮（3 转向 + 3 驱动轮）
在 `unistackbot_description/mobile_manipulators/r1_pro/mujoco/r1_pro.xml` 中：
1. 按 `r1_pro_wheels.xacro` 的精确几何参数在 `base_link` 下补全 3 组舵轮刚体与关节：
   - 位置：module 1 `(0.16897, 0.28, 0.16415)`、module 2 `(0.16897, -0.28, 0.16415)`、module 3 `(-0.32703, 0.0, 0.16415)`；
   - `steer_motor_joint1..3`：z 轴铰链 `range="-3.14 3.14"`；
   - `wheel_motor_joint1..3`：相对转向体 `(0, 0, -0.09415)`，y 轴无界旋转铰链（cylinder 半径 `0.0765`）；
2. 在 `<actuator>` 中补全 6 个底盘执行器：
   - `<position name="steer_motor_joint1..3" joint="steer_motor_joint1..3" kp="200" dampratio="1.0" ctrlrange="-3.14 3.14"/>`
   - `<velocity name="wheel_motor_joint1..3" joint="wheel_motor_joint1..3" kv="20" ctrlrange="-30 30"/>`
3. 验证 MuJoCo 可正常加载 `r1_pro.xml` 且运行稳定不发散，与 `mujoco_ros2_control` 24 轴接口名 100% 精确对齐。

---

## 2. 阶段二：落地 `unistackbot_bringup/config/robots/r1_pro/` 标准化配置清单

在 `unistackbot_bringup/config/robots/r1_pro/` 下新增：
- `robot.yaml`（`schema: unistackbot.robot/1`，`description.sim: package://unistackbot_description/mobile_manipulators/r1_pro/urdf/r1_pro.urdf.xacro`）
- `controllers.yaml`
- `left_arm_algorithm.yaml`（7 轴限位精确对齐 `r1_pro.ros2_control.xacro`）
- `right_arm_algorithm.yaml`（7 轴限位精确对齐 `r1_pro.ros2_control.xacro`）
- `torso_algorithm.yaml`（4 轴限位精确对齐 `r1_pro.ros2_control.xacro`）
- `chassis_external_algorithm.yaml`（3 转向 `position` + 3 驱动轮 `velocity` 限幅与 `cmd_timeout_s` 看门狗）
- `whole_body_external_algorithm.yaml`（24 轴混合限幅与 `cmd_timeout_s` 看门狗）
- 若 `split.external` 需单独限幅文件，可配套 `left_arm_external_algorithm.yaml` / `right_arm_external_algorithm.yaml` / `torso_external_algorithm.yaml`（或复用合理配置）。

配置模式矩阵：
- **`modes.split.internal`**（4 宿主并发默认推荐组合）：
  - `active: [left_arm_host, right_arm_host, torso_host, chassis_host]`
  - `inactive: [whole_body_host]`
  - 各宿主策略：
    - `left_arm_host`：`joint_position_adapter`，7 × `position`，`estop_policies`: 7 × `hold_position`
    - `right_arm_host`：`joint_position_adapter`，7 × `position`，`estop_policies`: 7 × `hold_position`
    - `torso_host`：`joint_position_adapter`，4 × `position`，`estop_policies`: 4 × `hold_position`
    - `chassis_host`：`external_algorithm_adapter`，3 × `steer_motor_joint*/position` + 3 × `wheel_motor_joint*/velocity`，`estop_policies: [hold_position, hold_position, hold_position, zero_velocity, zero_velocity, zero_velocity]`
- **`modes.split.external`**：
  - `active: [left_arm_host, right_arm_host, torso_host, chassis_host]`，`inactive: [whole_body_host]`，4 宿主全部使用 `external_algorithm_adapter`；
- **`modes.single.internal`** & **`modes.single.external`**：
  - `active: [whole_body_host]`，`inactive: [left_arm_host, right_arm_host, torso_host, chassis_host]`；
  - `whole_body_host`：`external_algorithm_adapter` 认领全部 24 轴（21 `position` + 3 `velocity`），`estop_policies`: 21 × `hold_position` + 3 × `zero_velocity`。

同步更新 `unistackbot_bringup/test/test_robot_config.py`：把 `r1_pro` 纳入内置机型全模式校验（包括 24 轴限位与 `r1_pro.ros2_control.xacro` 逐轴对账，以及 `available robots:` 列表）。

---

## 3. 阶段三：端到端多形态终极验收与本地提交（严禁 `git push`，严禁动 `dev`/`main`）

### 3.1 新增端到端验收脚本 `test/verify_r1_pro_multimorphology.sh`（及辅助脚本 `test/r1_pro_multimorphology.py`）
1. **第一轮（`backend:=mock mode:=split`，通过临时清单覆写开启 `flight_recorder`）**：
   - 通过唯一入口启动：`ros2 launch unistackbot_bringup robot.launch.py config:=<临时开启黑匣子的 r1_pro robot.yaml> backend:=mock mode:=split`；
   - 断言 4 个活跃宿主（`left_arm_host`、`right_arm_host`、`torso_host`、`chassis_host`）与 1 个待机宿主（`whole_body_host`）全部就绪；
   - **混通道并发控制**：同时驱动左臂、右臂、躯干走 `position` 目标跟踪到位，同时驱动 `chassis_host` 下发 `kDirectReference(12)` 让 3 转向轴转至 `0.30 rad`、3 驱动轮以 `2.0 rad/s` 持续旋转（断言驱动轮实测 `velocity ≈ 2.0 rad/s` 且位置持续单调积分增加）；
   - **整机广播混合急停分策略**：发布 `/robot/emergency_stop(true)`：
     - 断言 4 个宿主全部进入 `protection_latched=true`、`protection_reason="emergency_stop_active"`、`stop_phase_state=2`；
     - 断言 18 个上身轴 + 3 个转向轴原地锁死不漂移；
     - 断言 3 个驱动轮（`wheel_motor_joint1..3`）速度立即归零停转（`|v| < 0.05 rad/s` 且位置停止增长）；
     - 断言急停期间向任一宿主发新命令全部被拒（`reason_code = 13`）；
     - 断言 P8 黑匣子自动落盘 `.mcap` 且通过 `inspect_flight_mcap.py --assert-monotonic` 校验；
     - 逐宿主完成两步恢复（`emergency_stop(false)` → `recover`）；
   - **4 宿主分开 ↔ 24 轴全身合一严格无跳变热切**：
     - `switch_controllers(STRICT=2)`：`deactivate=[left_arm_host, right_arm_host, torso_host, chassis_host]`、`activate=[whole_body_host]`，验证原子交接 **24 个唯一命令接口**（21 `position` + 3 `velocity`），并按待机继承急停纪律先行对 `whole_body_host` 完成两步解除（如之前广播波及待机宿主，正好一并验证待机防绕过安全特性！），随后检查最大采样位置跳变 `< 0.01 rad`；
     - 在 `whole_body_host` 下经单话题 `kDirectReference(12)` 同时控制左臂 + 右臂 + 躯干 + 3 转向 + 3 驱动轮（24 轴混通道闭环！）；
     - 再次 `switch_controllers(STRICT=2)` 切回 4 宿主分开，验证 24 个接口完整交回且恢复独立跟踪！
2. **第二轮（`backend:=mujoco mode:=single`）**：
   - 通过唯一入口启动：`ros2 launch unistackbot_bringup robot.launch.py robot:=r1_pro backend:=mujoco mode:=single`；
   - 验证 `mujoco_ros2_control/MujocoSystemInterface` 实际加载并激活 24 轴 `whole_body_host`，驱动臂/腰位置目标与转向/轮速目标均产生真实物理响应，且整机急停锁死位置、驱动轮归零停转！
3. **第三轮（Gazebo 展开检查）**：
   - 执行 `xacro unistackbot_description/mobile_manipulators/r1_pro/urdf/r1_pro.urdf.xacro use_ros2_control:=true use_gazebo:=ign headless:=true` 确认零错误展开，并检查全部 24 个关节与 `gz_ros2_control` 块完整存在。

### 3.2 文档同步与本地分批提交（在 `unistackbot_22.04`，顺带纳入工作区已更新的 `docs/architecture/plans/README.md` 与本任务单）
同步更新 `README.md`（不删环境搭建章节）、`docs/guides/sim2real_backend_guide.md`、`docs/architecture/interfaces/external_ros_api.md` 中的仓内机型列表与 `r1_pro` 示例。

建议拆为 3 笔本地提交：
1. `feat(description): 从仓内历史恢复精简版 r1_pro 24 轴模型并补齐三后端与 MuJoCo 底盘执行器`
2. `feat(bringup): 新增 r1_pro 24 轴分层配置清单（4 宿主分开与全身合一）并补充单测`
3. `test(r1_pro): 新增 24 轴混通道、混合急停与全身热切端到端验收并同步文档`

### 3.3 必跑验收命令

```bash
# 1. 静态检查：零跨包 ../、robot.launch.py 零硬编码、未恢复 original/ 目录、核心代码零改动核验
! grep -rn '\.\./' --include='CMakeLists.txt' --exclude-dir=.git .
! grep -nE 'piper|stationlite|arm7_test|r1_pro|dual_arm_host|whole_body_host|/arms/|/mobile_manipulators/' unistackbot_bringup/launch/robot.launch.py
test ! -e unistackbot_description/mobile_manipulators/r1_pro/original
test -f unistackbot_bringup/config/robots/r1_pro/robot.yaml
xacro unistackbot_description/mobile_manipulators/r1_pro/urdf/r1_pro.urdf.xacro use_ros2_control:=true use_gazebo:=false > /dev/null
xacro unistackbot_description/mobile_manipulators/r1_pro/urdf/r1_pro.urdf.xacro use_ros2_control:=true use_gazebo:=mujoco > /dev/null
xacro unistackbot_description/mobile_manipulators/r1_pro/urdf/r1_pro.urdf.xacro use_ros2_control:=true use_gazebo:=ign > /dev/null

# 2. 双档独立前缀构建（20 纯框架包 & 21 全量包）
source /opt/ros/humble/setup.bash
rm -rf /tmp/unistackbot_p9_pure /tmp/unistackbot_p9_full
colcon --log-base /tmp/unistackbot_p9_pure/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --packages-skip mos_compat \
  --build-base /tmp/unistackbot_p9_pure/build \
  --install-base /tmp/unistackbot_p9_pure/install

colcon --log-base /tmp/unistackbot_p9_full/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --build-base /tmp/unistackbot_p9_full/build \
  --install-base /tmp/unistackbot_p9_full/install

# 3. 单测 + 新增 R1 Pro 24 轴多形态验收 + 全量既有回归
source /tmp/unistackbot_p9_full/install/setup.bash
python3 -m unittest discover -s unistackbot_bringup/test -v
bash test/verify_r1_pro_multimorphology.sh
bash test/verify_flight_recorder.sh
bash test/verify_real_estop_loopback.sh
bash test/verify_unified_access.sh
bash test/verify_host_sim2real.sh
bash test/verify_host_morphology_switch.sh
bash test/smoke_sim_control.sh
```

完成后汇报：本地提交清单、`git status --short`（期望空）、框架核心零改动核验结果、静态与配置单测结果、双档 20/21 包构建结果，以及 `verify_r1_pro_multimorphology.sh`（mock 24 轴混通道/混合急停/双向热切/黑匣子 + MuJoCo 24 轴物理闭环 + Gazebo 展开）和全部 6 条既有端到端回归结果。
