# Codex 任务单（P2-A2）：Sim2Real 双后端同构升级与仓内双形态开箱闭环

> **目标仓库**：`/home/work/project/git_project/UniStackBot_ws/src/UniStackBot`  
> **目标分支**：`unistackbot_22.04`（前置依赖：**P2-A1 已通过审核**；仅在当前分支本地提交，**严禁 `git push`**，**严禁修改 `dev`/`main`**）  
> **设计依据**：[p2a_universal_host_sim2real_design.md](../design/p2a_universal_host_sim2real_design.md)  
> **核心目标**：
> 1. 升级 `SimControlHardware`，使其在健康度接口、多通道命令、延迟/失鲜故障注入和 `motion` 门控上与真机 `RobotSystem` 严格同构；
> 2. 落地一参切后端通用入口 `unistackbot_bringup/launch/robot.launch.py`；
> 3. 跑通仓内零外部依赖的双官方闭环：**`piper` Sim2Real 同构（mock + MuJoCo + 失鲜保护恢复）** 与 **`stationlite` 分开双宿主 ↔ 合一单宿主运行期热切换**。

---

## 0. 执行红线

1. **零破坏既有回归链**：原有 `control.launch.py`、`sim.launch.py`、`test/smoke_sim_control.sh`、`test/verify_robot.sh` 必须保持 100% 兼容（新增 Sim2Real 注入参数默认全部为 0/关闭，未声明 `motion` 参数的旧 URDF 默认允许运动）。
2. **不手写重型业务算法**：全部闭环复用纯仓内的 `joint_position_adapter` 与 `AlgorithmHost` 标准机制，验证框架通用性本身。
3. **保持 19+1 框架纯净边界**：所有新增配置、launch、demo 脚本仅使用仓内开源机型（`piper`、`stationlite`），零 MOS 硬编码。

---

## 1. 阶段一：`SimControlHardware` Sim2Real 后端同构升级（`unistackbot_sim_control/core/`）

1. **补齐健康伴生状态接口（对齐真机 `RobotSystem`）**：
   - 为每个关节导出 `feedback_valid`（默认 `1.0`）与 `feedback_stamp`（单调时钟秒 `steady_clock`，每拍 `read()` 正常时更新；被注入失鲜时置 `feedback_valid = 0.0` 且**冻结 `feedback_stamp` 不刷新**，与真机失鲜契约完全同构）。
2. **放开多通道命令接口（对齐真机/Gazebo/MuJoCo）**：
   - 取消 `on_init()` 中“仅允许单一 `position` 命令接口”的硬限制，按 URDF `<command_interface>` 实际声明导出 `position` / `velocity` / `effort`（支持单轴单通道或同轴组合通道如 `position + effort`；0 个命令接口仍为 state-only）。
   - 在 kinematic 后端中保持清晰语义：`position` 走原有速度限幅跟踪；纯 `velocity` 命令关节按 `dt` 积分更新位置并限位；`effort` 透传到 `state_effort` 便于算法闭环观测。
3. **可选 Sim2Real 真实化注入参数（默认关闭，零影响旧链）**：
   - `<param name="cmd_delay_cycles">`（默认 `0`）：RT `write()` 侧定长环形 FIFO 延迟指定拍数再送入后端（无动态分配）。
   - `<param name="state_delay_cycles">`（默认 `0`）：RT `read()` 侧定长环形 FIFO 延迟指定拍数再对外暴露状态（无动态分配）。
   - 新增服务 `/sim_control/set_feedback_valid`（或扩展服务，接受 `joint_names[]` + `valid[]`）：允许运行期按关节注入/恢复反馈失鲜，用于纯仿真验证 `AlgorithmHost` 保护锁存与 `/recover`。
4. **对齐 `motion` 运动权限门控**：
   - 若关节在 URDF 显式声明 `<param name="motion">false</param>`，则在 `write()` 门控普通目标、保持首帧锚定实测位，同时继续更新反馈接口（未声明 `motion` 时默认 `true`，保证既有 `piper`/`stationlite`/`arm7_test` URDF 零改动兼容）。

---

## 2. 阶段二：一参切后端通用入口与机型 `AlgorithmHost` 配置

1. **新增通用入口 `unistackbot_bringup/launch/robot.launch.py`**：
   - 参数：`robot:=<机型>`（必填）、`backend:=mock|mujoco|gz|real`（默认 `mock`）、`mode:=single|split`（默认 `single`，供双臂 `stationlite` 演示分开/合一）、`use_rviz:=false`。
   - 关键约束：**同一份 `AlgorithmHost` 参数文件、同一份算法插件、同一套外部话题/服务名**，仅随 `backend` 自动切换硬件层与 `health_source_mode`（`mock`/`real` 走 `strict`，`mujoco`/`gz` 走 `derived_from_host_clock`）。
2. **新增仓内参考配置（住 `unistackbot_bringup/config/`）**：
   - `robots/piper/controllers.yaml` + `robots/piper/joint_algorithm.yaml`（`piper` 6 轴 + 夹爪，加载 `joint_position_adapter`）。
   - `robots/stationlite/controllers.yaml` + `robots/stationlite/left_algorithm.yaml` + `robots/stationlite/right_algorithm.yaml` + `robots/stationlite/dual_algorithm.yaml`：
     - 定义 `left_arm_host`（左 6 轴）、`right_arm_host`（右 6 轴）、`dual_arm_host`（双臂 12 轴），三者均为 `AlgorithmHost` 同一类！

---

## 3. 阶段三：极薄上层 Python 客户端与双官方闭环验收脚本

1. **新增极薄上层控制示范 `unistackbot_demo/scripts/demo_host_client.py`**：
   - 封装对 `AlgorithmHost` 的极薄客户端（面向 VLA/RL 高频 `~/command` 点流 + 事务 `~/submit_command` + 状态 `~/state` + `~/recover`），**不含任何 `if is_sim` 分支**。
2. **新增端到端自动验收脚本**：
   - **`test/verify_host_sim2real.sh`**（闭环 1 · `piper`）：
     1. 起 `robot.launch.py robot:=piper backend:=mock`，运行 `demo_host_client.py` 验证流式目标跟踪 + `kStop` 制动 + `~/recover`；
     2. 调用 `/sim_control/set_feedback_valid` 注入失鲜，断言 `AlgorithmHost` 进入保护锁存、普通命令被拒、恢复有效并调用 `~/recover` 后恢复正常；
     3. 切 `robot.launch.py robot:=piper backend:=mujoco`（**同一份客户端脚本零改动**），验证 `piper` 在 MuJoCo 物理动力学下同样跟踪到位与急停恢复通过！
   - **`test/verify_host_morphology_switch.sh`**（闭环 2 · `stationlite`）：
     1. 起 `robot.launch.py robot:=stationlite backend:=mock`，先激活分开模式（`left_arm_host` + `right_arm_host`），分别独立下发左右臂目标并断言互不干扰、各自到位；
     2. 通过官方 `ros2 control switch_controllers --deactivate left_arm_host right_arm_host --activate dual_arm_host` 原子热切到合一模式，验证单宿主 12 轴协同运动到位；
     3. 再热切回分开模式，验证资源交接无冲突、无跳变、零崩溃！

---

## 4. 阶段四：本地提交与全维度验收（严禁 `git push`，严禁动 `dev`/`main`）

建议拆为 3 笔本地提交（在 `unistackbot_22.04`）：
1. `feat(sim_control): 对齐 SimControlHardware 健康接口、多通道命令与延迟/失鲜注入`
2. `feat(bringup): 新增一参切后端 robot.launch.py 及 piper/stationlite 宿主配置`
3. `feat(demo,test): 新增极薄宿主客户端与 Sim2Real 同构及分开/合一热切端到端验收`

### 必跑验收命令

```bash
# 1. 全量 21 包独立前缀构建 + 零跨包 ../ 复核
source /opt/ros/humble/setup.bash
! grep -rn '\.\./' --include='CMakeLists.txt' --exclude-dir=.git .
rm -rf /tmp/unistackbot_p2a2_full
colcon --log-base /tmp/unistackbot_p2a2_full/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --build-base /tmp/unistackbot_p2a2_full/build \
  --install-base /tmp/unistackbot_p2a2_full/install

# 2. 旧仿真控制冒烟防回归（确认零破坏）
source /tmp/unistackbot_p2a2_full/install/setup.bash
bash test/smoke_sim_control.sh

# 3. 闭环 1：piper Sim2Real 双后端同构（mock + mujoco + 失鲜保护恢复）
bash test/verify_host_sim2real.sh

# 4. 闭环 2：stationlite 分开双宿主 ↔ 合一单宿主运行期热切换
bash test/verify_host_morphology_switch.sh
```

完成后按标准格式汇报：3 笔提交、`git status`、全量构建结果以及 3 个端到端验收脚本（`smoke_sim_control.sh`、`verify_host_sim2real.sh`、`verify_host_morphology_switch.sh`）的实际退出码与关键断言摘要。
