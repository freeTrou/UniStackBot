# Codex 任务单（P5）：标准化机器人总配置 `robots/<robot>/robot.yaml` 与对外 ROS 接口总文档

> **目标仓库**：`/home/work/project/git_project/UniStackBot_ws/src/UniStackBot`  
> **目标分支**：`unistackbot_22.04`（仅在当前分支本地提交；**严禁 `git push`**，**严禁修改 `dev`/`main`**）  
> **核心目标**：
> 1. 落地分层机器人配置体系 `unistackbot_bringup/config/robots/<robot>/robot.yaml`（覆盖 `piper`、`stationlite`、`arm7_test` 全部三款仓内机型），重构 `robot.launch.py` 彻底消除机型硬编码，并支持外部 `config:=<任意 robot.yaml 路径>`；
> 2. 整理并产出全仓唯一权威的对外话题、服务与数据类型总文档 `docs/architecture/interfaces/external_ros_api.md`。

---

## 0. 执行红线（必读）

1. **彻底清除 `robot.launch.py` 中的机型硬编码**：
   - 重构后的 `robot.launch.py` 严禁出现 `piper`、`stationlite`、`arm7_test`、`dual_arm_host`、`piper_external_host` 或硬编码的 `arms/` 形态目录。所有机型拓扑、模型路径、模式矩阵（`single`/`split` × `internal`/`external`）及运行默认参数全部由 `robot.yaml` 驱动。
2. **保留旧控制链配置兼容**：
   - 既有旧链文件 `unistackbot_bringup/config/{piper,stationlite,arm7_test}_{controllers,acceptance}.yaml` 原位保留不动（保证 `smoke_sim_control.sh` 与旧 `sim.launch.py`/`control.launch.py` 回归零破坏）。
   - 上一轮新增的平铺宿主配置（`piper_host_controllers.yaml`、`piper_joint_algorithm.yaml`、`piper_external_algorithm.yaml`、`stationlite_host_controllers.yaml`、`stationlite_{left,right,dual,external}_algorithm.yaml`）统一迁入 `config/robots/<robot>/` 子目录，避免重复留双份！
3. **保持全仓架构红线**：
   - 零跨包 `../`、零 ROS `unistackbot_common`、保持 `ulog`、**严禁删减 `README.md` 中的环境安装/ARM64 板卡部署/CycloneDDS 章节**。
4. **文档数据必须 100% 对账源码**：
   - `external_ros_api.md` 中的每个话题名、服务名、字段名、类型、QoS、默认频率、枚举整数值必须与仓内 `.msg`/`.srv` 及 `.cpp` 源码逐项核对，禁止凭空编造。

---

## 1. 阶段一：落地 `config/robots/<robot>/robot.yaml` 配置体系

### 1.1 配置目录与 Schema（`unistackbot.robot/1`）

在 `unistackbot_bringup/config/robots/` 下为全部 3 款仓内机型建立规范目录：

```text
unistackbot_bringup/config/robots/
  piper/
    robot.yaml
    controllers.yaml
    joint_algorithm.yaml
    external_algorithm.yaml
  stationlite/
    robot.yaml
    controllers.yaml
    left_algorithm.yaml
    right_algorithm.yaml
    dual_algorithm.yaml
    external_algorithm.yaml
  arm7_test/
    robot.yaml
    controllers.yaml
    joint_algorithm.yaml
    external_algorithm.yaml
```

每份 `robot.yaml` 统一遵循 Schema `unistackbot.robot/1`：

```yaml
schema: unistackbot.robot/1
robot: <机型名>

description:
  sim: "package://unistackbot_description/arms/<robot>/urdf/<robot>.urdf.xacro"
  real: ""   # 部署真机时填外部 RobotSystem xacro/urdf，或通过 launch 参数 real_description 覆盖

controllers_file: controllers.yaml   # 相对本 robot.yaml 所在目录（也支持绝对路径或 package://）

modes:
  single:
    internal:
      active: [<主宿主名>]
      inactive: [<待命宿主名...>]
    external:
      active: [<外部宿主名>]
      inactive: [<待命宿主名...>]
      overrides: {}   # 可选：按宿主名覆写 algorithm / private_config_path / state_publish_rate_hz 等参数
  # 若机型支持分开模式，再声明 split 段（如 stationlite）

runtime:
  default_backend: mock               # mock | mujoco | gz | real
  update_rate_hz: 500
  state_publish_rate_hz: 50.0
  estop_topic: /robot/emergency_stop
```

- `arm7_test` 的 7 轴关节限位（`min_pos`/`max_pos`）直接从 `unistackbot_description/arms/arm7_test/urdf/arm7_test_macro.xacro` 与 `arm7_test_ros2_control.xacro` 精确读取对齐，确保 `joint_algorithm.yaml` 与 `external_algorithm.yaml` 真实有效且可运行。
- 所有 `controllers.yaml` 中的 `private_config_path` 均按相对 `robot.yaml` 所在目录解析（支持相对路径、`package://` 与绝对路径）。

### 1.2 重构 `robot.launch.py` 与配置解析校验器

1. 在 `unistackbot_bringup/unistackbot_bringup/` 新增简洁的配置解析与校验模块（如 `robot_config.py`，附单元测试）：
   - 支持双入口定位 `robot.yaml`：
     - `config:=<路径>`（优先！支持任意外部产品仓或用户本地的 `robot.yaml`）
     - `robot:=<机型名>`（解析到 `unistackbot_bringup/config/robots/<robot>/robot.yaml`；若两者皆空或文件不存在则 fail-fast 列出可用机型）。
   - 解析 `package://<pkg>/<rel>` 路径（任意形态目录 `arms/`、`mobile_manipulators/`、`humanoids/` 均原生支持）。
   - 严格校验 `schema == "unistackbot.robot/1"`、所选 `mode` + `algorithm_mode` 存在、`active`/`inactive` 宿主名均在 `controllers.yaml` 中定义、`overrides` 指向合法宿主。
   - 参数优先级明确：**命令行参数 > `robot.yaml`（含 `modes.<mode>.<alg_mode>.overrides` 与 `runtime`）> `controllers.yaml` 原值**。
2. 重构 `unistackbot_bringup/launch/robot.launch.py`：
   - 新增 launch 参数 `config`（默认空，可与 `robot` 二选一）；
   - 通过 `robot_config.py` 装载并展开配置，**彻底删除 `robot.launch.py` 中全部机型/宿主硬编码分支**；
   - 确保 `unistackbot_bringup/CMakeLists.txt` 的 `install(DIRECTORY launch config ...)` 正确安装 `config/robots/` 及新 Python 模块。
3. 核查并清理全仓任何指向旧平铺 `*_host_controllers.yaml` / `*_external_algorithm.yaml` 的引用（如测试脚本或文档）。

---

## 2. 阶段二：编写全仓唯一权威对外接口文档 `docs/architecture/interfaces/external_ros_api.md`

新建 **`docs/architecture/interfaces/external_ros_api.md`**，面向外部算法作者、VLA/RL 接入者、测试与部署人员，逐项对照源码完整整理：

1. **文档定位与命名空间约定**：
   - 统一入口 `robot.launch.py` 参数表（`robot` / `config` / `backend` / `mode` / `algorithm_mode` / `algorithm` / `state_publish_rate_hz` / `real_description` / `use_rviz`）。
2. **现役对外 ROS 话题总表**：
   - 逐项列明：话题名、方向（订阅/发布）、完整消息类型、QoS 策略、默认频率、生产者/消费者、语义说明；
   - 覆盖：`/<host>/command`、`/<host>/state`、`/robot/emergency_stop`（及 `estop_topic` 配置）、`/joint_states`、`/dynamic_joint_states`、`/ee_state`、`/supervisor/alerts`、`/tf`、`/tf_static`、`/clock`。
3. **现役对外 ROS 服务总表**：
   - 控制与恢复：`/<host>/submit_command`、`/<host>/command_receipt`、`/<host>/recover`、`/<host>/emergency_stop`（明确标注当前为对外预留接口、内部动作待安全批次实现、且遵循不断使能与逐关节策略原则）；
   - 官方控制器切换：`/controller_manager/list_controllers`、`/controller_manager/switch_controllers`；
   - 仿真控制服务：`/sim_control/reset`、`/sim_control/pause`、`/sim_control/resume`、`/sim_control/step`、`/sim_control/set_joint_state`、`/sim_control/set_feedback_valid`。
4. **核心数据类型逐字段手册**（对照 `.msg`/`.srv` 原文件，标明字段类型、物理单位、流式缺省补齐规则与约束）：
   - `unistackbot_interface/msg/Command`
   - `unistackbot_interface/msg/ControlIdentity`
   - `unistackbot_interface/msg/InterfaceReference`
   - `unistackbot_interface/msg/EndEffectorTarget` & `EndEffectorOffset`
   - `unistackbot_interface/msg/ControlState`
   - `unistackbot_interface/msg/PlanFinalState`
   - `unistackbot_interface/msg/SystemAlert`
   - `unistackbot_interface/srv/{SubmitCommand, CommandReceipt, Recover, EmergencyStop}`
   - `unistackbot_sim_control/srv/{SetJointState, SetFeedbackValid}`
5. **完整枚举与错误码速查表**（对照 `contract_version.hpp` 与 ROS 接口精确对齐）：
   - `Command.cmd_type`（0..12，含 `12 = kDirectReference`）
   - `InterfaceReference.channel`（0..3）
   - `ControlState.controller_state`（0..4）与 `stop_phase_state`（0..4）
   - `SubmitCommand.admission`（0..2）与 `reason_code`（0, 11..21）
   - `PlanFinalState.error_code`（0..5）
   - `estop_policies` 词表（`hold_position` / `zero_velocity` / `zero_effort` / `delegate_to_algorithm`）
6. **机器人配置文件规范（`unistackbot.robot/1`）简要说明**：
   - 给出完整最小 `robot.yaml` 样例、字段说明、优先级规则，以及如何从仓外路径用 `config:=/path/to/robot.yaml` 启动自定义机器人。
7. **附录：旧控制链 / 产品兼容接口清单（Legacy）**：
   - 明确列出 `JointCommand`、`CartesianControl`、`CartesianMotionStatus`、`RobotStatus`、`MotorStatus`、`CollisionStatus`、`WrenchStatus`、`WheelTwist`、`PlanStatus`、`MotorInhibitPolicy`、3 个规划 Action 及 `/sdk/*` 服务属于旧链或 `mos_compat` 产品兼容面，与现役标准接口清晰隔离。

同步更新入口链接：`README.md`（不删环境搭建章节）、`CLAUDE.md`、`docs/README.md`、`docs/architecture/interfaces/README.md`、`docs/guides/sim2real_backend_guide.md`。

---

## 3. 阶段三：本地分批提交与全维度验收（严禁 `git push`，严禁动 `dev`/`main`）

建议拆为 2 笔本地提交（在 `unistackbot_22.04`，顺带包含当前工作区已标记 P4 审核通过的 `docs/architecture/plans/README.md` 与本任务单）：
1. `feat(bringup): 落地 robots/<robot>/robot.yaml 分层配置并消除 robot.launch.py 机型硬编码`
2. `docs(interfaces): 整理对外话题、服务与数据类型权威总文档并同步配置指南`

### 必跑验收命令

```bash
# 1. 静态检查：零跨包 ../、robot.launch.py 零机型硬编码、3 套 robot.yaml 齐全
! grep -rn '\.\./' --include='CMakeLists.txt' --exclude-dir=.git .
! grep -nE 'stationlite|piper_external_host|dual_arm_host|/arms/' unistackbot_bringup/launch/robot.launch.py
test -f unistackbot_bringup/config/robots/piper/robot.yaml
test -f unistackbot_bringup/config/robots/stationlite/robot.yaml
test -f unistackbot_bringup/config/robots/arm7_test/robot.yaml
test -f docs/architecture/interfaces/external_ros_api.md

# 2. robot_config 解析器离线单测（覆盖 3 款仓内机型 + 外部独立 config:= 临时路径 + 非法 schema/模式拒启）
python3 -m unittest discover -s unistackbot_bringup/test -v

# 3. 双档独立前缀构建（20 纯框架包 & 21 全量包）
source /opt/ros/humble/setup.bash
rm -rf /tmp/unistackbot_p5_pure /tmp/unistackbot_p5_full
colcon --log-base /tmp/unistackbot_p5_pure/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --packages-skip mos_compat \
  --build-base /tmp/unistackbot_p5_pure/build \
  --install-base /tmp/unistackbot_p5_pure/install

colcon --log-base /tmp/unistackbot_p5_full/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --build-base /tmp/unistackbot_p5_full/build \
  --install-base /tmp/unistackbot_p5_full/install

# 4. 全部端到端回归 + 新增 arm7_test 与外部 config:= 路径实测
source /tmp/unistackbot_p5_full/install/setup.bash
bash test/verify_unified_access.sh
bash test/verify_host_sim2real.sh
bash test/verify_host_morphology_switch.sh
bash test/smoke_sim_control.sh
# 另实测：
# (a) robot.launch.py robot:=arm7_test backend:=mock 启动并经 demo_host_client.py 下发目标跟踪到位
# (b) 将一份 robot.yaml 复制到 /tmp 外部目录并用 config:=/tmp/.../robot.yaml 启动，验证仓外配置零改框架直接跑通
```

完成后汇报：2 笔提交清单、`git status --short`（期望空）、静态与 `robot_config` 单测结果、双档 20/21 包构建结果，以及 4 条回归脚本 + `arm7_test` + 外部 `config:=` 实测结果。
