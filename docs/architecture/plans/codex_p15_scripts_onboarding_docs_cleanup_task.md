# Codex P15 任务单：脚本体系整理、外部开发者上手手册与 MOS 旧文档彻底清理（收官批次）

> 目标分支：`unistackbot_22.04`（基于 P14 已通过审核的 `7cff4d1`）
> 协作纪律：仅本地分批提交，**严禁执行 `git push`**，严禁修改 `dev` / `main` 分支；本轮为工程化收官批次，**不触碰框架 C++ 核心代码与通信契约**。

---

## 一、背景与目标

经过 P0–P14 演进，UniStackBot 核心架构已完全收敛为：
- 20 个纯通用框架包 + 1 个单向产品示范包 `mos_compat`；
- 唯一启动入口 `robot.launch.py` + `config/robots/<robot>/robot.yaml`（支持仓外 `config:=` 零改动接入）；
- 统一宿主 `AlgorithmHost` + ABI v5 + 零 ROS `AlgorithmRuntime` + `inline_rt` / `async_worker`；
- 协议中立的多通道 + 非关节传感器 `RobotSystem`（6 硬件包 + `RobotSystem` 编译零告警）；
- 1kHz 零分配 RT MCAP 黑匣子、`supervisor_node`、`rt_machine_check.py` 与 `qualify_algorithm_plugin`；
- 4 款机型（`piper` / `stationlite` / `arm7_test` / 24 轴 `r1_pro`）全通 `mock` + `MuJoCo`。

当前面向外部开发者开源/交付前仅剩最后 3 项外围整理工作（收官）：
1. **脚本体系整理**：`test/` 根目录下平铺 32 个新旧混杂文件（含 10 个已失效的旧控制链测试/压测脚本），`unistackbot_demo/` 残留 10 个依赖已退役 `joint_stream_controller`/`cartesian_motion_controller` 的死脚本。需重组为清晰分层结构，并提供一键全量验收入口 `test/run_all.sh`。
2. **MOS 及旧历史文档彻底清理（用户已拍板方案 B）**：直接从 `docs/` 删除所有 MOS 专属文档及 2026-11 旧 D0–D3 迁仓/探针/评审/旧控制器过时文档（**不迁入 `mos_compat/docs/`**，Git 历史完整保留），使 `docs/` 成为 100% 纯净的通用 UniStackBot 文档树，全仓 Markdown 断链清零。
3. **外部开发者上手手册**：新增端到端外部上手指南 [docs/guides/getting_started.md](../../guides/getting_started.md)，同步刷新 `robot_import_sop.md`、`controller_config_guide.md`、`docs/README.md`、`README.md`、`CLAUDE.md` 与各包 `README.md`，让外部工程师 15 分钟跑通全部闭环并零改动接入自己的机器人与算法。

---

## 二、红线与硬约束

1. **框架核心零改动**：严禁修改以下核心源码目录：`unistackbot_common/`、`unistackbot_algorithm/`、`unistackbot_hardware/`、`unistackbot_robot_system/`、`unistackbot_sim_control/`、`unistackbot_controller/`、`unistackbot_interface/`、`unistackbot_description/`、`unistackbot_bringup/launch/robot.launch.py`、`unistackbot_bringup/unistackbot_bringup/`、`unistackbot_bringup/scripts/`。
2. **包数量不变**：保持纯框架 **20 包**、全量（含 `mos_compat`）**21 包**独立前缀构建全部通过；硬件 6 包 + `unistackbot_robot_system` 保持 **0 字节编译告警**。
3. **`README.md` 环境章节铁律**：根目录 `README.md` 中 Ubuntu 22.04 / ROS 2 Humble 环境安装、ARM64 / RK3576 交叉或板端部署、CycloneDDS 配置三个章节必须**逐字节保留**，不得删减或改写。
4. **全仓断链清零**：完成清理与重组后，通过自动化脚本扫描全仓所有 `.md` 文件（排除 `.git/`），所有相对路径链接（文件、目录、锚点前的路径）失效数必须为 **0**。
5. **10 条端到端回归全部通过**：重组后的 `bash test/run_all.sh` 必须串行跑通全部 10 条 E2E 验收脚本，退出码为 0。

---

## 三、详细执行任务

### 任务 1：脚本体系重组与死脚本清理（建议提交 1）

#### 1.1 重组 `test/` 目录结构
将 `test/` 整理为如下清晰层级：

```text
test/
├── run_all.sh                              # 新增：一键执行全部 10 条 E2E 验收并打印汇总表
├── README.md                               # 新增：测试/压测脚本索引与运行说明
├── e2e/                                    # 10 条现役端到端验收脚本
│   ├── smoke_sim_control.sh
│   ├── verify_host_sim2real.sh
│   ├── verify_host_morphology_switch.sh
│   ├── verify_unified_access.sh
│   ├── verify_real_estop_loopback.sh
│   ├── verify_flight_recorder.sh
│   ├── verify_r1_pro_multimorphology.sh
│   ├── verify_supervisor.sh
│   ├── verify_inline_rt.sh
│   ├── verify_arm7_mujoco.sh
│   └── lib/                                # 10 个共享测试库/断言模块
│       ├── host_test_common.sh
│       ├── host_closed_loop.py
│       ├── smoke_sim_control.py
│       ├── unified_access.py
│       ├── real_estop.py
│       ├── flight_recorder_check.py
│       ├── r1_pro_multimorphology.py
│       ├── supervisor_check.py
│       ├── inline_rt_check.py
│       └── arm7_mujoco_check.py
├── bench/                                  # 现役 Linux RT 调优与负载工具
│   ├── rt_tune_boot.sh
│   └── cpu_load.py
├── fixtures/
│   └── real_udp_loopback/                  # 保留：UDP 环回测试夹具（供 verify_real_estop_loopback & verify_supervisor）
└── results/                                # 保留：历史 RT 基准实测记录（供 rt_tune_boot.sh 与 linux_rt_guide.md 溯源）
```

路径适配要求：
- 更新 `test/e2e/lib/host_test_common.sh` 及全部 10 条 `test/e2e/*.sh` 中的相对路径解析：
  - `e2e_dir` 指向 `test/e2e/`，`lib_dir` 指向 `test/e2e/lib/`，`test_dir` 指向 `test/`，`repo_root` 指向仓库根目录，`workspace` 指向 ROS 工作空间根目录；
  - `PYTHONPATH` 注入 `test/e2e/lib`（及 `unistackbot_demo/scripts` 等原有路径），确保在**任意工作目录**下执行 `bash test/e2e/verify_*.sh` 或 `bash test/run_all.sh` 均能正确找到 `lib/*.py` 和 `test/fixtures/real_udp_loopback/`；
  - `test/bench/rt_tune_boot.sh` 保持原有 `--disable-rt-throttle` / `--restore-rt-throttle` 与 sysfs 调优逻辑，核对内部注释路径引用同步更新。
- 彻底删除以下 **10 个已失效的旧控制链脚本**及对应死夹具（均硬编码已退役的 `control.launch.py` / `sim.launch.py` / `joint_stream_controller` / `cartesian_motion_controller` / `base_velocity_controller`）：
  - `test/verify_robot.sh`、`test/verify_motion.py`
  - `test/fault_injection.sh`、`test/fault_inject_bed.py`
  - `test/test_base_controller.sh`、`test/base_controller_bed.py`、`test/fixtures/diffbot/`
  - `test/check_fk_tf.sh`
  - `test/rt_chain_bench.sh`、`test/rate_matrix_bench.sh`、`test/rate_matrix_metrics.py`
- 新增 `test/run_all.sh`（具可执行权限 `chmod +x`）：
  - 支持 `--list`（列出 10 条 E2E 脚本名称）、`--only <pattern>`（按名称过滤）、`--skip <pattern>`（跳过匹配项）；
  - 逐条串行执行 `test/e2e/` 下 10 条验收脚本（每条自动记录耗时、退出码与日志路径），最终打印清晰的汇总表（名称 / 状态 / 耗时 / 日志），任一失败返回非零退出码。
- 新增 `test/README.md`：说明 `run_all.sh`、`e2e/` 10 条验收项各自覆盖的架构能力、`bench/` RT 工具与 `fixtures/` 用途。

#### 1.2 清理 `unistackbot_demo/` 旧控制器死脚本并补齐统一宿主弧度关节流示例
- **保留现役统一宿主示例（2 个）**：
  - `unistackbot_demo/scripts/demo_host_client.py`
  - `unistackbot_demo/scripts/demo_external_algorithm.py`
- **新增统一宿主连续弧度关节流示例（1 个）**：
  - 新增 `unistackbot_demo/scripts/demo_joint_stream.py`（具可执行权限，承接原 `demo_motion.py` 的连续弧度关节流演示能力，但完全基于统一 `AlgorithmHost` 契约 `/<host>/command` + `/<host>/state`，不引入任何旧控制器依赖）：
    - 命令行参数：`--host`（默认 `piper_host`）、`--hz`（默认 `50.0`，支持高频如 `200.0`）、`--duration`（默认 `6.0` 秒）、`--amplitude`（默认 `0.15` rad，对非 rad 轴如 `gripper` 自动按保守小幅或只动指定 `--joints`）、`--joints`（可选逗号分隔子集，默认跟随宿主 `command_resources` / 观测位）、`--cmd-type`（`joint_servo` 默认即 `cmd_type=0`，或 `direct_ref` 即 `cmd_type=12` 适配 `external_algorithm_adapter`）；
    - 启动时先从 `/<host>/state` 读取当前已锚定的实测位置作为基准（绝不从 0 跳变），按平滑正弦过渡连续发布弧度点流，结束前平滑回到起始位姿并检查最终跟踪误差；
    - 全程机型无关，可直接复用 `demo_host_client.py` 中的 `HostClient`（支持 `piper_host`、`piper_external_host`、`left_arm_host`、`arm7_test_host`、`whole_body_host` 等任意 `AlgorithmHost` 实例）。
- **删除全部依赖已退役控制器/`JointCommand` 的死示例**：
  - `unistackbot_demo/src/demo_joint_fullrate.cpp`
  - `unistackbot_demo/scripts/demo_cartesian.py`
  - `unistackbot_demo/scripts/demo_motion.py`
  - `unistackbot_demo/scripts/demo_points_playback.py`
  - `unistackbot_demo/scripts/demo_teleop_joint.py`
  - `unistackbot_demo/scripts/demo_teleop_key.py`
  - `unistackbot_demo/scripts/minimal/`（整目录）
  - `unistackbot_demo/scripts/arm7_test_arm/`（整目录）
  - `unistackbot_demo/scripts/stationlite_arm/`（整目录）
- 精简 `unistackbot_demo/CMakeLists.txt` 与 `unistackbot_demo/package.xml`：移除不再使用的 C++ 编译目标（`demo_joint_fullrate`、`TinyXML2`、`rclcpp`、`geometry_msgs`、`sensor_msgs`、`ament_index_cpp`、`rcl_interfaces`）和已删脚本的 `install(PROGRAMS ...)`，干净安装 `demo_host_client.py`、`demo_external_algorithm.py` 与 `demo_joint_stream.py`（保持 `unistackbot_demo` 包完整可构建且三个脚本均可通过 `ros2 run unistackbot_demo <script>` 调用）。
- 重写 `unistackbot_demo/README.md`：聚焦统一宿主三件套：`demo_host_client.py`（单点/事务/急停/恢复客户端）、`demo_joint_stream.py`（连续弧度关节流示例，支持平滑 `joint_servo` 与直推 `direct_ref`）、`demo_external_algorithm.py`（外部闭环算法接入示例）。

#### 1.3 工具包与 MoveIt 配置说明收口
- 核对 `unistackbot_tool/scripts/` 下 6 个现役工具脚本的可执行权限，更新 `unistackbot_tool/README.md`：
  - 突出 `rt_machine_check.py`（机台体检 + WCET 压测）、`inspect_flight_mcap.py`（RT MCAP 黑匣子检核）、`record_verify.sh`（v1.2 自动宿主发现录制）、`robot_dissect.py`、`check_effort_flips.py`、`convert_points_v0_v1.py`；
  - 移除对已删除 `demo_points_playback.py` 与旧 `joint_stream_controller`/`cartesian_motion_controller` 的过时引用。
- 更新 `unistackbot_moveit_config/README.md`：保留包与配置资产（不破坏 20/21 包列表），在顶部增加醒目的状态声明，说明本包为历史 MoveIt2 / JTC 试点参考资产，尚未迁移至统一入口 `robot.launch.py` 与 `AlgorithmHost`，避免外部开发者误照旧 `control.launch.py` 指令执行。

---

### 任务 2：彻底清理 `docs/` 中 MOS 与过时历史文档（方案 B，建议提交 2）

按用户拍板的**方案 B**：直接从 `docs/` 删除所有 MOS 专属文档与已淘汰的 D0–D3 历史草稿/报告/旧链文档（**不复制到 `mos_compat/docs/`**，全部可通过 Git 历史追溯）。

#### 2.1 必须删除的目录与文件清单
1. **整目录删除**：
   - `docs/architecture/history/`（58 份 2026-11 旧快照、MOS 探针、D0–D3 草稿及旧 `CLAUDE.md` 副本）
   - `docs/architecture/reports/`（7 份 MOS / D2 / D3 / M1 / MAINT-1 / 旧 `arm_controller` 评审报告）
   - `docs/sim/`（4 份硬编码 `r1_7a`、`control.launch.py`、`joint_stream_controller`、`cartesian_motion_controller`、`verify_robot.sh` 的旧仿真文档，能力已由 `docs/guides/sim2real_backend_guide.md` 与 `docs/architecture/interfaces/external_ros_api.md` 完整覆盖）
2. **从 `docs/architecture/interfaces/` 删除 MOS 兼容与已被 `external_ros_api.md` 取代的旧 v1/v2 草案**：
   - `docs/architecture/interfaces/mos_sdk_external_baseline_c54fc11.json`
   - `docs/architecture/interfaces/mos_sdk_external_baseline_c54fc11.md`
   - `docs/architecture/interfaces/mos_sdk_external_compatibility_contract.md`
   - `docs/architecture/interfaces/migration_change_list_v1.md`
   - `docs/architecture/interfaces/configuration_ownership_and_composition.md`
   - `docs/architecture/interfaces/robot_control_ros_api_v1.md`
   - `docs/architecture/interfaces/robot_configuration_schema_v1.md`
3. **从 `docs/architecture/reference/` 删除 MOS 专属与旧瘦身盘点文档**：
   - `docs/architecture/reference/mos_original_architecture_tradeoffs.md`
   - `docs/architecture/reference/mos_s0b_field_capture_guide.md`
   - `docs/architecture/reference/repository_slimming_review_2026-11-05.md`
4. **检查 `docs/architecture/design/`**：
   - 保留 `p2a_universal_host_sim2real_design.md`、`p4_unified_entrypoint_and_algorithm_access_design.md`、`torso_multidof_design.md`、`robot_control_architecture_baseline_v1.0.md`、`README.md`；清理其中指向已删 `history/`、`reports/` 或 `mos_*` 文件的断链。

#### 2.2 刷新保留的索引文档
- 同步更新以下索引文件，移除所有指向已删目录/文件的链接，使每份文档都反映当前纯通用框架（ABI v5、20 框架包 + `mos_compat`、`robot.launch.py`、`AlgorithmHost`）：
  - `docs/README.md`
  - `docs/architecture/README.md`
  - `docs/architecture/design/README.md`
  - `docs/architecture/interfaces/README.md`（明确 `external_ros_api.md` 为对外唯一权威；保留 `control_algorithm_contract_v1.md` 与 `lifecycle_and_safety_contract_v1.md` 并注明当前实现已演进至 ABI v5）
  - `docs/architecture/reference/README.md`
- 核查 `docs/bus/` 与 `docs/guides/` 中保留文档（如 `linux_rt_guide.md`、`ik_validation_playbook.md`、`sim2real_backend_guide.md`、`writing_control_algorithm_plugin.md`），修正其中因本轮脚本移动（`test/bench/rt_tune_boot.sh`、`test/e2e/verify_*.sh`）或删文档（`docs/sim/`、`docs/architecture/history/`）引起的任何断链或过时路径。

---

### 任务 3：编写外部开发者上手手册并同步主文档与规则（建议提交 3）

#### 3.1 新增外部开发者上手手册 `docs/guides/getting_started.md`
面向**第一次接触 UniStackBot 的外部机器人/算法工程师**，按“从零到跑通、从仿真到真机、从内置到自定义”的真实使用路径编写，章节清晰、每条命令均可直接复制执行：

1. **框架 3 分钟全景**：
   - 一图/一表讲清架构边界：通用控制核心（`AlgorithmHost` + 零 ROS `AlgorithmRuntime`）↔ 硬件契约（`RobotSystem` / `SimControlHardware` / MuJoCo / Gazebo）↔ 算法接入双路径（外部 ROS Topic / 内部 C++ ABI v5 插件）。
2. **环境准备与编译**：
   - 指引查看根目录 [README.md](../../README.md) 的 Ubuntu 22.04 + ROS 2 Humble / ARM64 / CycloneDDS 环境安装；
   - 给出**纯通用框架 20 包**（`--packages-skip mos_compat`）与**全量 21 包**构建命令，以及零 ROS 独立构建 `unistackbot_common` / `unistackbot_algorithm_runtime` 示例。
3. **快速体验 4 款内置机型（Sim-to-Real 同构入口）**：
   - `piper`（6 轴+夹爪，`mock` / `mujoco` / `gz`）
   - `stationlite`（双臂 12 轴，`mode:=split` ↔ `mode:=single` 严格热切）
   - `arm7_test`（7 轴冗余臂，`mock` / `mujoco`）
   - `r1_pro`（24 轴轮式双臂，`mode:=split` 四宿主并发 ↔ `mode:=single` 全身合一，位置+速度混通道与混合急停）
   - 给出 `demo_host_client.py`、`demo_joint_stream.py`（连续弧度关节流）与 `demo_external_algorithm.py` 的实际调用命令，以及如何运行 `bash test/run_all.sh` 一键自检。
4. **零改动框架核心：接入你自己的自定义机器人（仓外 `config:=`）**：
   - 给出最小可运行的仓外目录结构（`robot.yaml` + `controllers.yaml` + `algorithms/*.yaml` + `urdf/robot.xacro`）；
   - 展示直接通过 `ros2 launch unistackbot_bringup robot.launch.py config:=/abs/path/to/robot.yaml backend:=mock` 启动，不修改仓库内任何一行代码；
   - 说明配置优先级（CLI > `robot.yaml` > 默认值）与单宿主/多宿主分域配置要点。
5. **接入你自己的控制算法（两条路径如何选）**：
   - **路径 A：外部进程（Python / PyTorch / VLA / RL）**：走 `external_algorithm_adapter`，通过 `/<host>/state` 读观测、向 `/<host>/command` 发 `Command`（含 `direct_refs` 多通道参考 + TTL + 断流保持），链接至 [external_ros_api.md](../interfaces/external_ros_api.md)；
   - **路径 B：内部 C++ ABI v5 实时插件**：实现 `ControlAlgorithm` 6 方法，说明 `async_worker`（默认）与 `inline_rt`（零延迟，默认 50% 预算且多宿主总和 ≤ 50%）的选型门槛，以及上线前必跑的 `qualify_algorithm_plugin` 三关准入（含 `--check-rt-safe` 零堆分配 + 2× 安全余量验证），链接至 [writing_control_algorithm_plugin.md](../../guides/writing_control_algorithm_plugin.md)。
6. **走向真机与排障必备工具箱**：
   - **机台 RT 体检**：`ros2 run unistackbot_tool rt_machine_check.py --preflight --cpus 0,1,2` 与 `test/bench/rt_tune_boot.sh`（含 `isolcpus` 核分配说明与 `sched_rt_runtime_us` 显式 opt-in 警示）；
   - **安全急停与两步恢复**：不断使能、逐资源策略（`hold_position` / `zero_velocity` / `zero_effort` / `delegate_to_algorithm`）、先撤除急停再 `/<host>/recover`；
   - **整机健康聚合**：`use_supervisor:=true` 订阅 `/supervisor/alerts`（HOST / DEVICE / BUS 三域错误码）；
   - **1kHz RT 黑匣子排障**：开启 `flight_recorder`、急停/保护自动落盘与 `/<host>/dump_flight_recorder` 手动落盘、`inspect_flight_mcap.py` 离线解析与 Foxglove/PlotJuggler 兼容说明；
   - **常用清场与排障**：`ros2 run unistackbot_bringup chain_clean.sh` 及常见问题速查。

#### 3.2 刷新过时指南与顶层导航
- 刷新 `docs/guides/robot_import_sop.md`：去除旧 `control.launch.py` / `sim.launch.py` / `joint_stream_controller` / `verify_robot.sh` 与 MOS 残留表述，对齐 `config/robots/<robot>/robot.yaml`（或仓外 `config:=`）+ `robot.launch.py` + `robot_dissect.py` 的现役导入流程。
- 刷新 `docs/guides/controller_config_guide.md`：去除已退役的 4 个旧流派控制器配置，改为现役 `AlgorithmHost` + `robot.yaml` + `controllers.yaml` + `algorithms/*.yaml`（含 `execution_mode`、`inline_rt_budget_us`、`emergency_stop_policies`、`flight_recorder`、`supervisor`）权威配置指南。
- 更新 `README.md`：
  - 在文档导航/快速上手位置醒目链接 [外部开发者上手手册](../../guides/getting_started.md) 与 [测试脚本索引](../../../test/README.md)；
  - 更新所有迁移后的脚本路径（`test/run_all.sh`、`test/e2e/verify_*.sh`、`test/bench/rt_tune_boot.sh`）；
  - **严格逐字节保留** Ubuntu 22.04/ROS 2 Humble 环境安装、ARM64、CycloneDDS 三个章节。
- 更新 `CLAUDE.md`：
  - 同步脚本路径（`test/run_all.sh`、`test/e2e/`、`test/bench/`）与 `docs/` 精简后的文档入口；
  - 移除对已删 `docs/architecture/history/`、`docs/architecture/reports/` 及旧 `demo_motion.py` 等的引用。
- 纳入本任务单 `docs/architecture/plans/codex_p15_scripts_onboarding_docs_cleanup_task.md`，并在 `docs/architecture/plans/README.md` 将 P15 状态更新为 `（待独立审核）`（保留 P14 `已通过审核`）。

---

## 四、验收标准（全部实测并保留证据）

### 4.1 静态检查与红线核验
1. **核心代码零改动**：`git diff --stat 7cff4d1..HEAD -- unistackbot_common unistackbot_algorithm unistackbot_hardware unistackbot_robot_system unistackbot_sim_control unistackbot_controller unistackbot_interface unistackbot_description unistackbot_bringup/launch/robot.launch.py unistackbot_bringup/unistackbot_bringup unistackbot_bringup/scripts` 必须为空。
2. **MOS 旧文档清零**：
   - `docs/architecture/history/`、`docs/architecture/reports/`、`docs/sim/` 均不存在；
   - `find docs -iname '*mos*'` 命中数为 **0**（除 `docs/architecture/plans/` 中历史任务单记录的客观边界说明外，或按文件名零命中）；
   - `unistackbot_products/mos_compat/` 未被复制塞入旧 `docs/`（按方案 B）。
3. **死脚本清零**：
   - `test/` 根目录仅保留 `run_all.sh`、`README.md` 及 `e2e/`、`bench/`、`fixtures/`、`results/` 四个子目录；
   - `unistackbot_demo/scripts/` 仅保留 `demo_host_client.py`、`demo_joint_stream.py` 与 `demo_external_algorithm.py`，`unistackbot_demo/src/` 不存在。
4. **全仓 Markdown 断链检查（必须 0 失效）**：
   - 运行 Python 脚本扫描仓库内全部 `.md` 文件（排除 `.git/`），校验每个相对路径 Markdown 链接 `链接文本与括号内的路径`（剥离 `#anchor` 与 `http(s)://` / `mailto:` / `file://`）指向的目标文件或目录真实存在，输出 `BROKEN=0`。
5. **既有架构红线复核**：
   - 全仓 `CMakeLists.txt` 跨包 `../` 为 0；
   - `robot.launch.py` 机型硬编码为 0；
   - `RobotSystem` UDP 私有符号为 0；
   - `README.md` 环境安装 / ARM64 / CycloneDDS 三个章节与 `7cff4d1` 逐字节一致。

### 4.2 双档构建与单测（保留旧目录清理后的磁盘余量）
- 先清理过旧的 `/tmp/unistackbot_p10_*`～`/tmp/unistackbot_p13_*`（保留或覆盖到 `/tmp/unistackbot_p15_pure` 与 `/tmp/unistackbot_p15_full`），确认磁盘空间充足。
- 独立前缀纯框架构建（20 包，`--packages-skip mos_compat`）：退出码 0。
- 独立前缀全量构建（21 包）：退出码 0。
- 两档构建中硬件 6 包 + `unistackbot_robot_system` 共 14 份 `stderr.log` 全部为 **0 字节**。
- 单元测试全部通过：`robot_config`（11/11）、`universal_host_bindings`、`bus_registry`、`robot_system_multichannel`、`sim_channels`。
- 验证 `test/run_all.sh --list` 输出全部 10 条 E2E 脚本，验证 `bash test/bench/rt_tune_boot.sh --help` 或语法检查通过，验证 `ros2 run unistackbot_demo demo_host_client.py --help`、`demo_joint_stream.py --help` 与 `demo_external_algorithm.py --help` 正常退出；并在 `piper` `backend:=mock` 下实测运行一次 `demo_joint_stream.py`（至少覆盖 `piper_host` 的 `--cmd-type joint_servo` 与 `piper_external_host` 的 `--cmd-type direct_ref`，确认运动跟踪并平滑回位，退出码为 0）。

### 4.3 一键全量端到端验收
- 在独立纯框架（或全量）安装前缀下，运行：
  ```bash
  bash test/run_all.sh
  ```
- 要求全部 **10/10** 条 `test/e2e/` 端到端验收脚本通过（退出码均为 0），汇总表输出 10 PASS / 0 FAIL：
  1. `smoke_sim_control.sh`
  2. `verify_host_sim2real.sh`
  3. `verify_host_morphology_switch.sh`
  4. `verify_unified_access.sh`
  5. `verify_real_estop_loopback.sh`
  6. `verify_flight_recorder.sh`
  7. `verify_r1_pro_multimorphology.sh`
  8. `verify_supervisor.sh`
  9. `verify_inline_rt.sh`
  10. `verify_arm7_mujoco.sh`
- 额外测试从非仓库目录（如 `cd /tmp && bash <repo>/test/e2e/smoke_sim_control.sh`）调用单条脚本也能正确解析相对路径并通过。

---

## 五、提交要求

1. 建议按 3 笔本地提交落盘（仍在 `unistackbot_22.04` 分支）：
   - Commit 1：`refactor(scripts): 重组 test 目录、新增 run_all.sh 并清理旧链 demo 与测试死脚本`
   - Commit 2：`docs(cleanup): 按方案 B 清除 docs 中 MOS 与旧历史文档并更新文档索引`
   - Commit 3：`docs(guides): 新增外部开发者上手手册 getting_started.md 并同步配置与主文档`
2. 完成后确保 `git status --short` 为空，`dev`（`94f3614`）与 `main`（`d225c39`）指针不变，**严禁 `git push`**。
3. 保留 `/tmp/unistackbot_p15_pure/`、`/tmp/unistackbot_p15_full/` 及验收日志供独立审核，并输出简洁真实的执行报告。
