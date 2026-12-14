# Codex P16 任务单：`AlgorithmHost` → `UnifiedController` 正式重命名、经典 ROS 实例名统一与连续弧度流示例

> 目标分支：`unistackbot_22.04`（基于 P15 已通过审核的 `5b5a5f1`）
> 协作纪律：仅本地分批提交，**严禁执行 `git push`**，严禁修改 `dev` / `main` 分支。

---

## 一、背景与用户拍板决议

P15 收官后，用户就对外品牌与开发者直觉做出两项最终拍板，并补充一项演示脚本需求：
1. **A 层正式更名**：将 `ros2_control` 通用控制器从 `AlgorithmHost` 正式重命名为 **`UnifiedController`**（对齐 `UniStackBot` 定位与 `ros2_control` `XxxController` 社区习惯），**不保留旧名双别名**（贯彻 P14 不留双轨原则）。
2. **B 层实例名采用经典 ROS `*_controller` 后缀**：将仓内 4 款内置机型与 UDP 环回夹具的控制器实例名统一从 `*_host` 改为 `*_controller`（使对外话题前缀直观变为 `/piper_controller/command`、`/left_arm_controller/state`、`/chassis_controller/command`、`/whole_body_controller/recover` 等）。
3. **补齐连续弧度关节流示例**：在 `unistackbot_demo/scripts/` 新增基于 `UnifiedController` 的 `demo_joint_stream.py`，补足 P14/P15 退役旧链 `demo_motion.py` 后用户一键发送连续弧度点流的日常调试与演示能力。
4. **全仓同步更新文档**：代码、配置、测试、工具与文档保持 100% 一致，Markdown 断链保持为 0。

---

## 二、红线与零破坏边界

1. **零 ABI 破坏**：严禁修改 `unistackbot_algorithm/control/`（ABI v5 契约与 `ControlAlgorithm`）、`unistackbot_controller/runtime/`（零 ROS `AlgorithmRuntime`）、`unistackbot_common/`、6 个硬件包 `unistackbot_hardware/*`、`unistackbot_robot_system/`、`unistackbot_sim_control/`、`unistackbot_description/` 的功能逻辑与二进制布局（仅允许更新 `EmergencyStop.srv` 注释等纯注释文本，不得改动任何 `.msg`/`.srv` 字段名与类型）。
2. **不改 `supervisor_node` 既有 ROS 参数键与错误码语义**：`supervisor_node` 可继续通过现有 `hosts` 参数接收任意控制器名列表（如 `['left_arm_controller', 'chassis_controller']`），保持 `ErrorState` 枚举值与 `robot.yaml` schema `unistackbot.robot/1` 结构不变。
3. **`README.md` 受保护章节铁律**：根目录 `README.md` 中的 Ubuntu 22.04 / ROS 2 Humble 环境安装、ARM64、CycloneDDS 三个章节必须**逐字节保留**。
4. **包数量与硬件零告警**：纯框架 20 包与全量 21 包独立前缀构建全部通过；硬件 6 包 + `unistackbot_robot_system` 共 14 份 `stderr.log` 保持 **0 字节**。
5. **全仓 Markdown 断链为 0**：保留历史执行任务单 `docs/architecture/plans/codex_p0..p15_*.md` 原貌（历史记录不改写，仅同步 `plans/README.md` 与现役文档）。

---

## 三、完整命名对照表（单一权威）

### 3.1 A 层：代码、插件与库名

| 维度 | 原名 | 新名 |
|---|---|---|
| C++ 类全名 | `unistackbot_controller::AlgorithmHost` | `unistackbot_controller::UnifiedController` |
| pluginlib 插件名 | `unistackbot_controller/AlgorithmHost` | `unistackbot_controller/UnifiedController` |
| 源码目录 | `unistackbot_controller/algorithm_host/` | `unistackbot_controller/unified_controller/` |
| 头文件 / 源文件 | `algorithm_host_controller.hpp` / `.cpp` | `unified_controller.hpp` / `.cpp` |
| pluginlib XML | `algorithm_host.xml` | `unified_controller.xml` |
| 共享库 Target | `algorithm_host` | `unified_controller` |
| 测试可执行文件 | `test_host_bindings`（或保留并重命名为 `test_unified_controller_bindings`） | 保持 CTest 可运行且命名清晰 |

### 3.2 B 层：内置机型与测试夹具控制器实例名

| 机型 / 夹具 | 原实例名 | 新实例名（即 `/<name>/command`、`/name/state` 前缀） |
|---|---|---|
| `piper` | `piper_host` / `piper_external_host` | `piper_controller` / `piper_external_controller` |
| `arm7_test` | `arm7_test_host` / `arm7_test_external_host` | `arm7_test_controller` / `arm7_test_external_controller` |
| `stationlite` | `left_arm_host` / `right_arm_host` / `dual_arm_host` | `left_arm_controller` / `right_arm_controller` / `dual_arm_controller` |
| `r1_pro` | `left_arm_host` / `right_arm_host` / `torso_host` / `chassis_host` / `whole_body_host` | `left_arm_controller` / `right_arm_controller` / `torso_controller` / `chassis_controller` / `whole_body_controller` |
| `test/fixtures/real_udp_loopback` | `arm_host` | `arm_controller` |
| `unistackbot_products/mos_compat` | `type: unistackbot_controller/AlgorithmHost` | 仅将 `type` 更新为 `unistackbot_controller/UnifiedController`（保留 `mos_compat` 自有的 `arms_host` / `torso_host` 实例名，避免破坏 MOS 兼容脚本契约） |

---

## 四、详细执行任务

### 任务 1：核心控制器重命名与 Bringup / 工具适配（建议提交 1）

1. **`unistackbot_controller` 重命名**：
   - 将 `unistackbot_controller/algorithm_host/` 整体迁至 `unistackbot_controller/unified_controller/`；
   - 重命名 `unified_controller.hpp`、`unified_controller.cpp`、`unified_controller.xml` 及 `CMakeLists.txt` 中对应 Target（`unified_controller`）、头文件保护宏、日志前缀与 `PLUGINLIB_EXPORT_CLASS(unistackbot_controller::UnifiedController, controller_interface::ControllerInterface)`；
   - 更新 `unistackbot_controller/unified_controller/test/` 下单测及 `unistackbot_controller/tools/qualify_algorithm_plugin.cpp` 中引用（若有任何路径依赖）；
   - 更新 `unistackbot_controller/README.md` 与 `package.xml` 描述。
2. **`unistackbot_bringup` 配置与解析适配**：
   - 更新 `unistackbot_bringup/unistackbot_bringup/robot_config.py`：
     - 将类型校验改为 `unistackbot_controller/UnifiedController`，报错信息同步为 `UnifiedController`；
     - 保持 `robot.yaml` 现有 schema（`unistackbot.robot/1`）与所有运行期/安全校验逻辑不变。
   - 更新 `unistackbot_bringup/launch/robot.launch.py` 注释与临时目录前缀（如 `unistackbot_ctrl_` 或保持清晰一致）。
   - 更新全部 4 款内置机型配置（`config/robots/{piper,stationlite,arm7_test,r1_pro}/{robot.yaml,controllers.yaml}`）及 `unistackbot_bringup/test/test_robot_config.py`，按第 3.2 节映射表切换插件类型与实例名。
   - 更新 `unistackbot_products/mos_compat/config/mos_p20_d3_controllers.yaml` 中的 `type:` 为 `unistackbot_controller/UnifiedController`（保留其内部 `arms_host` / `torso_host` 实例名）。
3. **工具脚本兼容升级**：
   - 更新 `unistackbot_tool/scripts/record_verify.sh`：
     - CLI 参数同时支持 `--controller <name>` 与 `--host <name>`（兼容旧调用习惯）；
     - 自动发现逻辑不再写死 `$name == *_host`，改为识别暴露 `unistackbot_interface/msg/ControlState` / `Command` 的活跃控制器（或 `UnifiedController` 类型），确保对 `piper_controller`、`left_arm_controller`、`whole_body_controller` 及任意自定义名称均能准确自动发现。
   - 更新 `unistackbot_interface/srv/EmergencyStop.srv` 中的注释文字（不改字段定义）。

### 任务 2：新增 `demo_joint_stream.py` 并更新 Demo 与全套 E2E 测试（建议提交 2）

1. **新增连续弧度关节流示例 `unistackbot_demo/scripts/demo_joint_stream.py`**（具可执行权限并写入 `unistackbot_demo/CMakeLists.txt`）：
   - 完全基于统一控制器契约 `/<controller>/command` + `/<controller>/state`（可复用 `demo_host_client.py` 中的客户端逻辑），**机型无关**；
   - 支持命令行参数：
     - `--controller`（默认 `piper_controller`，并兼容别名 `--host`）
     - `--hz`（发布频率，默认 `50.0`，支持如 `200.0`）
     - `--duration`（单轮演示时长秒数，默认 `6.0`）
     - `--amplitude`（弧度正弦幅值，默认 `0.15` rad）
     - `--joints`（可选逗号分隔指定运动关节，默认按观测/配置中位置资源自动选取，对米制夹爪如 `gripper` 自动跳过或使用安全极小幅值，避免撞限位）
     - `--cmd-type`：`joint_servo`（默认，`cmd_type=0`，面向 `joint_position_adapter` Ruckig 平滑流）或 `direct_ref`（`cmd_type=12`，面向 `external_algorithm_adapter` 不经 Ruckig 的直推弧度流）；
   - 启动时先等待 `/<controller>/state` 锚定并读取当前实测位置作为起点（**绝不从 0 跳变**），按平滑 `0.5 * (1 - cos(2*pi*t/T))` 波形连续下发弧度点流并平滑回到起点，结束后核验跟踪精度并打印汇总结果（起止位置、最大跟踪误差、实测发布频率与退出码 0）。
2. **同步更新现役 Demo 脚本与文档**：
   - 更新 `unistackbot_demo/scripts/demo_host_client.py`（说明与提示词同步为控制器名，保留 CLI 位置参数 `<controller>` 兼容）与 `unistackbot_demo/scripts/demo_external_algorithm.py`（默认控制器改为 `piper_external_controller`，参数支持 `--controller` 并保留 `--host` 兼容别名）；
   - 更新 `unistackbot_demo/CMakeLists.txt`、`unistackbot_demo/package.xml` 与 `unistackbot_demo/README.md`（清晰列出三件套：`demo_host_client.py`、`demo_joint_stream.py`、`demo_external_algorithm.py`）。
3. **同步更新 `test/` 全套 E2E 与夹具**：
   - 更新 `test/fixtures/real_udp_loopback/{robot.yaml,controllers.yaml}`（`type: unistackbot_controller/UnifiedController`，实例名 `arm_controller`）；
   - 更新 `test/e2e/` 与 `test/e2e/lib/` 中全部引用旧实例名（`piper_host`、`piper_external_host`、`arm7_test_host`、`left_arm_host`、`right_arm_host`、`dual_arm_host`、`torso_host`、`chassis_host`、`whole_body_host`、`arm_host`）与 `AlgorithmHost` 的地方，全部对齐第 3.2 节新名称；
   - 更新 `test/README.md`。

### 任务 3：全仓文档同步与断链清零（建议提交 3）

同步更新所有现役文档，将 `AlgorithmHost` → `UnifiedController`、`algorithm_host/` → `unified_controller/` 及所有示例中的 `*_host` → `*_controller` 彻底对齐（**不动受保护的历史任务单 `codex_p0..p15_*.md` 与 `README.md` 的环境安装/ARM64/CycloneDDS 章节**）：
- 根目录：`README.md`、`CLAUDE.md`
- 外部接口与配置权威文档：
  - `docs/architecture/interfaces/external_ros_api.md`
  - `docs/guides/getting_started.md`（并补充 `demo_joint_stream.py` 用法示例）
  - `docs/guides/controller_config_guide.md`
  - `docs/guides/robot_import_sop.md`
  - `docs/guides/sim2real_backend_guide.md`
  - `docs/guides/writing_control_algorithm_plugin.md`
  - `docs/guides/linux_rt_guide.md`（如有路径或名称引用）
  - `docs/README.md`、`docs/architecture/README.md`、`docs/architecture/design/*.md`、`docs/architecture/interfaces/README.md`
- 各包文档：
  - `unistackbot_bringup/README.md`
  - `unistackbot_controller/README.md`
  - `unistackbot_demo/README.md`
  - `unistackbot_tool/README.md`
  - `unistackbot_moveit_config/README.md`
- 纳入本任务单 `docs/architecture/plans/codex_p16_unified_controller_rename_and_joint_stream_demo_task.md`，并在 `docs/architecture/plans/README.md` 保持 P15 `已通过审核`、将 P16 更新为 `（待独立审核）`。

---

## 五、验收标准（全部实测并保留证据）

### 5.1 静态检查与命名净度验收
1. **旧名清零扫描**（排除 `.git/` 与历史任务单 `docs/architecture/plans/codex_p[0-9]*.md` 及 `docs/architecture/plans/codex_repo_*.md` 等 P0–P15 历史归档，以及 `docs/architecture/design/p2a_*.md`/`p4_*.md` 如涉及历史背景可注明已更名，现役代码/配置/指南中必须彻底清零）：
   - 非 `docs/` 全仓扫描 `AlgorithmHost`：**0 命中**；
   - 非 `docs/` 全仓扫描 `algorithm_host`：**0 命中**；
   - `unistackbot_bringup/config/robots/`、`test/fixtures/real_udp_loopback/`、`test/e2e/` 扫描 `(_host\b)`：**0 命中**（不含 `mos_compat` 自有 `arms_host`/`torso_host`）；
   - `docs/guides/`、`docs/architecture/interfaces/external_ros_api.md`、`README.md`、`CLAUDE.md` 中 `AlgorithmHost` 与 `piper_host`/`left_arm_host`/`whole_body_host`：**0 命中**。
2. **零破坏边界核验**：
   - `git diff --stat 5b5a5f1..HEAD -- unistackbot_common unistackbot_algorithm unistackbot_hardware unistackbot_robot_system unistackbot_sim_control unistackbot_description unistackbot_controller/runtime` 为空；
   - `README.md` 环境安装 / ARM64 / CycloneDDS 三个章节与 `5b5a5f1` **逐字节一致**；
   - 全仓 CMake 跨包 `../` 为 0；`robot.launch.py` 机型硬编码为 0；`RobotSystem` UDP 私有符号为 0；
   - 全仓 Markdown 相对路径链接扫描：**BROKEN = 0**。

### 5.2 双档构建与单测
- 分别在 `/tmp/unistackbot_p16_pure`（纯框架 20 包，`--packages-skip mos_compat`）与 `/tmp/unistackbot_p16_full`（全量 21 包）独立前缀构建，退出码均为 0；
- 硬件 6 包 + `unistackbot_robot_system` 共 14 份 `stderr.log` 全部为 **0 字节**；
- 单测全通过：`robot_config`（11/11）、`unified_controller` 绑定单测（原 `universal_host_bindings`）、`bus_registry`、`robot_system_multichannel`、`sim_channels`；
- 零 ROS `run_slot_runtime_test.sh` 通过（确认路径同步至 `unistackbot_controller/unified_controller/test/`）。

### 5.3 `demo_joint_stream.py` 与 10/10 全量 E2E 验收
1. **`demo_joint_stream.py` 双向实测**（在 `piper` `backend:=mock` 下）：
   - `algorithm:=internal`：`ros2 run unistackbot_demo demo_joint_stream.py --controller piper_controller --cmd-type joint_servo --hz 50 --duration 4.0 --amplitude 0.15` → 退出码 0，关节平滑往返并回位误差 `< 0.005 rad`；
   - `algorithm:=external`：`ros2 run unistackbot_demo demo_joint_stream.py --controller piper_external_controller --cmd-type direct_ref --hz 100 --duration 4.0 --amplitude 0.12` → 退出码 0，关节平滑往返并回位误差 `< 0.005 rad`。
2. **`record_verify.sh` 自动发现复核**：
   - 在 `piper` 或 `stationlite` 运行时确认 `record_verify.sh` 能自动发现 `*_controller`（无需传 `--host`）并正常录包。
3. **一键全量回归**：
   - 运行 `bash test/run_all.sh`，全部 **10 PASS / 0 FAIL**（退出码 0）。

---

## 六、提交要求

1. 建议按 3 笔本地提交落盘（仍在 `unistackbot_22.04` 分支）：
   - Commit 1：`refactor(controller): 将 AlgorithmHost 重命名为 UnifiedController 并统一配置与工具`
   - Commit 2：`feat(demo): 新增 demo_joint_stream.py 并同步全部 E2E 与夹具为 *_controller 命名`
   - Commit 3：`docs: 全仓同步 UnifiedController 与 *_controller 命名并保持断链清零`
2. 完成后确保 `git status --short` 为空，`dev`（`94f3614`）与 `main`（`d225c39`）指针不变，**严禁 `git push`**。
3. 保留 `/tmp/unistackbot_p16_pure/`、`/tmp/unistackbot_p16_full/` 及验收日志供独立审核。
