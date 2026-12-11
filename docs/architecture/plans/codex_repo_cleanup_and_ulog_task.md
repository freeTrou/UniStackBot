# Codex 任务单：本仓恢复 `ulog`、移除内置 MOS URDF 与 dirty 工作区整理

> **目标仓库**：`/home/work/project/git_project/UniStackBot_ws/src/UniStackBot`  
> **目标分支**：`unistackbot`（基于当前 HEAD `a99f75c` 及现有未提交改动，不新建分支）  
> **任务定位**：聚焦本仓整理与后续开发基线收敛——保持自研 `unistackbot_common/ulog`、彻底移除内置 MOS URDF/mesh、保护现有有效 dirty 功能改动并完成构建与单测验收。

---

## 0. 执行红线（必读）

1. **严禁破坏既有 dirty 功能改动**：当前 `unistackbot` 分支包含大量有价值的未提交工作（`AlgorithmHost` + `AlgorithmRuntime`、JSB/EEB 健康检查、`sim_control_hardware` 的 `initial_value` 初值锚定、UDP V2 / `RobotSystem` / `deploy/2` 装配等）。
   - **禁止**执行 `git reset --hard`、`git stash`、`git clean -fd`。
   - 对“混合改动文件”**禁止**整文件 `git checkout HEAD -- <file>`，必须只回退 `mos_log` / `spdlog` 相关 hunk。
2. **文档已同步更新**：`README.md`、`CLAUDE.md`、`docs/README.md`、`docs/architecture/plans/README.md`、`docs/architecture/reference/repository_slimming_review_2026-11-05.md`、`unistackbot_common/README.md`、`unistackbot_description/README.md`、`unistackbot_products/README.md` 已按最新口径更新，执行时不要覆盖回退这些文档改动；如代码处理产生细微路径/说明差异，只做最小增量同步。
3. **不修改历史快照**：`docs/architecture/history/` 下的历史文档保持原样，不参与文本替换。
4. **注意 `COLCON_IGNORE`**：仓库根目录当前存在 `COLCON_IGNORE`。执行验证构建时请显式使用 `--base-paths`（或临时处理后恢复原状态），并在最终报告中说明 `COLCON_IGNORE` 的当前状态，不擅自改变用户工作区忽略策略。

---

## 1. 任务一：完整回退到 `ulog` 并移除 `unistackbot_common/mos_log`

### 1.1 恢复 `ulog` 组件并删除 `mos_log`

- 从 HEAD 恢复全部 5 个 `ulog` 文件：
  ```bash
  git checkout HEAD -- unistackbot_common/ulog
  ```
  核对恢复文件：`README.md`、`bench_ulog.cpp`、`test_ulog.cpp`、`tsan_suppressions.txt`、`ulog.hpp`。
- 删除未跟踪目录 `unistackbot_common/mos_log/`（含 `mos_log.cpp`、`mos_log.h`、`README.md`）。

### 1.2 回退纯日志改动文件（A 类：先 `git diff` 核对确认无其他业务改动后再还原）

以下 7 个文件当前工作区 diff 仅涉及 `ulog -> mos_log` 与 `spdlog`：

1. `unistackbot_bringup/include/unistackbot_bringup/supervisor_node.hpp`
2. `unistackbot_controller/tools/ik_demo_node.cpp`
3. `unistackbot_sim_control/core/CMakeLists.txt`
4. `unistackbot_sim_control/gazebo/CMakeLists.txt`
5. `unistackbot_sim_control/gazebo/src/sim_control_gz_node.cpp`
6. `unistackbot_sim_control/mujoco/CMakeLists.txt`
7. `unistackbot_sim_control/mujoco/src/sim_control_mujoco_node.cpp`

> 动作：执行前先用 `git diff -- <file>` 逐个确认无非日志改动，再恢复到 `ulog` 版本。

### 1.3 选择性回退混合改动文件（B 类：严禁整文件 `git checkout`）

以下 9 个文件同时包含“日志切换”与“有效功能改动”，必须**仅回退日志部分、完整保留功能改动**：

| 文件 | 必须回退的日志改动 | 必须保留的功能改动 |
| --- | --- | --- |
| `unistackbot_bringup/CMakeLists.txt` | 移除 `find_package(spdlog REQUIRED)`、`mos_log.cpp` 源文件、`target_link_libraries(supervisor_node spdlog::spdlog)` | 保留 `ament_cmake_python`、`ament_python_install_package(${PROJECT_NAME})`、`joint_states_gap_filler.py` / `m1_e2e_verify.py` 安装项 |
| `unistackbot_controller/CMakeLists.txt` | 移除 `find_package(spdlog REQUIRED)`、`MOS_LOG_SRC` 变量、所有目标中的 `${MOS_LOG_SRC}` 与 `spdlog::spdlog`（含 `algorithm_host`） | 保留 `algorithm_host` / `runtime` 构建目标、插件导出与新增依赖 |
| `unistackbot_controller/base_velocity_controller/base_velocity_controller.cpp` | `#include "mos_log/mos_log.h"` / `MOS_*` → `#include "ulog/ulog.hpp"` / `ULOG_*`（对照 `git show HEAD:<file>` 的 `ulog` 用法） | 保留全部底盘控制/运动学/状态更新改动（约 +197 行） |
| `unistackbot_controller/cartesian_motion_controller/cartesian_motion_controller.cpp` | 同上，回退日志头文件与宏 | 保留 CM 其余逻辑改动 |
| `unistackbot_controller/ee_state_broadcaster/ee_state_broadcaster.cpp` | 同上，回退日志头文件与宏 | 保留 EEB 反馈有效性与时间戳检查逻辑（约 +124 行） |
| `unistackbot_controller/joint_stream_controller/joint_stream_controller.cpp` | 同上，回退日志头文件与宏 | 保留 JS 其余逻辑改动 |
| `unistackbot_controller/uni_joint_state_broadcaster/uni_joint_state_broadcaster.cpp` | 同上，回退日志头文件与宏 | 保留 JSB 反馈有效性与时间戳检查逻辑（约 +105 行） |
| `unistackbot_controller/whole_body_controller/whole_body_controller.cpp` | 同上，回退日志头文件与宏 | 保留 WBC 其余逻辑改动 |
| `unistackbot_sim_control/core/src/sim_control_hardware.cpp` | 将 `mos_log/mos_log.h`、`MOS_*`、`MOSLOG_SYNC()` 及 `ulog_file` 废弃警告恢复为 `ulog/ulog.hpp`、`ULOG_*` 以及 `<param name="ulog_file">` 文件 sink 初始化/收尾 | **必须保留** `initial_value` 初值解析与安全姿态锚定逻辑 |

### 1.4 外部依赖边界说明（不要误删）

- `unistackbot_algorithm_solvers/CMakeLists.txt` 中仅在可选外部前缀 `MOS_ARM_PREFIX` / `MOS_CHASSIS_PREFIX`（或 `UNISTACKBOT_ALLOW_LEGACY_SOURCES`）生效时链接的外部 `mos_log` 动态库（来自 `${MOS_DEPS}/ml_install/lib`），属于外部 `libarm_controller.so` / `libchassis_controller.so` 的传递依赖，**不属于** `unistackbot_common/mos_log/`，纯仓内编译时该条件块自动跳过，**保留不动**。
- 检查 `unistackbot_controller/algorithm_host/` 与 `unistackbot_controller/runtime/`，确认其源码不依赖 `mos_log` 或 `spdlog`。

---

## 2. 任务二：移除内置 MOS URDF / Mesh 及 RViz 资产

### 2.1 删除资产目录与配置

1. 删除整个目录 `unistackbot_description/mobile_manipulators/mos_p20/`（包含 `urdf/mos_p20.urdf`、`urdf/mos_p20.urdf.xacro`、`original/mos_p20.urdf`、`meshes/*.STL`、`README.md`）。
2. 删除未跟踪文件 `unistackbot_description/config/rviz_mos_p20.rviz`。
3. 在 `unistackbot_description/mobile_manipulators/` 下创建空占位文件 `.gitkeep`（参照 `unistackbot_description/humanoids/.gitkeep`），确保 `unistackbot_description/CMakeLists.txt` 的 `install(DIRECTORY arms mobile_manipulators humanoids config launch ...)` 在任何环境均不报错。

### 2.2 下游直接断链处理（仅修明显断链，不整批删除 `bringup`/`mos_compat` 业务配置）

检查以下直接指向已删文件的下游引用并做最小修复：

1. `unistackbot_bringup/launch/d3_b_debug.launch.py`（约 line 178）：
   - 当前硬编码引用 `unistackbot_description/config/rviz_mos_p20.rviz`。
   - 改为默认使用 `config/rviz.rviz`（或提供可选 launch 参数 `rviz_config`，缺省回退 `rviz.rviz`）。
2. `unistackbot_robot_system/test/run_write_gate_test.sh`（约 line 13–15）：
   - 当前直接 `xacro "$SRC/unistackbot_description/mobile_manipulators/mos_p20/urdf/mos_p20.urdf.xacro"`。
   - 改为支持通过环境变量（如 `MOS_P20_XACRO`）指定外部 xacro 路径；若未设置或文件不存在，则显式打印提示信息并退出（或改用仓内最小自包含 test fixture，视脚本逻辑选择最清晰安全的方式）。
3. `unistackbot_bringup/config/mos_p20_*.yaml`（如 `mos_p20_deploy.yaml`、`mos_p20_controllers.yaml`、`mos_p20_d3_controllers.yaml`、`mos_p20_board_layout.yaml`）：
   - 按本次范围**暂不删除**这些业务配置文件，仅在指向 `mobile_manipulators/mos_p20/urdf/mos_p20.urdf.xacro` 的位置补充清晰注释，标明需替换为外部 MOS 模型路径（避免误以为仓内内置该文件）。

---

## 3. 任务三：清理遗留测试产物与整理工作区状态

1. 清理 `unistackbot_common/` 下已生成的本机测试二进制产物（仅删已编译二进制，严禁删源码）：
   - `unistackbot_common/mpsc_ring/test_mpsc_ring`
   - `unistackbot_common/mpsc_ring/test_asan`
   - `unistackbot_common/mpsc_ring/test_tsan`
   - `unistackbot_common/sp_latest/test_sp_latest`
   - `unistackbot_common/sp_ring/test_sp_ring`
2. 审查 `git status`，将剩余改动按功能主题分组（如：`ulog` 恢复与清理 / MOS URDF 移除 / 文档更新 / 既有在研功能改动），在最终汇报中给出清晰清单与建议的后续分批提交方案（**不要擅自执行 `git commit` 或 `git push`**，除非用户明确指令）。

---

## 4. 验收标准与必须执行的验证命令

所有验证均须真实执行并回报原始结果与退出码：

### 4.1 静态检查

```bash
# 1. 确认仓内代码与 CMake 中不再引用 unistackbot_common/mos_log 或 MOS_ 日志宏
grep -rnE "mos_log/mos_log|MOS_(TRACE|DEBUG|INFO|WARN|ERROR|CRITICAL)|MOSLOG_|spdlog::spdlog|find_package\(spdlog" \
  --exclude-dir=.git --exclude-dir=.claude --exclude-dir=history .
# 期望: 无任何命中 (exit 1)

# 2. 确认 MOS URDF/RViz 已移除且 .gitkeep 就位
test ! -e unistackbot_description/mobile_manipulators/mos_p20
test ! -e unistackbot_description/config/rviz_mos_p20.rviz
test -f unistackbot_description/mobile_manipulators/.gitkeep
```

### 4.2 `ulog` 组件自测

```bash
cd unistackbot_common/ulog
g++ -std=c++17 -O2 -pthread -Wall -Wextra -Wconversion -I.. test_ulog.cpp -o /tmp/test_ulog && /tmp/test_ulog
rm -f /tmp/test_ulog
```
期望：零编译错误、全部断言 PASS（exit 0）。

### 4.3 ROS 2 增量构建验证（独立临时前缀，不污染主构建目录）

```bash
source /opt/ros/humble/setup.bash
colcon build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --build-base /tmp/unistackbot_ulog_check/build \
  --install-base /tmp/unistackbot_ulog_check/install \
  --log-base /tmp/unistackbot_ulog_check/log \
  --packages-select \
    unistackbot_interface \
    unistackbot_description \
    unistackbot_algorithm \
    unistackbot_algorithm_solvers \
    unistackbot_sim_control \
    unistackbot_gazebo \
    unistackbot_mujoco \
    unistackbot_controller \
    unistackbot_bringup \
    unistackbot_robot_system
```
> 若因根 `COLCON_IGNORE` 导致 `--base-paths` 无法直接发现包，可显式传 `--paths` 指向上述各包目录，避免删除根目录 `COLCON_IGNORE`。

期望：全部选中包编译安装通过，零 `spdlog`/`mos_log`/`mos_p20` 错误。

### 4.4 保留机型与既有功能防回归检查

- 校验保留机型 xacro 展开（例如 `piper`、`stationlite`、`arm7_test`）：
  ```bash
  xacro unistackbot_description/arms/piper/urdf/piper.urdf.xacro > /dev/null
  xacro unistackbot_description/arms/stationlite/urdf/stationlite.urdf.xacro > /dev/null
  ```
- 检查 `git diff` 确认以下既有 dirty 成果均完好保留：
  - `unistackbot_controller/algorithm_host/` 与 `runtime/`
  - `unistackbot_controller/uni_joint_state_broadcaster/` 与 `ee_state_broadcaster/` 的健康检查改动
  - `unistackbot_sim_control/core/src/sim_control_hardware.cpp` 的 `initial_value` 支持
  - `unistackbot_hardware/` 与 `unistackbot_robot_system/` 的协议/安全/总线改动

---

## 5. 最终交付汇报格式

完成后向用户汇报：
1. **已执行变更摘要**：按“ulog 恢复与调用回退 / MOS URDF 移除 / 断链适配 / 产物清理”列出改动文件清单。
2. **验证结果表**：静态检查、`test_ulog`、colcon 构建、保留机型 xacro 展开的实际命令与结果（PASS/FAIL + 关键输出）。
3. **当前工作区 `git status` 分组清单**：清晰区分本次整理改动与既有在研功能改动，给出下一步清理/提交建议。
