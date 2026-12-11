# Codex 任务单（P0）：确立通用框架定位、收拢 MOS 残留进 `mos_compat` 并恢复工作区构建

> **目标仓库**：`/home/work/project/git_project/UniStackBot_ws/src/UniStackBot`  
> **目标分支**：`unistackbot_22.04`（仅在当前分支本地提交；**严禁 `git push`**，**严禁修改 `dev`/`main`**，待审核通过后再合并）  
> **核心目标**：确立“**19 个纯通用框架包（`unistackbot_*`） + 1 个独立产品示范包（`unistackbot_products/mos_compat`）**”的严格单向边界，移除根目录 `COLCON_IGNORE`，归档过时的 `RC-00R` 迁仓计划并重写顶层入口文档。

---

## 0. 架构铁律与执行红线

1. **一仓两域单向依赖**：
   - **框架域（19 个 `unistackbot_*` 包）**：零 MOS 配置文件、零 MOS launch/脚本、零 MOS 插件源码、零 `MOS_DEPS`/`MOS_ARM_PREFIX`/`MOS_CHASSIS_PREFIX` CMake 逻辑、零反向依赖 `mos_compat`。
   - **产品域（唯一包 `unistackbot_products/mos_compat`）**：单向依赖框架包；完整承接所有 MOS 配置、启动脚本、网关与 MOS 专属 `pluginlib` 插件（对外保持插件注册名 `arm_controller_adapter` / `four_ws_mos` / `upper_body_hqp` 不变）。
2. **保持 `ulog` 与零内置 MOS URDF**：延续既有基线，不引入 `mos_log`/`spdlog` 源码依赖，不引入 MOS URDF/mesh。
3. **无损平移原则**：P0 只做边界收口，不删旧 `upper_body_hqp` / `sdk_machine` / `machine_main` 功能（旧链退役留待 P2）。
4. **保持 `unistackbot_hardware` 通用抽象**：`udp_board_master` / `board_protocol` / `board_safety` 作为通用聚合板硬件层保留原位，不搬迁。
5. **严禁 `git push`、严禁修改 `dev`/`main`**。

---

## 1. 阶段一：保留 `unistackbot_bringup` 框架包，仅迁出其中的 14 个 MOS 专属文件至 `mos_compat`

> **显式保留清单（严禁删除或迁走 `unistackbot_bringup` 包本体）**：  
> `unistackbot_bringup` 作为通用框架核心编排包完整保留，以下通用资产全部留在 `unistackbot_bringup` 内：  
> - `launch/sim.launch.py`、`launch/control.launch.py`  
> - `src/supervisor_node.cpp`、`include/unistackbot_bringup/supervisor_node.hpp`  
> - `unistackbot_bringup/__init__.py`、`unistackbot_bringup/recipe_assembly.py`  
> - `scripts/deploy_assemble.py`、`scripts/chain_clean.sh`、`scripts/joint_states_gap_filler.py`  
> - `config/{piper,stationlite,arm7_test}_{controllers,acceptance}.yaml`  
> - `CMakeLists.txt`、`package.xml`、`README.md`

### 1.1 仅迁移以下 14 个 MOS 专属文件

- **配置（11 个）**：`unistackbot_bringup/config/mos_p20_*.yaml` → `unistackbot_products/mos_compat/config/`
  - `mos_p20_acceptance.yaml`
  - `mos_p20_arm_lift_profile.yaml`
  - `mos_p20_arms_profile.yaml`
  - `mos_p20_board_layout.yaml`
  - `mos_p20_controllers.yaml`
  - `mos_p20_d3_controllers.yaml`
  - `mos_p20_deploy.yaml`
  - `mos_p20_parts.yaml`
  - `mos_p20_topology.yaml`
  - `mos_p20_torso_algorithm.yaml`
  - `mos_p20_udp_health.yaml`
- **Launch（1 个）**：`unistackbot_bringup/launch/d3_b_debug.launch.py` → `unistackbot_products/mos_compat/launch/d3_b_debug.launch.py`
- **脚本（2 个）**：
  - `unistackbot_bringup/scripts/d3_chain_start.sh` → `unistackbot_products/mos_compat/scripts/d3_chain_start.sh`
  - `unistackbot_bringup/scripts/m1_e2e_verify.py` → `unistackbot_products/mos_compat/scripts/m1_e2e_verify.py`

### 1.2 同步路径与构建配置

1. **`unistackbot_products/mos_compat/launch/d3_b_debug.launch.py`**：
   - 将读取 `mos_p20_deploy.yaml` / `mos_p20_*.yaml` 的目录改为 `get_package_share_directory('mos_compat')`（例如 `mos_share = get_package_share_directory('mos_compat')`）。
   - `supervisor_node`、`joint_states_gap_filler.py` 以及 `from unistackbot_bringup.recipe_assembly import ...` 继续消费 `unistackbot_bringup`（合法单向依赖）。
2. **`unistackbot_products/mos_compat/launch/sdk_machine.launch.py`**：
   - 查找 `<robot>_controllers.yaml` 时优先查找 `mos_compat/config/<robot>_controllers.yaml`，不存在再回退 `unistackbot_bringup/config/<robot>_controllers.yaml`。
3. **`unistackbot_products/mos_compat/scripts/d3_chain_start.sh`**：
   - 将 `ros2 launch unistackbot_bringup d3_b_debug.launch.py` 改为 `ros2 launch mos_compat d3_b_debug.launch.py`。
4. **`unistackbot_bringup/CMakeLists.txt`**：
   - 从 `install(PROGRAMS ...)` 移除 `scripts/m1_e2e_verify.py`（保留 `scripts/chain_clean.sh` 与 `scripts/joint_states_gap_filler.py`）。
5. **净化框架侧残留引用**：
   - `unistackbot_bringup/scripts/deploy_assemble.py`：移除硬编码的 `mos_p20_deploy.yaml` 默认回退查找，未提供 `--deploy` 时明确报错并打印用法（通用装配引擎不绑定具体产品文件名）。
   - `unistackbot_bringup/launch/sim.launch.py`：将参数描述中的 `piper/stationlite/arm7_test/mos_p20` 改为 `piper/stationlite/arm7_test`。
   - `test/fault_injection.sh`：清理错误提示中 `mos_p20` 字样（改为通用说明，如 `仅 piper`）。

---

## 2. 阶段二：把 `unistackbot_algorithm_solvers` 中的 MOS 专属插件迁入 `mos_compat`

### 2.1 迁移文件清单

将以下 MOS 专属插件文件从 `unistackbot_algorithm_solvers/` 迁入 `unistackbot_products/mos_compat/plugins/`：

- `control_plugins/mos_arm_plugins.cpp` → `mos_compat/plugins/mos_arm_plugins.cpp`
- `control_plugins/mos_arm_plugins.xml` → `mos_compat/plugins/mos_arm_plugins.xml`
- `chassis/four_ws_mos.hpp` → `mos_compat/plugins/four_ws_mos.hpp`
- `chassis_plugins/four_ws_mos_plugins.cpp` → `mos_compat/plugins/four_ws_mos_plugins.cpp`
- `chassis_plugins/chassis_plugins.xml` → `mos_compat/plugins/mos_chassis_plugins.xml`
- `whole_body/upper_body_hqp_mos.hpp` → `mos_compat/plugins/whole_body/upper_body_hqp_mos.hpp`
- `whole_body/upper_body_hqp_mos_compile.cpp` → `mos_compat/plugins/whole_body/upper_body_hqp_mos_compile.cpp`
- `whole_body/vendor/mos_wbc/`（`types.h`、`wbc_solver.h`）→ `mos_compat/plugins/whole_body/vendor/mos_wbc/`
- 新建 `mos_compat/plugins/mos_whole_body_plugins.cpp` 与 `mos_compat/plugins/mos_whole_body_plugins.xml`（仅负责在 `UNISTACKBOT_HAS_MOS_WBC` 下导出 `upper_body_hqp`）。

### 2.2 净化 `unistackbot_algorithm_solvers`

1. `ik_plugins/whole_body_plugins.cpp` 与 `ik_plugins/whole_body_plugins.xml`：
   - 移除 `UNISTACKBOT_HAS_MOS_WBC` / `upper_body_hqp` 块，只保留通用 `dualarm_dls`。
2. `unistackbot_algorithm_solvers/CMakeLists.txt`：
   - 移除 `whole_body/upper_body_hqp_mos_compile.cpp` 源文件；
   - 彻底移除所有 `MOS_DEPS`、`ARM_CTRL_SRC`、`CHASSIS_CTRL_SRC`、`MOS_ARM_PREFIX`、`MOS_CHASSIS_PREFIX`、`UNISTACKBOT_ALLOW_LEGACY_SOURCES`、`chassis_solvers`、`control_solvers` 及仅为 `four_ws_mos` 引入的 `find_package(yaml-cpp)`；
   - 完整保留 `ik_solvers`、`trac_ik_solver`、`whole_body_solvers`（纯 `dualarm_dls`）、`position_solvers`（纯 `joint_position_adapter`）。
3. 删除迁空后的目录：`unistackbot_algorithm_solvers/chassis/`、`chassis_plugins/`、`whole_body/vendor/`。
4. 更新 `unistackbot_algorithm_solvers/README.md` 与 `whole_body/README.md`，说明本包只含通用/开源求解器参考实现，MOS 专属插件已归属 `unistackbot_products/mos_compat`。

### 2.3 在 `unistackbot_products/mos_compat` 中完成插件构建与导出

1. 更新 `unistackbot_products/mos_compat/package.xml`：
   - 补充 `<depend>unistackbot_algorithm</depend>`、`<depend>pluginlib</depend>`、`<depend>urdf</depend>`、`<depend>urdfdom</depend>`、`<depend>orocos_kdl</depend>`、`<depend>kdl_parser</depend>`、`<depend>eigen</depend>`（按实际 `CMakeLists.txt` 依赖补齐）。
2. 更新 `unistackbot_products/mos_compat/CMakeLists.txt`：
   - 安装 `config/` 目录与 `scripts/d3_chain_start.sh`、`scripts/m1_e2e_verify.py`；
   - 承接原 `MOS_DEPS` / `MOS_ARM_PREFIX` / `MOS_CHASSIS_PREFIX` / `UNISTACKBOT_ALLOW_LEGACY_SOURCES` 可选条件编译块，构建 3 个插件共享库：
     - `mos_control_solvers`（导出 `plugins/mos_arm_plugins.xml`，`<library path="mos_control_solvers">`）
     - `mos_chassis_solvers`（导出 `plugins/mos_chassis_plugins.xml`，`<library path="mos_chassis_solvers">`）
     - `mos_whole_body_solvers`（导出 `plugins/mos_whole_body_plugins.xml`，`<library path="mos_whole_body_solvers">`，含 `upper_body_hqp_mos_compile.cpp` 编译哨兵）
   - 通过 `pluginlib_export_plugin_description_file(unistackbot_algorithm ...)` 正确导出 3 份 XML，并 `install(TARGETS ...)` + `install(FILES ...)`。
   - 确保在**未设置** `MOS_DEPS`/`MOS_ARM_PREFIX`/`MOS_CHASSIS_PREFIX` 的纯仓内环境下，3 个目标均可零错误编译通过。

---

## 3. 阶段三：移除根 `COLCON_IGNORE`、归档旧迁仓计划并重写顶层文档

1. **移除根目录未跟踪的 `COLCON_IGNORE`**：
   ```bash
   rm -f /home/work/project/git_project/UniStackBot_ws/src/UniStackBot/COLCON_IGNORE
   ```
2. **归档过时的 `RC-00R` 迁仓计划文档**（移动到 `docs/architecture/history/2026-11-06_rc00r_migration_plans/`）：
   - `docs/architecture/plans/robot_control_execution_plan_v1.1.md`
   - `docs/architecture/plans/robot_control_execution_status.yaml`
   - `docs/architecture/plans/d3_two_terminal_parallel_plan.md`
   - `docs/architecture/plans/mos_arms_debug_v0.1_plan.md`
   *(保留 `docs/architecture/plans/README.md` 及历次 `codex_*.md` 任务单在 `docs/architecture/plans/`。)*
3. **重写/更新顶层定位文档**：
   - **`CLAUDE.md`**：精简重写为本仓清晰权威指南，明确：
     - 本仓定位 = **`UniStackBot` 通用机器人实时控制框架**（ROS 2 Humble，C++17，日志统一 `unistackbot_common/ulog`）；
     - 一仓两域边界 = 19 个框架包（零产品硬编码） + 1 个产品示范包 `unistackbot_products/mos_compat`（单向依赖，可 `--packages-skip mos_compat` 独立构建）；
     - 分支模型 = `main` / `dev` / `unistackbot_22.04` + 2 个归档 Tag；
     - 协作模式 = 讨论定案 → `docs/architecture/plans/` 任务单 → Codex 执行 → 独立审核；
     - 保留核心 RT/安全/数据契约纪律（单一 CM/RM、`AlgorithmHost` 五方法非 RT 串行、RT 只换无锁快照、反馈 `valid/stamp` 防失鲜、`motion: false` 安全缺省），**移除**所有已废弃的“先执行 RC-00R 迁名到 `src/mos_sources/robot_control` / `robot_control_*`”指令。
   - **`README.md`、`docs/README.md`、`docs/architecture/README.md`、`docs/architecture/plans/README.md`、`unistackbot_products/README.md`、`unistackbot_products/mos_compat/README.md`**：同步反映“通用框架 + 唯一产品示范包 `mos_compat`”架构、移除 `COLCON_IGNORE` 提示、修正已归档文档链接。

---

## 4. 阶段四：分批本地提交（在 `unistackbot_22.04` 分支，严禁 `git push`）

建议拆为 3 个清晰提交：
1. `refactor(bringup,mos_compat): 收拢 MOS 配置/launch/脚本至产品示范包 mos_compat`
2. `refactor(solvers,mos_compat): 将 MOS 专属算法插件迁出框架求解器包至 mos_compat`
3. `docs: 确立 UniStackBot 通用框架 + 单产品包定位并归档旧 RC-00R 迁仓计划`

---

## 5. 阶段五：全维度验收（必须真实运行并回报原始输出与退出码）

### 5.1 静态纯净度检查

```bash
# 1. 根 COLCON_IGNORE 已移除
test ! -e COLCON_IGNORE

# 2. 框架域（排除 unistackbot_products 与 docs）不再存在 MOS 专属文件名
! find . -not -path './.git/*' -not -path './unistackbot_products/*' -not -path './docs/*' | grep -iE 'mos_p20|mos_arm|four_ws_mos|upper_body_hqp_mos|mos_wbc|d3_b_debug|d3_chain_start|m1_e2e_verify'

# 3. 框架域源码/CMake（排除 products/docs/history）不再包含 MOS 专属构建宏与私有前缀
! grep -rnE 'MOS_DEPS|MOS_ARM_PREFIX|MOS_CHASSIS_PREFIX|UNISTACKBOT_HAS_MOS_|four_ws_mos|upper_body_hqp_mos|mos_arm_plugins' \
  --exclude-dir=.git --exclude-dir=.claude --exclude-dir=unistackbot_products --exclude-dir=docs .

# 4. 仍保持零仓内 mos_log/spdlog 代码依赖
! grep -rnE "mos_log/mos_log|MOS_(TRACE|DEBUG|INFO|WARN|ERROR|CRITICAL)|MOSLOG_|spdlog::spdlog|find_package\(spdlog" \
  --exclude-dir=.git --exclude-dir=.claude --exclude-dir=history --exclude='*.md' .
```

### 5.2 两档独立前缀 `colcon build` 验证（证明移除 `COLCON_IGNORE` 后原生可发现，且框架与产品包均可独立/联合编译）

```bash
source /opt/ros/humble/setup.bash

# 1. 验证 colcon list 能直接发现全部 20 个包（19 框架 + 1 产品包）
colcon list --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot

# 2. 档位 A：纯通用框架构建（整包跳过 mos_compat，证明框架零反向依赖）
rm -rf /tmp/unistackbot_p0_pure
colcon --log-base /tmp/unistackbot_p0_pure/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --packages-skip mos_compat \
  --build-base /tmp/unistackbot_p0_pure/build \
  --install-base /tmp/unistackbot_p0_pure/install

# 3. 档位 B：全量构建（19 框架包 + mos_compat 唯一产品包）
rm -rf /tmp/unistackbot_p0_full
colcon --log-base /tmp/unistackbot_p0_full/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --build-base /tmp/unistackbot_p0_full/build \
  --install-base /tmp/unistackbot_p0_full/install
```

### 5.3 单测与保留机型防回归

```bash
# 1. ulog 与 joint_position_adapter 单测
g++ -std=c++17 -O2 -pthread -Wall -Wextra -Wconversion -Iunistackbot_common \
  unistackbot_common/ulog/test_ulog.cpp -o /tmp/test_ulog && /tmp/test_ulog | tail -n 5 && rm -f /tmp/test_ulog
bash unistackbot_algorithm_solvers/control_plugins/test/run_joint_position_test.sh

# 2. 保留机型 xacro 展开 + deploy_assemble 缺参报错校验
source /opt/ros/humble/setup.bash
for r in piper stationlite arm7_test; do
  xacro "unistackbot_description/arms/$r/urdf/$r.urdf.xacro" > /dev/null && echo "xacro $r: OK"
done
python3 unistackbot_bringup/scripts/deploy_assemble.py ; echo "deploy_assemble no-arg exit=$?"
```

---

## 6. 最终汇报格式

完成后向用户汇报：
1. **3 笔提交摘要**：`git log --oneline -n 5`、`git status --short`（期望完全干净）。
2. **迁移与净化清单**：确认 19 个框架包与 `mos_compat` 的清晰职责边界。
3. **验证结果表**：静态纯净度扫描、`colcon list` 包数、档位 A（19 纯框架包）构建、档位 B（20 全量包含 `mos_compat`）构建、单测及 `xacro` 检查的实际退出码与关键输出。
