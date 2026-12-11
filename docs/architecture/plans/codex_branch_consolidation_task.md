# Codex 任务单：分批提交当前工作区并精简为 3 条标准分支

> **目标仓库**：`/home/work/project/git_project/UniStackBot_ws/src/UniStackBot`  
> **最终分支模型（3 条）**：`main`（保持 `d225c39` 不动）、`dev`（推进至本次分批提交后的最新完整主线）、`unistackbot_22.04`（与新 `dev` 对齐，替代原 `StationPro` 与 `unistackbot`）  
> **归档 Tag（2 个）**：`archive/v0.1-main-d225c39`、`archive/v0.2-multirobot-dev`  
> **执行边界**：**仅在本地执行，严禁执行 `git push` 或修改任何远端分支**（审核通过后由用户手动推送）

---

## 0. 执行红线（必读）

1. **严禁提交 `COLCON_IGNORE` 与任何编辑器/临时文件**：
   - 根目录 `COLCON_IGNORE` 必须保持未跟踪（不 `git add`、不删除），`.claude/`、`.vscode/`、`/tmp/*` 及任何编译产物严禁进入暂存区。
2. **严禁改动代码逻辑**：
   - 本任务是“分批整洁提交 + 分支精简”，不要借机修改源码逻辑或删除已有未提交研发成果。
3. **关于 `StationPro` 的 2 条独有提交**：
   - 已核实 `StationPro` 独有的 `ed813dc`（旧 `docs/architecture/repos_composition_spec.md`）与 `97ed1f6`（`.gitkeep` + 注释）均已被当前工作区更新版完整覆盖（`docs/architecture/history/discussions/repos_composition_spec.md`、`unistackbot_description/mobile_manipulators/.gitkeep` 及最新文档均已在工作区），因此**无需**做无意义的 `git merge StationPro`，直接完成本分支 6 批提交后删除 `StationPro` 即可。
4. **严禁自动 `git push`**：远端推送与旧远端分支删除留给用户审核后手动执行。

---

## 1. 阶段一：创建只读归档 Tag（在修改任何分支指针前执行）

先锁定旧 `main` 与旧 `dev`（含早期 `xarm7`/`r1_7a`/`r1_pro`/`galbot_s1` 四台开源机型资产）以便日后随时回溯：

```bash
cd /home/work/project/git_project/UniStackBot_ws/src/UniStackBot

# 核对前置条件：当前在 unistackbot 分支，暂存区为空
test "$(git branch --show-current)" = "unistackbot"
test -z "$(git diff --cached --name-only)"

# 打两个带注释的归档 Tag
git tag -a archive/v0.1-main-d225c39 d225c392483b9af68dd44cd44e562609482f0ab3 \
  -m "Archive main baseline before branch consolidation"
git tag -a archive/v0.2-multirobot-dev 41ab03197f5941908def634c540c29e1c28dec3f \
  -m "Archive dev baseline retaining multi-robot assets (xarm7/r1_7a/r1_pro/galbot_s1)"
```

---

## 2. 阶段二：按 6 个逻辑模块分批提交当前工作区

每批执行前先用 `git diff --cached --stat` 核对暂存文件清单，确认**不含 `COLCON_IGNORE`、不含 `.claude`、不含任何 `mos_log` 或 MOS URDF**，再提交：

### 批次 1：无锁并发原语、接口 IDL 与算法契约 SDK

```bash
git add \
  unistackbot_common/README.md \
  unistackbot_common/sp_latest \
  unistackbot_common/stale_watch/README.md \
  unistackbot_interface \
  unistackbot_algorithm

git commit -m "feat(core): 新增 SpscExchangeBuffer、控制宿主 IDL 与 ControlAlgorithm 契约 SDK"
```

### 批次 2：算法求解器与控制插件（`unistackbot_algorithm_solvers`）

```bash
git add unistackbot_algorithm_solvers

git commit -m "feat(solvers): 新增 ControlAlgorithm 插件注册、4WS 底盘与全身 WBC 适配"
```

### 批次 3：硬件协议/状态机/UDP V2、`RobotSystem` 写门控与仿真初值支持

```bash
git add \
  unistackbot_hardware \
  unistackbot_robot_system \
  unistackbot_sim_control/core/src/sim_control_hardware.cpp

git commit -m "feat(hardware): 升级 UDP/板级协议与安全状态机、RobotSystem 写门控及仿真 initial_value"
```

### 批次 4：`AlgorithmHost` 通用宿主、运行时与控制器反馈健康检查

```bash
git add unistackbot_controller

git commit -m "feat(controller): 落地 AlgorithmHost/Runtime 通用宿主与 JSB/EEB 反馈健康检查"
```

### 批次 5：描述目录占位、Bringup `deploy/2` 装配与产品兼容层

```bash
git add \
  unistackbot_description \
  unistackbot_bringup \
  unistackbot_products

git commit -m "feat(bringup): 新增 deploy/2 配方装配、补齐 mobile_manipulators/.gitkeep 并更新兼容层"
```

### 批次 6：文档体系重构、仓内口径统一与执行任务单归档

```bash
git add -A README.md CLAUDE.md docs

git commit -m "docs: 重构架构文档目录、统一 ulog 与外部模型口径并归档执行任务单"
```

### 批次收尾核对（必须全部通过才进入阶段三）

```bash
# 工作区除 COLCON_IGNORE 外必须完全干净！
git status --short
# 期望仅输出: ?? COLCON_IGNORE（若还有其他遗漏文件，归入最匹配的批次补齐或检查是否为垃圾文件）

# 确认 COLCON_IGNORE 未被跟踪
! git ls-files --error-unmatch COLCON_IGNORE 2>/dev/null
```

---

## 3. 阶段三：精简并对齐 3 条目标分支

```bash
# 1. 将当前分支 unistackbot 重命名为 unistackbot_22.04
git branch -m unistackbot unistackbot_22.04

# 2. 将 dev 指针推进到最新完整主线（与 unistackbot_22.04 对齐；旧 dev 已由 archive/v0.2-multirobot-dev 保护）
git branch -f dev unistackbot_22.04

# 3. 删除旧分支 StationPro（其 2 条文档提交已被当前主线覆盖）
git branch -D StationPro

# 4. 确认 main 未被移动，仍精确指向 d225c39
test "$(git rev-parse main)" = "d225c392483b9af68dd44cd44e562609482f0ab3"
```

---

## 4. 阶段四：全维度验证（必须真实运行并回报原始输出）

```bash
# 1. 核对本地分支恰为 3 条、Tag 恰为 2 个
git branch -vv
git tag -l -n1
git log --graph --oneline --decorate --all -n 12

# 2. 核对工作区仅剩未跟踪的 COLCON_IGNORE
git status --short

# 3. 静态安全复核：确认最新 HEAD 仍零 mos_log 代码、零内置 MOS URDF、.gitkeep 已入库
git ls-files --error-unmatch unistackbot_description/mobile_manipulators/.gitkeep
! git ls-tree -r --name-only HEAD | grep -iE 'mos_legacy|mobile_manipulators/mos_p20|mos_p20\.urdf|unistackbot_common/mos_log'
! git grep -qE "mos_log/mos_log|MOS_(TRACE|DEBUG|INFO|WARN|ERROR|CRITICAL)|MOSLOG_|spdlog::spdlog" HEAD -- '*.cpp' '*.hpp' '*.h' '*CMakeLists.txt'

# 4. 零 ROS 核心组件单测（ulog + spsc_exchange_buffer）
g++ -std=c++17 -O2 -pthread -Wall -Wextra -Wconversion -Iunistackbot_common \
  unistackbot_common/ulog/test_ulog.cpp -o /tmp/test_ulog && /tmp/test_ulog | tail -n 5 && rm -f /tmp/test_ulog
g++ -std=c++17 -O2 -pthread -Iunistackbot_common \
  unistackbot_common/sp_latest/test_spsc_exchange.cpp -o /tmp/test_spsc_exchange && /tmp/test_spsc_exchange && rm -f /tmp/test_spsc_exchange

# 5. 独立临时前缀 ROS 2 增量构建验证（与之前同口径，不污染主构建目录）
source /opt/ros/humble/setup.bash
colcon --log-base /tmp/unistackbot_branch_check/log build \
  --paths \
    unistackbot_interface \
    unistackbot_description \
    unistackbot_algorithm \
    unistackbot_algorithm_solvers \
    unistackbot_hardware/protocol \
    unistackbot_hardware/statemachine \
    unistackbot_hardware/bus \
    unistackbot_hardware/udp_board_master \
    unistackbot_sim_control/core \
    unistackbot_sim_control/gazebo \
    unistackbot_sim_control/mujoco \
    unistackbot_controller \
    unistackbot_bringup \
    unistackbot_robot_system \
  --build-base /tmp/unistackbot_branch_check/build \
  --install-base /tmp/unistackbot_branch_check/install
```

---

## 5. 最终汇报格式

完成后向用户汇报：
1. **6 个新提交列表**：`git log --oneline -n 8` 及每笔提交的文件数统计（`git show --stat` 摘要）。
2. **分支与 Tag 终态表**：`main`、`dev`、`unistackbot_22.04` 各自的 SHA，2 个归档 Tag 的 SHA，以及 `git status --short` 原始输出。
3. **验证结果表**：静态检查、`test_ulog`、`test_spsc_exchange`、14 包 `colcon build` 的实际退出码与关键输出。
4. **后续手动同步远端命令参考**（仅列命令，不要实际执行 `git push`）：
   - 推送 2 个归档 Tag
   - 推送更新后的 `dev` 与新建的 `unistackbot_22.04`
   - 删除远端旧分支 `StationPro` 与 `unistackbot`
