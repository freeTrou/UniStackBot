# Codex P17 任务单：彻底清除 `arm7_test` 内部原型模型及全分支 Git 历史（方案 B）

> 目标仓库：`/home/work/project/git_project/UniStackBot_ws/src/UniStackBot`
> 目标分支：`unistackbot_22.04`（基于 P16 已通过审核的 `5877f2c`）+ `dev` + `archive/v0.2-multirobot-dev`
> 核心纪律：**先完整备份再重写历史；`main`（`d225c392483b9af68dd44cd44e562609482f0ab3`）与 `archive/v0.1-main-d225c39` 必须丝毫不变；严禁执行 `git push` 或 `git fetch origin`**。

---

## 一、背景与已核实基线

`arm7_test` 源自内部未发布产品原型 CAD（`机械臂-咖爷-URDF-含片体-V2.stp` / StationPro 7 轴测试版，29 MB / 2,410 个文件，含 2,401 个 STL 与 `original/`）。为确保本仓对外开源干净无内部模型泄露，用户已拍板 **方案 B**：
1. **阶段 1**：在 `unistackbot_22.04` 彻底清理 `arm7_test` 模型、配置、测试与现役文档引用（内置机型收口为 3 款公开机型：`piper`、`stationlite`、`r1_pro`），完成双档构建、单测与全量 9/9 E2E 验收；
2. **阶段 2**：在独立裸仓库镜像中重写 Git 历史，彻底抹除 `unistackbot_22.04`、`dev` 与 `archive/v0.2-multirobot-dev` 历史上所有 `arm7_test` 路径与大对象（`main` 本就不含 `arm7_test`，SHA 保持不变），压缩回收 `.git` 空间，并在汇报中给出用户手动强推所需的精确 `--force-with-lease` 命令。

### 核实的重写前远端基线（保留供手动 `--force-with-lease` 使用）
- `refs/heads/main`：`d225c392483b9af68dd44cd44e562609482f0ab3`（0 个 `arm7_test` 文件，**不可变化**）
- `refs/tags/archive/v0.1-main-d225c39`：`fefbf1c483c9560eeaa8ae25bebe54f61f74e214`（0 个 `arm7_test` 文件，**不可变化**）
- `refs/remotes/origin/dev`：`94f3614db7d5dfa0daeeb6886bc5e5f32bdf7166`
- `refs/remotes/origin/unistackbot_22.04`：`dc5d3a55624a1da8463ceaeada32433b59250261`
- `refs/tags/archive/v0.2-multirobot-dev`：`381e441a12b73a5168b3ceec60719446284d3da4`（含 2,409 个 `arm7_test` 文件，须一并重写清除）

---

## 二、红线与硬约束

1. **框架核心零改动**：严禁改动 `unistackbot_common/`、`unistackbot_algorithm/`、`unistackbot_algorithm_solvers/`、`unistackbot_hardware/`、`unistackbot_robot_system/`、`unistackbot_sim_control/`（源码）、`unistackbot_controller/`、`unistackbot_interface/`、`unistackbot_bringup/launch/robot.launch.py`、`unistackbot_bringup/unistackbot_bringup/`、`unistackbot_bringup/scripts/`、`unistackbot_demo/`、`unistackbot_tool/`。
   - 注意：`urdf_fk`、`trac_ik_solver`、`display.launch.py` 中提到的 `xarm7` 是公开 7 轴臂注释/测试参数，与 `arm7_test` 无关，**不得误删**。
2. **`README.md` 受保护章节铁律**：根目录 `README.md` 的 Ubuntu 22.04 / ROS 2 Humble 环境安装、ARM64、CycloneDDS 三章节必须**逐字节保留**。
3. **历史重写零数据丢失**：阶段 2 执行前必须把全仓 `git bundle` 与 `.git` 完整备份至 `/tmp/unistackbot_arm7_purge_backup/`；在独立裸镜像通过全部门禁检查后，才允许回灌本地仓库。
4. **严禁 `git push` 与 `git fetch origin`**：清除本地过期 `refs/remotes/origin/dev` 与 `refs/remotes/origin/unistackbot_22.04`（以释放 `.git` 中旧对象）后，**严禁执行 `git fetch origin`**，否则会把远端旧 29 MB STL 重新拉回 `.git`。
5. **保留历史任务单文本完整性**：阶段 1 与阶段 2 不需要去修改 `docs/architecture/plans/codex_p0..p16_*.md` 历史文本（它们不包含任何 CAD/URDF/STL 二进制，也不含 `咖爷` 字样）；仅维护 `docs/architecture/plans/README.md` 并纳入本任务单。

---

## 三、阶段 1：当前分支 `unistackbot_22.04` 工作树彻底清理与验收

### 3.1 删除模型、配置与专属 E2E
- 彻底删除目录与文件：
  - `unistackbot_description/arms/arm7_test/`（29 MB / 2,410 文件）
  - `unistackbot_bringup/config/robots/arm7_test/`（4 份 YAML）
  - `test/e2e/verify_arm7_mujoco.sh`
  - `test/e2e/lib/arm7_mujoco_check.py`

### 3.2 更新测试入口与单测
- `test/run_all.sh`：从 `TESTS=(...)` 移除 `verify_arm7_mujoco`，现役 E2E 列表收口为 **9 条**（覆盖 `piper`、`stationlite`、`r1_pro` 与 UDP 环回）。
- `unistackbot_bringup/test/test_robot_config.py`：
  - 内置机型列表改为 `('piper', 'stationlite', 'r1_pro')`；
  - 错误提示正则改为 `'available robots:.*piper.*r1_pro.*stationlite'`；
  - 移除 `test_arm7_limits_match_both_models`（其余 10 项单测保持全通过）。

### 3.3 同步全仓现役文档（3 款内置公开机型：`piper` / `stationlite` / `r1_pro`）
同步移除以下现役文档中的 `arm7_test` 条目、表格行与示例命令，将内置机型数量统一更新为 3 款（`piper`、`stationlite`、`r1_pro`），并保持全仓 Markdown 断链为 0：
- `README.md`（逐字节保留环境安装 / ARM64 / CycloneDDS 章节）
- `CLAUDE.md`
- `test/README.md`
- `unistackbot_bringup/README.md`
- `unistackbot_description/README.md`、`unistackbot_description/arms/original_README.md`
- `unistackbot_sim_control/mujoco/README.md`、`unistackbot_sim_control/gazebo/README.md`
- `docs/guides/getting_started.md`
- `docs/guides/sim2real_backend_guide.md`
- `docs/guides/robot_import_sop.md`
- `docs/guides/ik_validation_playbook.md`（去除对 `arm7_test` 的现役示例引用）
- `docs/architecture/interfaces/external_ros_api.md`
- 纳入本任务单 `docs/architecture/plans/codex_p17_purge_arm7_test_and_history_task.md`，并在 `docs/architecture/plans/README.md` 保持 P16 `已通过审核`、将 P17 标记为 `（待独立审核）`。

### 3.4 阶段 1 本地提交与实测验收
1. 提交 1 笔整洁提交到 `unistackbot_22.04`：
   - `chore(models): 移除内部测试臂 arm7_test 模型、配置、测试与文档引用`
2. 静态检查：
   - 非历史任务单（排除 `.git/`、`.claude/`、`docs/architecture/plans/codex_p[0-9]*.md` 等历史归档）中扫描 `arm7_test` 与 `咖爷`：**0 命中**；
   - 全仓 Markdown 相对链接扫描：**BROKEN = 0**；
   - `README.md` 环境安装 / ARM64 / CycloneDDS 三章节与 `5877f2c` 逐字节一致；
   - 受保护核心目录相对 `5877f2c` 零改动。
3. 双档构建、单测与 E2E 回归（在阶段 2 重写历史前或重写后均须确认最终树全部通过；建议在阶段 2 历史重写完成后对最终本地工作树跑完整双档构建 + 单测 + 9/9 `bash test/run_all.sh` 作为最终铁证！）：
   - `/tmp/unistackbot_p17_pure`（纯框架 20 包，`--packages-skip mos_compat`）：退出码 0；
   - `/tmp/unistackbot_p17_full`（全量 21 包）：退出码 0；
   - 硬件 6 包 + `unistackbot_robot_system` 共 14 份 `stderr.log` 全部为 **0 字节**；
   - `robot_config` 单测 10/10 OK，`unified_controller_bindings`、`bus_registry`、`robot_system_multichannel`、`sim_channels` 全通；
   - `bash test/run_all.sh`：**9 PASS / 0 FAIL**（退出码 0）。

---

## 四、阶段 2：全分支 Git 历史彻底抹除 `arm7_test`（独立裸镜像安全重写）

### 4.1 强制全量备份（必须先完成）
在阶段 1 提交落盘、确认 `git status --short` 为空后，于仓库根目录执行：

```bash
BACKUP_DIR=/tmp/unistackbot_arm7_purge_backup
rm -rf "$BACKUP_DIR" && mkdir -p "$BACKUP_DIR"

git bundle create "$BACKUP_DIR/repo_all.bundle" --all
cp -a .git "$BACKUP_DIR/dot_git_backup"
git show-ref > "$BACKUP_DIR/refs_before.txt"
du -sh .git > "$BACKUP_DIR/git_size_before.txt"
git rev-parse HEAD > "$BACKUP_DIR/head_tree_before.txt"
git rev-parse 'HEAD^{tree}' > "$BACKUP_DIR/head_tree_sha_before.txt"
```

### 4.2 独立裸镜像历史重写
在独立裸镜像 `/tmp/unistackbot_arm7_rewrite.git` 中清除历史上全部 `arm7_test` 路径（包含所有历史演进路径，共覆盖 2,421 个历史文件对象）：

```bash
MIRROR=/tmp/unistackbot_arm7_rewrite.git
rm -rf "$MIRROR"
git clone --bare /home/work/project/git_project/UniStackBot_ws/src/UniStackBot "$MIRROR"
cd "$MIRROR"

FILTER_BRANCH_SQUELCH_WARNING=1 git filter-branch --force --prune-empty \
  --index-filter 'git rm -rf --cached --ignore-unmatch \
    unistackbot_description/arms/arm7_test \
    unistackbot_bringup/config/robots/arm7_test \
    unistackbot_bringup/config/arm7_test_controllers.yaml \
    unistackbot_bringup/config/arm7_test_acceptance.yaml \
    unistackbot_demo/scripts/arm7_test_arm \
    test/verify_arm7_mujoco.sh \
    test/arm7_mujoco_check.py \
    test/e2e/verify_arm7_mujoco.sh \
    test/e2e/lib/arm7_mujoco_check.py' \
  --tag-name-filter cat -- --all

# 清理 filter-branch 原始引用与旧对象
git for-each-ref --format='delete %(refname)' refs/original | git update-ref --stdin
git reflog expire --expire=now --all
git gc --prune=now --aggressive
```

### 4.3 镜像前置门禁检查（全部通过才允许回灌主仓）
在 `$MIRROR` 中必须逐条验证通过：
1. `main` 未变：`test "$(git rev-parse refs/heads/main)" = "d225c392483b9af68dd44cd44e562609482f0ab3"`
2. `archive/v0.1-main-d225c39` 未变：`test "$(git rev-parse refs/tags/archive/v0.1-main-d225c39)" = "fefbf1c483c9560eeaa8ae25bebe54f61f74e214"`
3. 全历史对象库零 `arm7_test` 残留：
   ```bash
   ! git rev-list --objects --all | grep -iE 'arms/arm7_test|robots/arm7_test|arm7_test_controllers|arm7_test_acceptance|arm7_test_arm|arm7_mujoco'
   ```
4. `unistackbot_22.04` 顶层 tree SHA 与重写前阶段 1 提交的 `HEAD^{tree}` **完全一致**（确保重写过程没有误删任何非 `arm7_test` 文件！）：
   ```bash
   test "$(git rev-parse refs/heads/unistackbot_22.04^{tree})" = "$(cat $BACKUP_DIR/head_tree_sha_before.txt)"
   ```
5. 检查 `dev` 与 `archive/v0.2-multirobot-dev` 已成功移除 `arm7_test` 且其余文件完好。

### 4.4 安全回灌主仓库与 `.git` 对象清理
在主仓库 `/home/work/project/git_project/UniStackBot_ws/src/UniStackBot` 中：
1. 从 `$MIRROR` 获取重写后的本地分支与重写后的 `archive/v0.2-multirobot-dev` 标签（**不得触碰 `main` 与 `archive/v0.1-main-d225c39`**）：
   - 更新 `refs/heads/unistackbot_22.04`、`refs/heads/dev`、`refs/tags/archive/v0.2-multirobot-dev`；
   - 删除本地指向旧历史的远端跟踪引用 `refs/remotes/origin/dev` 与 `refs/remotes/origin/unistackbot_22.04`（防止它们钉住旧 29 MB 对象导致 `gc` 回收不掉；**严禁再执行 `git fetch origin`**）；
   - `git reset --hard refs/heads/unistackbot_22.04`（工作树与 `HEAD^{tree}` 逐字节一致）；
   - `git reflog expire --expire=now --all && git gc --prune=now --aggressive`。
2. 在主仓复核终态门禁：
   - `git rev-parse main` 仍为 `d225c392483b9af68dd44cd44e562609482f0ab3`；
   - `git rev-list --objects --all | grep -iE 'arms/arm7_test|robots/arm7_test|arm7_test_controllers|arm7_test_acceptance|arm7_test_arm|arm7_mujoco'` 为 **0 命中**；
   - 对比 `du -sh .git` 前后体积变化（如实记录瘦身幅度）；
   - `git status --short` 为空、`git fsck --full` 通过；
   - 最终跑通双档独立构建（20/20 + 21/21，硬件 14 份 `stderr.log` = 0 B）、`robot_config` 10/10 单测、以及 `bash test/run_all.sh` **9 PASS / 0 FAIL**。

---

## 五、交付报告要求

1. **严禁执行 `git push`**，工作区必须保持 `git status --short` 为空；
2. 保留 `/tmp/unistackbot_arm7_purge_backup/`、`/tmp/unistackbot_p17_pure/`、`/tmp/unistackbot_p17_full/` 及验收日志供独立审核；
3. 在执行报告中如实给出：
   - 重写前后 `main` / `dev` / `unistackbot_22.04` / `archive/*` 新旧 SHA 对照表与 `.git` 体积前后对比；
   - 静态扫描、零对象残留验证、双档构建、单测与 9/9 E2E 实测结果；
   - 一条用户审核后可直接复制执行的手动 `--force-with-lease` 原子推送参考命令（基于重写前记录的 `origin/dev=94f3614db7d5dfa0daeeb6886bc5e5f32bdf7166` 与 `origin/unistackbot_22.04=dc5d3a55624a1da8463ceaeada32433b59250261`）。
