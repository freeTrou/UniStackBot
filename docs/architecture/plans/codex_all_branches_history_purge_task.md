# Codex 任务单：全分支确认 `ulog` 并彻底重写历史清除 MOS URDF/Mesh

> **目标仓库**：`/home/work/project/git_project/UniStackBot_ws/src/UniStackBot`  
> **覆盖分支**：全部分支（`main`、`dev`、`StationPro`、`unistackbot`）  
> **核心策略**：**隔离镜像重写历史 + 强制全量备份 + 零触碰 `unistackbot` 现有 dirty 工作区 + 仅本地更新，严禁 `git push`**

---

## 0. 盘点事实与执行红线

### 0.1 已核实的基线事实

- `main`（`d225c39`）：原本即为 `ulog`，从未包含任何 MOS URDF/mesh。**重写后其 commit SHA 必须保持 `d225c392483b9af68dd44cd44e562609482f0ab3` 不变**。
- `mos_log`：从未进入任何 Git 提交历史；当前 `unistackbot` 工作区已在上一轮完整回退为 `ulog` 且审核通过。
- 全历史（`--all`）中曾包含 MOS URDF/mesh 的路径仅有两个目录树（共涉及 5 个提交：`278cf1a`、`6e8a779`、`2e04d40`、`73edb52`、`5a9de65`）：
  1. `unistackbot_products/mos_legacy`（含 `mos_p20_description` 整包及 26 个 STL）
  2. `unistackbot_description/mobile_manipulators/mos_p20`（含 `urdf/`、`original/`、`meshes/*.STL`、`README.md`）
- `git-filter-repo` 未安装，本任务统一使用内置 `git filter-branch` 在**独立裸仓库镜像**中执行（仅重写约数十个提交，数秒完成，零外部依赖）。

### 0.2 执行红线（违背任一条立即停止）

1. **严禁破坏 `unistackbot` 当前 dirty 工作区**：
   - 禁止在主工作区执行 `git checkout <其他分支>`、`git reset --hard`、`git stash`、`git clean`。
   - 重写前必须保存完整 `.git` 备份、全分支 `git bundle` 以及当前工作区 `git diff` 快照；重写后必须逐字节校验非 MOS 文件的 `git diff` 与重写前完全一致。
2. **严禁执行 `git push` 或 `git fetch origin`**：
   - 本轮仅更新本地分支，**不要推送远端**（待人工审核后再决定是否强推）。
   - 删除本地残留的 `refs/remotes/origin/dev` 与 `refs/remotes/origin/StationPro` 后**不要再执行 `git fetch origin`**，否则会把远端旧 MOS 大对象重新拉回 `.git`。
3. **`unistackbot` 分支保持未提交状态**：
   - 重写后更新 `unistackbot` 指针和索引（`git reset --mixed`），**不要**在 `unistackbot` 分支新增 commit。
4. **`dev` 与 `StationPro` 在独立临时 worktree 中补充清理提交**：
   - 只做最小的 `.gitkeep` 与文档注释对齐，不夹带无关改动。

---

## 1. 阶段一：全量备份与重写前基线快照（必须最先执行）

在主仓 `/home/work/project/git_project/UniStackBot_ws/src/UniStackBot` 执行：

```bash
BACKUP_DIR=/tmp/unistackbot_history_purge_backup
rm -rf "$BACKUP_DIR" && mkdir -p "$BACKUP_DIR"

# 1. 全量 bundle 与 .git 目录备份（可 100% 原样回滚）
git bundle create "$BACKUP_DIR/repo_all.bundle" --all
cp -a .git "$BACKUP_DIR/dot_git_backup"

# 2. 记录重写前分支指针、对象库大小与非 MOS 工作区 diff（用于事后逐字节校验）
git show-ref > "$BACKUP_DIR/refs_before.txt"
du -sh .git > "$BACKUP_DIR/git_size_before.txt"
git diff -- ':!unistackbot_description/mobile_manipulators/mos_p20' > "$BACKUP_DIR/worktree_before.diff"
git status --short > "$BACKUP_DIR/status_before.txt"
```

确认 `$BACKUP_DIR/repo_all.bundle` 与 `$BACKUP_DIR/dot_git_backup` 均已生成后再进入阶段二。

---

## 2. 阶段二：在独立裸镜像中彻底抹除历史 MOS URDF/Mesh

```bash
MIRROR=/tmp/unistackbot_rewrite.git
rm -rf "$MIRROR"
git clone --bare /home/work/project/git_project/UniStackBot_ws/src/UniStackBot "$MIRROR"
cd "$MIRROR"

# 彻底清除全历史中的两个 MOS URDF/mesh 目录树
FILTER_BRANCH_SQUELCH_WARNING=1 git filter-branch --force --prune-empty \
  --index-filter 'git rm -rf --cached --ignore-unmatch unistackbot_products/mos_legacy unistackbot_description/mobile_manipulators/mos_p20' \
  --tag-name-filter cat -- --all

# 清理 filter-branch 备份引用与旧对象
git for-each-ref --format='delete %(refname)' refs/original | git update-ref --stdin
git reflog expire --expire=now --all
git gc --prune=now --aggressive
```

在 `$MIRROR` 中执行**前置门禁检查**（全部通过才可进入阶段三）：

```bash
# 1. main 提交 SHA 必须丝毫未变
test "$(git rev-parse refs/heads/main)" = "d225c392483b9af68dd44cd44e562609482f0ab3"

# 2. 全历史提交不再触及两个 MOS 目录
test -z "$(git log --all --oneline -- unistackbot_products/mos_legacy unistackbot_description/mobile_manipulators/mos_p20)"

# 3. 对象库中不再存在任何 MOS URDF/xacro/STL/mos_legacy 对象
! git rev-list --objects --all | grep -iE 'mos_legacy|mobile_manipulators/mos_p20|mos_p20\.urdf'

# 4. 四分支均完好保留 unistackbot_common/ulog
for b in main dev StationPro unistackbot; do
  test "$(git ls-tree -r --name-only "$b" unistackbot_common/ulog | wc -l)" -eq 5
done
```

---

## 3. 阶段三：在临时 Worktree 中为 `dev` 和 `StationPro` 补齐最小文档/`.gitkeep` 提交

> 在 `$MIRROR` 上创建临时 worktree 操作，**不触碰主工作区**。

### 3.1 `dev` 分支（`/tmp/wt_dev`）

```bash
rm -rf /tmp/wt_dev
git --git-dir="$MIRROR" worktree add /tmp/wt_dev dev
```

在 `/tmp/wt_dev` 内执行：
1. 检查 `unistackbot_products/README.md`，移除指向已删 `mos_legacy/` / `mos_p20_description` 的表格行，并补充一句说明：本仓不内置 MOS 模型资产，由外部路径按需提供。
2. 检查 `git grep -nE 'mos_legacy|mos_p20_description'` 确认无遗留引用。
3. 验证 `unistackbot_common/ulog/test_ulog.cpp` 可独立 `g++` 编译运行通过，并确保不留下临时二进制。
4. 在 `/tmp/wt_dev` 提交 1 个干净 commit：
   ```bash
   git -C /tmp/wt_dev add unistackbot_products/README.md
   git -C /tmp/wt_dev commit -m "docs: 移除 mos_legacy 文档引用（同步清除 MOS URDF 资产）"
   ```
5. 清理临时 worktree：`git --git-dir="$MIRROR" worktree remove /tmp/wt_dev`。

### 3.2 `StationPro` 分支（`/tmp/wt_StationPro`）

```bash
rm -rf /tmp/wt_StationPro
git --git-dir="$MIRROR" worktree add /tmp/wt_StationPro StationPro
```

在 `/tmp/wt_StationPro` 内执行：
1. **必须补齐** `unistackbot_description/mobile_manipulators/.gitkeep`（空文件），保证 `unistackbot_description/CMakeLists.txt` 的 `install(DIRECTORY ... mobile_manipulators ...)` 正常安装。
2. 更新以下 3 处过时文档/注释（仅做最小说明同步，不改功能代码）：
   - `CLAUDE.md`：更新原先写明“mos_p20 迁入 `unistackbot_description/mobile_manipulators/mos_p20/`”的说明，改为本仓不内置 MOS URDF/mesh，按需由外部路径提供；明确日志统一保持 `unistackbot_common/ulog`。
   - `unistackbot_products/README.md`：同上，移除“mos_p20 迁入 `unistackbot_description/mobile_manipulators/mos_p20/`”说明。
   - `unistackbot_bringup/config/mos_p20_controllers.yaml`：`machine_main.ros__parameters.xacro` 上方增加注释 `# 使用前请将下方模型路径替换为外部 MOS 模型路径。`。
3. 校验保留机型 `xacro` 展开（`piper`、`stationlite`、`arm7_test`）及 `unistackbot_description` 在独立临时前缀下 `colcon build` 通过。
4. 在 `/tmp/wt_StationPro` 提交 1 个干净 commit：
   ```bash
   git -C /tmp/wt_StationPro add \
     unistackbot_description/mobile_manipulators/.gitkeep \
     CLAUDE.md \
     unistackbot_products/README.md \
     unistackbot_bringup/config/mos_p20_controllers.yaml
   git -C /tmp/wt_StationPro commit -m "chore: 移除内置 MOS URDF 后补齐 .gitkeep 并同步文档注释"
   ```
5. 清理临时 worktree：`git --git-dir="$MIRROR" worktree remove /tmp/wt_StationPro`。

---

## 4. 阶段四：安全回写主仓本地引用并物理清理旧对象（零破坏 `unistackbot` dirty 工作区）

回到主仓 `/home/work/project/git_project/UniStackBot_ws/src/UniStackBot` 执行：

```bash
cd /home/work/project/git_project/UniStackBot_ws/src/UniStackBot

# 1. 确认当前仍在 unistackbot 分支且暂存区为空
test "$(git branch --show-current)" = "unistackbot"
test -z "$(git diff --cached --name-only)"

# 2. 移除会钉住旧 MOS 大对象的远端跟踪分支引用（main 未改，保留 origin/main）
git update-ref -d refs/remotes/origin/dev || true
git update-ref -d refs/remotes/origin/StationPro || true

# 3. 从已验证的镜像拉取重写后的本地分支（unistackbot 先落临时分支名）
git fetch "$MIRROR" \
  +refs/heads/main:refs/heads/main \
  +refs/heads/dev:refs/heads/dev \
  +refs/heads/StationPro:refs/heads/StationPro \
  +refs/heads/unistackbot:refs/heads/unistackbot_rewritten

# 4. 仅移动 unistackbot 分支指针与索引，绝不触碰任何工作区文件！
git reset --mixed unistackbot_rewritten
git branch -D unistackbot_rewritten

# 5. 物理清除所有不可达旧对象（含 105MB MOS STL 历史对象）
git reflog expire --expire=now --all
git gc --prune=now --aggressive

# 6. 清理镜像临时目录（保留 /tmp/unistackbot_history_purge_backup 供审核与回滚）
rm -rf "$MIRROR"
```

---

## 5. 阶段五：全维度验收（必须真实运行并回报原始输出）

在主仓 `/home/work/project/git_project/UniStackBot_ws/src/UniStackBot` 运行以下全部验证：

```bash
# 1. 校验 unistackbot 工作区所有非 MOS 修改与重写前逐字节一致！
git diff > /tmp/unistackbot_history_purge_backup/worktree_after.diff
diff -u /tmp/unistackbot_history_purge_backup/worktree_before.diff \
        /tmp/unistackbot_history_purge_backup/worktree_after.diff
# 期望: 退出码 0，输出为空（证明 0 字节回归！）

# 2. 校验主仓全对象库已物理抹除全部 MOS URDF/xacro/STL 对象
! git rev-list --objects --all | grep -iE 'mos_legacy|mobile_manipulators/mos_p20|mos_p20\.urdf'
# 期望: 退出码 0（零命中）

# 3. 校验四分支全部为 ulog、无 mos_log 代码/组件、无内置 MOS URDF
for b in main dev StationPro unistackbot; do
  echo "=== CHECK $b ==="
  test "$(git ls-tree -r --name-only "$b" unistackbot_common/ulog | wc -l)" -eq 5
  test -z "$(git ls-tree -r --name-only "$b" unistackbot_common/mos_log)"
  test -z "$(git ls-tree -r --name-only "$b" | grep -iE 'mos_legacy|mobile_manipulators/mos_p20|mos_p20\.urdf')"
  ! git grep -qE "mos_log/mos_log|MOS_(TRACE|DEBUG|INFO|WARN|ERROR|CRITICAL)|MOSLOG_|spdlog::spdlog" "$b" -- '*.cpp' '*.hpp' '*.h' '*CMakeLists.txt'
done

# 4. 校验 main 提交 SHA 未变、.git 体积明显缩小、remote origin 保留完好
test "$(git rev-parse main)" = "d225c392483b9af68dd44cd44e562609482f0ab3"
du -sh .git
git show-ref
git remote -v

# 5. 校验当前 unistackbot 工作区 status（原本 30 条 mos_p20 删除记录应已消失，其余保留）
git status --short | wc -l
test -f unistackbot_description/mobile_manipulators/.gitkeep
```

---

## 6. 最终汇报格式

完成后向用户汇报：
1. **备份位置**：列出 `/tmp/unistackbot_history_purge_backup/` 内容（供审核确认前保留，勿删）。
2. **分支前后对照表**：4 个分支重写前/后的 SHA、commit 说明、`.git` 体积变化（重写前 135M → 重写后实测值）。
3. **验证结果表**：逐项列出阶段三（`dev` / `StationPro` 验证）与阶段五（5 项终验，特别是 `worktree_before.diff` vs `worktree_after.diff` 零差异证明）的实际输出与退出码。
4. **后续推送提示**：明确列出审核通过后用户需自行执行的强推命令（仅写说明，不要实际执行 `git push`）。
