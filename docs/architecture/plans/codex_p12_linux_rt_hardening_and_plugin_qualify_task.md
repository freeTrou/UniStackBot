# Codex 任务单（P12）：Linux 实时防护闭环、`sched_rt_runtime_us` 预留接口、目标机体检与外部算法准入工具

> **目标仓库**：`/home/work/project/git_project/UniStackBot_ws/src/UniStackBot`  
> **目标分支**：`unistackbot_22.04`（仅在当前分支本地提交；**严禁 `git push`**，**严禁修改 `dev`/`main`**）  
> **核心目标**：
> 1. **框架内部 Linux 实时防护补强**：`inline_rt` 默认 50% 周期安全预算（不再默认不限），`robot_config.py` 启动前静态拦截多宿主 `inline_rt` 预算总和超 50%，`AlgorithmHost` 启用 `inline_rt` 时自动联动 `rt_tune::lock_memory()` 并增加 `CLOCK_THREAD_CPUTIME_ID` 归因统计（区分算法超算 vs OS 抢占）；
> 2. **核心层预留 `sched_rt_runtime_us` 关闭与恢复接口**：在零 ROS `unistackbot_common/rt_tune/rt_tune.hpp` 新增 `read_rt_throttle` / `disable_rt_throttle` / `restore_rt_throttle` 显式 opt-in 接口（支持自定义路径便于无 root 单测），并在 `test/rt_tune_boot.sh` 增加 `--disable-rt-throttle` / `--restore-rt-throttle` 开关；
> 3. **目标机 RT 体检工具与外部算法准入测试套件**：新增 `unistackbot_tool/scripts/rt_machine_check.py`（免 root 体检 + 满载 WCET 判准）与 `unistackbot_controller` 通用插件准入 CLI `qualify_algorithm_plugin`（一键覆盖第 1 关 ABI/脏输入、第 2 关生命周期/非零锚定/急停不重放/失鲜、第 3 关 `heap_calls == 0` 零堆分配 + 双时钟 WCET）。

---

## 0. 执行红线（必读）

1. **绝不静默修改系统内核参数**：
   - `rt_tune::disable_rt_throttle()` 仅作为**显式 opt-in 预留接口**，框架默认启动流程严禁自动改写 `/proc/sys/kernel/sched_rt_runtime_us`；无 root/CAP_SYS_ADMIN 权限时返回明确 `errno`（如 `EACCES`/`EPERM`），绝不静默吞错。
2. **RT 热路径绝对纯净**：
   - `AlgorithmHost::update()` 在 `inline_rt` 下采样 `CLOCK_THREAD_CPUTIME_ID` 仅用轻量 `clock_gettime`，超时日志一律推迟到非 RT 侧限流打印（RT 路径 0 日志、0 锁、0 堆分配）。
3. **既有架构红线不变**：
   - `unistackbot_common`、`unistackbot_algorithm/control/`、`unistackbot_algorithm_runtime` 保持 **100% 零 ROS 依赖**；
   - 实时线程交换原语统一复用 `unistackbot_common`（严禁业务包私造并发队列/缓冲）；
   - 零跨包 `../`、`robot.launch.py` 零机型硬编码、`RobotSystem` 零 UDP 私有符号、保持 `ulog`、严禁删减 `README.md` 环境搭建/ARM64/CycloneDDS 章节。

---

## 1. 阶段一：`unistackbot_common/rt_tune` 预留 `sched_rt_runtime_us` 接口与脚本集成

### 1.1 扩展 `unistackbot_common/rt_tune/rt_tune.hpp`（纯 C++17，零 ROS）
新增显式 RT 节流查询/关闭/恢复接口（通过默认路径参数支持无 root 离线单测）：
```cpp
inline constexpr const char * kDefaultRtRuntimePath = "/proc/sys/kernel/sched_rt_runtime_us";
inline constexpr const char * kDefaultRtPeriodPath  = "/proc/sys/kernel/sched_rt_period_us";

// 读取内核 RT 节流参数；返回 0 成功，否则返回 errno
[[nodiscard]] inline int read_rt_throttle(
  std::int64_t & runtime_us, std::int64_t & period_us,
  const char * runtime_path = kDefaultRtRuntimePath,
  const char * period_path  = kDefaultRtPeriodPath) noexcept;

// 显式写入 -1 关闭内核 RT 节流（需 root / CAP_SYS_ADMIN；仅建议在已核隔离或带看门狗的专用机上调用）
// 若 prev_runtime_us 非空，写入前先保存旧值；返回 0 成功，否则返回 errno
[[nodiscard]] inline int disable_rt_throttle(
  std::int64_t * prev_runtime_us = nullptr,
  const char * runtime_path = kDefaultRtRuntimePath) noexcept;

// 恢复内核 RT 节流值（仅接受 -1 或 >0 的合法微秒值，否则返回 EINVAL）
[[nodiscard]] inline int restore_rt_throttle(
  std::int64_t runtime_us = 950000,
  const char * runtime_path = kDefaultRtRuntimePath) noexcept;
```
- 在 `unistackbot_common/rt_tune/` 独立单测中补充（清空 ROS 环境编跑）：
  - 使用 `/tmp` 临时文件模拟 `sched_rt_runtime_us` / `sched_rt_period_us`，验证读取、关闭写 `-1` 并返回旧值 `950000`、恢复原值、非法值（如 `0`、`-2`）返回 `EINVAL` 及只读路径返回 `EACCES`；
  - 对真实 `/proc/sys/kernel/sched_rt_runtime_us` 做只读 `read_rt_throttle` 核验。

### 1.2 同步扩展 `test/rt_tune_boot.sh`
- 新增可选显式标志（默认不改写 `sched_rt_runtime_us`，保持原行为 100% 兼容）：
  - `--disable-rt-throttle`：打印明确风险提示（建议配合 `isolcpus` / 看门狗使用），写入 `-1` 到 `/proc/sys/kernel/sched_rt_runtime_us`；
  - `--restore-rt-throttle`：恢复 `/proc/sys/kernel/sched_rt_runtime_us` 为 `950000`。

---

## 2. 阶段二：框架内部 `inline_rt` 实时防护补强

### 2.1 `AlgorithmHost` 默认 50% 预算、自动锁页联动与双时钟归因
修改 `unistackbot_controller/algorithm_host/algorithm_host_controller.{hpp,cpp}`：
1. **安全默认预算（防漏配裸奔）**：
   - 当 `execution_mode == "inline_rt"` 时：
     - 若未显式提供参数 `inline_rt_budget_us`：自动设为 **`static_cast<int64_t>(0.5 * dt_s_ * 1e6)`**（例如 500Hz/2ms → `1000 μs`，1kHz/1ms → `500 μs`）；
     - 若显式提供 `inline_rt_budget_us == 0`：显式关闭超时判定（仅统计）；
     - 若显式提供 `inline_rt_budget_us < 0` 或 `inline_rt_budget_us > static_cast<int64_t>(dt_s_ * 1e6)`：`on_init()` 直接返回 `ERROR` 拒启！
2. **自动锁页联动**：
   - 当 `execution_mode == "inline_rt"` 时，在 `on_configure()`（非 RT）自动调用 `unistackbot_common::rt_tune::lock_memory()`；
   - 若返回非 0（如普通开发机 `ulimit -l` 权限不足），打印清晰的 `WARN`（含 `strerror(rc)` 与 `ulimit -l` 调优提示），不阻塞仿真开发机启动；
   - 同处调用只读 `rt_tune::read_rt_throttle(...)`，若检测到内核仍处于默认节流（`runtime_us > 0`），记录一次 `INFO` 诊断日志告知当前节流状态（不改内核）。
3. **双时钟超时归因**：
   - 在 `inline_rt` 单拍执行前后除既有 `CLOCK_MONOTONIC`（墙钟 `wall_exec_ns`，用于硬截止期看门狗）外，额外读取轻量 `clock_gettime(CLOCK_THREAD_CPUTIME_ID, ...)` 得到纯线程 CPU 耗时 `cpu_exec_ns`，存入原子遥测变量（`last_overrun_wall_ns_`、`last_overrun_cpu_ns_`）；
   - 非 RT 限流告警日志中同时打印 `wall_us` 与 `cpu_us`（一眼区分“算法本身超算” vs “被 OS/高优中断抢占”）。

### 2.2 `robot_config.py` 多宿主 `inline_rt` 预算总和静态校验
修改 `unistackbot_bringup/unistackbot_bringup/robot_config.py`（及 `test/test_robot_config.py`）：
- 在 `load_robot()` 解析完选中模式的全部 `active` 宿主后：
  - 计算周期微秒 `period_us = 1e6 / update_rate`；
  - 遍历所有 `execution_mode == "inline_rt"` 的活跃宿主：
    - 读取其 `inline_rt_budget_us`（未配则按默认 `0.5 * dt_s * 1e6` 推算；显式配 `0` 则不计入预算总和校验；若单宿主 `> period_us` 直接报错）；
    - 统计非零预算总和 `total_inline_budget_us`：若 `total_inline_budget_us > 0.5 * period_us + 1e-6` → **启动前直接 `ValueError` fail-fast 拒启**，明确提示多宿主串行共享同一 CM 周期，请拆分预算使总和 `<= 50%` 周期（或将重算法改回 `async_worker`）！
- 在 `test_robot_config.py` 中补充单测：
  - 单宿主 `inline_rt` 默认 50% 放行；
  - 双/四宿主同时 `inline_rt` 若各自用默认 50%（总和 100%~200%）被启动前拦截；
  - 双宿主各自显式配 `25%` 预算（如 500Hz 下各 `500 μs`，总和 `1000 μs <= 50%`）放行；
  - 单宿主显式配 `> period_us` 拒启。

---

## 3. 阶段三：目标机 RT 体检工具与外部算法通用准入工具

### 3.1 目标机 RT 体检与 WCET 压测工具（`unistackbot_tool/scripts/rt_machine_check.py`）
新增可执行 Python 脚本（纯标准库，安装到 `unistackbot_tool`）：
1. **`--preflight [--cpus 1,2]`（只读体检，免 root）**：
   - 逐项输出 `PASS / WARN / FAIL` 体检表与修复命令提示：
     1. 内核版本与 `PREEMPT_RT`（检查 `/sys/kernel/realtime` 与 `uname -v`）；
     2. `/proc/sys/kernel/sched_rt_runtime_us` 与 `sched_rt_period_us` 状态（显示当前节流比或 `-1` 已关闭）；
     3. `/proc/cmdline` 中的核隔离参数（`isolcpus` / `nohz_full` / `rcu_nocbs`）；
     4. 目标核 `cpufreq/scaling_governor`（期望 `performance`）与 `cpuidle` 深睡档（是否存在退出延迟 > 2μs 未禁用的档）；
     5. `resource.getrlimit(RLIMIT_MEMLOCK)`（能否 `mlockall`）；
     6. `SCHED_FIFO` 权限探测（`/proc/self/status` `CapEff` / `RLIMIT_RTPRIO`）；
   - 支持 `--json` 输出结构化体检报告便于部署归档。
2. **`--bench` 模式（可选配合 `--mcap <file>` 或调用 `qualify_algorithm_plugin`）**：
   - 可直接分析 P8 黑匣子 `.mcap` 或拉起 `qualify_algorithm_plugin`（可选叠加 `test/cpu_load.py` 背景负载），汇总 `period_ns` / `exec_ns` 的 **P50 / P99 / P99.9 / Max**，按 **`max(exec_ns) < 0.5 × budget`（2× 安全余量）** 输出明确准入结论。

### 3.2 外部算法插件通用准入工具（`qualify_algorithm_plugin`）
在 `unistackbot_controller/tools/qualify_algorithm_plugin.cpp` 新增轻量 C++ CLI（安装为 `ros2 run unistackbot_controller qualify_algorithm_plugin`）：
- 支持参数：
  - `--plugin <pluginlib 名>`（必填，如 `joint_position_adapter`、`external_algorithm_adapter` 或任意外部插件）
  - `--config <controllers.yaml>` + `--host <宿主名>`（直接复用项目标准配置解析 `command_bindings` / `observation_bindings` / `private_config_path` / `dt_s`，外部算法工程师零重复配置！）
  - `--cycles <N>`（默认 `5000`）
  - `--budget-us <us>`（默认 `0.5 * dt_s * 1e6`）
  - `--check-rt-safe`（要求插件声明 `rt_safe == true` 并强制启用热路径零堆分配检测）
- 自动依次执行 **3 道准入关卡** 并打印清晰报告（全部通过退出码 `0`，任一项失败退出码 `1`）：
  1. **第 1 关（ABI v5 与脏输入防御）**：
     - 校验 `configure()` 成功、能力位读取正常；
     - 注入 `NaN`/`Inf` 观测值、非法 `cmd_type`、过期 TTL，断言 0 崩溃、0 非有限输出、0 越界 `resource_index`/`channel`、`refs.count <= capacity`；
  2. **第 2 关（生命周期与安全语义）**：
     - **非零锚定不跳零**：在合法非零初始位置 `activate()` 后无目标连跑 200 拍，断言输出紧贴初始实测位；
     - **`kStop` 握手与停止保持**：发合法目标运动后发 `kStop`，断言有界拍数内进入 `OutputClass::kBraking/kHolding` 与 `AlgorithmState::kHolding` 且停稳不漂移；
     - **恢复不重放旧轨迹**：发 `kResume` + `activate()` 重锚后无目标连跑 200 拍，断言不重放旧目标；
     - **观测失鲜降级**：将 `observation.fields[i].valid = false` 连跑 100 拍，断言输出有限且进入保护/保持不飞车；
     - **有界 `deactivate()`**：断言退出耗时 `< phase_deadline_ns` 且 `threads_stopped == true`；
  3. **第 3 关（RT 确定性与双时钟 WCET）**：
     - 当 `--check-rt-safe` 开启时，通过全局 `operator new` 钩子计数，断言 `activate()` + `submit()` + `cycles` 拍 `step()` 期间 **`heap_calls == 0`**；
     - 统计全部 `step()` 的 **墙钟（`CLOCK_MONOTONIC`）与纯 CPU（`CLOCK_THREAD_CPUTIME_ID`）** 的 P50 / P99 / P99.9 / Max（μs），并对照 `--budget-us` 输出是否超硬预算及 2× 余量评估。

---

## 4. 阶段四：文档同步、本地分批提交与全维度验收（严禁 `git push`，严禁动 `dev`/`main`）

### 4.1 同步文档
- 更新 `docs/guides/writing_control_algorithm_plugin.md`：增加“算法插件上线前 4 关准入流程”与 `qualify_algorithm_plugin` 使用示例；
- 更新 `unistackbot_tool/README.md` 与 `unistackbot_common/README.md`（补充 `rt_machine_check.py` 与 `rt_tune` RT 节流接口说明及风险提示）；
- 更新 `docs/architecture/interfaces/external_ros_api.md`（同步 `inline_rt_budget_us` 默认 50% 与多宿主预算总和校验规则）。

### 4.2 建议分批提交（在 `unistackbot_22.04`，顺带纳入已更新的 `docs/architecture/plans/README.md` 与本任务单）
1. `feat(common): 在 rt_tune 新增显式 sched_rt_runtime_us 查询关闭恢复接口与单测`
2. `feat(controller,bringup): 落地 inline_rt 默认 50% 预算、多宿主预算静态校验、锁页联动与双时钟归因`
3. `feat(tool,controller): 新增目标机 RT 体检脚本与外部算法插件通用准入工具并同步文档`

### 4.3 必跑验收命令

```bash
# 1. 静态检查（零跨包 ../、common 零 ROS、robot.launch.py 零硬编码、RobotSystem 零 UDP 符号）
! grep -rn '\.\./' --include='CMakeLists.txt' --exclude-dir=.git .
! grep -rnE 'rclcpp|ament_|rosidl' unistackbot_common/rt_tune/
! grep -nE 'piper|stationlite|arm7_test|r1_pro|dual_arm_host|whole_body_host|/arms/|/mobile_manipulators/' unistackbot_bringup/launch/robot.launch.py

# 2. 清空 ROS 环境的 rt_tune 独立单测（含 sched_rt_runtime_us 临时文件读写/恢复/错误码单测）
env -i PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin HOME="$HOME" \
  bash -c 'set -e; g++ -std=c++17 -O2 -pthread -Wall -Wextra -Iunistackbot_common unistackbot_common/rt_tune/test_rt_tune.cpp -o /tmp/test_rt_tune && /tmp/test_rt_tune'

# 3. 双档独立前缀构建（20 纯框架包 & 21 全量包）
source /opt/ros/humble/setup.bash
rm -rf /tmp/unistackbot_p12_pure /tmp/unistackbot_p12_full
colcon --log-base /tmp/unistackbot_p12_pure/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --packages-skip mos_compat \
  --build-base /tmp/unistackbot_p12_pure/build \
  --install-base /tmp/unistackbot_p12_pure/install

colcon --log-base /tmp/unistackbot_p12_full/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --build-base /tmp/unistackbot_p12_full/build \
  --install-base /tmp/unistackbot_p12_full/install

# 4. 工具与插件准入实测 + 全量单测 + 全量 9 条既有回归
source /tmp/unistackbot_p12_full/install/setup.bash
python3 -m unittest discover -s unistackbot_bringup/test -v
ctest --test-dir /tmp/unistackbot_p12_full/build/unistackbot_controller -R 'universal_host_bindings' --output-on-failure
ctest --test-dir /tmp/unistackbot_p12_full/build/unistackbot_robot_system -R 'bus_registry|multichannel' --output-on-failure

# 目标机 RT 体检实测（免 root，输出体检表）
ros2 run unistackbot_tool rt_machine_check.py --preflight --cpus 0,1,2

# 外部算法插件准入工具实测（分别验 joint_position_adapter 与 external_algorithm_adapter）
ros2 run unistackbot_controller qualify_algorithm_plugin \
  --plugin joint_position_adapter \
  --config unistackbot_bringup/config/robots/piper/controllers.yaml \
  --host piper_host --cycles 5000 --budget-us 1000 --check-rt-safe
ros2 run unistackbot_controller qualify_algorithm_plugin \
  --plugin external_algorithm_adapter \
  --config unistackbot_bringup/config/robots/piper/controllers.yaml \
  --host piper_external_host --cycles 5000 --budget-us 1000 --check-rt-safe

# 全部既有端到端回归（9/9）
bash test/verify_inline_rt.sh
bash test/verify_supervisor.sh
bash test/verify_r1_pro_multimorphology.sh
bash test/verify_flight_recorder.sh
bash test/verify_real_estop_loopback.sh
bash test/verify_unified_access.sh
bash test/verify_host_sim2real.sh
bash test/verify_host_morphology_switch.sh
bash test/smoke_sim_control.sh
```

完成后汇报：本地提交清单、`git status --short`（期望空）、`rt_tune` 独立单测结果、`robot_config` 多宿主预算单测结果、双档 20/21 包构建结果、`rt_machine_check.py` 体检输出、`qualify_algorithm_plugin` 对两个随仓插件的三关实测数据（含 `heap_calls` 与墙钟/CPU 双时钟 WCET），以及全部 9 条端到端回归结果。
