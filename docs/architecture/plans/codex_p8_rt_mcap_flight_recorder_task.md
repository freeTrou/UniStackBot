# Codex 任务单（P8）：1kHz RT 内存黑匣子（MCAP Flight Recorder）

> **目标仓库**：`/home/work/project/git_project/UniStackBot_ws/src/UniStackBot`  
> **目标分支**：`unistackbot_22.04`（仅在当前分支本地提交；**严禁 `git push`**，**严禁修改 `dev`/`main`**）  
> **核心目标**：
> 1. 在零 ROS 基础库 `unistackbot_common/flight_recorder/` 中实现**双环原子切换（Double-Ring Flip）RT 内存黑匣子**与**零外部依赖的标准 MCAP v0 写入器**，做到 RT 热路径零堆分配、零互斥锁、零 syscall、零阻塞；
> 2. 将黑匣子接入 `AlgorithmHost` 的 CM RT 线程（每宿主实例独占一环），支持**急停/保护闩锁前沿自动触发（含触发前+触发后完整窗口）**与 **`/<host>/dump_flight_recorder` 手动服务触发**，异步低优先级落盘标准 `.mcap`；
> 3. 提供轻量回读检核工具 `unistackbot_tool/scripts/inspect_flight_mcap.py`、零 ROS 60 轴 1kHz 零分配/TSan 单测及端到端闭环验收 `test/verify_flight_recorder.sh`。

---

## 0. 执行红线（必读）

1. **RT 热路径绝对零干扰红线**：
   - `FlightRecorder::record(...)` 在 `AlgorithmHost::update()` 中每拍调用，**严禁**出现任何堆分配（`new`/`malloc`/`std::vector` 扩容）、互斥锁、条件变量、文件 I/O、字符串拼接或 JSON 序列化；
   - 全部缓冲内存（双环 `ring[0]` / `ring[1]`）在非 RT `configure()` 阶段一次性预分配并预触页（可选 `mlock` 锁页，权限不足降级告警不报错）；
   - 当后台低优先级线程仍在落盘上一份 `.mcap` 时，若再收到新翻转请求，RT 侧绝不阻塞等待，直接递增 `dropped_dumps` 计数并继续无损录制。
2. **标准 MCAP v0 合规且零外部依赖**：
   - `unistackbot_common` 必须保持 **100% 零 ROS 依赖**与零新增第三方 C++ 库依赖（纯 C++17 实现 MCAP v0 二进制封装 + IEEE CRC32，非 RT 后台线程输出 `jsonschema` + `json` 编码的标准 MCAP v0 文件，可直接被 Foxglove Studio、PlotJuggler、Python `mcap` / `rosbag2` 回读）。
3. **既有架构红线不变**：
   - 零跨包 `../`、保持 `ulog`、`robot.launch.py` 零机型硬编码、`RobotSystem` 零 UDP 私有耦合符号、**严禁删减 `README.md` 环境安装/ARM64/CycloneDDS 章节**。

---

## 1. 阶段一：零 ROS RT 内存黑匣子内核（`unistackbot_common/flight_recorder/`）

在 `unistackbot_common/flight_recorder/` 新增纯 C++17 头文件组件（并更新 `unistackbot_common/CMakeLists.txt` 的 `install(DIRECTORY ... flight_recorder ...)`）：

### 1.1 双环原子切换内存黑匣子（`flight_recorder.hpp`）
1. **每 RT 线程独占、运行期动态定容（无 32 轴上限）**：
   - 配置结构 `FlightRecorderConfig`：
     - `std::string host_name;`
     - `std::string algorithm_name;`
     - `double dt_s = 0.002;`
     - `std::vector<std::string> obs_names;`（观测维度 = `obs_names.size()`）
     - `std::vector<std::string> cmd_names;`（命令维度 = `cmd_names.size()`）
     - `std::size_t capacity = 4096;`（每环帧数，支持 10,000+，必须 `> 0`）
     - `std::size_t default_post_trigger_frames = 250;`（自动异常触发后续录帧数，自动钳位 `<= capacity / 2`）
     - `std::string output_dir = "/tmp/unistackbot_flight_recorder";`
     - `bool lock_memory = false;`（若为 true，对双环缓冲调用 `::mlock` 或 `rt_tune::lock_memory()`，失败不致命）
2. **平坦连续帧存储（Cache-Friendly POD 布局）**：
   - 单环 `RingStorage` 在 `configure()` 中一次性分配 4 块平坦数组：
     - `std::vector<FrameHeader> headers`（大小 `capacity`）：`seq`, `stamp_ns`, `period_ns`, `exec_ns`, `controller_state`, `stop_phase_state`, `flags`（位图：`bit0=anchored`, `bit1=estop_active`, `bit2=estop_latched`, `bit3=protection_latched`）；
     - `std::vector<double> obs_values`（大小 `capacity * obs_dim`）；
     - `std::vector<std::uint8_t> obs_valid`（大小 `capacity * obs_dim`）；
     - `std::vector<double> cmd_values`（大小 `capacity * cmd_dim`）；
   - 启动时对双环数组预触页清零（消除首次缺页抖动）。
3. **无锁翻转状态机（RT 写者 ↔ 非 RT 后台落盘线程）**：
   - RT 侧仅操作当前 `active_idx_` 指向的环，按 `write_pos % capacity` 写入 `FrameHeader` + 3 段紧凑 `std::memcpy`，并递增 `total_written`；
   - 触发接口（供非 RT 回调或 RT 边沿无锁调用）：
     - `bool requestDump(TriggerReason reason, std::size_t post_trigger_frames, std::uint64_t * dump_id = nullptr)`；
     - `TriggerReason` 枚举：`kManual`、`kEmergencyStop`、`kProtectionLatched`；
     - 若当前已有未完成冻结环在落盘（`frozen_busy_`），返回 `false` 并原子递增 `dropped_dumps_`；
     - 否则设置待翻转目标倒计时 `post_remaining = post_trigger_frames` 与 `trigger_reason`、`pending_flip_ = true`（`memory_order_release`）；
   - RT `record()` 末尾检查 `pending_flip_.load(std::memory_order_acquire)`：
     - 当倒计时归零时（`post_trigger_frames == 0` 即本拍立即翻转；`> 0` 则录满后置窗口再翻转）：
       - 冻结当前环的 `(write_pos, count, trigger_seq, reason)` 信息交给 `frozen_idx_`；
       - 原子发布 `frozen_ready_.store(true, std::memory_order_release)`，清空 `pending_flip_`；
       - RT 立即切换到 `active_idx_ ^= 1`（并清零新环的 `write_pos`/`count`，旧数据覆盖写无需 `memset` 整块大数组！）；
   - **后台低优先级落盘线程**（`rt_tune::apply(-1, 0, 10, "flight_dump")`）：
     - 轻量轮询或短周期 sleep（如 5–10ms，绝不让 RT 线程调用 `cv.notify_one()` 进内核锁！）；
     - 检测到 `frozen_ready_.load(std::memory_order_acquire)` 后，按时间先后顺序从最旧帧到最新帧（完整保留触发前 + 触发后帧序）写出标准 `.mcap` 到 `output_dir/<host>_<reason>_<timestamp>_<id>.mcap`（先写 `.tmp` 再原子 `rename` 防半截文件）；
     - 写完记录 `last_dump_path_` / `last_dump_frames_` / `last_dump_ok_`，释放 `frozen_ready_` / `frozen_busy_`（`memory_order_release`），并通知等待手动服务的非 RT `waitDump(dump_id, timeout_ms, result)`。

### 1.2 零外部依赖标准 MCAP v0 写入器（`mcap_writer.hpp`）
严格遵循 MCAP v0 二进制格式规范（小端序）：
1. 8 字节文件头 Magic：`\x89MCAP0\r\n`；
2. `Header` 记录（opcode `0x01`）：`profile = "unistackbot_flight"`、`library = "unistackbot_common/flight_recorder"`；
3. `Schema` 记录（opcode `0x03`, id=1）：`name = "unistackbot.rt_flight.v1"`、`encoding = "jsonschema"`，附合法自描述 JSON Schema 字节；
4. `Channel` 记录（opcode `0x04`, id=1, schema_id=1）：`topic = "/<host>/rt_flight"`、`message_encoding = "json"`，metadata 含 `host_name`、`algorithm`；
5. `Metadata` 记录（opcode `0x0C`, name=`"unistackbot.flight_summary"`）：包含 `host_name`、`algorithm`、`trigger_reason`、`dt_s`、`obs_names`（JSON 数组字符串）、`cmd_names`（JSON 数组字符串）、`trigger_seq`、`dropped_dumps`；
6. 逐帧 `Message` 记录（opcode `0x05`, channel_id=1）：`sequence`、`log_time = stamp_ns`、`publish_time = stamp_ns`，JSON 载荷含 `seq`、`t_ns`、`period_ns`、`exec_ns`、`controller_state`、`stop_phase_state`、`anchored`、`estop_active`、`estop_latched`、`protection_latched`、`obs`、`obs_valid`、`cmd`（非有限值安全写 `null`，不产出非法 JSON）；
7. `DataEnd` 记录（opcode `0x0F`）：携带真实数据区 IEEE CRC32；
8. Summary 区：重复 `Schema`、`Channel`、`Statistics`（opcode `0x0B`，准确填写 `message_count`、`schema_count=1`、`channel_count=1`、`metadata_count=1`、`message_start_time`、`message_end_time`、`channel_message_counts`）；
9. `Footer` 记录（opcode `0x02`）：准确填写 `summary_start`、`summary_offset_start=0` 与 `summary_crc`（IEEE CRC32）；
10. 8 字节文件尾 Magic：`\x89MCAP0\r\n`。

### 1.3 零 ROS 独立单测（`unistackbot_common/flight_recorder/test_flight_recorder.cpp`）
在清空 ROS 环境的独立 CMake / `g++` 构建下跑通：
1. **60 轴 1kHz 零堆分配与延迟测试**：重载全局 `operator new` 计数，60 观测 + 60 命令连续 `record()` 10,000 帧并触发翻转，断言热路径 **`heap_calls == 0`**，P99 单拍记录耗时 `< 20 us`（Release 下通常 `< 5 us`）；
2. **Pre/Post Trigger 精确窗口测试**：写满环后在第 500 帧触发 `post_trigger_frames = 50`，继续写 100 帧，断言落盘 `.mcap` 中帧序严格单调递增、总帧数等于环容量、精确包含触发前旧帧 + 第 500 帧 + 第 501..550 帧；
3. **TSan + ASan/UBSan 并发翻转锤测**：RT 写线程高频持续写入 + 非 RT 线程连续发起 10 次翻转落盘，零 data race、零内存错误，验证并发繁忙时 `dropped_dumps` 计数正确且 RT 绝不阻塞；
4. **标准 MCAP v0 合规性验证**：校验 Magic、所有 Record 边界、DataEnd CRC32、Footer Summary CRC32、Statistics 计数与全部 JSON 载荷可解析。

---

## 2. 阶段二：`AlgorithmHost` 集成 CM RT 黑匣子与检核工具

### 2.1 `AlgorithmHost` 集成（`unistackbot_controller/algorithm_host/`）
1. 新增可选参数组（默认 `flight_recorder.enabled = false`，对既有配置零侵入；同步支持在 `robot.yaml` 的 `runtime` 中可选配置并由 `robot_config.py` 透传至各宿主）：
   - `flight_recorder.enabled`（bool，默认 `false`）
   - `flight_recorder.capacity`（int，默认 `4096`，必须 `> 0`）
   - `flight_recorder.post_trigger_frames`（int，默认 `250`，必须 `>= 0`）
   - `flight_recorder.output_dir`（string，默认 `"/tmp/unistackbot_flight_recorder"`）
   - `flight_recorder.lock_memory`（bool，默认 `false`）
2. 生命周期管理：
   - `on_configure()`（当 `enabled == true` 时）：创建并配置 `FlightRecorder`（启动低优先级后台线程），并创建手动落盘服务 `~/dump_flight_recorder`（`std_srvs/srv/Trigger`）；
   - `update()` 首尾计测单调时钟，计算 `period_ns` 与本拍 `exec_ns`，在输出写入 `command_interfaces_` 后调用 `flight_recorder_->record(...)`（传入本拍已采集的观测值/有效位、`last_refs_` 命令值及状态/急停/保护位，**严禁在 `update()` 中分配临时 `std::vector`**，观测/命令临时快照数组在 `on_configure()` 预分配好！）；
   - **自动触发前沿**：
     - 急停进入激活态前沿（`handleEmergencyStop(true)` / 广播触发）→ 调用 `requestDump(kEmergencyStop, post_trigger_frames)`；
     - 运行时保护闩锁前沿（从 `false -> true`，且非急停重复触发）→ 调用 `requestDump(kProtectionLatched, post_trigger_frames)`；
   - **手动服务触发** `~/dump_flight_recorder`：
     - 调用 `requestDump(kManual, 0, &id)` 并 `waitDump(id, 5000, result)`；
     - 成功返回 `success = true`，`message` 包含落盘 `.mcap` 绝对路径与帧数（如 `path=/tmp/.../xxx.mcap frames=1234`）；若未启用黑匣子返回 `success = false, message = "flight recorder disabled"`。
   - `on_deactivate()` / 析构：干净停止后台线程并回收资源。
3. 同步更新 `unistackbot_bringup/unistackbot_bringup/robot_config.py`（及单测）：支持 `robot.yaml` 的 `runtime` 段可选透传 `flight_recorder` 参数组（或 CLI 覆写）到宿主 `ros__parameters`。

### 2.2 轻量检核脚本（`unistackbot_tool/scripts/inspect_flight_mcap.py`）
- 新增可执行 Python 脚本（纯标准库实现完整 MCAP v0 解析与 CRC32 校验，零额外 pip 依赖，并安装到 `unistackbot_tool`）：
  - 校验头尾 Magic、Record 解析、DataEnd CRC32、Summary CRC32、Metadata 与 Statistics 一致性；
  - 输出摘要：文件触发原因、宿主名、总帧数、起止序号（校验严格单调无跳号）、周期 P50/P99/Max（μs）、RT 执行耗时 P50/P99/Max（μs）、急停/保护跃变序号及前后位姿变化；
  - 支持 `--assert-monotonic`、`--assert-trigger <reason>`、`--assert-estop-hold` 供自动化验收调用；
  - 验收时另使用系统已装 `rosbag2_py` 或 `mcap` 工具交叉打开生成的 `.mcap` 确认生态兼容性。

---

## 3. 阶段三：端到端验收、文档同步与本地分批提交（严禁 `git push`，严禁动 `dev`/`main`）

### 3.1 新增端到端验收脚本 `test/verify_flight_recorder.sh`
1. 通过 `robot.launch.py` 以 `piper` + `backend:=mock` 启动（通过临时 `robot.yaml` 启用 `flight_recorder.enabled: true`、`capacity: 2048`、`post_trigger_frames: 150`、独立临时 `output_dir`）；
2. 运动跟踪过程中触发 `/<host>/emergency_stop(true)`：
   - 验证自动生成 `emergency_stop` 触发的 `.mcap` 文件（等待后置窗口落盘完成）；
   - 用 `inspect_flight_mcap.py` 校验该文件：Magic/CRC 全通过、帧序严格连续、包含急停前运动帧 + `estop_active` `false -> true` 跃变点 + 急停后 `>= 150` 帧锁死保持（命令位置不漂移）；
3. 完成两步恢复并再次运动，调用 `/<host>/dump_flight_recorder`（`std_srvs/srv/Trigger`）：
   - 验证返回 `success=true` 且给出真实存在的 `.mcap` 路径；
   - 用 `inspect_flight_mcap.py` 校验该手动落盘文件完整性与单调帧序；
4. 用系统 `ros2 bag info` 或 `mcap` 交叉验证两份 `.mcap` 可被标准生态识别读取。

### 3.2 同步文档
- 更新 `docs/architecture/interfaces/external_ros_api.md`（补充 `/<host>/dump_flight_recorder` 服务与 `flight_recorder.*` 配置参数说明）；
- 更新 `unistackbot_common/README.md` 与 `unistackbot_tool/README.md`；
- 保持 `README.md` 环境安装/ARM64/CycloneDDS 章节完整无删减。

### 3.3 建议分批提交（在 `unistackbot_22.04`，顺带纳入工作区已更新的 `docs/architecture/plans/README.md` 与本任务单）
1. `feat(common): 新增零 ROS 双环原子切换 RT 内存黑匣子与标准 MCAP v0 写入器`
2. `feat(controller): AlgorithmHost 集成 CM RT 黑匣子自动与手动落盘`
3. `test(flight_recorder): 新增黑匣子检核脚本、端到端闭环验收并同步文档`

### 3.4 必跑验收命令

```bash
# 1. 静态检查（零跨包 ../、common 零 ROS、robot.launch.py 零硬编码、RobotSystem 零 UDP 符号）
! grep -rn '\.\./' --include='CMakeLists.txt' --exclude-dir=.git .
! grep -rnE 'rclcpp|ament_|rosidl|sensor_msgs|geometry_msgs|unistackbot_interface' unistackbot_common/flight_recorder/
! grep -nE 'piper|stationlite|arm7_test|dual_arm_host|piper_external_host|/arms/' unistackbot_bringup/launch/robot.launch.py
! grep -nE 'board_assembly|board_protocol|SlotKind|board_layout|board_ctrl_word|parseJointSlot|parseBoardParams|validateBoardLayout|arm_kind_' \
  unistackbot_robot_system/include/unistackbot_robot_system/robot_system.hpp \
  unistackbot_robot_system/src/robot_system.cpp

# 2. 清空 ROS 环境的 unistackbot_common 独立零依赖构建 + flight_recorder 单测（普通 + TSan + ASan/UBSan）
env -i PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin HOME="$HOME" \
  bash -c '
    set -e
    g++ -std=c++17 -O2 -pthread -Wall -Wextra -Iunistackbot_common \
      unistackbot_common/flight_recorder/test_flight_recorder.cpp -o /tmp/test_flight_recorder
    /tmp/test_flight_recorder
    g++ -std=c++17 -O1 -g -fsanitize=thread -pthread -Iunistackbot_common \
      unistackbot_common/flight_recorder/test_flight_recorder.cpp -o /tmp/test_flight_recorder_tsan
    /tmp/test_flight_recorder_tsan
    g++ -std=c++17 -O1 -g -fsanitize=address,undefined -pthread -Iunistackbot_common \
      unistackbot_common/flight_recorder/test_flight_recorder.cpp -o /tmp/test_flight_recorder_asan
    /tmp/test_flight_recorder_asan
  '

# 3. 双档独立前缀构建（20 纯框架包 & 21 全量包）
source /opt/ros/humble/setup.bash
rm -rf /tmp/unistackbot_p8_pure /tmp/unistackbot_p8_full
colcon --log-base /tmp/unistackbot_p8_pure/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --packages-skip mos_compat \
  --build-base /tmp/unistackbot_p8_pure/build \
  --install-base /tmp/unistackbot_p8_pure/install

colcon --log-base /tmp/unistackbot_p8_full/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --build-base /tmp/unistackbot_p8_full/build \
  --install-base /tmp/unistackbot_p8_full/install

# 4. 单测 + 新增黑匣子端到端验收 + 全量既有回归
source /tmp/unistackbot_p8_full/install/setup.bash
ctest --test-dir /tmp/unistackbot_p8_full/build/unistackbot_controller -R 'universal_host_bindings' --output-on-failure
ctest --test-dir /tmp/unistackbot_p8_full/build/unistackbot_robot_system -R 'bus_registry|multichannel' --output-on-failure
python3 -m unittest discover -s unistackbot_bringup/test -v
bash test/verify_flight_recorder.sh
bash test/verify_real_estop_loopback.sh
bash test/verify_unified_access.sh
bash test/verify_host_sim2real.sh
bash test/verify_host_morphology_switch.sh
bash test/smoke_sim_control.sh
```

完成后汇报：本地提交清单、`git status --short`（期望空）、零 ROS 单测（含 60 轴零堆分配与 P99 耗时、TSan、ASan/UBSan）、双档 20/21 包构建结果，以及 `verify_flight_recorder.sh`（自动急停落盘 + 手动落盘 + 生态回读摘要）和全部 5 条既有端到端回归结果。
