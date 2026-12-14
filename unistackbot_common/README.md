# unistackbot_common

零 ROS 依赖的 C++17 纯 CMake 包。colcon 可自动发现并构建；独立安装时从仓库根运行：

```bash
cmake -S unistackbot_common -B /tmp/common-build -DCMAKE_INSTALL_PREFIX=/tmp/common-install
cmake --build /tmp/common-build
cmake --install /tmp/common-build
```

下游在 `CMAKE_PREFIX_PATH` 中包含安装前缀后，可按目标选择依赖：

```cmake
find_package(unistackbot_common REQUIRED)
target_link_libraries(my_logger PRIVATE unistackbot_common::unistackbot_common)
target_link_libraries(my_motion_plugin PRIVATE unistackbot_common::ruckig)
```

头文件目标提供组件 include 路径与线程依赖。Ruckig 目标额外链接可用于共享插件的 PIC 静态库。使用 `ruckig/cartesian_shaper.hpp` 的目标还需 Eigen。组件目录及原有 g++ 测试入口保持兼容。

| 组件 | 一句话 | 语义 | 状态 |
|---|---|---|---|
| [`sp_latest/`](sp_latest/README.md) | 双缓冲覆盖写 / 取最新 | 最新 **1** 个（值通道） | 已交付（外部评审 7 轮） |
| [`sp_ring/`](sp_ring/README.md) | SPSC 无锁环形队列 | 逐条必达（事件通道），满拒新 | 已交付 |
| [`mpsc_ring/`](mpsc_ring/README.md) | 多写单读覆盖式无锁环 | 丢旧保新（日志 / 滑动窗口） | 已交付（外部评审 6 轮，TSAN 零竞争） |
| [`ulog/`](ulog/README.md) | 高性能异步日志（本仓统一日志组件，替代临时引入的 `mos_log`） | 前端无锁入队，后端单线程双 sink（console + file） | 已交付（29 项断言 + 三 sanitizer） |
| [`ruckig/`](ruckig/README.md) | vendored pantor/ruckig v0.14 + `otg_stream.hpp` 防御封装 | RT 轨迹整形（已知数值风险有防线；稳态零 malloc） | 已交付（压测套件实测触发原生 -110） |
| [`stale_watch/`](stale_watch/README.md) | 陈旧看门狗 | IDLE/LIVE/STALE 三态，周期计数制零 syscall（"无流=待命≠断流"） | 已交付（链上消费者随断流语义统一删除 2026-10-10；组件保留，bench 在用） |
| [rt_stats](rt_stats/rt_stats.hpp) | 周期与抖动统计 | 单写者、固定 65 桶，p99 取所在桶上界并受实测最大值约束 | C++17 |
| [rt_filter](rt_filter/rt_filter.hpp) | 一阶低通、幅值和斜率限幅 | 时间单位秒，非有限输入保持上次输出 | C++17 |
| [`rt_tune/`](rt_tune/README.md) | `RtTune` RT 线程调优参数化应用 | 亲和性/调度策略只作用于**自有线程**（CM 主线程走 yaml 预留接口，分工勿混） | 已交付（双线程 FIFO 基准 p99 8-11µs） |

## 测试

在组件目录下 g++ 直接编译运行（规范命令见 [`ulog/README.md`](ulog/README.md)，其余同型）：

```bash
cd <component>
g++ -std=c++17 -O2 -pthread -Wall -Wextra -Wconversion -I.. test_<component>.cpp -o test_<component> && ./test_<component>
```

测试二进制已在仓库根 `.gitignore`，勿提交。

## flight_recorder

`flight_recorder/flight_recorder.hpp` 提供 C++17 单写者双环记录器。用 `FlightRecorderConfig` 指定宿主、算法、周期、观测和命令名称。在非实时阶段调用 `configure()` 分配并预触两环，启动低优先级写盘线程。两环的帧存储共占约 `2 × capacity × (sizeof(FrameHeader) + 9 × 观测数 + 8 × 命令数)` 字节。

每拍由同一写者传入单调时间戳和固定维度数组。记录器生成从 1 开始的连续序号。`requestDump()` 可以从写者或非实时服务调用，返回 false 表示请求未受理。触发帧之后再收集指定帧数，随后原子发布冻结环。另一环从空窗口开始，后台按时间顺序生成未分块的 MCAP v0，先写临时文件，关闭后再改名。仅在非实时线程调用 `waitDump()`。停止生产并结束请求后调用 `stop()` 释放资源。

从仓库根目录运行 60 轴 1 kHz 独立测试：

```bash
g++ -std=c++17 -O2 -pthread -Wall -Wextra -Iunistackbot_common \
  unistackbot_common/flight_recorder/test_flight_recorder.cpp -o /tmp/test_flight_recorder
/tmp/test_flight_recorder
```

测试打印输出目录、热路径分配次数、P99 耗时以及窗口和并发验证结果。可使用[检核工具](../unistackbot_tool/README.md)读取生成的文件。

## Linux 实时节流与锁页

`rt_tune/rt_tune.hpp` 的 `unistackbot_common::rt_tune` 接口返回 0 表示成功，失败返回具体 errno。只在非实时阶段调用。

- `read_rt_throttle(runtime_us, period_us)` 只读内核 RT 配额与周期，单位为微秒。
- `disable_rt_throttle(&old)` 先保存旧值，再显式写入 -1。仅限已评估核隔离与独立看门狗的专用机。失控的 FIFO 线程可能使普通任务和管理终端饿死。
- `restore_rt_throttle(old)` 接受 -1 或正值，缺省为 950000。旧值若为 -1，恢复它仍会关闭节流。写入需要系统授权，调用者必须检查返回码。
- `lock_memory()` 调用进程级 `mlockall(MCL_CURRENT | MCL_FUTURE)`。请为未来分配和线程栈预留锁页额度，检查 `ulimit -l`。

框架启动只查询节流状态。管理员可单独执行 `sudo bash test/rt_tune_boot.sh --disable-rt-throttle` 或 `sudo bash test/rt_tune_boot.sh --restore-rt-throttle`。脚本恢复固定值 950000，不保存站点原配置。两个标志均独立执行，不调整其他参数。无标志的常规调优不会写入 RT 配额。
