# Codex 任务单（P1-A）：`unistackbot_common` 纯 CMake 化与清零全仓 `../` 相对路径直引

> **目标仓库**：`/home/work/project/git_project/UniStackBot_ws/src/UniStackBot`  
> **目标分支**：`unistackbot_22.04`（仅在当前分支本地提交；**严禁 `git push`**，**严禁修改 `dev`/`main`**）  
> **核心目标**：
> 1. 将 `unistackbot_common` 升格为**零 ROS 纯 CMake 包**，正式导出 `unistackbot_common::unistackbot_common`（头文件）与 `unistackbot_common::ruckig`（消除 3 处重复 GLOB 编译）；
> 2. 彻底清零全仓跨包 `../` / `../../` 源码路径直引，使全部 21 个包（`unistackbot_common` + 19 框架包 + `mos_compat`）严格通过标准 `find_package` / 导出 target 消费上游。

---

## 0. 硬约束与红线

1. **`unistackbot_common` 必须保持零 ROS 依赖**：
   - `CMakeLists.txt` 严禁出现 `ament_cmake`、`rclcpp` 或任何 ROS 包依赖；
   - `package.xml` 使用 `<build_type>cmake</build_type>`（colcon 原生支持纯 CMake 包自动发现与拓扑排序）；
   - 原有非 ROS `g++ -std=c++17 -I.. test_*.cpp` 直编单测路径和目录结构保持完全兼容。
2. **保持 P0 确立的一仓两域边界与 `ulog` 基线**：
   - 19 个框架包继续保持零 MOS 耦合、零 `mos_log`/`spdlog`；
   - `mos_compat` 中指向工作区同级外部私有仓库的可选缓存变量（`ARM_CTRL_SRC` / `CHASSIS_CTRL_SRC`）可保留（或改为默认空路径由用户显式传入），但 `mos_compat` 消费本仓框架包（`unistackbot_common`、`unistackbot_interface`、`unistackbot_algorithm`、`unistackbot_bringup`）必须全部切到标准 `find_package`。
3. **不要破坏既有功能行为**：不改动算法数学、控制器逻辑、ROS 话题/服务名或 pluginlib 注册名。

---

## 1. 阶段一：`unistackbot_common` 升格为纯 CMake 包

### 1.1 新增 `unistackbot_common/package.xml`

使用 `package format="3"`，`<name>unistackbot_common</name>`，`<build_type>cmake</build_type>`，零 ROS 依赖（仅 `<buildtool_depend>cmake</buildtool_depend>`）。

### 1.2 新增 `unistackbot_common/CMakeLists.txt`

要求：
1. 导出纯头文件库 `unistackbot_common`（`INTERFACE`，别名 `unistackbot_common::unistackbot_common`）：
   - `BUILD_INTERFACE` 指向 `${CMAKE_CURRENT_SOURCE_DIR}`；
   - `INSTALL_INTERFACE` 指向 `include`（安装 `ulog/`、`sp_latest/`、`sp_ring/`、`mpsc_ring/`、`stale_watch/`、`rt_tune/` 中的 `.hpp`/`.h` 以及 `ruckig/otg_stream.hpp`、`ruckig/cartesian_shaper.hpp` 到 `include/<component>/`，保持 `#include "ulog/ulog.hpp"`、`#include "sp_latest/spsc_exchange_buffer.hpp"`、`#include "ruckig/otg_stream.hpp"` 等既有 include 路径 100% 不变！）；
   - 声明 `cxx_std_17` 与 `Threads::Threads`（`find_package(Threads REQUIRED)`）。
2. 导出编译库 `ruckig`（`STATIC`，导出名 `unistackbot_common::ruckig`，**必须设 `POSITION_INDEPENDENT_CODE ON`** 以便被下游 `SHARED` 插件库链接！）：
   - 显式列出 `ruckig/src/ruckig/` 下 11 个 `.cpp` 源文件（不再在下游用 `file(GLOB ...)` 重复编译 3 遍）；
   - `PUBLIC` 包含 `ruckig/include`（安装 `ruckig/include/ruckig/*.hpp` 到 `include/ruckig/`）并 `PUBLIC` 链接 `unistackbot_common::unistackbot_common`。
   - 核对安装后的 include 路径：下游 `#include <ruckig/ruckig.hpp>` 与 `#include "ruckig/otg_stream.hpp"` 均能无冲突解析（两者同在 `include/ruckig/` 下，确认文件名无冲突）。
3. 生成并安装标准 `unistackbot_commonConfig.cmake` 与 `unistackbot_commonTargets.cmake` 到 `lib/cmake/unistackbot_common`（含 `find_dependency(Threads)`）。
4. 更新 `unistackbot_common/README.md`，说明其现为“零 ROS 纯 CMake 包，支持 colcon `find_package(unistackbot_common)` 与独立 `cmake`/`g++` 双消费方式”。

---

## 2. 阶段二：补齐上游框架包导出面

1. **`unistackbot_bringup/CMakeLists.txt`**：
   - 补齐 `ament_export_include_directories(include)`，让 `mos_compat` 等下游通过 `find_package(unistackbot_bringup REQUIRED)` 即可找到 `unistackbot_bringup/supervisor_node.hpp`。
2. **`unistackbot_interface/CMakeLists.txt`** 与 **`unistackbot_algorithm/CMakeLists.txt`**：
   - 核对二者已有的 `ament_export_include_directories(include)` 与导出 target；确保 `unistackbot_algorithm` 的 `urdf_fk/urdf_fk.hpp`、`ik_solver/ik_solver.hpp`、`ik_result/ik_result.hpp`、`whole_body/whole_body.hpp`、`base_kinematics/base_kinematics.hpp`、`chassis/chassis_solver.hpp`、`unistackbot_algorithm/control/*.hpp` 均已正确安装到 `include/`，无需下游任何 `SDK_INCLUDE_DIR = ../unistackbot_algorithm`。
   - 若 `dualarm_dls.hpp` 或 `upper_body_hqp_mos.hpp` 中存在裸 `#include "whole_body.hpp"` 而非 `#include "whole_body/whole_body.hpp"`，统一改为 `#include "whole_body/whole_body.hpp"`。

---

## 3. 阶段三：全仓 11 个下游包切换标准 `find_package`，清零跨包 `../`

逐包完成以下改造（同步在各包 `package.xml` 中补充 `<depend>unistackbot_common</depend>`；`mos_compat/package.xml` 补 `<depend>unistackbot_bringup</depend>`）：

| 包 | 具体改造项 |
| --- | --- |
| **`unistackbot_algorithm_solvers`** | 1. 删 `SDK_INCLUDE_DIR`（`../unistackbot_algorithm`）与 `COMMON_INCLUDE_DIR`（`../unistackbot_common`）；<br>2. 删 `file(GLOB POSITION_RUCKIG_SOURCES ...)`；<br>3. `find_package(unistackbot_common REQUIRED)`，需要 `ruckig` 的 `position_solvers` 链 `unistackbot_common::ruckig`，其余按需链 `unistackbot_common::unistackbot_common`。 |
| **`unistackbot_bringup`** | 1. 删所有 `../unistackbot_common` 与 `../unistackbot_interface/include`；<br>2. `find_package(unistackbot_common REQUIRED)`，`supervisor_node` 链 `unistackbot_common::unistackbot_common`。 |
| **`unistackbot_controller`** | 1. 删全部 `../unistackbot_interface/include`（顺手修复 line 117 的 `}` 语法笔误）和全部 `../unistackbot_common`、`../unistackbot_common/ruckig/include`；<br>2. 删 2 处重复的 `file(GLOB CM_RUCKIG_SOURCES ...)` / `file(GLOB RUCKIG_SOURCES ...)`，改为链接 `unistackbot_common::ruckig`（CM / JS / BaseVelocity）与 `unistackbot_common::unistackbot_common`；<br>3. 清理 `algorithm_host` 的 `$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/..>`：将 `algorithm_host_controller.hpp` 中 `#include "unistackbot_controller/runtime/runtime_context.hpp"` 改为 `#include "runtime/runtime_context.hpp"`（及对应 `.cpp`/测试同步）；<br>4. 清理反向依赖：删 `SOLVERS_INCLUDE_DIR`（`../unistackbot_algorithm_solvers`），移除已因 `dls_ik` 删除而无法编译的死文件 `tools/ik_tool.cpp` 及对应 CMake 块（保留可用的 `fk_tool` 和 `ik_demo_node`，且验证 `-DBUILD_DEBUG_TOOLS=ON` 可编通！）；同步从 `unistackbot_controller/package.xml` 移除冗余的 `<depend>unistackbot_algorithm_solvers</depend>`（先确认无其他源码引用）。 |
| **`unistackbot_hardware/{canfd_master,serial_master,udp_board_master}`** | 1. 删各自 `../../unistackbot_common`；<br>2. `find_package(unistackbot_common REQUIRED)` 并链接 `unistackbot_common::unistackbot_common`；同步 `package.xml` 补 `<depend>unistackbot_common</depend>`。 |
| **`unistackbot_robot_system`** | 1. 主 `CMakeLists.txt` 删 `../unistackbot_common`，改 `find_package(unistackbot_common REQUIRED)` + 链 `unistackbot_common::unistackbot_common`；<br>2. `test/CMakeLists.txt` 改用 `find_package(unistackbot_common REQUIRED)` 替代 `../../unistackbot_common`（同包内 `../include` 保留或改用 exported target）。 |
| **`unistackbot_sim_control/{core,gazebo,mujoco}`** | 1. 删各自 `../../unistackbot_common` 与 `../../unistackbot_interface/include`；<br>2. `find_package(unistackbot_common REQUIRED)` + 链 `unistackbot_common::unistackbot_common`；同步 3 个 `package.xml` 补 `<depend>unistackbot_common</depend>`（`gazebo`/`mujoco` 若未声明 `<depend>unistackbot_interface</depend>` 一并补齐）。 |
| **`unistackbot_products/mos_compat`** | 1. 删 `../../unistackbot_bringup/include`、`../../unistackbot_common`、`../../unistackbot_interface/include`、`SDK_INCLUDE_DIR`、`COMMON_INCLUDE_DIR`；<br>2. 改为 `find_package(unistackbot_common REQUIRED)` + `find_package(unistackbot_bringup REQUIRED)` 并链接标准导出 target；<br>3. `ARM_CTRL_SRC`/`CHASSIS_CTRL_SRC` 可改为默认空缓存变量（避免静态扫描命中 `../../../` 跨仓相对路径，同时仍支持用户 `-DARM_CTRL_SRC=...` 显式传入）。 |

---

## 4. 阶段四：分批本地提交（在 `unistackbot_22.04` 分支，严禁 `git push`）

建议拆为 3 笔清晰提交：
1. `feat(common): 将 unistackbot_common 升格为零 ROS 纯 CMake 包并导出 ruckig`
2. `refactor(cmake): 清零全仓跨包 ../ 相对路径直引并移除失效 ik_tool`
3. `docs: 同步包依赖与 unistackbot_common 使用说明`

---

## 5. 阶段五：全维度验收（必须真实运行并回报原始输出与退出码）

### 5.1 静态扫描零跨包 `../` 残留

```bash
# 全仓所有 CMakeLists.txt 扫描 ../（仅允许同包内部 test/CMakeLists.txt 的 ../include，零跨包 ../）
grep -rn '\.\./' --include='CMakeLists.txt' --exclude-dir=.git . || true
# 期望: 零跨包 ../（若连 test/CMakeLists.txt 也走 exported target 则为完全 0 命中）

# 确认 unistackbot_common 零 ROS 依赖
! grep -rnE 'ament_cmake|rclcpp|rosidl' unistackbot_common/CMakeLists.txt unistackbot_common/package.xml

# 确认无重复 GLOB 编译 ruckig
! grep -rn 'RUCKIG_SOURCES' --include='CMakeLists.txt' --exclude-dir=.git .
```

### 5.2 零 ROS 独立 CMake 构建 + 零 ROS 单测（不 source ROS！）

```bash
# 新开纯净无 ROS 子 shell 验证 unistackbot_common 可完全脱离 ROS 独立构建安装
env -i PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin" HOME="$HOME" \
  cmake -S unistackbot_common -B /tmp/p1a_common_noros/build -DCMAKE_INSTALL_PREFIX=/tmp/p1a_common_noros/install
env -i PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin" HOME="$HOME" \
  cmake --build /tmp/p1a_common_noros/build -j
env -i PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin" HOME="$HOME" \
  cmake --install /tmp/p1a_common_noros/build

# 原有 g++ 直编单测全部通过
g++ -std=c++17 -O2 -pthread -Wall -Wextra -Wconversion -Iunistackbot_common \
  unistackbot_common/ulog/test_ulog.cpp -o /tmp/test_ulog && /tmp/test_ulog | tail -n 3 && rm -f /tmp/test_ulog
g++ -std=c++17 -O2 -pthread -Iunistackbot_common \
  unistackbot_common/sp_latest/test_spsc_exchange.cpp -o /tmp/test_spsc && /tmp/test_spsc && rm -f /tmp/test_spsc
```

### 5.3 双档 `colcon build` + `BUILD_DEBUG_TOOLS=ON` 验收

```bash
source /opt/ros/humble/setup.bash

# 1. colcon list 应精确发现 21 个包（unistackbot_common + 19 框架包 + mos_compat）
colcon list --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot

# 2. 档位 A：纯框架构建（--packages-skip mos_compat，共 20 包）+ 开 BUILD_DEBUG_TOOLS=ON 验 fk_tool/ik_demo_node
rm -rf /tmp/unistackbot_p1a_pure
colcon --log-base /tmp/unistackbot_p1a_pure/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --packages-skip mos_compat \
  --cmake-args -DBUILD_DEBUG_TOOLS=ON \
  --build-base /tmp/unistackbot_p1a_pure/build \
  --install-base /tmp/unistackbot_p1a_pure/install

# 3. 档位 B：全量 21 包构建（含 mos_compat）
rm -rf /tmp/unistackbot_p1a_full
colcon --log-base /tmp/unistackbot_p1a_full/log build \
  --base-paths /home/work/project/git_project/UniStackBot_ws/src/UniStackBot \
  --build-base /tmp/unistackbot_p1a_full/build \
  --install-base /tmp/unistackbot_p1a_full/install

# 4. 校验 joint_position_adapter 测试
bash unistackbot_algorithm_solvers/control_plugins/test/run_joint_position_test.sh
```

---

## 6. 最终汇报格式

完成后向用户汇报：
1. **3 笔提交摘要**与 `git status --short`（期望完全干净）。
2. **`../` 扫描结果**与 `unistackbot_common` 安装布局摘要。
3. **验证结果表**：零 ROS 独立 CMake 构建、`test_ulog` / `test_spsc_exchange`、`colcon list`（21 包）、档位 A（20 包含 `BUILD_DEBUG_TOOLS=ON`）、档位 B（全量 21 包）及 `joint_position_adapter` 测试的实际退出码与关键输出。
