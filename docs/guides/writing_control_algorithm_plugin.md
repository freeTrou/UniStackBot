# 编写 ControlAlgorithm 插件

下面的 C++17 示例控制一个位置接口。激活时从有效的位置观测取锚，每拍输出该锚点。可以先独立编译核心，再把它注册进宿主。需要实际接受运动目标时，可参考仓内[关节位置适配器](../../unistackbot_algorithm_solvers/control_plugins/joint_position_adapter.hpp)。

## 1. 写纯 C++ 核心

在工作区的 `src` 中运行 `ros2 pkg create hold_example --build-type ament_cmake --dependencies pluginlib unistackbot_algorithm`，进入生成的包，将以下内容保存为 `hold.hpp`。

```cpp
#pragma once
#include <cmath>
#include <initializer_list>
#include <cstring>
#include "unistackbot_algorithm/control/algorithm.hpp"

namespace hold_example {
namespace api = unistackbot_algorithm;
class Hold final : public api::ControlAlgorithm {
public:
    api::ConfigureResult configure(const api::AlgorithmConfig &c) override {
        api::ConfigureResult result{};
        if (c.abi_version != api::kAlgorithmAbiVersion || c.command_resources.count != 1 ||
            !c.command_resources.data || c.command_channel_masks.count != 1 ||
            !c.command_channel_masks.data || !(c.command_channel_masks[0] & api::kChannelMaskPosition) ||
            !c.observation_bindings.count || !c.observation_bindings.data ||
            c.observation_bindings[0].kind != api::FieldKind::kPosition ||
            std::strncmp(c.command_resources[0], c.observation_bindings[0].resource,
                         api::kMaxResourceName) != 0) {
            result.code = api::Status::kInvalid;
        }
        result.capabilities.rt_safe = true;
        result.capabilities.semantic_version = api::kAlgorithmAbiVersion;
        for (auto cmd : {api::CommandType::kStop, api::CommandType::kResume})
            result.capabilities.supports[static_cast<std::size_t>(cmd)] = true;
        return result;
    }
    api::ActivateResult activate(const api::ObservationView &v) override {
        api::ActivateResult result{};
        if (!v.anchor_valid || !v.fields.data || !v.fields.count || !v.fields[0].valid ||
            !std::isfinite(v.fields[0].value)) {
            result.code = api::Status::kNotReady;
            return result;
        }
        anchor_ = v.fields[0].value;
        result.module_initialized = true;
        return result;
    }
    api::Admission submit(const api::AlgorithmCommand &cmd, const api::ObservationView &) override {
        if (cmd.type == api::CommandType::kStop || cmd.type == api::CommandType::kResume)
            return {api::AdmissionKind::kAccepted, api::AdmissionReason::kNone, 0, false};
        return {api::AdmissionKind::kRejected, api::AdmissionReason::kUnsupportedCmd, 0, false};
    }
    api::StepResult step(const api::CycleInput &in, api::CycleOutput &out) override {
        if (!in.observation.anchor_valid || !out.refs.data || out.refs.capacity < 1)
            return api::StepResult::kFault;
        out.refs[0] = {0, 0, 0, anchor_, false};
        out.refs.count = 1;
        out.used_snapshot_id = in.observation.snapshot_id;
        out.state = api::AlgorithmState::kHolding;
        out.output_class = api::OutputClass::kHolding;
        return api::StepResult::kNewReference;
    }
    api::DeactivateResult deactivate(const api::DeactivateRequest &) override {
        return {api::Status::kOk, {}, true, true};
    }
private:
    double anchor_{};
};
}
```

ABI v5 的 `Span<T>` 由指针和元素数构成；`MutableSpan<T>` 另有容量。输入缓冲只在本次调用内有效。周期输出由宿主预分配，先检查 capacity，再填元素并写实际 count。需要长期保存的配置在 configure 阶段复制。能力声明返回的视图须由插件持有至停用。step 中避免分配、扩容、阻塞和保存槽指针。

### ABI v5 的输入与实时承诺

旧插件需要用 v5 头文件重新编译。基类位于内联命名空间 `abi_v5`。不要缓存宿主传入的临时视图，配置时复制所需字段。

| 字段 | 含义 |
|---|---|
| `AlgorithmCapabilities::rt_safe` | 默认 false。声明 true 前须验证 activate、submit、step 的最坏路径，包括故障和恢复 |
| `AlgorithmConfig::command_channel_masks` | 与去重后的 command_resources 等长。位置、速度、力矩分别占位 0、1、2，组合值 7 表示三通道 |
| `ObservationBinding::interface_name` | 实际接口名，如 position、angular_velocity.x。与 resource 合成完整路径 |
| `CycleInput::actual_dt_s` | 相邻两次执行起点的单调时钟间隔，首拍或间隔非正时回退到 dt_s |
| `CycleInput::step_deadline_ns` | 周期起点加预算的绝对单调时间，单位 ns。0 表示无预算 |
| `CycleInput::mode_epoch` | 上一有效输出的 output_epoch，初始为 0 |

默认 `async_worker` 由工作线程串行调用插件。`inline_rt` 在控制更新线程中直接执行当前观测，返回的参考在同一次 update 写入。只有 configure 可动态分配。实时插件在 activate（含恢复重锚）、submit、step 中禁止堆分配、等待互斥锁、日志和阻塞 I/O。规划命令依赖带锁账本，内联模式拒绝此类请求。时限在调用返回后检查，不能抢占卡死的插件。

| kStop 握手阶段 | state | output_class | 要求 |
|---|---|---|---|
| 正在制动 | kStopping | kBraking | 丢弃旧目标，逐拍输出制动参考 |
| 已稳定 | kHolding | kHolding | 保持安全参考，已静止的算法可以直接进入此阶段 |
| 恢复 | 由新锚点决定 | 按新状态填写 | 接受对应代次的 kResume 后，activate 从最新有效实测值重锚，不重放旧目标 |

选择 `delegate_to_algorithm` 时，宿主只采纳匹配停止代次的非普通输出。上面的 Hold 示例只适合固定位置演示，不提供动态制动。预算、连续阈值、告警与锁存见[宿主执行模式](../architecture/interfaces/external_ros_api.md#执行模式与超时保护)。

## 2. 独立检查锚点和容量

将下例保存为 `test_hold.cpp`。在同目录设置 `UNISTACKBOT_SRC` 为 UniStackBot 仓库根目录并运行 `g++ -std=c++17 -I"$UNISTACKBOT_SRC" test_hold.cpp -o /tmp/test_hold && /tmp/test_hold`。

```cpp
#include "hold.hpp"
#include <cassert>
int main() {
    using namespace unistackbot_algorithm;
    hold_example::Hold plugin;
    ResourceName names[] = {"axis"};
    ObservationBinding binding{};
    std::strcpy(binding.resource, "axis");
    std::strcpy(binding.interface_name, "position");
    binding.kind = FieldKind::kPosition;
    AlgorithmConfig config{};
    config.abi_version = kAlgorithmAbiVersion;
    config.command_resources = {names, 1};
    const std::uint8_t mask = kChannelMaskPosition;
    config.command_channel_masks = {&mask, 1};
    config.observation_bindings = {&binding, 1};
    assert(plugin.configure(config).code == Status::kOk);
    ObservationField field{0.25, true, true, 1, 1};
    CycleInput in{};
    in.observation.fields = {&field, 1};
    in.observation.anchor_valid = true;
    assert(plugin.activate(in.observation).code == Status::kOk);
    CycleOutput out{};
    assert(plugin.step(in, out) == StepResult::kFault);
    InterfaceReference ref{};
    out.refs = {&ref, 0, 1};
    assert(plugin.step(in, out) == StepResult::kNewReference);
    assert(out.refs.count == 1 && ref.value == 0.25);
    assert(plugin.deactivate({}).threads_stopped);
}
```

如需在纯 C++ 进程内测试运行时，将 common、algorithm 和 controller 的安装前缀加入 CMAKE_PREFIX_PATH。使用 `find_package(unistackbot_algorithm_runtime CONFIG REQUIRED)`，链接 `unistackbot_controller::unistackbot_algorithm_runtime` 并包含 `runtime/runtime_context.hpp`。通过 configureOwned 注入插件，或通过 configureDirect 移交裸指针所有权。内联调用返回的输出视图只在下次调用或停用前有效。参考[独立运行时测试](../../unistackbot_controller/unified_controller/test/test_standalone.cpp)。

## 3. 注册并装配

新建 `plugin.cpp`，在这个翻译单元引入 pluginlib：

```cpp
#include "hold.hpp"
#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(hold_example::Hold, unistackbot_algorithm::ControlAlgorithm)
```

在包根目录保存 `plugins.xml`：

```xml
<library path="hold_plugin">
  <class name="hold_example/Hold" type="hold_example::Hold"
         base_class_type="unistackbot_algorithm::ControlAlgorithm"/>
</library>
```

把包的 `CMakeLists.txt` 写为：

```cmake
cmake_minimum_required(VERSION 3.8)
project(hold_example)
find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(unistackbot_algorithm_contract REQUIRED)
add_library(hold_plugin SHARED plugin.cpp)
target_compile_features(hold_plugin PRIVATE cxx_std_17)
target_link_libraries(hold_plugin unistackbot_algorithm::contract)
ament_target_dependencies(hold_plugin pluginlib)
pluginlib_export_plugin_description_file(unistackbot_algorithm plugins.xml)
install(TARGETS hold_plugin LIBRARY DESTINATION lib)
ament_package()
```

从工作区运行 `colcon build --packages-up-to hold_example` 并 source 安装环境。下面是控制器 YAML 片段。硬件需要导出表中认领的接口；请将 `private_config_path` 设置为部署路径（该保持示例只需要一个非空参数）。

```yaml
controller_manager:
  ros__parameters:
    axis_controller:
      type: unistackbot_controller/UnifiedController
axis_controller:
  ros__parameters:
    algorithm: hold_example/Hold
    private_config_path: hold_example
    health_source_mode: derived_from_host_clock
    command_bindings:
      resource: [axis, axis, axis]
      channel: [position, velocity, effort]
    observation_bindings:
      resource: [axis, imu]
      kind: [position, velocity]
      unit: [rad, rad_per_s]
      interface: ["", angular_velocity.z]
```

`resource_index` 按去重后的命令资源顺序编号。示例只写 `{0,0}` 的位置锚点；扩展算法可分别通过 `{0,1}` 和 `{0,2}` 写速度和力矩。第二条观测绑定读取 `imu/angular_velocity.z`。仅需位置时可以只认领 position。真机部署使用 strict 并导出每个观测资源的两个健康接口。见[后端切换指南](sim2real_backend_guide.md)。

## 通过外部进程提供参考

`external_algorithm_adapter` 在宿主内将 ROS 名称解析后的参考交给 ABI v5。外部节点订阅 `/<controller>/state`，按观测绑定行读取 `observation_values`、有效位和时间戳。一个资源可以有多行，须按配置辨别位置、速度及传感器分量。

向 `/<controller>/command` 发布类型 12。每个 `direct_refs` 元素包含资源名、通道（0 位置、1 速度、2 力矩）、标量元素号 0、有限值及 `feedforward` 标志。同一帧每个接口只能出现一次。反馈和前馈参考都受相同的幅值与步长约束。配置在 `joints.<resource>` 下声明 `min_pos`、`max_pos`、`max_vel`、`max_effort` 和 `max_step_delta`。随仓 Piper 示例认领位置接口，力矩限值为零。

流式时间戳缺省使用宿主单调时钟，TTL 缺省使用 `stream_default_ttl_ms`（500 ms）。`cmd_timeout_s` 独立控制断流后的保持，超时后须收到新目标才继续运动。失鲜保护另需有效观测并调用 recover。源代码示例见 [demo_external_algorithm.py](../../unistackbot_demo/scripts/demo_external_algorithm.py)。

## 算法插件上线前 4 关准入流程

构建并加载工作区后，在仓库根目录执行。工具通过 pluginlib 加载插件，在独立进程内使用模拟观测，无需启动硬件。只加载可信插件。

```bash
ros2 run unistackbot_controller qualify_algorithm_plugin \
  --plugin joint_position_adapter --config unistackbot_bringup/config/robots/piper/controllers.yaml \
  --host piper_controller --cycles 5000 --budget-us 1000 --check-rt-safe
```

替换插件名和宿主即可复用同一配置，例如 `external_algorithm_adapter` 与 `piper_external_controller`。私有文件相对 controllers.yaml 所在目录解析，也支持 package URI。通用运动探针要求每个资源有位置观测，并支持 JointServo 或 DirectReference。自定义指令族需增加对应运动探针，缺少可测试的运动路径时准入失败。

1. **契约和异常输入**。检查 ABI v5、能力位、非法命令、NaN 和 Inf 输入、参考数量及通道路由。过期 TTL 在共享的 Runtime 准入检查处拒绝。
2. **生命周期**。从非零实测位开始，无目标运行 200 拍。合法指令必须产生运动。检查 kStop 事务回显和停稳，kResume 重锚后再检查 200 拍，并在运动时注入 100 拍失鲜，最后检查有界退出。无新参考时沿用上次宿主指令。
3. **实时确定性**。inline_rt 必须带 `--check-rt-safe`，要求插件声明 rt_safe，测量线程在 activate、submit、step 中的 C++ new 计数为零。该钩子不覆盖直接 malloc 或其他线程。输出墙钟与线程 CPU 微秒分位数，最大墙钟须小于预算的一半。默认预算为 dt_s 的 50%。前三关由 CLI 执行，失败返回 1。
4. **目标机复验**。按[工具说明](../../unistackbot_tool/README.md)运行只读体检，叠加生产负载后复测，使用实机 MCAP 核对周期抖动和执行余量。若 wall_us 明显高于 cpu_us，检查调度、抢占和等待。二者同时偏高时检查算法计算量。单次样本无法证明最坏情况上界。
