# 编写 ControlAlgorithm 插件

下面的 C++17 示例控制一个位置接口。激活时从有效的位置观测取锚，每拍输出该锚点。可以先独立编译核心，再把它注册进宿主。需要实际接受运动目标时，可参考仓内[关节位置适配器](../../unistackbot_algorithm_solvers/control_plugins/joint_position_adapter.hpp)。

## 1. 写纯 C++ 核心

在工作区的 `src` 中运行 `ros2 pkg create hold_example --build-type ament_cmake --dependencies pluginlib unistackbot_algorithm`，进入生成的包，将以下内容保存为 `hold.hpp`。

```cpp
#pragma once
#include <cmath>
#include <cstring>
#include "unistackbot_algorithm/control/algorithm.hpp"

namespace hold_example {
namespace api = unistackbot_algorithm;
class Hold final : public api::ControlAlgorithm {
public:
    api::ConfigureResult configure(const api::AlgorithmConfig &c) override {
        api::ConfigureResult result{};
        if (c.abi_version != api::kAlgorithmAbiVersion || c.command_resources.count != 1 ||
            !c.command_resources.data || !c.observation_bindings.count || !c.observation_bindings.data ||
            c.observation_bindings[0].kind != api::FieldKind::kPosition ||
            std::strncmp(c.command_resources[0], c.observation_bindings[0].resource,
                         api::kMaxResourceName) != 0) {
            result.code = api::Status::kInvalid;
        }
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
    api::Admission submit(const api::AlgorithmCommand &, const api::ObservationView &) override {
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

ABI v4 的 `Span<T>` 由指针和元素数构成；`MutableSpan<T>` 另有容量。输入缓冲只在本次调用内有效。周期输出由宿主预分配，先检查 capacity，再填元素并写实际 count。需要长期保存的配置在 configure 阶段复制。能力声明返回的视图须由插件持有至停用。step 中避免分配、扩容、阻塞和保存槽指针。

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
    binding.kind = FieldKind::kPosition;
    AlgorithmConfig config{};
    config.abi_version = kAlgorithmAbiVersion;
    config.command_resources = {names, 1};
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
    axis_host:
      type: unistackbot_controller/AlgorithmHost
axis_host:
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

`external_algorithm_adapter` 在宿主内将 ROS 名称解析后的参考交给 ABI v4。外部节点订阅 `/<host>/state`，按观测绑定行读取 `observation_values`、有效位和时间戳。一个资源可以有多行，须按配置辨别位置、速度及传感器分量。

向 `/<host>/command` 发布类型 12。每个 `direct_refs` 元素包含资源名、通道（0 位置、1 速度、2 力矩）、标量元素号 0、有限值及 `feedforward` 标志。同一帧每个接口只能出现一次。反馈和前馈参考都受相同的幅值与步长约束。配置在 `joints.<resource>` 下声明 `min_pos`、`max_pos`、`max_vel`、`max_effort` 和 `max_step_delta`。随仓 Piper 示例认领位置接口，力矩限值为零。

流式时间戳缺省使用宿主单调时钟，TTL 缺省使用 `stream_default_ttl_ms`（500 ms）。`cmd_timeout_s` 独立控制断流后的保持，超时后须收到新目标才继续运动。失鲜保护另需有效观测并调用 recover。源代码示例见 [demo_external_algorithm.py](../../unistackbot_demo/scripts/demo_external_algorithm.py)。
