# unistackbot_controller

统一控制器由 [unified_controller](unified_controller/) 构建为 `libunified_controller.so`。控制器实例名（如 piper_controller）决定话题与服务前缀，插件类型决定加载的类。升级后请使用新构建前缀，避免旧插件索引残留。

控制器包通过 pluginlib 导出两种 ros2_control 插件。

| 类型 | 用途 |
|---|---|
| `unistackbot_controller/UnifiedController` | 按配置认领命令与观测接口，将控制交给 ABI v5 算法插件，处理反馈健康、急停和恢复 |
| `unistackbot_controller/EeStateBroadcaster` | 仅读取关节状态，按配置计算正运动学，以 `geometry_msgs/PoseStamped` 发布到 `/ee_state`，默认 50 Hz |

关节状态由标准 `joint_state_broadcaster/JointStateBroadcaster` 发布。消费端按关节名匹配数据。整机启动与宿主组合见 [bringup](../unistackbot_bringup/README.md)。

## 运行时

`runtime/` 提供零 ROS 的 AlgorithmRuntime 核心。默认 `async_worker` 在独立线程执行算法，`inline_rt` 要求插件声明 `rt_safe`，并在当前控制周期完成步进。安装后可使用 `find_package(unistackbot_algorithm_runtime CONFIG REQUIRED)` 和 `unistackbot_controller::unistackbot_algorithm_runtime`。动态加载只在 ROS 集成层使用。

## 验证和调试

从仓库根目录执行以下准入测试，无需启动控制器或硬件。

```bash
ros2 run unistackbot_controller qualify_algorithm_plugin \
  --plugin joint_position_adapter --config unistackbot_bringup/config/robots/piper/controllers.yaml \
  --host piper_controller --cycles 5000 --budget-us 1000 --check-rt-safe
```

`-DBUILD_DEBUG_TOOLS=ON` 额外构建 `fk_tool` 和 `ik_demo_node`。前者按关节名和指定运动链计算正运动学。后者提供 RViz 交互标记，运行时指定 `--ros-args -p base_link:=<基坐标系>`，在 RViz 订阅 `/ik_target/update`。拖动时节点向 `~/target` 发布 PoseStamped，需要单独接入处理目标位姿的消费者。该话题不会直接驱动关节。

参见[算法插件指南](../docs/guides/writing_control_algorithm_plugin.md)与[对外接口手册](../docs/architecture/interfaces/external_ros_api.md)。
