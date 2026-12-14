# AlgorithmHost 客户端示例

在已加载工作区的两个终端中分别运行启动和客户端命令。仅在模拟环境试跑，切换模式前先结束上个启动实例。

```bash
ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=mock
```
```bash
ros2 run unistackbot_demo demo_host_client.py piper_host state
ros2 run unistackbot_demo demo_host_client.py piper_host stream joint1=0.1
```

外部算法示例读取观测，计算参考并发送 direct_refs。保持两个 Python 文件在同一安装目录，外部算法复用 HostClient。

```bash
ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=mock algorithm_mode:=external state_publish_rate_hz:=200
```
```bash
ros2 run unistackbot_demo demo_external_algorithm.py --host piper_external_host --resource joint1 --target 0.15
```

详见[接口手册](../docs/architecture/interfaces/external_ros_api.md)和[闭环验收](../test/e2e/verify_unified_access.sh)。
