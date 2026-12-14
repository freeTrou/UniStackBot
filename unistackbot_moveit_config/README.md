# MoveIt 2 与 JTC 参考配置

> **历史试点，尚未迁移。** 本包保留 MoveIt 2 与 JointTrajectoryController 的配置样例。现有 launch 和规划演示依赖已退役的控制链，无法直接接入 robot.launch.py 与 UnifiedController。请勿照旧脚本启动或向真机发送轨迹。

可参考包内规划配置与关节映射。接入统一宿主前，需要另行适配轨迹执行、接口归属、取消与恢复语义。当前可运行的控制示例见[宿主客户端](../unistackbot_demo/README.md)，通信契约见[对外接口](../docs/architecture/interfaces/external_ros_api.md)。
