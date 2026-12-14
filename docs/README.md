# 项目文档

对接统一启动入口、订阅观测、发送命令或查询回执，请查[对外 ROS 接口与机器人配置规范](architecture/interfaces/external_ros_api.md)。

框架由 20 个通用包组成，产品示范包 mos_compat 单向消费框架。开发入口见 [架构导航](architecture/README.md) 和 [执行任务单](architecture/plans/README.md)。

## 开发者指南

- [编写 ControlAlgorithm 插件](guides/writing_control_algorithm_plugin.md)
- [Sim-to-Real 后端切换与验证](guides/sim2real_backend_guide.md)

## 专题资料

| 目录/文件 | 用途 |
|---|---|
| [架构基线](architecture/design/robot_control_architecture_baseline_v1.0.md) | 控制仓、SDK、算法、硬件边界 |
| [总线与硬件](bus/) | 协议、同步和硬件后端设计 |
| [仿真与验证](sim/) | 仿真能力、录制和机型验证参考 |
| [开发规范](guides/) | 编码风格、RT调优等 |
| [历史记录](architecture/history/README.md) | 旧执行单、评审与整理前快照 |

仅计划/状态/任务单维护执行安排；其他文档是规范、技术参考或证据。保留历史来源，避免每轮再新增同义“下一步计划”。
