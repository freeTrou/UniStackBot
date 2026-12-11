# UniStackBot 开发指南

UniStackBot 是基于 ROS 2 Humble、C++17 和 ros2_control 的通用机器人实时控制框架。仓内 C++ 日志使用 `unistackbot_common/ulog`。

## 包与资产

20 个框架包提供硬件抽象、算法契约、通用求解器、控制器、机型描述与启动编排。框架包可通过 `colcon build --packages-skip mos_compat` 独立构建。`unistackbot_bringup` 提供通用 launch、supervisor 和配方装配，聚合板协议、安全状态机和 UDP 总线在硬件层维护。

唯一产品示范包 `unistackbot_products/mos_compat` 单向依赖框架，维护 MOS 配置、启动入口、SDK 网关和专属算法插件。MOS URDF、mesh 与厂商库由外部提供。

## 运行与安全契约

- 一台机器人使用一套 controller manager/resource manager。RobotSystem 是总线整机快照的唯一读者。
- AlgorithmHost 在同一个非 RT 线程串行调用算法五方法。RT 回调只交换无锁快照，线程等待、join 和资源析构在非 RT 路径完成。
- 反馈通道保留真实 valid/stamp。失效或陈旧反馈不得刷新为当前时间。
- 部位运动权限采用 `motion: false` 安全缺省。已选但禁止运动的部位仍提供反馈；未选部位不导出逻辑接口。

## 分支与协作

`main` 保留基线，`dev` 用于集成，`unistackbot_22.04` 用于 Humble 开发。归档标签为 `archive/v0.1-main-d225c39` 和 `archive/v0.2-multirobot-dev`。

讨论定案后，在 [执行任务单](docs/architecture/plans/README.md) 登记范围和验收条件，由 Codex 执行并提交验证结果，再独立审核。接口约定见 [架构规范](docs/architecture/interfaces/README.md)。
