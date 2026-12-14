# 当前接口规范

现役对外接口以[对外 ROS 接口手册](external_ros_api.md)为准。以下设计文件记录契约演进和产品兼容约束。

更新：2026-11-06。配合[总计划v2](../history/2026-11-06_rc00r_migration_plans/robot_control_execution_plan_v1.1.md)执行；目标字段尚待实现，进度只查[状态表](../history/2026-11-06_rc00r_migration_plans/robot_control_execution_status.yaml)。

| 文件 | 职责 |
|---|---|
| [ControlAlgorithm v2](control_algorithm_contract_v1.md) | 五方法、无自主线程内核、ABI=2增量/通道、真实状态/结果 |
| [内部ROS v2](robot_control_ros_api_v1.md) | 同一业务提交/回执/状态，原Action投影；不另建内部任务/会话管理平台 |
| [生命周期v2](lifecycle_and_safety_contract_v1.md) | CM委派、worker/快照、停止、拥有权、回收 |
| [配置schema v2](robot_configuration_schema_v1.md) | deploy/2、按关节/通道装配、库存/引用/换算 |
| [配置责任v2](configuration_ownership_and_composition.md) | 各仓私有参数、唯一维护者和部署选择 |
| [实施退出清单v2](migration_change_list_v1.md) | 按仓职责与旧生产入口退出时点 |
| [外部兼容约束](mos_sdk_external_compatibility_contract.md) | 原C++/Python/ROS/消息身份和行为边界 |

框架内部唯一robot_control_interface，C++契约独立target，外部仍mos_sdk_msgs。[固定源码基线](mos_sdk_external_baseline_c54fc11.md)及[摘要JSON](mos_sdk_external_baseline_c54fc11.json)不修改；完整启用配置的业务和旧二进制ABI另验。

[旧规范快照](../history/2026-11-05_single_manager_decision/README.md)仅供查证，不覆盖当前“CM唯一管理、原核心单步、SDK无本地执行器”条款。
