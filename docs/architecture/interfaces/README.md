# 接口规范

[external_ros_api.md](external_ros_api.md) 是统一入口 robot.launch.py、UnifiedController 及配置 schema 的唯一权威对外 ROS 接口手册。20 个框架包独立提供这些能力，mos_compat 是可选产品包。

[算法契约](control_algorithm_contract_v1.md)和[生命周期与停止契约](lifecycle_and_safety_contract_v1.md)保留早期设计背景。实现已演进至 [ABI v5](../../guides/writing_control_algorithm_plugin.md)，请按当前头文件开发。
