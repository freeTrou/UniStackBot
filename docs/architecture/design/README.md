# 设计说明

通过 robot.launch.py 选择机型和后端。UnifiedController 管理接口，插件遵循 [ABI v5](../../guides/writing_control_algorithm_plugin.md)。框架 20 包可独立构建，mos_compat 为可选产品包。

以下设计记录解释决策背景，配置字段与可用能力以[当前接口](../interfaces/external_ros_api.md)为准。

- [单一管理与资源边界](robot_control_architecture_baseline_v1.0.md)
- [多自由度躯干与部分装配](torso_multidof_design.md)
- [通用宿主与仿真后端](p2a_universal_host_sim2real_design.md)
- [统一入口和算法接入](p4_unified_entrypoint_and_algorithm_access_design.md)
