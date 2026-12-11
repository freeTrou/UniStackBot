> 历史快照：2026-11-05整理前接口导航，不作为当前指令。返回[总入口](../../README.md)。

# robot_control接口与执行入口

更新：2026-11-05。当前实施以[分批执行计划v1.1](../../plans/robot_control_execution_plan_v1.1.md)和[执行状态表](../../plans/robot_control_execution_status.yaml)为准。D1基础及D2已登记最小接缝收口；P1和D3-A1按对应执行方报告范围接收，审核者未独立重跑。不重做JSB/EEB/P1/A1历史矩阵，当前D3-H1宿主接线。

**当前D3-A1维护者交付收尾**：按用户最新要求，先将唯一适配归入arm_controller可选构建单元，补参考生产身份及执行/停止语义，修安装导出和[原仓使用说明](../../../../../mos_sources/arm_controller/docs/robot_control_integration.md)。已通过离线成绩及H1来源切换保留，宿主实现随后继续；不把整机/实机矩阵塞进算法仓交付。源码统一src/mos_sources，测试分支unistackbot；首测15轴目标不变。

历史复测exit=1及旧arms端口绑定失败保留追溯；最新执行方报告独立域40/端口11086受控复验14项断言零失败，已覆盖daemon唯一、STOP注入、失效与恢复、EEB静默与续发。该最新结果关闭最小接入复验，恢复valid的三关节抽样不扩展成全库存验收；旧arms运行不作为有效证据。

## 执行AI阅读顺序

1. 查状态表的current_batch及已完成接缝，不重复旧修复。
2. 读v1.1对应批次的范围、步骤、前置、验收和结束条件。
3. 按需读下方契约及实际源文件，再改代码。
4. 产出批次报告并更新状态表。未启用能力与完整发布验证按后续阶段承接。

## 当前契约与基线

- [总体定档基线](../../design/robot_control_architecture_baseline_v1.0.md)：唯一算法入口、SDK/控制仓边界、配置归属及正确上游。
- [ControlAlgorithm契约](../../interfaces/control_algorithm_contract_v1.md)：五方法、载荷、能力、ABI语义。
- [内部ROS API](../../interfaces/robot_control_ros_api_v1.md)：原生消息/服务/Action、受理/回执/会话/恢复。
- [生命周期与权限](../../interfaces/lifecycle_and_safety_contract_v1.md)：状态分层、非RT调用、停止与资源所有权。
- [配置schema](../../interfaces/robot_configuration_schema_v1.md)：拓扑、硬件资产、算法私有配置、profile及deploy。
- [迁移改动面](../../interfaces/migration_change_list_v1.md)：各仓/包承接者及AC验收ID；其历史状态不覆盖执行状态表。
- [外部源码基线](../../interfaces/mos_sdk_external_baseline_c54fc11.md)及[摘要JSON](../../interfaces/mos_sdk_external_baseline_c54fc11.json)：原公共C++/Py/ROS身份，不为适配新实现改写。

## 历史证据

[旧入口原文归档](../execution_entry_history_2026-11-05.md)；[旧执行计划v1.0](../plans/robot_control_execution_plan_v1.0.md)及同目录D0/D1/D2评审保留。其多轮“当前/下一步/阻塞”不再作为开工清单；失败事实在实际使用批次处理，不伪装已修。
