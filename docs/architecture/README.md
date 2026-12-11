# 控制架构文档

当前决定：**一台机器人一套ros2_control CM/RM，原算法无自主线程，薄SDK直接提交业务目标。** 原仓保留，生产不保留旧新双轨。

开工只读三件：[完整执行方案v2](plans/robot_control_execution_plan_v1.1.md)、[状态表](plans/robot_control_execution_status.yaml)、[双终端分工](plans/d3_two_terminal_parallel_plan.md)。连续做到本地M1的SM-01～12再统一审核。

| 目录 | 内容 |
|---|---|
| [plans](plans/README.md) | 唯一总计划、状态与A/B执行归属 |
| [design](design/README.md) | 单一管理总体结构和多自由度torso |
| [interfaces](interfaces/README.md) | 计算/ROS/生命周期/配置与外部兼容规范 |
| [reference](reference/README.md) | 现场资料、硬件背景和瘦身参考 |
| [reports](reports/) | 实际报告及[路线源码复核](reports/control_management_route_review.md) |
| [history](history/README.md) | 历史文档；[本次决定前快照](history/2026-11-05_single_manager_decision/README.md)不作为执行指令 |

文件名保留原链接，正文v2替代旧“完整托管原控制器线程/只改模式”的安排。目标规范不等于代码已实现；旧17/17等成绩继续保留，不借用为新终态已通过。内部接口包唯一robot_control_interface，外部mos_sdk_msgs身份保持。

仓库归位补充：当前源树为src/UniStackBot，先执行总计划RC-00R导入已有src/mos_sources/robot_control并统一unistackbot_*→robot_control_*。完成后文档/状态只在新仓维护；当前文中使用目标包名不代表源码已经改名。
