# 控制架构文档

当前决定：**一台机器人一套ros2_control CM/RM，原算法无自主线程，薄SDK直接提交业务目标。** 原仓保留，生产不保留旧新双轨。

执行范围见 [任务单](plans/README.md)。19 个框架包独立构建，产品配置与专属插件归属 mos_compat。

| 目录 | 内容 |
|---|---|
| [plans](plans/README.md) | 本仓任务单及验收条件 |
| [design](design/README.md) | 单一管理总体结构和多自由度torso |
| [interfaces](interfaces/README.md) | 计算/ROS/生命周期/配置与外部兼容规范 |
| [reference](reference/README.md) | 现场资料、硬件背景和瘦身参考 |
| [reports](reports/) | 实际报告及[路线源码复核](reports/control_management_route_review.md) |
| [history](history/README.md) | 历史文档；[本次决定前快照](history/2026-11-05_single_manager_decision/README.md)不作为执行指令 |

旧迁仓方案见 [历史归档](history/2026-11-06_rc00r_migration_plans/)。
