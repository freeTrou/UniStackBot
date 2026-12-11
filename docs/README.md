# 项目文档

## 本仓整理与当前任务（Codex）

当前 `UniStackBot` 仓保持自研 `unistackbot_common/ulog`、不内置 MOS URDF/mesh。具体代码回退、模型移除、dirty 状态保护与验收清单见 [Codex 本仓整理任务单](architecture/plans/codex_repo_cleanup_and_ulog_task.md)。

## 控制架构与当前实施

从[架构与计划总入口](architecture/README.md)开始。开工仅需[实施总计划](architecture/plans/robot_control_execution_plan_v1.1.md)、[执行状态表](architecture/plans/robot_control_execution_status.yaml)和[双终端任务单](architecture/plans/d3_two_terminal_parallel_plan.md)。接口字段按[规范目录](architecture/interfaces/README.md)查阅，不从历史报告恢复“下一步”。

## 专题资料

| 目录/文件 | 用途 |
|---|---|
| [架构基线](architecture/design/robot_control_architecture_baseline_v1.0.md) | 控制仓、SDK、算法、硬件边界 |
| [总线与硬件](bus/) | 协议、同步和硬件后端设计 |
| [仿真与验证](sim/) | 仿真能力、录制和机型验证参考 |
| [开发规范](guides/) | 编码风格、RT调优等 |
| [历史记录](architecture/history/README.md) | 旧执行单、评审与整理前快照 |

仅计划/状态/任务单维护执行安排；其他文档是规范、技术参考或证据。保留历史来源，避免每轮再新增同义“下一步计划”。
