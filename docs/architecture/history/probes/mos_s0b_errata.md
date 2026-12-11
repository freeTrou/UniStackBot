# S0 报告勘误（S0B 批附页）

> 历史设计/探测快照：保留原文和证据；下文“当前、暂停、下一步、待修”只代表成文时状态，不作现行指令。当前入口见[架构文档导航](../../README.md)。

日期：2026-11-03。依据：[评审与下一批任务](../reviews/mos_s0_review_and_next_tasks.md) §2（用户+方案负责人核对源码后的修正）。原报告 [mos_s0_probe_report.md](mos_s0_probe_report.md) 保持原样不改，以下四条为修正口径。

| # | 原报告表述 | 修正 | 复验 |
|---|---|---|---|
| 1 | §4"mos_hal2.0 checkout 落后 main 75 提交……基线应换 main" | **分叉关系**：feature 独有 8 提交、main 独有 75 提交（`git rev-list --left-right --count HEAD...origin/main` = `8 75`）。feature 的实录（capture.txt 等）仍是相应板/实验的有效证据，main 是新增协议与部署配置的候选参考；产品基线由实机库+配置+板行为确定，**不能直接以 main 取代全部对拍基线** | 命令如左 |
| 2 | §2.3"setWaistState（腰进 WBC——我们当前把 body_joint 锁零位，行为分叉点）" | setWaistState 只更新**碰撞模型**中的腰部观测（外部 q/v），臂求解 reduced model 仍锁 body_joint（候选 ctor 点名锁 {body_joint, head_yaw, head_pitch}）。缺口应写为"**腰/头观测及碰撞约束接入**"，不得外推为臂腰联合控制或要求 WholeBody 认领腰部 | `git show origin/zcl/plan-status-feedback:src/wbc_controller/wbc_solver.cpp` 构造段；collision_constraints.cpp:135-137 external_joint |
| 3 | §3 缺口矩阵"实机 HAL yaml——不在仓（仅 example 占位名）" | **main 已有真关节名配置**（`config/mos_p20.yaml`、`mos_p20_onlychassis.yaml`，bus4 含 body_joint）。仓内配置≠实机配置；缺的是**实机实际加载的那份**的取证 | `git show origin/main:config/mos_p20.yaml` |
| 4 | §2.3"若实机确用 SDK_V2，则实机 arm_controller 必是 plan-status 线" | 收紧为"**实机 arm 必须满足所装 SDK 的接口依赖**"——实机也可能是其他提交、私有分支、回移补丁或较早 SDK_V2 产物；plan-status-feedback 只是**已发现的仓内配套候选** | 评审 §2.4 |

另：S0 执行中的 stash 隔离实验超出原只读范围（评审 §2.5 已登记）。工作树已恢复：`git stash pop` 完成（37 文件 dirty 与实验前一致），相关包已重建（controller/sim_control/bringup/algorithm/solvers 五包 Finished）。F6 实验日志残留位置：`/tmp/fault_launch.log`（故障链日志）、`/tmp/js_probe2.log`、`/tmp/js_probe3.log`（手动探针）；两轮脚本终端输出未落盘。F6 单独排障时以此为起点，且"rclpy 与 CLI 投递差异"不足以定根因为 DDS——待专项。
