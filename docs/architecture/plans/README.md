# 当前执行

| 顺序 | 文件 | 职责 |
|---|---|---|
| 本仓优先 | [Codex 本仓整理任务单](codex_repo_cleanup_and_ulog_task.md) | 保持 `ulog`（完整回退 `mos_log`）、移除内置 `mos_p20` URDF/meshes 及 dirty 保护与验证（已通过审核） |
| 全分支历史清除 | [Codex 全分支历史清除任务单](codex_all_branches_history_purge_task.md) | 全分支核验 `ulog` 并隔离重写历史彻底抹除 MOS URDF/STL、`dev`/`StationPro` 补齐提交、零触碰 `unistackbot` dirty 工作区（已通过审核） |
| 分支精简收口 | [Codex 分支精简任务单](codex_branch_consolidation_task.md) | 打旧基线归档 Tag、按 6 批次整洁提交工作区并精简为 `main` / `dev` / `unistackbot_22.04` 三分支 |
| 1 | [完整执行方案v2](robot_control_execution_plan_v1.1.md) | 终态、按仓改动、RC-00～08顺序、M1～M4和SM-01～12 |
| 2 | [状态表](robot_control_execution_status.yaml) | 当前RC任务与证据；historical_tasks不作为当前入口 |
| 3 | [双终端任务单](d3_two_terminal_parallel_plan.md) | A/B文件唯一写者、并行工作、H1/H2/H3交接与汇合 |
| 按需 | [首版交付范围](mos_arms_debug_v0.1_plan.md) | 15轴调试版边界，不另设步骤 |

给GLM总计划路径，按分配A/B角色连续完成M1再审核。不执行旧五步小幅收敛/原库线程整件托管；不新增同义执行计划。原仓、Git历史和已验证成果保留复用，生产只实现同一终态。

开始顺序补充：先完成总计划RC-00R及H0（导入robot_control仓＋19包前缀统一＋跨仓改名/发现验收），再按A/B并行。保留目标.git及唯一unistackbot分支，旧源树不再参与colcon。
