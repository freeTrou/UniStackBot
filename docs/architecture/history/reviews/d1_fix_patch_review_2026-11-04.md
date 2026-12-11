# D1 FIX-0～FIX-5补丁审核与定点补修

> 历史评审/修复记录：用于追溯，不作为当前开工或审批门槛。现行规范见[接口目录](../../interfaces/README.md)，任务见[并行执行单](../../plans/d3_two_terminal_parallel_plan.md)。

日期：2026-11-04。审核对象：`/home/work/d1a_verify/d1a_fix/report/d1_fix_report.md`及当前工作树。职责不变：方案负责人审核，GLM实现。本轮仅新增审核文档和`/tmp`离线探针，未改控制代码、未提交、未连接硬件。

**结论：部分认可，暂不接受“FIX-0～FIX-5全部关闭”。三个实际缺陷和对应验收缺口需定点修复；架构/D0不重开。lumos-dev继续后移至正式ABI冻结及部署候选前。**

## 1. 已认可的改进

- ABI的`expect_reject`已参与判定；脚本为每例重置干净产物并末尾复跑正例。审核者独立执行现有二进制的correct、abi_version、contract_headers、arch、key_flags：均按预期exit=0，正例真实创建，四负例构造前拒绝。未独立重跑会修改隔离库字节的library_bytes或反向故障场景，其结果仍标执行方报告。
- 新缓冲从观察推断改为槽状态交接，`read()`在持有槽内取得载荷与帧序，首个真实帧为Live。原型与正式头文件SHA-256相同：`59bc9d128c6d3aca1513effa9441002aba3ff6aa3a651bd1b78e194587d16afd`。这些改进成立，但不能覆盖下述`seq()`旁路。
- Finalizer已使用真实可卸载DSO，永久阻塞子进程的断言进入退出码；不再按旧版dlopen(nullptr)及detach问题重复立项。
- 主站`state()`改为泵发布的原子聚合面，方向正确，避免完整状态通道被两个读者消费；聚合规则与重启边界仍须修正。
- A/B/C/D补丁分组可保留。分组清单不等于当前混合dirty工作树已具备可独立应用的补丁；归档时仍需列出必要A批依赖。

## 2. P1：seq()绕过槽所有权，仍有真实数据竞争

位置：`unistackbot_common/sp_latest/spsc_exchange_buffer.hpp:146–149`，对应写入`:88`。

`seq()`取得published槽下标后直接读取普通`frame_seq`，没有取得Held所有权。写者可在这两步之间退役并复用该槽，造成并发读写。Serial/CANFD的命令泵确实调用`cmd_ch.seq()`，不是未使用的测试辅助接口。

独立探针只让一个写者循环publish，另一个线程循环seq；未增加抑制。TSan **exit=66**，明确报告`:88`写与`:149`读竞争。证据：`/tmp/codex_d1_seq_review_r5s_ox8h/{seq_probe.cpp,review_tsan.log}`。

补修要求：覆盖所有公开读入口的同步协议。若seq仅作“可能有更新”的提示，可独立发布原子计数，并明确其与`read()`返回帧身份的关系；最终载荷身份仍以持有槽的读结果为准。不能直接改读写者私有的非原子frame_counter，也不能给seq附加会破坏唯一读者的第二套持槽操作。

验收：publish与seq并发的无抑制TSan；实际命令泵的seq→read路径；重复读、最后一帧、首帧及停止/重配边界。

## 3. P1：Serial/CANFD聚合遗漏Unknown，失鲜被掩盖

位置：`serial_master/src/serial_master.cpp:588–597`；`canfd_master/src/canfd_master.cpp:732–743`（均在`unistackbot_hardware/`下）。

新逻辑只保留Fault/QuickStop覆盖规则，漏掉HEAD原实现的Unknown规则。例：节点状态`[Ready, Unknown]`得到Ready；原实现得到Unknown。节点顺序改变还会改变结果。这里的Unknown可直接来自`stale_cycles`失鲜判断，不能被健康节点掩盖。

补修要求：恢复原聚合语义，至少`Fault > QuickStop > Unknown > 健康态`；Ready/Enabled的历史处理也须明确，不能随手套枚举大小比较。空集合为Unknown。

同时补重启边界：两主站新增`worst_state_cache`和`state_last_seq`仅构造初始化，当前start/stop未显式复位；通道init则会归零帧序。旧缓存可能跨重启保留，旧last_seq也可能与新首帧碰撞。在线程停止、读者静止的合法边界复位这些状态。

验收：以原实现为对照覆盖状态组合与节点顺序，明确健康态规则；失鲜注入、空集合、stop→start、重启首帧必须算新帧；使用Serial/CANFD离线替身验证。UDP套件及MOS mock不能替代这两模块的回归。

## 4. P1：健康Finalizer必被误报超时，自主回收证明仍不完整

位置：隔离`tests/v5c_registry_dso.cpp:127–143`及`:165–174`。

watchdog等待deadline后检查joined_all；finalize先join watchdog，再将joined_all置true。因此即使模块立即退出，watchdog也必读到false并置timed_out。原测试没有断言健康路径不得超时，绿灯遗漏此错误。

审核者仅在健康用例的reaper.join后增加`check(!ctx->timed_out.load(), ...)`，其他流程不改：编译成功，执行 **exit=1**，该新增断言失败。证据：`/tmp/codex_d1_finalizer_review_jnns8hvv/{probe.cpp,probe.log}`。

补修要求：将模块收尾完成信号与“所有服务线程已join”分开；watchdog独立观察前者，健康完成时能被唤醒退出，不必等满deadline。保留超时后上下文及库所有权，晚完成后再回收。

另一个验收缺口：submitDeactivate仍将每上下文reaper线程返回调用方，测试显式join它；RuntimeContext内的reaper成员并未承接所有权。这尚未实现执行单要求的常驻服务自主管理。将任务/线程句柄交由常驻Finalizer所有；测试提交后只保留weak_ptr/观察ID并等待结果，最后才可关闭整个服务。不得以每上下文手工join替代自主回收。

验收：健康不超时；真实超时保留；解除后自主回收；真实DSO卸载；满额与创建异常回滚；挂起者不阻塞健康者。明确配额的资源范围及归还时点，全程无detach。

## 5. 验收证据必须同步纠正

1. **确定性调度未复刻原反例。** 正式`test_spsc_exchange.cpp:39–42`及隔离v4c在进入read前等待resume；恢复后才首次读取published。这没有覆盖“已取得发布信息、尚未声明持有”窗口。增加仅测试启用的内部交接点钩子，暂停于该窗口，再让写者循环复用；要求旧方案失败、新方案通过。同步覆盖槽复用和身份，不能只sleep后调用完整read。
2. **mock29/4证据范围写大。** `verify_robot.sh`的mock路径调用`verify_motion.py js/cm`验证仿真关节跟随、CM收敛和资产/生命周期等；不能据此声称覆盖真实UDP的非零启动锚定、停止恢复、反馈断流、协议字节和15轴权限。若这些来自独立A批E2E，给出本批实际命令、加载产物、日志与逐场景结果；否则撤回新增证明，保留“mock结果与历史相同”的有限结论。
3. **ABI矩阵还有执行单尾项。** 当前7例没有compiler/stdlib单独篡改负例，也未显示缺失/非法manifest的完整矩阵。比较代码存在不等于负例已测。补齐即可，已通过的正例和四负例不重复修；ABI=1仍未发布。
4. Serial/CANFD其余SpLatest实例及全部读者身份清点应在本批边界结清：逐实例写者/读者/是否迁移/保留理由。不能把未清点项自动表述为无影响。

## 6. 下一批最小执行顺序

| 顺序 | GLM任务 | 通过条件 |
|---|---|---|
| R1 | 修seq旁路并补真正交接点调度测试 | 并发seq/read/publish各自覆盖，无抑制TSan通过；旧反例确实被触发 |
| R2 | 修两主站聚合及重启状态 | 原语义对照、失鲜、重启及首帧离线用例通过 |
| R3 | 修Finalizer健康超时，落实常驻服务所有权 | 调用方不代join，健康不误报、超时保留及自主卸载通过 |
| R4 | 补ABI遗漏负例、调用方清点并纠正回归陈述 | 按真实测试范围列证据；A/B/C/D可独立审核且依赖清楚 |

R1/R2解决后再重建受影响模块并跑针对性宿主回归；R3维持隔离，不混入控制算法迁移。仅新改动及相关风险触发复跑，不要求重做全部历史成绩。所有结果继续区分代码完成、本地通过、部署、实机通过。当前不进入D2生产迁移或上机；容器不作为本批补修前置。
