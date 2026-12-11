# 生命周期、权限与停止阶段契约 v1.1（D0-3，D0-R1 修订版）

> 文档整理说明（2026-11-05）：本文定义目标语义，不是全量开工清单。实际状态查[状态表](../plans/robot_control_execution_status.yaml)，本批步骤查[双终端执行单](../plans/d3_two_terminal_parallel_plan.md)。

日期：2026-11-04。修订级别：**D0-R2 收口勘误版**（含 [d0_r2 验收单](../history/plans/d0_r2_acceptance_and_d1_scope_2026-11-04.md) §2 勘误）。修订：D0-R1（R05/R06/R07/R08 关闭；对照见 [d0_r1_revision_notes](../history/reviews/d0_r1_revision_notes.md)）。状态：**当前生命周期与权限实施规范；实际完成情况见状态表**。

上游：[基线 v1.0](../design/robot_control_architecture_baseline_v1.0.md)、[收口评审](../history/reviews/architecture_review_r01_r12_2026-11-04.md)（含 Humble 官方事实：控制器 on_activate/on_deactivate 可在实时更新上下文执行）。

## 1. 四层状态分离（不变）

CM（ros2_control 生命周期）/ 算法运行（Ready·Running·Stopping·Holding·Fault + configured_ok/anchored 旗）/ 任务计划（原生 Action + module_sequence + PlanFinalState）/ 驱动节点（NeutralState，泵单写者）。跨层不等式：CM inactive≠制动完成；Holding≠实测停稳；心跳≠新参考；reference_finished≠target_reached。

## 2. 写者与快照协议（R07 修订）

| 对象 | 唯一写者 | 读者 |
|---|---|---|
| 插件实例（全部五方法） | 宿主**单一非 RT 执行线程**（生命周期请求与 submit/step 同队列串行） | 无人并发（RT 零调用） |
| 宿主状态快照（state/anchored/mode_epoch/stop 代次/reference 序号**同版**） | 唯一执行线程经**已验证且匹配实际读写者拓扑的整体快照机制**发布；不逐字段裸原子拼装 | RT/状态发布等读者逐通道登记；SPSC组件不能直接共用多个读者，旧DynamicSpLatest天然安全保证已撤回 |
| 停止屏障（代次与锁存整组） | **单个lock-free原子状态字，所有变更对整组CAS**；禁止fetch_add(epoch)后另写latch。Stop通过CAS提交“代次递增且锁存”；Recover仅对核验过的完整状态CAS提交“新代次且清锁存”。RT/主站一次acquire读整组。若实现用uint64打包，须明确位分配/溢出拒绝及工具链lock-free断言。 | RT/主站直读，独立于阻塞执行器；算法快照不覆盖此权威屏障 |
| 观测快照（ObservationView 装配） | RobotSystem::read唯一消费主站完整NodeSnapshot，经过有明确同步协议的状态/快照交接，由宿主执行线程装配 | 插件仅在调用期读取视图；宿主不能再次take_state成为第二个SPSC读者 |
| 驱动安全机 | 总线泵（A 批 R6 先例） | 快照向外 |

## 3. CM 回调边界（预算分列，R07 修订）

| 回调 | **RT 提交预算**（回调内动作） | **非 RT 启动预算**（执行线程动作，不占回调） |
|---|---|---|
| on_configure | 读参数、写成员、置 configure 请求标志（≤百 µs 级） | ABI 核验、创建对象、configure()、装配校验、摘要计算（秒级允许） |
| on_activate | 读 configured_ok 原子 → SUCCESS/ERROR（≤百 µs 级） | （无——激活后异步等锚定） |
| on_deactivate | 置停用意图 + mode_epoch 递增（≤百 µs 级） | D1–D5 停用协议全程 |
| update | 消费快照、输出参考（RT 纪律不变） | — |

旧稿"on_configure ≤1ms 含装载/摘要"混淆两预算，已拆。配置未完成时 on_activate 恒 ERROR（诚实拒活）。

## 4. 激活时序（R07 定稿）

```text
T0 执行线程: sidecar 核验 → 创建 → configure() → configured_ok=true
T1 CM on_activate: 核验 configured_ok → Ready (未锚定, 未锚定只挡非保护命令)
T2 执行线程: 首份有效观测 (锚定所需绑定全 valid) → activate(initial=该观测)
   → module_initialized → anchored=true   [a246228 setInitJoint 语义: 真观测初始化]
T3 权限交集通过 + anchored → submit 受理 → Running
```

activate 失败的自动重试**仅限 NotReady/暂态**（观测尚无效、模块忙）；真实模块 Fault **不走自动重试**——按显式 ~/recover 事务 + 清理/幂等初始化规则处理（不旁路恢复）。重试不复活旧目标。**保护命令豁免**：Stop/Cancel/查询/Close 在任何状态（未锚定/Stopping/Fault/恢复途中）恒受理——"未锚定 submit 一律 Reject"仅限运动目标（ROS API §6 码 19 注）。

## 5. 停止四阶段（R05/R06 修订）

**计时起点分列**（不同周期不合并"≤1 拍"）：

| 测点 | 定义 | 预算 |
|---|---|---|
| M0→M1 | 客户端发出 → 宿主回调入口 | DDS 往返（D5 实测） |
| M1→M2 | 回调入口 → RT/主站门控生效 | ≤1 **控制周期**（停止屏障 RMW→RT 每拍 acquire 读；§2 线性化协议；与总线周期分列） |
| M2→M3 | 门控生效 → 最终 TX 帧 | ≤1 **总线周期** |

| 阶段 | 判据（R06 修订） | 超时处置 |
|---|---|---|
| P1 Gating | mode_epoch 递增 + RT/主站读屏障拦新目标与旧代次参考 | **有超时**：M1→M2 超一个控制周期 → 看门狗置执行器不合作 → 保护输出走主站既定策略（不经插件；宿主所有） |
| P2 ModuleBraking | submit(kStop) 已交付模块且模块停止路径启动（模块停止状态出口，如 a246228 kStopping） | 模块预算（待测）超时 → Fault + 主站保护输出 |
| P3 ReferenceStopped | **模块按 stop_transaction_id 申报 brake_complete**，且输出信封 `stop_transaction_id_echo == 宿主当前事务`（S2：迟到旧事务的 brake_complete 不采纳、不进 Holding——宿主不得用读取时最新代次给旧结果重盖章）；输出信封同时携带 `output_epoch`/`output_class`，主站按字段执行"旧代次 kNormal 参考拒绝、当前事务 kBraking/kHolding 参考**允许**"。**参考序号停增不作为完成判据**——只作失效信号（序号停增+心跳在 → 看门狗介入） | 超时 → Fault；E_STOPPED 仅在本阶段完成后发出 |
| P4 Settled | 有效实测：观测 \|v\|<阈值 持续 T（设备类阈值/T 待 F0/D6） | 不收敛/反馈丢失 → 上报未停稳；**设备策略要求实测停稳才允许释放/断能时，P4 未达 → 阻止该释放动作**（不是无条件继续） |

P1 门控路径独立于 submit/step 处理器（R05：处理器阻塞不影响屏障生效）；插件侧制动仍唯一经 submit。合法制动/保持输出经同一主站仲裁。

## 6. 状态转换表（修订）

| 从 | 事件 | 到 | 备注 |
|---|---|---|---|
| — | configure 成功 | Ready（configured_ok） | T0 |
| Ready | 首份有效观测+activate 成功 | Ready（anchored） | T2；E_ANCHORED |
| Ready(anchored) | 运动命令 Accepted | Running | |
| Running | Stop/取消/失联/依赖失效 | Stopping | E_PHASE；P1 立即生效 |
| Stopping | 模块 brake_complete（P3） | Holding | E_STOPPED **此时**发出 |
| Holding | ~/recover 事务成功+新命令 | Running | mode_epoch 递增；旧目标作废 |
| 任意 | 真实故障/输入失效/停止超时/看门狗 | Fault | 结构化原因；对象/线程/库保留 |
| Fault | ~/recover（含原故障消失证据，A 批 R5 事务语义推广） | Ready | 重新锚定后可运动 |

## 7. 停用协议与卸载所有权（R07 定稿）

```text
D1 停止受理 (非保护命令 Reject-stale) —— RT 提交预算内完成 (置标志)
D2 DeactivateRequest{deadline} 交付模块 (执行线程)
D3 独立收尾者 = Finalizer (宿主常驻库的线程池线程; 不属于被监控执行队列,
     不由模块线程自任): 有界等待"整个线程退出"证据
D4 真实退出 = Finalizer 的 join 返回 (唯一判据; 循环内 exit_done 标志仅作早期提示,
     其后仍可能有栈/线程局部对象析构——join 前不宣称退出, 也不卸载任何库)
D5 deadline 内 join 未返回 → 算法态 Fault; 所有权保留 (见下)
```

**RuntimeContext 所有权表（S4 定稿）**：

| 被持有物 | 规则 |
|---|---|
| 插件对象 + 适配/算法库句柄 + 模块全部线程（逐模块登记，含原模块自建线程） | RuntimeContext 持有至 D4 join 返回后才释放/卸载；每个原模块线程逐条纳入（close/deactivate 不保证"已初始化线程全结束"——按登记表收尾） |
| **宿主运行时代码库**（RuntimeContext/Finalizer/Registry/账本实体的 .so） | 住**常驻库** `librobot_control_runtime.so`（进程级，永不随控制器卸载）——CM 卸载控制器壳库时，仍执行的宿主代码（线程入口/析构函数所在）不被一并卸载 |
| 引用所有权 | 进程级 **Registry**（住常驻库）持最后引用——禁止"最后引用落在模块线程自身"（自释放/自 join 不可达）；worker/模块线程只捕获 RuntimeContext 弱引用或 Registry 句柄，**不捕获控制器 this** |
| CM 直接 unload | 控制器壳销毁后 RuntimeContext 存活继续 D3–D5；卸载请求登记，join 返回后由 Finalizer 执行库释放；期间不访问 LoanedInterface/控制器对象 |

任意第三方线程无响应 → 如实报告"未安全收尾"，Fault 保持；**禁止"等下次激活再收尾"**。

## 8. 权限公式（R08 补协议）

公式与五因子求值点同 v1.0（profile∩owned∩healthy − inhibit）。**新增提交协议**：策略更新三阶段（Validated→Persisted→Effective，ROS API §9）；`effective_revision` 由 state 回显；确认丢失 → 查真实生效序号。恢复唯一入口 = ~/recover（claim/renew/fault_clear 均不解锁停止）。LUT 输入 = 原 SDK 归一化位（normalizeDomainMask 域扩展保留）；27 维全量；0xff 跳过≠已安装失联。

## 9. 观测失效传播（不变+一条）

依赖图失鲜 → 撤销依赖方运动（Stopping→Holding）；不撤无关；**保留原全局急停/LUT 域扩展的整机语义**——依赖图是局部粒度，不得削弱原全局保护（LUT 命中的目标关节掩码按原语义执行，可跨部位）。

## 10. 直接 CM 操作（R07 修订）

switch/load/unload：最终门控不变；unload 走 §7 延迟卸载；被禁资源不被 spawner 复活（导出面装配期已裁）。set_hardware_component_state：触发设备 idle_policy 保护输出（非统一断能）；Humble 急停路径不触发 on_deactivate 的事实不变——真急停走主站 quick_stop。CM deactivate 无协议参与时：宿主 on_deactivate 至少完成 D1（停止受理+意图），D2–D5 由 RuntimeContext 继续——不留可自动恢复旧参考。

## 11. 待测数值（R-04 纪律不变）

P2/P3 模块预算（a246228 精读+实测）；P4 阈值/T（设备类，F0/D6）；M0→M1 DDS（D5）；观测失效窗口（总线超时×算法敏感度两源分列）。
