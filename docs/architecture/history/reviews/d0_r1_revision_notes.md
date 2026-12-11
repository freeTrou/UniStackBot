# D0-R1 修订记录（问题ID→修改章节→验证示例）

> 历史评审/修复记录：用于追溯，不作为当前开工或审批门槛。现行规范见[接口目录](../../interfaces/README.md)，任务见[并行执行单](../../plans/d3_two_terminal_parallel_plan.md)。

> **D0-R2 追订（同文件，见 §5）**：二审 [d0_r1_second_review](d0_r1_second_review_2026-11-04.md) 两裁决 + S1–S6 + §3 一致性已关闭——对照表在本文 §5。

日期：2026-11-04。对象：首轮审核 [d0_review_2026-11-04.md](d0_review_2026-11-04.md) 全部问题（D0-R01～R10 + 第 3 节细项）在五件文档 v1.1 中的关闭记录。控制代码仍未启动。

## 1. 逐项关闭表

| 问题ID | 修改文档/章节 | 修订内容 | 验证示例 |
|---|---|---|---|
| **D0-R01** 规划/取消未穿唯一接口 | D0-1 §4.1/4.4；D0-2 §4.2/4.3 | CommandType 扩 12 值（+3 计划类+kCancelPlan）；AlgorithmCommand 增 plan_duration_s/cancel_target；Action Goal→Command（同语义）→submit；CancelGoal→kCancelPlan(cancel_target)；`pose[14]` 删除，改 EndEffectorTarget{frame,reference_frame,position,quaternion}×kMaxEndEffectors 按名绑定；InterfaceReference 增 `element`（离散组内定位） | 单臂：`cmd_type=0, joint_targets=[left_shoulder_pitch_joint], values=[0.4]`；双臂笛卡尔：`cmd_type=1, ee_targets=[{frame:left_end_link},{frame:right_end_link}]`（MOS 左右布局只在适配器换算）；六通道手：`refs=[{resource=left_hand,channel=3,element=0..5}]` |
| **D0-R02** 类型/状态/版本不统一 | D0-1 §4.1（重写）；D0-2 §2；D0-4 §8 | 四域分立：Status（调用）/AdmissionReason（受理拒绝 11..20）/AlgorithmState（Ready..Fault）/PlanError（原 0..5 原值）；Digest 全文档唯一表示（C++=32B 字节，ROS=64 hex 字符，转换唯一点=宿主序列化层；旧稿 uint64/string 混用全改）；Uuid/EventOut 完整布局定容；CycleOutput.state 改 AlgorithmState；Admission.reason 改 AdmissionReason | §2 跨文档对照表逐行核对（见下） |
| **D0-R03** 观测身份不足 | D0-1 §4.2/4.4 | ObservationBinding 终表（resource+FieldKind+Unit+source_id+required_for_anchor）；ObservationField 增全宽 `sample_id`（uint64 来源侧计数，替代 8 位）+stamp；ObservationView 增 snapshot_id/freshest_sample_id/max_source_skew_ns/clock_domain_id；CycleOutput 增 used_snapshot_id/used_freshest_sample_id；valid_for_ns=0=**拒绝**（kInputInvalid），TTL 显式；prismatic effort=kNewton 或 unsupported（禁 Nm 伪装） | `sample_id`@500Hz 连续运行 >200 年不回绕；视图示例：`{snapshot_id=1001, freshest={source_id=0,sample_id=88231}, skew≤2ms}` |
| **D0-R04** 结果恢复不完整 | D0-2 §4.2/§5 | PlanFinalState.msg=原 PlanStatus **全字段**（sequence/error/reject/finished/reference_finished/target_reached/feedback_valid/feedback_age/joint_error/position_error/rotation_error）；Receipt state=4 时携完整终态=恢复 future 的唯一权威；Expired→**PlanError=kControl(2)+detail**（原枚举无 Expired，不新增公开值——**审核决策点**）；module_sequence 仅计划类 Accepted 非 0，伺服/Stop/SetMode/Cancel 恒 0；三类序号（模块计划/命令受理/原 receipt）分列 | 恢复示例：断线重连→Receipt(request_id)→`{state=4, final_state={sequence=57, error_code=3, finished=true, target_reached=true,...}}`→SDK 以同值兑现 future |
| **D0-R05** 停止门控独立性 | D0-1 §7；D0-2 §3；D0-3 §5 | 门控=宿主自有原子屏障（stop_latch+mode_epoch），RT/主站每拍直读——submit 处理器阻塞不影响；插件侧制动仍唯一经 submit(kStop)+stop_transaction_id；看门狗（宿主所有）超时处置；计时起点 M0→M1（DDS）/M1→M2（≤1 控制周期）/M2→M3（≤1 总线周期）分列；P1 有超时处置；未锚定/停止中/失鲜/恢复途中 Stop/查询/关闭恒受理（码 19 仅挡运动目标） | 反例：人为阻塞 submit 线程 500ms 后发 Stop→屏障在下一控制周期生效（帧面可测），插件线程恢复后补走 kStop |
| **D0-R06** 停止判据 | D0-3 §5/§6；D0-2 §6 | P3 判据=模块按 stop_transaction_id 申报 `brake_complete`（CycleOutput 新字段，仅停止事务内有效）；**参考序号停增=失效信号**（触发看门狗），非完成判据；E_STOPPED 仅 P3 完成后发；P4 未达时按设备策略**阻止释放/断能**（非无条件继续）；不收敛/反馈丢失/超时各有升级规则；保留全局急停/LUT 域扩展（依赖图不削弱整机语义） | 卡死反例：worker 挂起→序号停增+心跳在→看门狗 Fault（不误判 Holding）；正常停：brake_complete=true→E_STOPPED→Holding |
| **D0-R07** 生命周期所有权 | D0-1 §3/§8；D0-3 §2/§4/§7 | 唯一执行线程（五方法同队列串行；删"准备线程+执行器"双线程方案）；写者/快照协议表；CM 回调**RT 提交预算与非 RT 启动预算分列**（on_configure 的装载/摘要归启动预算）；激活时序 T0–T3（activate(initial)=首份**有效**观测，a246228 setInitJoint 语义；两旗标 configured_ok/anchored 消除三时点歧义）；卸载所有权=**RuntimeContext**（持插件/ClassLoader/账本/线程，CM unload 后继续 D1–D5，延迟卸载至 exit_done 证实；worker 不捕获控制器 this）；join 仅在观察到 exit_done 后调用（退出协议=线程离循环后置位） | unload 反例：CM 强制 unload→控制器销毁→RuntimeContext 存活完成制动→exit_done→join→库卸载；全程无悬空 this |
| **D0-R08** 认领/恢复/策略 | D0-2 §4.1/§8/§9；D0-3 §8 | 首版**忙则拒**（回显 current_holder，无隐式交接）；Close/租约到期=撤销权限+停止事务终结+idle_policy 保护输出（不解停止锁存）；恢复唯一入口=**~/recover**（intent+checklist_mask；claim/renew/fault_clear 均不解锁）；SetSafetyPolicy 三阶段（Validated/Persisted/Effective+乐观锁 expected_revision）；确认丢失=查真实 effective_revision；租约截止带 epoch 标识 | 忙例：B 持有时 A claim→`granted=false, current_holder=B`；恢复例：Stop 后 claim 成功但停止锁存仍在→~/recover(checklist)→mode_epoch 新值 |
| **D0-R09** schema 落地 | D0-4 全文 v1.1 | **四块 YAML PyYAML 全过**（本机验证 4/4）；资产引用语法定义 `${file:id#key[idx]}`+解析规则（指向 @1ed512a 真实键 socket.bus*.PCL.*）；引用名统一（hw/hardware/hal_yaml→hw）；groups/installed_inventory（reserved=唯一 kUnused 来源；右后轮 pending_d2 在案）；direction **单点归属**=传动层（协议层退≡1）+逐族 TX/RX 表达式表+joint 空间复合对拍；丝杆 `lead_m`（带单位，非无量纲 ratio）；证据标注 evidence 五值+**生产装配拒启规则**（sim_only/pending/unconfirmed 不入生产）；PCL 归 hardware_params（非算法私有）；digest 含解析实际值+全资产（model/collision/teleop/覆盖/校准）+绝对路径规范化（cwd 无关）；`/opt/lumost` 笔误修 | `PyYAML safe_load×4` 通过输出；生产拒启示例：deploy.mode=production+`evidence: pending_f0`→装配失败并列缺证据清单 |
| **D0-R10** 唯一入口 | D0-5 §1.1/1.2/1.4/1.5/§7 | 旧三 ClassLoader（IkSolver/WholeBodySolver/ChassisSolver）**退出生产装配**表（消费者/替换者/退出点 D3–D5）；迁移期隔离回归限 mock/verify 且 D5 前移除；删"过渡期有界 join"中间形态（直接按 exit_done 协议落）；statemachine 从"不动"改"对照 v1.1 重审 idle/恢复/brake_complete 契约"；sidecar 时点=最终安装产物（构建写/安装重算/装载复核，D1 演示） | 生产 launch diff：D3 末 ik_plugins.xml 不再加载；grep ClassLoader<IkSolver> 生产目标零命中 |

## 2. 第 3 节细项关闭

| 细项 | 修改 | 位置 |
|---|---|---|
| 伪 IDL/同行多字段 | 全部消息逐块合法语法（一字段一行、应答完整） | D0-2 §4 |
| 单一权威 identity | SubmitCommand 请求=Command（identity 内嵌一次）；非请求消息规则明确（全零/留空） | D0-2 §2 |
| 码冲突（NOT_READY=18 撞 INPUT_INVALID） | 域B 重编号：18=InputInvalid，19=NotReady（仅挡非保护命令），20=Expired | D0-2 §6 |
| Cancel 闭合 | CancelGoal→kCancelPlan(cancel_target)；Feedback 携完整 request_id（无 request_short 依赖） | D0-2 §4.3 |
| 数组溢出/账本有界 | §4.6 越界表；终态先入账本后通知；幂等账本 10min LRU（待测）；窗口外=Expired 不重执行 | D0-1 §4.6、D0-2 §5 |
| 事件不承担账本 | event_sequence+缺口检测；恢复权威=state+receipt；KeepLast(20)=有损窗口 | D0-2 §7 |
| sidecar 时点 | 最终安装产物（安装期重算） | D0-5 §7 |
| stop_phase 编码统一 | 0..4+每阶段 state 枚举，两文档同表 | D0-2 §10、D0-3 §5 |

## 3. 跨文档字段对照表（R02 验收载体）

| 词汇 | C++（D0-1） | ROS IDL（D0-2） | 转换规则 |
|---|---|---|---|
| ABI 版 | `kAlgorithmAbiVersion` uint32 | （不进 IDL；capabilities.schema_major/minor 为接口语义版本） | — |
| 摘要 | `Digest{bytes[32]}` | `string`（64 小写 hex） | 宿主序列化层唯一转换点 |
| UUID | `Uuid{bytes[16]}` | `uint8[16]` | 直拷 |
| 调用状态 | `Status`（域A 0..6） | （不进 IDL——服务 bool+reason 表达） | — |
| 受理拒绝 | `AdmissionReason`（域B 0,11..20） | `uint8 reason_code` | 同值 |
| 算法运行态 | `AlgorithmState`（域C 0..4） | `ControlState.controller_state`（0..4） | 同值 |
| 模块计划错误 | `PlanError`（域D 0..5） | `PlanFinalState.error_code`（原值） | 同值（原枚举冻结） |
| CommandType | `CommandType`（0..11） | `Command.cmd_type`（0..11） | 同值 |
| 停止阶段 | `stop_transaction_id`+`brake_complete`（契约层） | `stop_phase` 0..4 + `stop_phase_state`（接口层） | 宿主映射（P3=brake_complete 证实） |
| 观测快照 | `ObservationView.snapshot_id/sample_id` | `ControlState.observation_snapshot_id`（+stamps 数组） | 同值；sample_id 不出插件边界 |
| 会话/代次 | `Uuid session_id`/`uint64 mode_epoch` | 同名同型 | 直拷 |
| 事件 | `EventOut{code,severity,subject_seq,detail[64]}` | `ControlEvent{event_sequence,event_code,severity,subject_seq,detail}` | 宿主补 event_sequence（实例级单调，插件不填） |

## 5. D0-R2 限定修订对照（二审 S1–S6 + 两裁决）

| 问题ID | 修改文档/章节 | 修订内容 | 验证示例 |
|---|---|---|---|
| **裁决A** Expired 映射 | D0-2 §5 | 采纳 kController(2)：原 sequence 保留、finished=true、reference_finished=false；已交出 receipt/future 保持可读（重启/过期不清空副本）；诊断进 receipt.detail/Action.message/诊断面，不新增原 C++ 字段；**"三者逐字段同值"删除**→C++ future（四字段）/Python PlanReceipt/Action Result 各自投影共享权威（账本） | 过期重连查询→final_state={sequence=57, error_code=2, finished=true, reference_finished=false}；SDK future 取 kController+sequence 57 |
| **裁决B** 防重淘汰 | D0-2 §5 表 | 墓碑表（会话期不淘汰，满→REJECT_CAPACITY=21 拒新受理）与结果缓存（LRU+10min 待核）分层；每会话/流 source_sequence 高水位（hwm 之上未知 ID=首次；之下=StaleEpoch 拒绝不重执行）；UUID 无年龄，判定只靠 hwm/墓碑 | A 完成后被淘汰→重发 A：墓碑在→Expired（不执行）；同刻新 B（hwm 之上）正常受理；Close 受理≠交接完成，停止事务前新 Claim 被拒 |
| **S1** 计划终态通道 | D0-1 §4.5（PlanResultDelivery + CycleOutput.plan_results） | 类型化终态端口（request_id/sequence/PlanError/reject/finished/reference_finished/target_reached），独立于 NewReference（交付结果不刷新参考年龄）；满载=cap 保留重发+宿主幂等去重；被替代计划终态必须交付；宿主先入账后通告 | 模块 sequence=57 kSuperseded→plan_results 交付→入账→事件丢→Receipt 仍取回同值；全程无新参考 |
| **S2** 停止事务识别 | D0-1 §4.5 输出信封；D0-3 §2/§5/§8 | 输出信封 `stop_transaction_id_echo/output_epoch/output_class`——迟到旧事务 brake_complete 不采纳（宿主不得重盖章）；主站按字段放行当前 Braking/Holding、拒旧代次 Normal；**停止屏障=[d0_r2 勘误 2.1 整组 CAS]**——初稿 fetch_add+独立 latch 的叙述为**历史记录不得作为实现依据**（Recover 迟到写可覆盖新 Stop 的竞争已证实）；定稿=单原子状态字整组 CAS（latch 位+代次位域，溢出拒绝+预定失效策略，RT 一次 acquire 读整组） | 停止 A 未完又来 B：A 迟到 brake_complete(echo=A)≠B → B 继续 Stopping；恢复核验 N 期间 Stop(N+1)→CAS 失败→恢复失败+代次 N+1 |
| **S3** LRU 防重 | 同裁决B 行（同一修改） | 同上 | 同上 |
| **S4** 真实退出/卸载 | D0-3 §7 | **真实退出=Finalizer（常驻库线程池，独立于被监控队列）的 join 返回**（循环内 exit_done 仅早期提示，其后尚有析构）；RuntimeContext 所有权表：逐模块登记全部线程；**宿主运行时住常驻库 librobot_control_runtime.so**（CM 卸控制器壳不卸仍执行的宿主代码）；Registry 持最后引用（禁线程自持/自 join）；worker 不捕获控制器 this | 线程离循环后析构阻塞：不报退出、不卸库、不碰 LoanedInterface，Finalizer 继续等 join；CM unload 控制器后同路径 |
| **S5** 相对规划 | D0-2 §4.2/4.3；D0-1 §4.2/4.4 | ExecutePlan 去固定左右（ee_targets[]+ee_offsets[]+tcp_frame，与 Command 同构）；EndEffectorOffset.msg 定义；转换唯一时点=适配器（原 TCP×offset⁻¹/RPY 后乘次序）；绑定表增 `discrete_element_count`（六通道输入维度）；LinearServo=values[0] 绝对高度承接 setBody(height)+speed_rate（非纯速度） | tcp_frame=true 偏移经 /sdk→Action→submit 全程保参考系语义，只在适配器转换一次；单臂/四末端目标无 left/right 依赖；setBody(0.45,0.5)→kLinearServo{values[0]=0.45, speed_rate=0.5} |
| **S6** 方向/缺项 | D0-4 §2/§3/§4/§5/§7；D0-2 §9 | lift **TX dir 在协议层乘一次**（非对称原式事实，不迁传动）；传动映射为显式可解析字段 `tx_position_map/rx_position_map`（非注释抵消）；逐族表补位置/速度/力矩/PCL limit_vel 符号；**canfd fixture 真实数据块补回**（自含，标注离线）；`${deploy:}` 前缀并入 `file:` 语法（去 `${}` 包裹，全稿统一）；`deploy.mode` 必填缺省拒启；**PolicyLut.msg 定义**（原 LUT 字段承接）+ **GetSafetyPolicy.srv 正文** + expected_revision 无强制通道 | PyYAML 5/5；dir=±1 lift TX 字节与原式逐字节一致、RX 保持非对称公式；两后端样例解析且引用闭合；策略 Set/Get 类型依赖齐全 |
| §3 一致性 | D0-2 §4.1/§6/§11；D0-3 §2/§4 | stop_phase 注释统一（失败态走 stop_phase_state，不复用 4）；activate 自动重试限 NotReady/暂态（Fault 走显式 recover）；快照协议具体化（DynamicSpLatest 整体快照=同版，替代 relaxed/acquire 笼统）；保护命令登记仍过身份/资源/代次校验；Resume≠停止解除；绑定 optional/必需分层（调和 supported 矛盾）；expected_revision=0 仅首装（无强制通道，不绕 revision 单调） | 对照表逐行核对 |

## 6. D0-R2 验证声明

- D0-4 YAML 块 **5/5** PyYAML 通过（含 canfd fixture；引用语法示例块已为真实数据）。
- IDL 块新增/修改：Command（offsets/tcp_frame）、EndEffectorOffset、ExecutePlan、PolicyLut、SetSafetyPolicy（重写）、GetSafetyPolicy、CloseSession 注释——均合法语法草案；MotorInhibitPolicyLike 引用已消（改 PolicyLut）。
- 未建包/未编译/未提交；A 批工作树原状。


- D0-4 YAML 块解析通过（R1 时点 4/4；R2 复核 5/5 含 canfd fixture——**旧"四块"计数不得混入 R2 成绩**）。
- C++ 载荷完整性以"声明/类型/映射清单"核对（§3 表）；未编译契约、未建包（遵审核令）。
- 原枚举值域冻结核对：PlanError 0..5、reject 0..3 与 mos_sdk_msgs/PlanStatus.msg 原文一致；无新增公开枚举值。
- **R2 复核修正**：C++ core 字段实名 `error`（非 error_code），已补显式映射注；rosidl_adapter 复核 IDL 定义数为 **19**（非 18）。
- 未修改控制代码；未执行 git add/commit（A 批工作树改动保持原状）。
