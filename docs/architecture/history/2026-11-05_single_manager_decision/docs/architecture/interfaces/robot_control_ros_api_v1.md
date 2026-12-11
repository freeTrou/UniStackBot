# robot_control 内部 ROS API 契约 v1.1（D0-2，D0-R1 修订版）

2026-11-05小幅适配补充：按[算法契约§0](control_algorithm_contract_v1.md)保留现有内部命令及外部接口；ControlState及SubmitCommand响应贯通control_mode_valid/control_mode两字段，回显原模块真实模式。现有controller_state和mode_epoch不代替模式；代码落位/统一重建按当前执行单，不把本稿的目标字段当已实现。错模式用kNotReady(19)，切模式由原SDK/遥操作/调用方显式发起，宿主不自动代选。

> 文档整理说明（2026-11-05）：本文定义目标语义，不是全量开工清单。实际状态查[状态表](../plans/robot_control_execution_status.yaml)，本批步骤查[双终端执行单](../plans/d3_two_terminal_parallel_plan.md)。

日期：2026-11-04。修订级别：**D0-R2 收口勘误版**（含 [d0_r2 验收单](../history/plans/d0_r2_acceptance_and_d1_scope_2026-11-04.md) §2 勘误）。修订：D0-R1（R01/R02/R03/R04/R08 及第 3 节细项关闭；对照见 [d0_r1_revision_notes](../history/reviews/d0_r1_revision_notes.md)）。状态：**当前内部ROS语义规范；按本批子集实施，包归属统一为unistackbot_interface**。

外部 19 份 mos_sdk_msgs 保持原样（[基线](mos_sdk_external_baseline_c54fc11.md) §5）。本稿全部 IDL 块为**合法语法草案**（逐字段一行，无省略、无未定义类型；YAML/IDL 可解析性同 D0-4 纪律）。

## 1. 包归属与命名（不变）

内部IDL统一归现有`unistackbot_interface`包，不新建同职责包。原`mos_sdk_msgs`对外身份独立保留；非ROS算法契约留`unistackbot_algorithm/control`。已起草的旧新包定义由A迁入，本次只改归属，不重做字段语义或复制两份。`control_ns`默认空；通用部位名torso；本批实例arms_host/torso_host，其他实例由装配决定；CM私有默认`/controller_manager`。

## 2. 公共身份（每请求一份权威 identity，R 细则修订）

```
# ControlIdentity.msg —— 每条请求消息内**只出现一次** (嵌于 Command/Goal);
# 应答携带同 request_id + 后端回显字段; 非请求消息 (state/events) 的该字段为全零
uint16 schema_major
uint16 schema_minor
uint8[16] backend_epoch
uint8[16] session_id
uint8[16] request_id
uint64 source_sequence
uint64 mode_epoch
string config_digest            # 64 字符小写 hex (SHA-256; 与 C++ Digest 唯一转换点=宿主)
int64 generated_ns
string clock_domain             # 非请求消息留空
uint64 valid_for_ns
```

## 3. 接口清单与 QoS

| 接口 | 机制 | QoS | 备注 |
|---|---|---|---|
| ~/capabilities | Service | default | 只读 |
| ~/open_session | Service | default | |
| ~/claim_control | Service | default | **忙则拒**（§8） |
| ~/renew_session | Service | default | 只续会话 |
| ~/close_session | Service | default | 触发权限撤销+停止事务 |
| ~/recover | Service | default | **停止锁存/Fault 唯一恢复事务入口**（R08） |
| ~/command | Topic | reliable+KeepLast(1) | 点流 |
| ~/submit_command | Service | default | bool 入口/模式/Stop/Resume/Cancel |
| ~/command_receipt | Service | default | 终态查询（含完整原 PlanStatus） |
| ~/execute_plan | Action | goal/result reliable; feedback best_effort | |
| ~/state | Topic | reliable+KeepLast(1), 20–50Hz | RT 快照发布 |
| ~/events | Topic | reliable+KeepLast(20) + `event_sequence` | **通告非账本**（§7） |
| ~/set_safety_policy ~/get_safety_policy | Service | default | 三阶段提交（§9） |

Stop 路径（R05 修订）：Service 回调内置**宿主原子屏障**（不经 submit 处理器排队）；插件侧制动仍经唯一 submit(kStop)。与 Topic 目标同处理器的排序仅指**受理记录顺序**，门控不依赖该顺序。

## 4. IDL 草案（合法语法）

### 4.1 会话与恢复

```
# Capabilities.srv
uint16 schema_major
uint16 schema_minor
uint8[16] backend_epoch
---
bool ok
string reason
string profile
uint64 policy_revision
string config_digest
string[] command_types
string[] interfaces
string[] end_effector_frames
string[] observation_bindings
string[] atomic_groups
bool frozen_non_commanded_joints
float64 min_dt_s
float64 max_dt_s
uint32 max_plan_horizon_steps
```

```
# OpenSession.srv
string client_instance
string role
---
bool ok
string reason
uint16 schema_major
uint16 schema_minor
uint8[16] backend_epoch
uint8[16] session_id
string granted_scope
uint64 policy_revision
string config_digest
```

```
# ClaimControl.srv
uint8[16] session_id
string[] resources
---
bool granted
string reason
uint64 mode_epoch
string current_holder      # 忙时回显现持有者 (首版忙则拒, 无隐式交接)
```

```
# RenewSession.srv
uint8[16] session_id
uint64 lease_ms
---
bool ok
string reason
uint64 policy_revision
int64 lease_expires_ns     # 截止 = 后端单调钟 + epoch 标识, 供客户端对账
uint8[16] backend_epoch
```

```
# CloseSession.srv
uint8[16] session_id
---
bool accepted
string reason
uint8 stop_phase           # §10 统一枚举 0..4 (NotStarted/Gating/ModuleBraking/ReferenceStopped/Settled);
                              #   失败态由 stop_phase_state 表达, 不复用 4
uint64 mode_epoch
```

```
# Recover.srv —— 唯一恢复事务 (claim/renew/fault 类调用均不触碰停止锁存)
uint8[16] session_id
uint8[16] request_id
string intent              # "recover_from_stop" | "recover_from_fault"
---
bool accepted
string reason
uint64 mode_epoch          # 成功后新代次; 旧请求/目标全作废
uint8 checklist_mask       # 已满足的恢复前置位 (有效反馈/模式确认/重新锚定)
```

### 4.2 命令与受理

```
# Command.msg —— 唯一 identity 在此; SubmitCommand 请求只含本消息+服务自身字段
ControlIdentity identity
uint8 cmd_type                # 0..11 与契约 CommandType 对位 (含 3 计划类 + 11 Cancel)
string[] joint_targets
float64[] values
unistackbot_interface/EndEffectorTarget[] ee_targets
unistackbot_interface/EndEffectorOffset[] ee_offsets
bool tcp_frame
float64[3] linear             # LinearServo: values[0]=绝对高度承接 setBody; linear 备用
float64[6] twist
float64 speed_rate
uint8 mode
float64 plan_duration_s
uint8[16] cancel_target       # cmd_type=11 时被取消计划的 request_id
```

```
# EndEffectorTarget.msg
string frame
string reference_frame
float64[3] position
float64[4] quaternion

# EndEffectorOffset.msg   (S5)
string frame                 # 命名末端 (与绑定表对位)
float64[3] xyz
float64[3] rpy
```

```
# SubmitCommand.srv
unistackbot_interface/Command command
---
uint8 admission               # 0 Queued / 1 Accepted / 2 Rejected
uint8 reason_code             # §6 域B (11..20); Queued/Accepted = 0
uint64 module_sequence        # 仅计划类 Accepted 非 0 (伺服/Stop/SetMode/Cancel 恒 0)
bool clears_receipt
uint64 mode_epoch             # Stop/Resume 返回新代次
bool control_mode_valid       # 实际模式快照有效；kSetMode在真实采样后应答
uint8 control_mode            # 不回填请求mode、不以运行态或epoch替代
string detail
```

```
# PlanFinalState.msg —— 原 PlanStatus.msg 全字段承接 (R04: 可恢复同一 future 结果)
uint64 sequence
uint8 error_code              # 原值 0..5
uint8 plan_cmd_reject_code    # 原值 0..3
bool finished
bool reference_finished
bool target_reached
bool feedback_valid
float64 feedback_age_s
float64 joint_error_rad
float64 position_error_m
float64 rotation_error_rad
```

```
# CommandReceipt.srv —— 终态查询; 不重新执行
uint8[16] backend_epoch
uint8[16] request_id
---
uint8 state                   # 0 Pending / 1 Queued / 2 Accepted-Active / 3 Rejected
                              # 4 Completed / 5 Expired / 6 UnknownEpoch
uint8 admission_reason        # 拒绝时=域B
unistackbot_interface/PlanFinalState final_state   # state=4 时完整 (恢复 future 的唯一权威)
string detail
duration completed_age
```

### 4.3 规划 Action

```
# ExecutePlan.action  (S5: 去固定左右——与 Command 同构)
ControlIdentity identity
uint8 plan_kind                # 0 JointPlan / 1 CartesianPlan / 2 CartesianPlanOffset
string[] joint_targets
float64[] target_positions
unistackbot_interface/EndEffectorTarget[] ee_targets    # 命名末端 (任意数量≤4)
unistackbot_interface/EndEffectorOffset[] ee_offsets   # Offset 类: 命名末端偏移
bool tcp_frame                 # 偏移参考系语义 (原 SDK 同名; 转换唯一时点=适配器)
float64 speed_rate
---
# Result
bool success
string message
unistackbot_interface/PlanFinalState status
---
# Feedback
uint8[16] request_id           # 完整身份 (request_short 类缩写不做关联依据)
uint64 sequence
uint8 phase                    # 停止/执行阶段 (§10)
float64 progress
float64 feedback_age_s
float64 joint_error_rad
float64 position_error_m
float64 rotation_error_rad
```

Cancel 闭合（R01/R 细则）：原生 CancelGoal(goal_uuid) → 宿主换 `Command{cmd_type=11, cancel_target=对应 request_id}` 经唯一 submit → 适配器调原模块取消；结果按 §5 终态机（Stopped 或 Superseded 视模块语义）。

### 4.4 状态与事件

```
# ControlState.msg
uint16 schema_major
uint16 schema_minor
uint8[16] backend_epoch
uint8 controller_state         # 0 Ready..4 Fault (与 AlgorithmState 对位)
bool control_mode_valid
uint8 control_mode             # 手臂命令族模式约定见算法契约§0.2
bool configured_ok
bool anchored
uint64 mode_epoch
uint64 policy_revision
string config_digest
uint64 reference_sequence
uint64 observation_snapshot_id
uint8 stop_phase
uint8 stop_phase_state         # 0 NotStarted/1 Active/2 Complete/3 Timeout/4 Failed
string[] observation_names
bool[] observation_valid
uint64[] observation_stamps_ns
float64[] joint_positions      # 观测绑定序; 与 valid 数组对位
float64[] joint_velocities
float64[] joint_efforts
uint8 module_telemetry_mask    # 适配器能力位 (produces_reference_sequence=false 时对应位恒 0)
```

```
# ControlEvent.msg —— 通告非账本; 恢复权威=state+receipt (§7)
uint64 event_sequence          # 每实例单调; 消费方可检缺口
uint8[16] backend_epoch
uint8 event_code               # E_* (§6)
uint8 severity
uint64 subject_seq
string detail
```

## 5. 回执映射与 future 完成（R04 定稿）

映射建立时点：`request_id` 先入账本（Pending）→ 插件 submit 返回 **Accepted** 且为计划类 → 建 `(goal_uuid ↔ module_sequence ↔ 原 uint64 sequence)`；其余不建。

**终态先入账本、后通知**（事件丢失不悬挂 future）。**投影规则（裁决A 修订）**：权威终态 = 账本内 PlanFinalState；C++ future（原 core::PlanStatus 四字段，**实际字段名为 `sequence/finished/reference_finished/error`**——`error` 即 PlanError 枚举，内部 `error_code` 需显式映射（PlanFinalState.error_code ↔ core error），D4 SDK 层做该换名转换）、Python PlanReceipt（其原生导出字段）、Action Result（PlanFinalState 全字段+message）**各自投影共享权威结果**——删除旧稿"三者逐字段同值"承诺；三方不一致处即各自类型的字段边界，以账本为核对源。

| 场景 | bool/receipt | future/Action 终值 | Receipt 查询 |
|---|---|---|---|
| 受理执行完成 | receipt 有效 | PlanFinalState(error_code=终态, finished=true...) | Completed+完整终态 |
| 提交拒绝 | 清空 receipt（原语义） | 立即拒绝（非 Superseded） | Rejected+域B |
| 已受理被替代 | 新 receipt 顶替 | PlanError=kSuperseded | Completed+终态 |
| 取消成功 | 原语义 | PlanError=kStopped | Completed+终态 |
| 后端重启（epoch 变） | 失效 | **PlanError=kShutdown** + detail="backend restarted" | UnknownEpoch |
| 结果缓存过期（后端同代次、已确认无法恢复） | **已交出的 receipt/future 保持可读**（重启/过期不得清空其副本代替完成）；原 C++ future 完成值 = `core::PlanError::kController`(2) + 原 sequence + finished=true + reference_finished=false（不伪造成功/实测到位）；诊断原因进 receipt.detail/Action.message/诊断面，**不新增原 C++ PlanStatus 字段**（裁决A 定稿） | Expired + detail |

**防重与淘汰协议（裁决B + S3 定稿——淘汰不得打开重复执行）**：

| 机制 | 规则 |
|---|---|
| 分层 | ①**防重墓碑表**保存request_id、原内容摘要、会话/流/序号及受理/终态种类（无完整结果）；会话期不淘汰。同ID异内容仍拒ID_CONFLICT；容量满拒新普通受理（21），保护门控不受普通容量耗尽阻塞；②完整结果缓存独立LRU+时间窗（10min待核），淘汰不删除墓碑 |
| 流水高水位 | 先核对同ID记录/内容；每会话/明确流作用域维护source_sequence。未知ID只有seq>hwm才可进入首次受理，seq<=hwm均拒绝，不遗漏相等分支；hwm只前进。墓碑和容量预留在执行副作用之前完成 |
| 淘汰后判定 | 墓碑在 → 按终态应答（含 Expired）；墓碑+缓存均不在 + hwm 之下 → StaleEpoch；+ hwm 之上 → 首次。UUID 无年龄，判定**只依赖 hwm/墓碑**，不猜测 |
| 关闭语义 | CloseSession 受理 ≠ 资源已安全交接：其停止事务（P1–P4）完成前，同资源新 Claim 一律拒绝（占用保护），不绕过 |

## 6. 错误映射（域B，重编号去冲突）

| 码 | 名称 | 原对位 |
|---|---|---|
| 0 | REASON_NONE | 受理 |
| 11 | REJECT_WORKSPACE | REJECT_CARTESIAN_WORKSPACE=1 |
| 12 | REJECT_JOINT_LIMIT | REJECT_JOINT_LIMIT=2 |
| 13 | REJECT_SOFT_STOP | REJECT_SOFT_STOP=3 |
| 14 | REJECT_NOT_AUTHORIZED | 内部（权限/会话） |
| 15 | REJECT_ID_CONFLICT | 内部（幂等） |
| 16 | REJECT_STALE_EPOCH | 内部（代次） |
| 17 | REJECT_UNSUPPORTED_CMD | 内部（能力） |
| 18 | REJECT_INPUT_INVALID | 内部（载荷/越界/valid_for=0） |
| 19 | REJECT_NOT_READY | 内部（未锚定/未配置/目标模式不匹配；detail列当前及期望模式；保护命令不因运动模式拒绝） |
| 20 | REJECT_EXPIRED | 内部（账本窗口外） |
| 21 | REJECT_CAPACITY | 内部（墓碑容量满——拒绝新受理，不静默淘汰） |

E_ 事件词汇：`E_REJECTED=1, E_ADMITTED=2, E_PHASE=3, E_ANCHORED=4, E_STOPPED=5, E_SUPERSEDED=6, E_SHUTDOWN=7, E_FAULT=8, E_OBSERVATION_STALE=9, E_POLICY_CHANGED=10, E_EVENT_OVERFLOW=11`（events 满时通告一次）。**E_STOPPED 仅在约定停止阶段完成（P3，含模块 brake_complete）时发出**（R06）。

## 7. 事件通道语义（R 细则）

KeepLast(20) 是有损窗口，**不承担跨断线事件账本**；消费方以 `event_sequence` 检缺口，恢复权威 = ~/state 快照 + ~/command_receipt 查询。断线重连后先查 state/receipt，不依赖事件重放。

## 8. 认领与会话（R08 修订）

- **首版忙则拒**：资源已有持有者 → Claim 拒 + 回显 current_holder；显式交接 = 旧会话 Close（走停止事务）→ 新 Claim。无隐式夺权。
- Close/租约到期：撤销该会话权限 → 其活动任务按停止事务终结（PlanError=kStopped）→ 保护输出按 idle_policy。租约到期不等于停止锁存解除（恢复仍走 ~/recover）。
- **禁止**仅凭 claim/renew/fault_clear 解除停止锁存（恢复唯一入口 = ~/recover，含前置清单校验）。

## 9. 安全策略服务（R08 补齐）

```
# PolicyLut.msg —— 原 mos_sdk_msgs/MotorInhibitPolicy.msg 同字段承接 (内部包; 外部身份不动)
uint16 schema_version           # 原 LUT schema v1
uint64 revision
uint32 joint_count
uint32 error_code_count
string[] joint_names
uint32[] action                 # 展平 LUT[joint*error_code_count + bit]; 0xff 离线哨兵原义
```

```
# SetSafetyPolicy.srv
unistackbot_interface/PolicyLut policy
uint64 expected_revision        # 乐观锁: 与 effective 不符拒绝 (REJECT_ID_CONFLICT);
                                 # 0=首装。**无"强制"通道**——修订不绕过 revision 单调/同版校验
---
bool accepted
string reason
uint64 committed_revision
uint64 effective_revision
uint8 phase                     # 0 Validated / 1 Persisted / 2 Effective
```

```
# GetSafetyPolicy.srv
---
unistackbot_interface/PolicyLut policy    # 当前生效版本 (查询=确认丢失的权威)
uint64 effective_revision
string config_digest
uint32 active_inhibit_mask_domains           # 当前被抑制关节域位图 (27 位内)
```

三阶段：Validated（结构/域校验）→ Persisted（原持久化路径）→ Effective（控制侧快照切换，state 回显 effective_revision）。确认丢失 → GetSafetyPolicy 查真实生效序号（不假设回滚）；补偿恢复同样走三阶段。原 Set/Get 服务语义由薄 SDK 原样承接，本接口为其后端。

## 10. 阶段编码统一

stop_phase：`0 NotStarted, 1 Gating, 2 ModuleBraking, 3 ReferenceStopped, 4 Settled`；每阶段附 `state: NotStarted/Active/Complete/Timeout/Failed`（P1–P4 定义与判据住 [生命周期文档](lifecycle_and_safety_contract_v1.md) §5，两文档同一枚举）。

## 11. 边界补充（二审 §3）

- 保护命令（Stop/查询/Close）任何状态**可登记**，不等于必然成功：仍过身份/资源作用域/后端代次校验（未知计划取消=REJECT_INPUT_INVALID、越权=NOT_AUTHORIZED、旧代次=STALE_EPOCH）。
- **Resume 不是停止解除入口**：kResume 命令仅用于模块内部暂停/恢复语义；停止锁存/Fault 的解除唯一入口 = ~/recover。

## 12. 执行器/QoS 纪律（不变+补）

回调不进 RT；state 预分配+RealtimePublisher；Service 不阻塞等 RT/插件（有界，超时 Queued）；DDS 受理延迟/500Hz 压力/停止门控时延 = D5 实测（UDP RTT 不作证据）；`enableRosPublisher(false)` 不关内部通信。

## 13. 待定项

状态遥测模块字段终表（D3 适配器出口）；租约时长/账本窗口数值（D4/D5）；Expired→kControl 的映射决策（本文 §5，待审核确认或改选）。
