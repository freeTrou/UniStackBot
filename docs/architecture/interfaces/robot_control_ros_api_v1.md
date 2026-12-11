# robot_control 内部 ROS API v2：业务目标与真实状态

更新：2026-11-06。内部未发布接口按本目标一次落位；外部mos_sdk_msgs、SDK和三个原Action不改。[总计划](../history/2026-11-06_rc00r_migration_plans/robot_control_execution_plan_v1.1.md)规定实施顺序，[算法契约](control_algorithm_contract_v1.md)规定ABI=2；旧D0草案已归档，不据此同时实现另一套管理面。

## 1. 归属与唯一入口

全部内部IDL住现有robot_control_interface。一个CM管理AlgorithmHost实例；默认control_ns为空，CM=/controller_manager，首版实例arms_host/torso_host。命名由部署配置，SDK内部翻译，原/sdk名字冻结。

每种运动/计划只有一个submit处理器。Topic与Service是不同传输入口，提交到同一实例/队列；外部三个Action由原MosRosInterface映射同一任务。内部不再另建ExecutePlan Action或一套open_session/claim_control/lease管理服务；CM管理资源，客户端身份只用于请求关联、防重及停止授权，不再重复认领硬件。

## 2. 生产接口清单

| 端点（每实例私有） | 机制 | 语义 |
|---|---|---|
| ~/command | Command Topic，reliable KeepLast(1) | 最新点流目标；不以“消息到达”宣称受理 |
| ~/submit_command | SubmitCommand Service | 显式模式、需bool回执目标、计划、停止与取消；返回真实受理 |
| ~/command_receipt | CommandReceipt Service | 按request_id恢复受理/结果；只查询、不再执行 |
| ~/recover | Recover Service | 具备条件后复位/重锚/清停止屏障的唯一入口 |
| ~/state | ControlState Topic，reliable KeepLast(1) | 真实执行/能力与资源快照，默认20Hz可配，不是控制时钟 |
| ~/set_safety_policy、~/get_safety_policy | Service，控制侧策略出口 | 复用原LUT格式转换、持久化及effective revision；不由每个算法各起一份 |

M1使用前五种和已有必要保护策略；M3/M4补齐全部原LUT/持久化边界。错误/保护事件可以复用日志或既有通知，但查询权威在state/receipt，不能只依赖有损事件。

原ROS命令QoS按外部基线保留；内部Topic回调异步，C++ bool路径内部等待实际受理；不得在同一被阻塞executor里等待响应/停止。取消请求校验目标身份，不以无条件停新计划来冒充取消旧计划成功。

## 3. 身份、时间与受理

复用ControlIdentity/Command。每请求一份request_id和source_sequence、backend_epoch、配置digest/代次、generated_ns/clock_domain/valid_for_ns；所有重试沿用原ID。session字段若保留是客户端标识，不再引入第二资源管理服务。

- 接受前完整校验计数/长度/有限性/资源/模式/时效；超容不截断。没有运行时中间“补模式”或目标重放。
- Accepted表示原模块实际受理，之后才建立request_id↔module_sequence；仅计划sequence非零。Queued/Pending不伪装true。
- 模式应答由同一worker完成setControlMode后采真实快照，随后兑现受理信箱。get紧接set可读该真实值，后续状态继续更新，不能只复制请求值。
- timeout不是算法Rejected；按同ID查询原结果，不能以新ID再次提交。SDK无法确认时报告通信失败/不确定并进入约定停控处理，不谎称目标从未执行。完整网络故障兼容在M4验证。
- 本机控制请求TTL/输出源时间使用一致的steady时钟域；ROS header时间用于发布/TF，不能直接与steady_ns相减。跨机时钟不在首版隐式支持范围，必须显式转换/校验。
- backend重启后旧代次请求不执行；本地旧future按原Shutdown语义收尾。活动任务不被结果缓存淘汰；防重记录和结果缓存分开，满则拒新，不能因淘汰而重执行旧请求。

## 4. SubmitCommand 和模式响应

现有请求仍只有一份Command；现有admission/reason/module_sequence/clears_receipt/mode_epoch/detail保留。响应一次追加以下真实字段（由A统一IDL/生成/重编）：

```text
bool control_mode_valid
uint8 control_mode
```

Accepted/Rejected均尽量返回可确认的真实模式，未取得就valid=false。模式数值为手臂族0..4，非该族不得伪造Idle。错模式19、格式18、未支持17、软停13，与C++逐值一致。外部原Mode/拒绝枚举不扩值，细因走已有message/detail/诊断。

## 5. ControlState 最小完整载荷

保留已有controller_state/configured_ok/anchored/epoch/digest/stop_phase/protection等字段。按ABI=2快照转发真实模式/原软停/碰撞事实，字段与CycleOutput同名：control_mode_valid/control_mode、soft_stop_state_valid/soft_stop_state、collision_status_valid/collision_detected/collision_part。

| 数据 | 同版字段/对齐规则 |
|---|---|
| 实测关节 | 新增joint_names；既有joint_positions/velocities/efforts统一按这个唯一名字序，不再按重复的binding行塞入 |
| 实测健康 | feedback_valid、feedback_stamps_ns、feedback_supported_masks均与joint_names同长；mask bit0/1/2为pos/vel/eff；不支持和失鲜分开 |
| 原绑定诊断 | observation_names/valid/stamps_ns保留为binding行视图；补observation_kinds明确行含义，不冒充joint数组索引 |
| 指令参考 | reference_names/positions/velocities/efforts与reference_supported_masks按命名资源同长；源reference_sequence/reference_generated_ns来自真实生产点 |
| 资源/能力发现 | command_resource_names、command_channel_masks、supported_command_types及end_frames从本次装配/实际插件能力产生，供SDK确认所选能力；不手写第二份目录 |

q/dq/gravity经现有refs的0/1/2通道构造参考状态；只有配置command mask的通道写硬件，其他已声明通道只作参考。ddq留内核，不扩SDK公共字段。状态与受理响应只转发事实，不能把reference_sequence设0、valid全true或时间设0冒充已实现。

硬件电机错误/温度/状态/enable和总线通信计数由RobotSystem/硬件诊断出口按名发布到SDK/控制侧策略，支持位及源时间明确；不通过算法伪造。M1选中资源所需健康/故障/前馈接通，其余原遥测完整映射在M3/M4逐项交付。

## 6. 原公共面投影

- C++ PlanReceipt/shared_future：只兑现模块不可变参考结果；SDK缓存副本可继续读。参考完成不表示实测到达。
- 原三个Action：保持其Goal检查/模块拒绝/Feedback/取消/Result规则，投影同一模块sequence，不二次规划。通知丢失以receipt查询恢复。
- 真实PlanStatus与到达观测：由同一控制侧任务记录关联，PlanFeedback计算移为控制侧观察助手；SDK只映射state结果，不另裁决执行。
- 原RobotState/ROSViz：reference与real分别赋值，保持TCP/法兰及相对变换次序；原zero_plan_guard等无状态入口校验读取后端实测/已受理目标，不另建SDK执行状态。动态joint_names按本次所选关节，不补不存在的反馈；固定14维命令/27位LUT不裁短。
- SDK disconnect/析构的原停控含义通过后端请求承接；单纯关闭MosRosInterface观察者不暗中取消运动。connect确认后端部署状态，不再持硬件。

## 7. 恢复与策略

Recover检查观测/故障/设备就绪和当前停止代次，再复位原模块、重锚、CAS清锁存；普通Resume不直接解锁。SetSafetyPolicy使用expected_revision、验证/持久化/生效三步，确认丢失查实际effective revision；不存在强制绕过通道。

策略格式与外部原MOS归一化位和27位域扩展逐项映射，不拿raw error直接索引、不按15轴截断原LUT。已选节点失联仍归在线/新鲜度保护。

## 8. 实施与验证

A负责IDL/契约/宿主，B消费同版产物。接口目标这轮只写文档，实际IDL仍待RC-02修改。M1验证同步模式/坏输入拒绝/结果查询、超时不重复执行、状态源有效性、原C++/Python/ROS臂腰调用和原遥操作；完整缓存/断网/并发/ABI矩阵按总计划M4，不额外建设通用会话管理平台。
