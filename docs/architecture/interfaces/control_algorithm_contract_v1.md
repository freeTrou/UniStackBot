# ControlAlgorithm 契约 v2：CM 所属的单步运动内核

更新：2026-11-06。用户已确定 ros2_control 唯一管理；本文是待实施目标，不代表当前头已更新。替代旧“适配完整原库自主线程”的条款。实施顺序见[总计划](../history/2026-11-06_rc00r_migration_plans/robot_control_execution_plan_v1.1.md)，旧布局全文已[归档](../history/2026-11-05_single_manager_decision/docs/architecture/interfaces/control_algorithm_contract_v1.md)。

## 1. 边界与包

- 五方法仍是唯一计算插件入口，头在 robot_control_algorithm/control，独立零链接依赖 target 为 robot_control_algorithm::contract。FK/Pinocchio/KDL 不通过契约传递。
- CM 认领资源并委派生命周期；AlgorithmHost 持一个非RT worker，Runtime 只作其执行/快照/账本工具。插件不能另起推进/管理线程，不能创建 ROS/总线/CM 或认领 LoanedInterface。
- 原 ArmController 的规划、WBC、碰撞、重力、制动继续留原仓；改为 advanceOneCycle 外部推进。不要把四种模式的数学流程复制到宿主。
- 同一执行线程串行调用全部五方法；configure 的解析/分配在非实时阶段，update 只交换预分配快照。插件内部原目标、模式和OTG状态是必要运动状态，不是第二资源管理者。

## 2. 五方法（签名保留）

```cpp
class ControlAlgorithm {
public:
    virtual ~ControlAlgorithm() = default;
    virtual ConfigureResult configure(const AlgorithmConfig&) = 0;
    virtual ActivateResult activate(const ObservationView&) = 0;
    virtual Admission submit(const AlgorithmCommand&, const ObservationView&) = 0;
    virtual StepResult step(const CycleInput&, CycleOutput&) = 0;
    virtual DeactivateResult deactivate(const DeactivateRequest&) = 0;
};
```

| 方法 | 行为 |
|---|---|
| configure | 校验模型、绑定、周期和能力；预分配；不启动计算线程、不做设备动作 |
| activate | 必需观测全有效后初始化当前实测锚；只初始化，不 start |
| submit | 完整校验后在原锁域提交；实际模块接受才 Accepted；不推进一次算法来伪装受理 |
| step | 同步观测→推进一次→同版真实快照；停止/保持也按同入口推进 |
| deactivate | 非RT中的清理/重置；正常情况下在制动/输出处理已协调后调用；不能自行 join 原库线程，因为原库不应有线程 |

DeactivateResult若保留threads_stopped字段，仅表达插件无遗留内部线程；宿主worker真正退出仍须由非RT join确认，不能拿该字段代替。CM停用立即撤接口时，由控制侧/硬件idle策略保护；不能靠停用后私下写LoanedInterface继续制动。失败或未退出时，Runtime保有对象与代码，不在RT析构或detach。

## 3. 保留布局与本批 ABI=2 增量

保留当前 contract_version.hpp/types.hpp 的命令/观测/参考/计划结果结构与数值词汇。当前代码 ABI=1；本批一次改为2并重编所有消费者，不并行支持旧新ABI。

四域继续分立：Status 是调用状态；AdmissionReason 是受理拒绝；AlgorithmState 是运行状态；PlanError 保留原0..5。Uuid=16字节、Digest=32字节；ROS摘要用64位小写hex。数组计数超容、名字过长、非有限数、非法单位都拒绝，不截断。

以下是本批必须加入的字段，不给其他协议/ABI设计开新批次：

```cpp
// AlgorithmConfig：每项索引均对应 command_resources[i]。
std::uint8_t command_channel_masks[kMaxResources];
// AlgorithmCapabilities：该计算实现能够给出的参考通道。
std::uint8_t reference_channel_masks[kMaxResources];
// CycleOutput：从本拍 ExecutionSnapshot 取得的事实。
bool control_mode_valid;
std::uint8_t control_mode;
bool soft_stop_state_valid;
std::uint8_t soft_stop_state;
bool collision_status_valid;
bool collision_detected;
std::uint8_t collision_part;
```

command_channel_masks 是装配选择的实际硬件命令接口，reference_channel_masks 是插件能力；前者必须是后者子集。掩码bit0=position、bit1=velocity、bit2=effort、bit3=discrete_group，沿用 InterfaceReference.channel=0..3；元素维度/单位继续由绑定声明。

MOS PCL：装配为每臂轴 command mask=0x05（position+effort）、reference mask=0x07（另有dq）；dq只读参考，不写PCL tar_vel。腰位置通道 command mask=0x01。用户不填这些位数，由机型模式资产与能力校验生成。ddq保留在原内核制动中，原SDK没有对应公共字段，不扩展通用遥测载荷。

InterfaceReference 所有输出必须落在 reference mask；命令mask中的每一必需通道必须有合法输出并由同一控制器认领。未映射但被声明为reference-only的通道仅发布参考状态，不能误写position，也不能无声明地静默丢弃未知通道。

ConfigureResult能力及所有新增数组初始化完整；ABI清单按最终安装库生成，至少验证同版创建和旧版拒载。完整指纹/压力矩阵后移，不引入第二套加载器或逐版本兼容shim。

## 4. 模式和无副作用提交

手臂族原模式：0 Idle、1 JointServo、2 CartesianServo、3 JointPlan、4 CartesianPlan；这不是所有算法都必须实现的全局状态机。

- kSetMode 显式调用原 setControlMode；普通目标不隐式切模。getControlMode/同步应答都来自真实快照，不复制请求mode。
- 错模式=19 NotReady；格式错=18 InputInvalid；未支持=17；软停锁存期间运动或切模=13。明确列当前/期望模式及拒因。
- 验证顺序：计数/名字/有限性/速率→能力与实际模式→原库目标语义→提交。在拒绝前不得改变在途规划或重锚。
- 同模式新计划走原生替代，旧未完成计划结果=Superseded。原不可达笛卡尔伺服的停止旧目标行为保留，不用回滚/重放改变策略。
- 先落原库validate-before-commit，再同批删除适配ensureMode/ModeSnapshot/rollback及仅为回滚保存的目标缓存。原算法真正的在途目标仍保留。
- 显式重复设置同模式按原API处理，不伪造空成功；被拒的模式设置不推进接受代次。

## 5. 观测、模型与单步身份

ObservationBinding 和 ObservationView 继续按名字、kind、unit和source绑定。position/velocity/effort与valid、源stamp/sample身份必须来自同版硬件；缺必需观测、失鲜、单位/时钟域不兼容时不以默认值代替。

原模型的必要外部观测先于初始化；MOS腰先setWaistState，再setInitJoint。每拍和停止期间更新腰观测；恢复不重放旧目标。头未选且模型依赖头时，必须使用经确认固定模型或真实观测，不能补零。

advanceOneCycle() 固定按配置dt推进一次；没有调用就不得有后台推进。ExecutionSnapshot同版包含 ControlResultStamped、Mode、SoftStopState、CollisionStatus、PlanStatus。新参考序号/生成时间在实际生产点推进，同值新帧也可有新序；NoNewReference保持旧参考身份，不重盖时间。新模式/结果/停止确认即使无新参考仍交付状态。

output_epoch 与真实新参考所属命令代次绑定；无新生产不能给旧参考贴最新代次。used_snapshot_id对应实际本次使用的观测，不能给尚未进入原计算的反馈贴号。单线程推进后这些关联由同一次调用建立，不另建事务回滚框架。

三自由度腰用具名外部关节集，按实际revolute/prismatic单位。当前setWaistState只更新碰撞，不能证明旋转腰已影响臂FK/Jacobian/重力；维护者在同一模型中补齐基座/目标系和外部运动影响。通用框架不实现第二份运动学。

## 6. 停止与结果

- Stop门控由CM控制器/硬件侧独立屏障先行；计算制动唯一通过submit(kStop)并继续step。
- brake_complete只代表原参考制动完成，必须匹配实际受理的stop_transaction_id；改输入号而未提交不能回显确认。重复Stop正确关联当前事务。
- 当期Braking/Holding输出允许通过，旧Normal被拦；仅有心跳/停止序号不等于安全停止。物理停稳来自有效实测与设备条件。
- 恢复经控制侧Recover，检查反馈与故障、清锁存并重锚；普通kResume不能绕过宿主门控，恢复后需要新目标。
- 原native PlanReceipt/future可以保留，模块sequence只描述该模块活动计划；request_id等网络词汇在适配/宿主关联，不写入数学求解器。
- Accepted才绑定模块sequence，Rejected清空receipt，不叫Superseded。PlanResultDelivery先同步入宿主账本，再通知；不能只放最新参考快照。
- future为原不可变参考结果；实时PlanStatus可能在参考结束后继续报告跟踪/停止，target_reached由真实观测单独评估。宿主不能再规划同一目标或改写原future结果。

## 7. 新算法和新机型接入

一个实现能复用就新增模型/私有参数/绑定，差异是数学时才新增ControlAlgorithm实现。配置申报可支持的命令、参考通道、原子资源组、观测依赖与周期，宿主对照装配校验。MOS双臂目前不可拆，frozen_non_commanded_joints=false；严格单臂不支持，不以neutral锁定冒充实测冻结。

算法仓持核心和本仓适配/测试；适配主体放.cpp，头不携带一份inline实现；algorithm_solvers只放pluginlib注册薄壳与安装链接，头/库/主yaml/collision/model同源。原仓可以独立做非ROS外部循环测试，生产仍只有CM委派的同一个计算入口。

## 8. 直接验收

单步不自走/N拍推进、真实非零锚、坏计数/NaN/坏名字/同模式语义拒绝无副作用、显式模式回读、计划替代/取消/参考结果、停止/重复停止/恢复不重放、腰观测失效、通道映射与非零重力、正式加载同版/旧ABI拒载。原数学回归继续跑受影响部分，不把旧全绿数字沿用为新执行组织已通过。
