# arm_controller 改动审核

日期：2026-11-05。审阅者独立读取源码、隔离构建并执行测试；未修改实现、未连接硬件。本文是M1内的组件审核，不新增阶段或逐项审批关卡。

## 结论

原库复用和适配归仓方向成立；模型缩减、最小公开出口和安装前缀改造可继续保留。原算法数学求解/规划实现没有被另一份实现替换。

**当前适配不能判为全部正确，有5项P1问题。** 其中未提交诊断代码已实证导致“拒绝但执行”；另外4项在已提交1acfaa8中同样存在。应由A随当前M1集中修复和补相关断言，不回滚架构、不重开D1/D2/MAINT-1原有全矩阵。

## 1. 审核输入与验证范围

- 稳定基点：zcl/plan-status-feedback@a246228。
- 交付HEAD：unistackbot@1acfaa8bda42ca15ce9c0189d4a9576985b54984。
- 审核时工作树：适配头有未提交TEMP DEBUG改动；.build未跟踪。其余原仓实现没有未提交差异。
- 工作树适配头SHA-256：156f09fd3d0c53c34a61d1ed648208461ad75017c95b3bd5b31a0889d03a6eac。复验结束再次比对相同；后续GLM改动不自动属于本次审核覆盖。
- 隔离目录：`/tmp/arm_controller_review_cdprh3fx`。保存source快照、contract头、inventory.json、构建/安装产物及探针日志，不与两个GLM共用build/install。
- 探针分别编译工作树头和git show取得的干净1acfaa8头，链接同一隔离重建原库，区分已提交缺陷与临时调试缺陷。

审核者实跑结果：

| 验证 | 结果 | 证据 |
|---|---|---|
| 干净隔离配置/构建，含可选适配 | 通过 | configure.log、build.log |
| 原库CTest | **9/9通过**，39.52s | build/Testing/Temporary/LastTest.log |
| 现有适配离线测试 | 全部既有断言通过，exit=0 | adapter.log |
| 隔离安装及pc前缀 | 通过，prefix为本次隔离install | install.log及install/lib/pkgconfig/arm_controller.pc |
| 实际测试环境ldd | 原库解析到隔离build，无缺库 | runtime_ldd.log |
| 新增边界探针 | 检出下述问题 | probe-results.json、extra-probe-results.json及逐例.log |

原库CTest不包含适配二进制；本次已额外执行适配测试。既有测试全绿只覆盖既有用例，不能据此推断下述输入、替代和事务边界正确。探针exit=0表示程序完成观察，不代表观察行为符合规范；越界例由UBSan以exit=1中止。

## 2. P1：临时诊断重复提交，出现拒绝但执行

位置：[适配头规划拒绝分支](../../../../mos_sources/arm_controller/adapters/robot_control/arm_controller_adapter.hpp:330)。**只存在于审核时未提交工作树，不在1acfaa8。**

失败分支的fprintf参数再次调用toMosOrderNamed和setPlanningJoint，日志不再是只读操作。以14项目标中把right_wrist_pitch_joint名字改成bad_joint为例：第一次映射失败后q已部分填充；诊断调用再次提交该向量，原库实际受理，但适配仍返回Rejected，且不登记计划/不推进epoch。

实际对照：

```text
干净HEAD：Rejected，module_sequence=0，epoch=0，参考保持 -0.10000000
当前工作树：Rejected，module_sequence=0，epoch=0，参考变为 -0.14994797
诊断输出：named=0，pj=1（原库第二次提交返回true）
```

后果：上层以为失败，实际产生了未跟踪的运动参考，破坏受理、权限、回执和停止代次的一致性。

处理：移除带副作用诊断；日志只读取已缓存的结果。补“含坏关节名的请求被拒后，没有新计划、没有目标改变”的断言。不要通过保留第二次提交、只修改返回值来掩盖问题。

## 3. P1：输入数量/观测长度没有形成完整边界

位置：[关节伺服入口](../../../../mos_sources/arm_controller/adapters/robot_control/arm_controller_adapter.hpp:297)、[按名转换循环](../../../../mos_sources/arm_controller/adapters/robot_control/arm_controller_adapter.hpp:660)、[观测查找](../../../../mos_sources/arm_controller/adapters/robot_control/arm_controller_adapter.hpp:636)。**干净1acfaa8可复现。**

- kJointServo没有要求joint_target_count与value_count都等于14；toMosOrderNamed按声明数量遍历，找到后直接读values[pos]。
- 固定数组的长度上界未先校验；configure的observation_binding_count还会被min式循环静默截断。
- findField不核对view.field_count，能把有效范围外、仍保留旧valid标志的数据用于锚定。

实际探针：

| 输入 | 实际行为 | 应有行为 |
|---|---|---|
| 14个名字，value_count=0 | Accepted、epoch=1 | 拒绝不完整载荷 |
| 14个已知名字＋1个未知资源 | Accepted，未知项被忽略 | 拒绝未知/额外资源 |
| joint_target_count=10000且缺必需轴 | UBSan：index 33 out of bounds for char[32][48]，exit=1 | 访问前拒绝 |
| observation_binding_count=129，容量128 | configure返回Ok，静默截断 | 明确拒绝超容 |
| field_count=0但固定缓冲保留旧有效值 | activate返回Ok | 拒绝缺失观测 |
| dt_s=NaN | configure返回Ok | 拒绝非有限节拍，避免继续计算TTL等时间字段 |

处理：入口先完整校验所有count和固定数组容量，再索引；本实现关节伺服目标严格14项、数量一致、名字唯一且逐名匹配，不静默忽略或截断。观测查找必须限定在field_count范围内，必需绑定缺失明确失败。普通格式错误先拒绝，不先调用模式/目标修改方法。

## 4. P1：每次提交都切模式，破坏拒绝和计划替代语义

位置：[伺服/规划提交](../../../../mos_sources/arm_controller/adapters/robot_control/arm_controller_adapter.hpp:297)，原库行为见[setControlMode](../../../../mos_sources/arm_controller/src/arm_controller.cpp:747)。**干净1acfaa8可复现。**

问题有两个实际表现：

1. 同为JointServo也调用setControlMode，它会把原OTG目标改成当前参考保持。之后才发现新命令名字/数量错误并拒绝，旧合法目标却已被覆盖。
2. 原库setControlMode会拒绝在规划尚未结束时切模式；适配在同模式新计划前仍调用它，因此无法保留原库“新计划替代旧计划、旧receipt得到kSuperseded”的能力。

实际对照：

```text
合法伺服目标 -0.15，无额外请求：参考最终 -0.15000000
同一合法目标后提交缺名字请求，被拒：参考停在 -0.10000300，epoch仍1

计划替代：第一次Accepted/sequence=1；立即提交第二个合法同模式计划
结果：第二次Rejected/InputInvalid，module_sequence=0
```

原库自己的test_plan_status.cpp第40～46行直接验证连续计划受理和kSuperseded，本次该原库测试通过；差异来自新增适配，而不是算法缺少替代能力。

处理：先做无副作用格式/能力检查；同模式不要重复切换；同模式规划直接复用原提交接口的替代语义。跨模式切换与受理协调不能让被拒目标改变旧执行。需要原仓最小验证出口时沿现有维护边界补，不另写规划器或靠软停重启替代Superseded语义。

## 5. P1：已停后再次受理Stop，缺少新事务确认

位置：[停止受理](../../../../mos_sources/arm_controller/adapters/robot_control/arm_controller_adapter.hpp:366)、[Stopped边沿回执](../../../../mos_sources/arm_controller/adapters/robot_control/arm_controller_adapter.hpp:492)。**干净1acfaa8可复现。**

Stop在原库已Stopped时仍返回true，适配相应Accepted并推进代次；但brake_complete只在prev_soft不为Stopped的边沿产生。真实再次提交Stop不会带来状态边沿，新的事务永远没有确认。

```text
第一次Stop：Accepted，tx=777，brake_complete+echo777收到
已Holding时再次submit(Stop)：Accepted，tx=888
后续30拍：没有brake_complete+echo888
```

现有测试仅验证“没有新submit、只把输入事务号改成888时不能冒充回执”，该断言正确但不覆盖真实重复提交。

处理：按“实际受理的停止请求＋对应事务”维护确认状态；已停时受理新请求应明确确认该请求所要求的参考制动已完成，不依赖再次发生状态边沿。保留未受理新请求时禁止把旧结果盖新号的防线；不能把这个确认当成物理实测停稳。

## 6. P1：参考结果交付后丢失仍可取消的计划身份

位置：[CancelPlan查找](../../../../mos_sources/arm_controller/adapters/robot_control/arm_controller_adapter.hpp:380)、[终态交付后删除记录](../../../../mos_sources/arm_controller/adapters/robot_control/arm_controller_adapter.hpp:453)。**干净1acfaa8可复现。**

plans_同时被当作“待交付future列表”和“取消目标到原模块sequence的唯一映射”。step一旦交付reference_finished结果就erase；随后即使原库仍保有该计划的命令拥有权，也无法按原request_id取消，返回IdConflict。

```text
适配：计划Accepted，reference_finished结果已交付；取消同一request_id
结果：Rejected/IdConflict(15)

同一重建原库：计划Accepted，reference_finished=true；
commandSoftStop(kRequest, receipt.sequence) 返回true
```

这是实际兼容面：原SDK公开MosController::cancelPlan(uint64_t)，原ROS取消结果处理还考虑参考刚完成的竞态，不能把参考结束当作已经实测到位、或当作当前计划身份自动失效。

处理：待交付结果与当前命令拥有者的request_id/sequence映射分离。只要原模块仍允许对当前sequence停止，就保留必要映射；替代/模式变化后旧请求仍通过原序号校验拒绝，不能为修复而允许陈旧计划停止新计划，也不需要无限保存全部历史future。

## 7. 保留项及验证边界

- 同版生产序号出口、按名资源映射方向、双臂14轴能力限制、独立腰观测、安装前缀及原算法复用继续保留。
- 头内实现/弱符号与真正独立DSO导出差异已在MAINT-1记账，不在本次重新要求结构返工。
- deactivate的phase_deadline仅覆盖制动等待，之后impl_.reset触发的原库join仍非有界退出证据。宿主必须按既定非RT协调/所有权保留规则使用；完整退出/卸载压力是原有承接项，本次不因普通停用测试通过就宣称全部边界已验证。
- 未做真实硬件、全机URDF新一轮等价性、完整ABI/卸载压力或所有故障组合验证；本次9项回归不是这些能力的证据。
- 宿主还须落实观测依赖和恢复、计划停用终结等整链约束；本次不把宿主在建实现当作已验收，也不把其所有问题扩成原仓新任务。

## 8. 给M1执行方的处理范围

A先修临时诊断和输入边界，再修模式/替代、重复停止事务及当前计划身份保留，补入现有适配离线测试入口。B继续配置/腰插件/SDK，不因本审阅停下无依赖工作。A修完运行相关断言及受影响原库回归，再继续M1整链，不需要五项分别回来审批；最终在M1_report.md引用本报告并逐项给出关闭证据。

临时复现命令（源/契约/库均在隔离目录，无硬件）：

```bash
source /home/work/.mos-compat-deps/env.sh
export LD_LIBRARY_PATH=/tmp/arm_controller_review_cdprh3fx/build:$LD_LIBRARY_PATH
/tmp/arm_controller_review_cdprh3fx/probe-build/probe_committed repeat_stop \
  /tmp/arm_controller_review_cdprh3fx/source/config/mos_p20.urdf \
  /tmp/arm_controller_review_cdprh3fx/source/config/mos_p20.yaml
```

probe_committed还支持zero_fields、binding_overflow、servo_count、servo_extra、oob、replacement、servo_baseline、reject_changes_mode、bad_dt、cancel_after_result及vendor_cancel_after_result；probe_worktree的debug_reject_plan验证未提交诊断的拒绝但执行。源码为隔离目录probe.cpp，构建与逐例结果为同目录probe-build.log、probe-results.json、extra-probe-results.json、lifecycle-probe-results.json。临时探针是审核证据；正式回归由执行方加入原测试，不能让产品交付依赖该/tmp目录。
