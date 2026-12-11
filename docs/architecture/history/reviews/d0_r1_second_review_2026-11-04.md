# D0-R1 v1.1二审与剩余闭环

> 历史评审/修复记录：用于追溯，不作为当前开工或审批门槛。现行规范见[接口目录](../../interfaces/README.md)，任务见[并行执行单](../../plans/d3_two_terminal_parallel_plan.md)。

日期：2026-11-04。对象：五件v1.1正文及修订记录，共1125行。结论：**多项首审问题已修正，但D0实现准入仍未通过。剩余工作是本文限定的契约闭环，不重开总体架构、不重复十项全文重写。**

控制代码、生产契约头、接口建包、分支迁移及实机测试仍不启动。可独立安排只读来源/dirty/环境盘点和F0资料，不等于冻结ABI或开始控制实现。

## 1. 本轮认可的内容与两个裁决

认可：四类状态/错误域分立、32字节Digest和64hex的明确转换、全宽sample_id、命名末端与离散元素、唯一非RT插件调用线程、旧三类loader退出生产表、最终安装库摘要时点，以及参考序号停增不作为制动完成判据。

**裁决A：结果过期映射方向采纳。** 后端仍为同一代次、已确认原结果过期且无法恢复时，原C++完成值使用`core::PlanError::kController`（2；内部名kControl须显式转换），不新增Expired公开枚举。至少保持原sequence，`finished=true`、`reference_finished=false`，不伪造成功/实测到位。诊断原因通过内部receipt.detail、Action.message及既有诊断面表达，不能给原C++ PlanStatus追加detail字段。

已交给调用方的PlanReceipt/shared_future仍保持可取最终失败值；重启/过期不能通过清空其副本来代替完成。只有原提交被拒绝时按旧API清空receipt。原C++ future只承载core::PlanStatus的四字段；ROS PlanStatus有更多实测/误差字段，Python PlanReceipt也不是一个完整PlanFinalState，删除“三者逐字段同值”的承诺，改为各自投影共享权威结果。

**裁决B：10min只能是待核保留参数，不能作为防重复执行的证明。** 租约和性能数值可在D4/D5按来源测定，但防重淘汰协议必须先在D0明确。severity=0 info/1 warn/2 error/3 safety已在契约定义，可固定为接口枚举，无需等待现场测量。

## 2. 六个剩余阻塞及关闭标准

### S1：插件到宿主的计划终态通道仍缺失

位置：[算法契约](../../interfaces/control_algorithm_contract_v1.md) §4.1/4.5/4.6、[ROS契约](../../interfaces/robot_control_ros_api_v1.md) §4.2/5。

ROS侧新增PlanFinalState和查询终态是正确的，但CycleOutput仍只有refs、运行态、brake_complete和允许丢失的EventOut；没有可靠、带计划身份/错误/完成标志的模块结果载荷。宿主无法只依五方法从原模块取得完整结果并先入账，文字上的“终态先入账”还没有数据来源。

补齐唯一step/输出契约中的类型化计划结果，或者同一契约内明确的结果端口；不得旁路直调原模块或把终态塞进可丢事件。定义结果满载/重试/提交确认规则，不能丢掉被替代计划的终态。状态/结果推进与运动参考新鲜度分别更新：没有NewReference也应能交付结果，不能为通知结果刷新旧参考年龄。

关闭示例：原模块产生sequence=57、error=Superseded的终态→插件交付→宿主完整入账→事件丢失→SDK查询仍取回相同结果；此过程没有新运动参考、旧参考时间也不变化。

### S2：停止结果身份及恢复竞争没有闭合

位置：算法契约§4.5/7、[生命周期](../../interfaces/lifecycle_and_safety_contract_v1.md) §2/5/7/8。

stop_transaction_id只有CycleInput字段，CycleOutput只有brake_complete布尔值；旧停止的迟到完成无法与新停止区分。输出还没有正常/制动/保持类别、输出生成代次及停止事务身份，主站无法按字段执行“旧运行参考禁止、当前制动参考允许”。宿主不能拿读取结果时的最新输入代次重新盖章，伪造成模块已执行新停止。

此外“唯一写者或ROS入口原子置位”实际是多个并发写者；原子变量并不自动保证Stop与Recover不丢更新。明确一个可线性化的停止代次/屏障协议，恢复只能清除自己核验过的停止代次，新Stop必须使在途恢复失效。

关闭示例：停止A未结束又来B，A的brake_complete迟到不能让B进入Holding；恢复核验代次N期间收到N+1停止，恢复不能清除N+1。通过输出信封识别并拒绝旧普通参考，允许当前合法制动参考。

### S3：LRU淘汰后“旧UUID不重执行”没有判定机制

位置：ROS契约§5/8。

普通UUID没有可直接推导的年龄；LRU淘汰一条记录后，后端不能仅凭“不在表中”区分首次请求与旧请求重试。10min窗口和“活动任务不淘汰”不能解决已完成请求的再次执行。

明确防重范围、截止和容量策略：例如按会话/流保存单调高水位与拒绝规则，或将防重墓碑保留至请求生命周期结束，并在容量不足时拒绝新受理。给出晚到、乱序和窗口外查询的结果；终态缓存与防重元数据分别管理。

关闭示例：请求A执行完成→其结果缓存和LRU记录被淘汰→重发A仍不能执行；同一时刻首次合法请求B仍能被正确分类。Close被接受不等于资源已经安全交接，停止/释放前不能让新Claim绕过占用保护。

### S4：退出标志仍不等于线程真正退出或库可卸载

位置：生命周期§7。

“离开循环后置exit_done”仍在线程函数内部，此后可能有栈对象及线程局部对象析构，join不保证即刻返回。应由独立非RT收尾者承担join，真实join完成后才释放库；超时继续保留对象。若采用线程退出通知，说明通知是在整个线程退出而非仅退出循环后发生。

RuntimeContext必须由独立所有者保留并收尾，不能仅依靠线程捕获自身导致最后一次引用在线程自身上释放/自join。除算法库外，还要保证运行上下文、线程入口和析构函数所在代码的库被保留；CM卸载控制器库时不能把仍执行的宿主代码一并卸载。关闭/停用本身不保证已载入并初始化的所有原模块线程均结束，逐模块纳入同一所有权表。

关闭示例：线程离循环后清理阻塞，或CM控制器被卸载；仍不报告真实退出、不释放相关代码库、不访问LoanedInterface，并由存活的非RT收尾者处理。禁止“等下次激活再收尾”。[C++工作草案对线程退出通知的定义](https://eel.is/c++draft/futures.promise)也明确区分函数内通知与线程局部对象析构后的就绪时点。

### S5：Action→命令与特殊目标仍有数据丢失

位置：ROS契约§4.3、算法契约§4.4。

Command已去固定pose[14]，但内部ExecutePlan仍固定left/right。尤其Action的rpy/xyz offset和tcp_frame在AlgorithmCommand没有对应字段；尚未给出唯一的相对目标转换时点/来源快照。新增枚举不能代替这些载荷。

将内部Action也改为命名末端/参考系；相对目标要么完整传递到唯一适配入口，要么在明确唯一位置按权威快照转换为绝对目标并标明来源。保留原SDK TCP变换与RPY乘法次序；其他层不重复转换。六通道输入也需声明组维度/元素布局，不能只定义输出element；LinearServo须明确如何承接旧setBody(height,speed_rate)，不能误换成纯速度语义。

关闭示例：同一条tcp_frame=true偏移，经原SDK到内部Action/submit仍保留原参考系语义；单臂和四末端目标均不依赖left/right字段。原MOS双臂保持其既定外部布局。

### S6：方向分段不等价、schema/策略文件仍有缺项

位置：[schema](../../interfaces/robot_configuration_schema_v1.md) §3/5/7、ROS契约§9。

- lift TX原式乘direction，RX位置独立于该direction。现表规定协议T=1、lift transmission又为identity，dir=-1时TX方向丢失。分别定义TX/RX映射，不强迫两向对称；gear/lead identity必须是可解析字段，不能靠lead_m_note注释抵消一个非identity的lead_m。
- 臂/轮/舵需逐项覆盖位置、速度、力矩和PCL限速符号，保留原表达式类型/量化次序。对拍比较相同输入下的TX字节和独立RX结果；lift非互逆，不以FakeBoard闭环接近原目标作等价判据。
- 四个YAML块中一块仅注释，三个是MOS数据。当前v1.1没有canfd数据块；引用“v1.0 §6”的旧样例在本文件已被改写，不能当实际可核对的第二样例。补回明确标注的离线fixture。
- 引用语法只定义file，样例又用deploy前缀；模式production/mock的必填与缺省未出现在deploy实例。补齐语法/缺省失败规则，不能因缺mode落入宽松模式。
- MotorInhibitPolicyLike有引用无定义；GetSafetyPolicy只有名字，没有srv正文。补完整策略载荷、查询及外部原Set/Get的映射，不以parse通过代替类型依赖闭合。

关闭示例：lift direction分别为±1时，TX与release参考逐字节一致，RX保留原非对称公式；两个后端样例均能解析且引用全部闭合，生产缺证据必拒启；策略Set/Get类型依赖齐全。

## 3. 需一并修正的文字与边界

- CloseSession的stop_phase注释仍称“4 Failed”，实际公共表4是Settled；消除重复枚举描述。
- activate失败后“自动重试”须限定可重试的NotReady/暂态；真实模块Fault仍按显式Recover及清理/幂等初始化规则处理，不能旁路恢复。
- 原子快照不能以“relaxed/acquire”笼统表述。指定完整发布/读取协议，确保state/anchored/epoch/reference同版；看门狗执行者不能与被监控的阻塞线程共用执行队列。
- 保护命令任何状态可登记不代表取消未知计划、越权目标或旧后端代次必成功；保持身份和资源作用域校验。Resume不得成为recover之外的解除停止入口。
- 状态元数据支持/有效性和字段绑定继续对齐：已配置但不支持的可选effort如何声明，不能一边规定绑定必须supported=true一边又要求unsupported绑定。
- policy expected_revision=0若表示跳过比较，仍不得绕过原policy.revision单调/同版同内容要求，避免“强制”被理解为任意回退。

## 4. 实测验证范围

- 全文读取五稿和修订记录。
- 用PyYAML解析四块：4/4语法通过，其中一块为纯注释；无实际CANFD数据块。
- 用本机Humble rosidl_adapter对文档16个msg/srv/action块作字符串语法解析：16/16通过。静态类型引用检查仍发现缺MotorInhibitPolicyLike，且没有GetSafetyPolicy定义；没有建包或生成生产IDL代码。
- 核对原arm PlanStatus：C++ future不含detail/实测误差等字段；核对原SDK相对规划包含TCP与旋转乘法次序转换。
- 没有编译插件、调用ROS服务、构建控制包或运行机器人测试；未提交代码。

## 5. 下一批：D0-R2限定修订

只关闭S1～S6及第3节的一致性事项，沿用已认可词汇/结构，不重写已收口总体架构。提交六条逐字段数据链/竞争时序/转换示例以及类型引用清单，数值待测项仍独立保留。

D0通过后D1再落契约target、ABI清单、独立消费工程及最小插件。当前可继续来源/环境只读盘点，不能把本轮局部认可解释成冻结ABI=1或整体实现放行。工作树A批仍保持原状，文档和控制实现分开提交。
