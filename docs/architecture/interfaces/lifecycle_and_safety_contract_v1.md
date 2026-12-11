# 生命周期与停止契约 v2：CM 委派与单步计算

更新：2026-11-06。当前终态规范，替代旧“原模块线程＋宿主线程”的组织。实际状态查[状态表](../history/2026-11-06_rc00r_migration_plans/robot_control_execution_status.yaml)，实施与范围见[总计划](../history/2026-11-06_rc00r_migration_plans/robot_control_execution_plan_v1.1.md)。

## 1. 管理关系与局部状态

CM/RM是控制器/硬件生命周期、资源认领和释放的唯一上级。AlgorithmHost是ControllerInterface；Runtime是其工作线程、快照和必要回执的工具，不独立提供资源/生命周期管理。ControlAlgorithm与原运动内核不自建控制线程。

CM生命周期、运动执行阶段、计划结果、设备状态属于不同范围：inactive≠参考制动完成；Holding≠实测停稳；心跳≠新参考；reference_finished≠target_reached。局部状态不能反过来绕开CM接口拥有权。

## 2. 所有权与读写者

| 对象 | 写者/持有者 | 消费规则 |
|---|---|---|
| 五方法、原内核模式/目标/推进 | 每实例唯一非RT worker | 其余线程只提交请求和读同版快照 |
| 硬件全量快照 | 总线泵写，RobotSystem唯一take_state | 宿主只能通过已交接状态读，不能增加第二take_state读者 |
| ObservationView | CM update按接口读并定容交接 | valid/stamp来自真实源；worker收到后先验证依赖 |
| 算法输出/模式/结果 | worker写 | RT、状态发布各有正确同步的读通道；SPSC不可共用多个读者 |
| CM_owned通道集 | CM接口启停经硬件标准mode-switch回调同步 | prepare只校验，perform提交；失败不留下半套允许集 |
| 停止屏障 | 控制侧原子状态字 | epoch+锁存一次CAS提交，RT/主站直接读；Recover对核验过的整组CAS |
| 对象和库/worker所有权 | Controller所属RuntimeContext；未退出时由既有保有/回收设施持有 | worker不捕获可能卸载的控制器this，不在RT析构/卸载 |

## 3. 配置与激活

1. on_init声明参数；配置的非实时阶段建立worker，串行完成ABI/配置核验、预分配及configure。未配置完成不能宣称configured_ok。
2. on_activate按实时切换路径处理，只检查/绑定预分配接口和提交CM已激活标记；不能创建线程、等待反馈、调用耗时初始化或join。
3. CM激活后Ready可以未锚定。update持续交接有效状态；worker首次收到满足required_for_anchor的同版观测后activate(initial)，再置anchored。
4. 权限/依赖/模式合法后才受理运动；保护请求可先门控，但模块没有初始化时不能假报原库已受理制动。
5. 原MOS先腰观测后臂初始化。缺必需观测是NotReady/输入错误，不自动填零。真实Fault不作无限自动激活重试。

on_configure的解析/装载不假定百微秒完成，按实际非RT启动预算管理；on_activate/on_deactivate/update均不得等待这些工作。依据[Humble控制器说明](https://control.ros.org/humble/doc/ros2_controllers/doc/writing_new_controller.html)。

## 4. 周期与输出

一实例一个worker直接推进内核，原ArmController零自主线程。算法dt、worker周期和CM降频关系启动校验；禁止突发补跑欠账。执行超时的输出失效/保护判据独立于插件合作，数值按模块配置并在本地测量，不能用UDP回环RTT冒充DDS或控制周期预算。

NoNewReference不延长旧参考TTL；新模式/停止/结果仍交付。参考序、生成时间、所属epoch在真实生产点记录。RT同时校验参考有效期、代次、输出类、CM_owned、运动允许与观测健康，不能只要worker活着就持续旧目标。

## 5. 停止四阶段

| 阶段 | 判据 | 超时/失效 |
|---|---|---|
| P1门控 | 回调先CAS推进停止屏障；旧Normal和新运动立即受拦 | 独立于慢submit；超过配置控制/总线预算即硬件保护 |
| P2开始制动 | worker唯一submit(kStop)，原内核进入Stopping并继续单步 | 模块未响应不能宣称制动，撤旧参考并按设备保护 |
| P3参考停止 | 原数值制动完成，真实事务echo匹配，brake_complete | 参考序停增不是完成；未完成/错误事务不进Holding |
| P4实测停稳 | 有效反馈速度在设备阈值内持续规定窗口 | 反馈缺失不算停稳；设备要求停稳后释放时阻止释放 |

门控须允许当前合法Braking/Holding参考，不能把正常制动也截断。重复Stop有自己的确认，未实际提交的新号不能冒充回执。参考完成、碰撞触发和物理接触/停稳分别报告。

## 6. 停用、硬件故障与退出

常规产品路径：先Stop并保持控制器active以发送制动/保持参考；满足设备要求后通过CM停用。on_deactivate本身只撤运动入口/提交退出意图，不在实时回调等待制动或join。

直接CM停用、硬件错误或强制卸载可能使普通命令接口立即失去拥有者：RobotSystem必须切设备idle/quick_stop策略，不能指望已停用控制器继续经释放后的接口制动，也不能报告平滑制动已完成。设备保持/失能按机型配置，不统一发零位置或断能。

非RT worker清理完成后，由非RT回收者join成功再释放对象/代码；exit_done仅是提示。超时保留上下文/库，报Fault及未安全收尾，禁止detach、悬空this或RT裸join。复用已有组件，不建设“杀死任意算法线程”平台。M1验正常退出及一次超时保有；完整卸载压力归M4。

## 7. 权限、依赖与恢复

普通允许=selected_motion ∩ CM_owned ∩ healthy − (policy_inhibit ∪ stop/fault_inhibit)。同一关节position/effort等接口组合归同一控制器，使用CM标准切换机制同步拥有权，不能仅profile允许就发kRun。

必需观测失效停止依赖它的控制组；不误停无依赖部分，但保持原全局急停/LUT跨域语义。停止过程中观测继续更新；恢复观测不自动清锁存/复活旧目标。

Recover为唯一恢复入口：验证反馈/故障/设备就绪和当前停止代次，执行原复位与重锚，再CAS解除核验过的屏障；新Stop使旧Recover不能解锁。普通Resume不直接清宿主门控。恢复后需显式模式及新目标，模式真实状态以原模块回读为准。

原LUT输入为SDK归一化故障位，保留normalizeDomainMask扩展/恢复/持久化语义；0xff不动作不等于已选节点失联可忽略。策略更新Validated→Persisted→Effective及生效revision对账，不能由SDK和控制器分别评价/锁存同一份业务策略。

## 8. 本批验收与后移范围

M1检查：非零锚、真实valid/stamp失效、停止独立门、合法制动放行、重复Stop/恢复不重放、CM直接停用的设备门控、正常退出/超时保有。真实设备P4阈值/保持模式待现场；完整并发/ABI/卸载压力归后续里程碑，不回到多轮基础研究。
