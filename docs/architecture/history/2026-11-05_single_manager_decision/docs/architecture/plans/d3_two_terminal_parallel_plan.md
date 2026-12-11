# D3 双GLM终端并行执行单

日期：2026-11-05。定位：M1大里程碑的A/B工作分解；完成/审核条件只看[总计划第4、7节](robot_control_execution_plan_v1.1.md)，进度看[状态表](robot_control_execution_status.yaml)。目标：真实ArmController＋腰通道＋原SDK/原遥操作形成可调试15轴本地链。组件完成后自动接续，不在D3结束时停等审核。原仓审阅版基点为unistackbot@1acfaa8。

## 本批直接执行：原库校验分离、显式模式与ABI=2

用户已要求本批直接改造。以下裁决和步骤是当前起点，不再等待“错模式用什么码/谁发模式命令”的确认；其余M1范围继续按下文承接。保留五方法及载荷主体，不增加接口包、loader或通用回滚引擎。

### 已裁决的行为与编排

- **错模式 = kNotReady(19)**。detail 至少包含 current_mode、required_mode、cmd_type；不新增枚举。格式/名字/非有限值错误仍为 kInputInvalid(18)，未知能力为 kUnsupportedCmd(17)，软停锁存下运动/切模仍按 kSoftStop(13)。先校验可安全解析的格式和能力，再判断状态/模式，不用原库目标调用试探模式。
- **模式命令由调用方明确发起**：薄SDK的 `setControlMode()` 转成 `kSetMode`；原ROS模式服务、原遥操作继续调用该公共方法。SDK的普通servo/plan方法不偷偷切模。原connect/初始化流程中已有的模式选择按原流程转交，不新增自动选择。
- **宿主不选运动模式**：宿主激活只完成准备和有效锚定；算法可保留其原Idle/Ready初始化。宿主不在activate、收到首个目标、切换话题或配置parts时自动发JointServo/CartesianServo。
- **测试/调试程序也要显式选模式**：每个控制阶段先提交一次所需 `kSetMode`、确认受理及实际回读，再发目标；连续点流不逐点重复切模。mos_compat若作为当前测试入口，B同步修改其实际命令调用方，不能在普通目标处理器隐藏切模。
- **两字段净新增，内部ABI=2**：CycleOutput与ControlState增加 `control_mode_valid/control_mode`。内部SubmitCommand响应也转发这同一真实快照，用于同步SDK调用后的立即回读；不改原SDK公共签名、mos_sdk_msgs、PlanStatus/PlanReceipt或公开枚举。
- **明确顺序**：vendor validate-before-commit通过 → ABI=2产物准备 → 适配器在同一补丁中补kSetMode并删除目标隐式切模/回滚 → SDK/调用方换装 → 完整本地演练。任何中间态不作为可运行交付，不装入仍在运行的旧进程。

### 1. 先修原库校验与锁域提交（A，后续删除回滚的硬前置）

修改 `mos_sources/arm_controller/include/arm_controller/planning_controller/planning_controller.h`、`src/planning_controller/planning_controller.cpp`、`src/arm_controller.cpp` 及对应原库测试。可以增加无副作用的 `validateJointTarget(q, speed_rate)` 或等价内部助手；复用同一套限位/维度/有限值规则，不在适配器复制算法限位。

1. `setPlanningJoint` 在原wbc/planner锁域内完成全部可拒绝校验，**校验通过后才setNewJoint及提交新目标**。不先修改OTG状态再判断100rad/NaN/非法速度。后续提交若仍可能失败，应先准备候选参数再提交，不能把被拒请求的半成品留在活动状态。
2. `setServoJoint` 及笛卡尔提交同步检查拒绝前的状态修改；保留原不可达CartesianServo清除旧目标活动标志的保护语义，不能顺手改成重放旧目标。
3. 锁内校验和提交复用内部助手，不在已持非递归锁时再次调用同一public加锁方法。保留规划receipt清空、原生Superseded、取消sequence校验及数学实现。
   模式切换准备中的保持目标也要先校验再重锚，避免setControlMode内部留下半写状态供外层补偿。
4. 原库可以先以RC_BUILD_ADAPTER=OFF在A独立目录构建验证；此时**保留现有适配回滚代码**，不覆盖运行中的安装前缀。

最小证据：无副作用校验本身不改后续轨迹；同模式在途计划被超限/非法速度新计划拒绝后，原sequence/receipt及目标保持、旧计划最终正常交付；合法替代仍返回旧Superseded。原库受影响CTest执行一次。校验helper绿但ArmController仍先setNewJoint，不算完成。

B同时准备第4步SDK/脚本与配置差异清单；不改这几个原库文件，不发布旧头/新库混合产物。

### 2. ABI=2与真实模式通路（A主责，B消费同版产物）

A修改 `unistackbot_algorithm/control/types.hpp / contract_version.hpp`、`unistackbot_interface/msg/ControlState.msg / srv/SubmitCommand.srv`、`controller/runtime` 与 `algorithm_host` 的转换。只有两个模式语义字段，不扩整套协议：

| 位置 | 必须完成 |
|---|---|
| CycleOutput | `bool control_mode_valid`、`uint8 control_mode`；ABI更新为2 |
| ControlState / SubmitCommand响应 | 同名同义两字段，来自实际插件状态快照，不回填请求值 |
| Runtime受理信箱 | 保存实际受理和对应模式快照/实际代次；不靠last_epoch+1猜模式或真实代次 |
| AlgorithmHost | 无新参考的step也转发模式/结果；未取得有效模式时valid=false；不把Ready或Idle数值当所有插件的默认能力 |
| 腰及其他本批插件 | 没有手臂模式能力则valid=false，不能读取未初始化新增字段；全部按ABI=2重编 |

原遥操作 `TeleopManager::setControlMode` 会在设置后立刻getControlMode。为保留它的调用行为：kSetMode受理后，在同一worker串行采集插件真实模式并回填信箱，**再应答并处理后续普通目标**；复用正常step/输出消费逻辑，结果先入账，不开第二个线程并发读插件。不仅依赖20Hz状态Topic。停止屏障仍独立，不因该应答顺序失去优先级。

模式采样使用本拍有效观测，不额外构造零观测step当查询。当前ControlState发布死点与参考序号固定0、valid全true、stamp为0等占位一起修：读既有反馈健康与源时间，不靠接口存在/数值有限就声称有效；无新参考时状态仍可更新。对外状态从同版快照发布，不让ROS定时器无同步读实时loaned接口，不给既有SPSC通道增加第二个读者。

SDK以内部响应中的真实模式快照更新缓存，并继续接收同后端的状态更新；丢弃旧后端/旧代次状态。不将请求mode复制成“真值”，不以引用参考的旧generated_ns冒充模式采样时刻；断连/不可用按原接口约定处理。

当前ABI=1产物不匹配。A在独立候选前缀先生成契约安装件并交给B；第3步完成后重建并安装原臂core＋adapter、实际pluginlib注册库、腰插件、宿主、IDL与选用SDK消费端，统一来源。B只写自己的构建/安装目录和solvers构建文件；注册库在A的臂安装产物就绪后再最终链接。A只读B候选产物做最终集成，不并发覆盖对方prefix。

最小检查：当前ABI=2组合实际创建；旧ABI=1组合明确拒载/装配失败而非进入控制循环；核对实际加载的注册库、臂库和头摘要。复用既有ABI清单工具，完整指纹/卸载压力矩阵继续后移。布局即使sizeof未变也按新类型处理。

### 3. 适配器同一补丁完成显式模式与补偿删除（A，必须在步骤1之后）

文件为 `arm_controller/adapters/robot_control/arm_controller_adapter.hpp` 与本仓离线测试、说明；原库必要真实状态出口同归A修改。

1. 实现kSetMode：合法值校验、显式枚举映射、软停保护、真实调用setControlMode；Accepted才推进代次，拒绝不推进；capabilities相应置true。显式重复设置同模式仍按原库行为处理，不伪装空成功。
2. joint/cartesian servo/plan目标先校验格式与按名绑定，再检查实际当前模式，最后调用原目标接口。**普通目标路径不再setControlMode/ensureMode**。同模式新计划直接使用原生替代入口。
3. 在以上两项一起就绪、步骤1验证已通过后，删除ModeSnapshot、captureModeSnapshot、rollbackMode及只为回滚保存的伺服目标缓存。保留原库实际目标、计划future及必要取消关联。
4. step读vendor真实getControlMode（必要时补原锁域快照），同步两字段；NoNewReference照样交付模式与结果。原参考生产序号、时间、代次/停止归属不能在轮询时重盖章。
5. 保留现有Stop/Resume/取消、停止确认与超时所有权修复；模式切换不清除宿主停止屏障，普通Resume仍不能越过Recover。

**测试换装不能减覆盖**：

| 场景 | 期望 |
|---|---|
| 激活后未选运动模式就发合法目标 | kNotReady(19)，非零锚保持，目标接口不被调用 |
| JointServo在途直接发JointPlan | kNotReady(19)，旧伺服继续；这是错模式测试，不再测回滚 |
| 已进入JointPlan，在途计划遇超限/非法速度新计划 | 真正进入vendor校验后拒绝，旧计划/receipt保持；**不能用上一行替代** |
| 同模式连续合法计划 | 双受理、旧Superseded、新结果交付 |
| 规划执行中显式切模被拒 | 原计划继续，实际模式不变、受理代次不变 |
| 非法模式值 / soft-stop期间切模 | 分别InputInvalid / SoftStop，无越界或绕过保护 |
| 原不可达CartesianServo | 按基线拒绝并如实报告保护效果，不回放旧目标 |
| 停止/重复Stop/恢复/取消 | 保留已过断言；恢复后仍需新目标 |

### 4. SDK、原遥操作与调试调用方换装（B）

B可在步骤1并行写代码和脚本，模式语义及字段名按本节固定；收到A的ABI=2安装件后构建，并等步骤3成套适配产物就绪再跑真实新链。

- `MosController::setControlMode` → BackendClient短Service提交kSetMode；getControlMode使用实际回传/状态快照。原Mode、C++/Python绑定和ROS模式服务不改。
- `setJointServo/setCartesianServo/setJointPlan/setCartesianPlan`只发目标，不自动切模、不替业务纠正错模式。
- 原TeleopManager保持现有“显式切模式→立即回读→同步目标”顺序。宿主、普通Topic处理器、launch不代选模式；测试端显式准备模式不是生产目标入口的隐式切模。
- 修改实际使用的 `m1_e2e_verify.py`、离线示例与新链调试说明：每阶段切一次对应模式，确认受理及真值再提交。原未接管的旧mock隔离路径不为了该新链强制改行为。
- 验证已知FakeBoard起姿问题：从关节空间安全姿态按实际layout方向生成/核对raw，再经RX解码检查14臂轴均在算法安全限位内。左肘direction=-1时raw=-1250会成为+0.5，不是-0.5；已修则直接保留本次证据，不修改协议公式绕过它。腰模拟可控与真实未知bus4分开。
- 当前机型绑定/外部观测改造按契约§0.4/§0.5处理已识别差异：A维护原算法接缝，B维护机型资产与装配。同一实现优先新增配置；新真实模型缺失只登记缺什么，不开新算法平台或假报三自由度腰已验证，不阻塞MOS本地链。
- 对照[契约§0.7能力承接表](../interfaces/control_algorithm_contract_v1.md)补当前原SDK模式/软停/碰撞/计划/FK的真实数据来源；不把已有算法功能都塞回臂库或增加一个监控框架。参考dq、gravity逐通道对账：release的PCL tar_vel仍用limit_vel；原gravity→tar_tor路径不能因新链只输出position而被默认为已复用。使用既有InterfaceReference.channel及硬件模式语义修必要接缝，禁止盲目增加驱动控制模式；未接项在报告明确登记，进入M2实机前必须关闭对应缺口。

交接给A：同版SDK候选prefix、模式/目标调用命令、原遥操作或可控输入回放入口、实际状态与错误返回说明。

### 5. 一次集中本地验收并继续完成M1（A汇总，B修所属问题）

1. **静态/离线**：原库校验分离用例、适配新模式矩阵、真实模式两字段及ABI=2正反例通过；保留原输入边界/停止/取消覆盖，不重做不受影响的全部压力矩阵。
2. **ABI=2真算法/FakeBoard链**：15资源与唯一拥有者；非零锚定；显式JointServo/JointPlan运动和结果；域内Cartesian成功；腰目标/反馈；停止及依赖断流恢复不重放旧目标。原布局/方向与安全限位按实际资产核对。
3. **SDK/原遥操作**：设置模式后立即get真实模式通过；将周期状态Topic延迟/降低频率时仍能由同步受理响应正确回读；明确错模式拒绝；旧业务调用和ROS身份不改。状态Topic恢复后继续真实更新，不锁死在一次响应缓存。
   同时核对参考序号实际前进、断流valid撤销且源时间冻结、恢复继续；原SDK软停/碰撞/计划/FK字段各有权威来源，未承接不能填正常值。dq/重力前馈对账及必要发送通道给出帧面或明确未覆盖证据，不用FakeBoard位置跟随证明全部硬件行为等价。
4. **产物与交付**：记录HEAD/dirty、契约ABI/头摘要、实际库路径、配置与命令；必要脚本入库。M1_report.md补本批依赖、改动、测试及未覆盖项；其余M1八项未完成继续执行，不因这次接口小批通过就标M1完成。

本批中间步骤均为执行方自验，不新增逐步审核点。只做本地/FakeBoard，不启停实机；M2现场参数与部署仍按原里程碑。失败集中修复受影响项，不能靠删断言、改拒因预期或仅保留错模式用例掩盖原库语义校验缺口。

## 共同约定

- 都在当前unistackbot测试分支工作，保留已有dirty；不同终端不切分支、不清理对方进程或构建目录，不整仓暂存/回滚。
- 唯一ControlAlgorithm契约主体沿用；[契约§0](../interfaces/control_algorithm_contract_v1.md)新增的真实模式回读由A统一落契约头/内部ROS字段并更新ABI、重编受影响产物，B只消费同版安装件，不另起接口或自行修改公共头。其他字段沿用D0-2，框架IDL统一放unistackbot_interface；原mos_sdk_msgs及SDK外部布局保留。
- 通用ros2_control插件类型约定为unistackbot_controller/AlgorithmHost；MOS装配arms_host、torso_host两个实例，分别拥有14臂轴和1腰轴，均使用同一宿主类型、同一算法基类。停止协调由A负责。未来联合臂腰算法可改为一个实例拥有整组，不把14+1写死在通用层。
- 臂算法pluginlib标识沿用arm_controller_adapter；B新增关节位置算法标识joint_position_adapter，首用腰1轴，不实现第二种loader。
- 数据交接使用既有AlgorithmConfig/ObservationBinding/CycleOutput主体；A列出宿主参数名及字段映射，B先做资源展开和算法适配，不等该清单才开工。普通命名差异改消费映射；仅契约§0列明的模式字段统一小幅扩展，不借机重写载荷或公共入口。
- 启动只加载本批宿主及JSB/EEB；旧js_arms/js_torso/WBC/CM/JTC不认领本批资源。旧回归入口保留，不趁本批删除。
- A构建/安装/日志根用/tmp/unistackbot_d3/A，B用/tmp/unistackbot_d3/B；各自只source需要的明确前缀，不并发写工作区共用build/install/log。正式arm安装前缀由A单独维护，B只读。
- 如同时跑ROS/FakeBoard：A用domain 41、板端口12086、本地端口12090；B用domain 42、板端口12087、本地端口12091。只回环模拟，不启动真机链；按本次启动的PID清理，不用宽泛pkill。
- 五方法在每个算法实例的单一非RT执行线程串行调用，RT只交接快照；参考、结果、停止状态分开消费。普通Resume不能绕过宿主Recover。

## 终端A：最小宿主＋真实双臂链＋最终汇合

对应I1/R1/H1步骤②③。负责目录：

- unistackbot_interface/（现有包，补既定IDL本批子集；A同时负责合并已起草的新包定义及新增消费者依赖）。
- unistackbot_controller/algorithm_host/、runtime/及本包CMakeLists.txt、package.xml。
- 本批A专用测试、宿主参数映射说明和报告。

立即实施：

1. 在现有1acfaa8及本轮dirty修复基础上完成上方小幅收敛，消费同版成套安装产物并加载arm_controller_adapter；不reset回干净1acfaa8，不复制适配实现。
2. 接最小Topic/短Service、必要状态/结果查询与Recover；同一受理处理器。先交付本批字段，未接能力明确拒绝，不做全SDK矩阵。
3. RuntimeContext持插件、线程及输出/结果状态；生命周期回调有界，等待/析构不进入RT，超时保留对象。复用已验证组件，不再先写演示插件。
4. RT反馈到worker，原算法参考回RT；计划终态先入账再通知。停止门控不排在慢submit之后；参考不因轮询续期；内部失效停事件转为宿主保护状态，不伪造停止事务确认。
5. 接真实臂算法的非零锚定、关节运动、计划、停止和恢复。B未就绪时可用现有反馈链或明确的接线fixture开发；不把它宣称为15资源装配通过。
6. B交付资源配置及腰插件后接入两实例，作为唯一最终整链执行人。集中运行下方汇合验收；失败按所属模块修复并复验受影响段，不让两边分别重复全套，也不因首跑失败回交未完成里程碑。
7. 宿主端点可消费就交给B接SDK，自己继续集成/停止与结果闭环；收到B的SDK/遥操作产物后执行M1最终完整演练，汇总M1_report.md及调试说明，不在仅D3链通过时申请审核。

不修改B负责的solvers CMake、RobotSystem、description、bringup配置/launch。需要这些接缝时列出最小需求，由B落地。本轮已授权A按上述步骤修改原库校验/状态接缝、契约和适配；不重做归仓或改数学实现，不与B并发写适配文件。

## 终端B：15资源装配＋腰插件

对应步骤④，提前并行。负责目录：

- unistackbot_bringup配置、recipe_assembly/deploy_assemble及本包构建文件。
- unistackbot_description的MOS装配xacro。
- unistackbot_robot_system及必要的UDP后端装配接缝；不改协议系数/猜实机模式。
- unistackbot_algorithm_solvers新增关节位置适配、注册、CMake及package.xml；现有臂注册保留。
- 新的本批调试launch及B专用测试/报告。旧sdk_machine入口本批不改。
- 第一段产物可交接后负责mos_sources/mos_sdk的私有BackendClient、原SDK/原遥操作臂腰路径及其必要构建/部署配置。保留原公共头、pybind和mos_sdk_msgs身份，不另造SDK；既有sdk_machine的旧回归行为暂留，M1新入口由B明确接原SDK。

立即实施：

1. 用户部署入口只选择robot及parts：arms/torso均motion=true。保留既有资产引用，不要求用户另改profile、xacro开关、控制器关节名单。模式等既定部署必填项按schema保留。
2. 由同一解析结果生成有效资源表：MOS恰14臂＋1腰，15轴反馈和命令。未选头/夹爪/底盘不导出逻辑关节状态或命令；motion=false的已选部位保留反馈。
3. 物理整板帧仍按协议处理；逻辑未选不代表物理空槽，不能把已安装电机伪装reserved，也不因裁剪公开关节破坏帧布局和禁用门控。算法模型仍须保留经确认的必要几何。
4. 实现joint_position_adapter，通过同一ControlAlgorithm接口承载命名关节目标、实测锚定、限位及停止/保持。优先封装现有可复用轨迹组件，不复制整个JointStream控制器。通用资源与单位不写死body_joint/单轴；本次只承诺MOS升降已接，三自由度联合算法不在本批实现。
5. MOS兼容绝对高度/速度比例语义；rate=0须按原调用语义处理，不除零或统一误拒。模拟值与实机资产分列。真实bus4模式/参数未知时保持拒开，不把原查询门控下腰不动算控制通过。
6. 交付派生资源/绑定、两个插件实例配置、JSB/EEB参数及本批launch。先做解析/接口集合检查和腰插件离线调用；A宿主产物一到即可消费，不另造临时宿主。
7. 装配及腰插件有可用产物后立即转D4臂腰：原C++/Python/ROS入口→私有BackendClient→A宿主；保留原定长布局与拒绝语义，缺席部位不伪装在线或实测。原SDK不再同时构造争资源的HAL/算法。
8. 接原现役遥操作的臂腰目标、输入失鲜、停止和恢复，包含腰rate=0。可用控制输入或回放；不得用新写的直发宿主demo替代原路径。持续交给A集成，自己修复对应问题，不等一个D3小批审核才开始D4。

B不修改A的IDL、runtime或controller构建文件。硬件生命周期若需调整，由A说明准备/锚定要求，B只改RobotSystem对应接缝；不两边同时改同一文件。

## 连续交接，不设额外审核轮次

| 谁先可用 | 立即交给另一方 |
|---|---|
| A宿主初版 | 插件类型、实际参数映射、安装前缀及一条可用启动/提交命令 |
| B装配初版 | 同次解析的15资源、绑定及派生控制器配置；先让A使用，不等全部尾项 |
| B腰插件可用 | 标识、安装前缀、能力/停止语义及离线成绩，A直接接第二实例 |

各自只写reports/D3-PAR-A_report.md或D3-PAR-B_report.md，不并发维护CLAUDE.md/总状态表/总计划。发现共享文件改动需求交给归属方，不因等对方一处接口停止其他工作。

## A负责的D3内部汇合（中间自验，随后继续M1）

1. 15个状态资源、15个普通命令资源，双臂与腰各有唯一拥有者；头/夹爪/底盘无逻辑接口。数量与名字集合都符合本次装配。
2. 非零实测锚定，无目标不跳零；真实臂算法生成目标参考；腰命令和反馈改变，臂算法读到更新腰状态。
3. 规划受理与终态可查；停止门控、模块制动及恢复分别记录，观测恢复不重放旧运动，普通Resume不越过Recover。
4. 一条域内笛卡尔成功路径。模拟升降确实经过允许运动的模拟模式；不得放开未知实机bus4验证。

只构建受影响包、验证当前链。保留MAINT-1及既有回归成绩；因实际改动影响旧入口才补相关冒烟。完整ABI/卸载压力、其他部位和瘦身删除继续后移。

本地D3汇合不作为独立审核点。A集成、B接SDK/原遥操作持续并行，直到[总计划M1八项条件](robot_control_execution_plan_v1.1.md)齐备。A提交唯一M1总报告及调试说明后再找用户审核；此前普通修复、相关回归及角色交接自行推进。涉及必须改变公共/架构边界或缺外部事实时，按总计划第7节精确反馈，其他工作继续。
