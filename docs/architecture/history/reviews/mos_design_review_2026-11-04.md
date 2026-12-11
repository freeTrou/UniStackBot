# 融合设计审查：多形态、完整反馈与双臂升降

> 历史设计/探测快照：保留原文和证据；下文“当前、暂停、下一步、待修”只代表成文时状态，不作现行指令。当前入口见[架构文档导航](../../README.md)。

日期：2026-11-04。范围：当前未提交工作树、既有执行单、HAL/算法接缝与实际代码；实现仍在持续修改，本文是引用位置对应的静态快照。本助手未修改控制源码，未连接机器人、启动控制服务或执行运动。

**上游基线更新**：用户已指定mos_hal2.0/release/1.0、arm_controller/zcl/plan-status-feedback、gripper_controller/main与chassis_controller/feature/liyang，参考仓均已检出。HAL当前SHA为1ed512a；本文67a0a0c对拍仍是历史验证，需按[执行单第18节](../plans/mos_arm_lift_today_2026-11-04.md#18-用户确定的上游分支与版本冻结)补release对账，不能直接记作新基线通过。

## 1. 总体结论

多形态框架＋可替换算法/硬件实现＋MOS产品兼容层的方向成立；完整HAL反馈与上层控制允许集分离也成立。但当前状态语义、权限及生命周期尚未闭合，不能仅凭codec/FakeBoard成绩判定可上机。

P0为实机运动前需修复或以明确证据排除的问题；P1为通用架构合并/接口交付前需收口的问题。下列检查不要求改换已选的自写UDP路线。

## 2. P0：运动前的阻塞项

### R1 启动目标没有被硬件适配层可靠锚定

证据：[RobotSystem](../../../../unistackbot_robot_system/src/robot_system.cpp) 的 on_configure:175、on_activate:183、write:285。configure将命令/状态置零；激活只检查总线非Unknown并逐节点请求使能；motion=true的write路径直接发送cmd_pos，不要求anchor_ok或已有有效控制器命令。

触发：硬件已激活、模式已确认，而JS/产品桥尚未初始化，或重新configure后。使能锚定帧之后，默认零目标可能取得命令权；腰部当前非零高度也在此范围。

修正：就绪条件覆盖本profile必需节点的新鲜、有效、无阻塞故障状态；首份有效快照初始化目标锚点，控制器接管前不接受默认命令。安全使能与业务命令接管分别确认。按部位配置idle策略，不能对所有已观测关节无条件使能。

验收：初始臂位置非零、腰高0.45m，延迟启动控制器，最终帧不能发出回零目标；重configure同样覆盖。

### R2 新鲜度没有从总线完整传到上层

证据：[MasterBase](../../../../unistackbot_hardware/bus/include/unistackbot_bus/master_base.hpp):98、138，[UdpMaster](../../../../unistackbot_hardware/udp_board_master/src/udp_master.cpp):475、[RobotSystem](../../../../unistackbot_robot_system/src/robot_system.cpp):263、[状态广播器](../../../../unistackbot_controller/uni_joint_state_broadcaster/uni_joint_state_broadcaster.cpp):237。

take_state局部seq丢弃，实际可重复读相同快照；接口注释却承诺“比上次新”。失鲜时RobotSystem只保留数值和anchor_ok并返回OK，没有导出valid/last_rx等元数据；广播器使用当前发布时间。新消息或新发布戳不能证明内部位置是新测量。

修正：完整状态携带真实采样/接收序号、单调时间、有效性与字段支持信息，并在主站→硬件适配→观测使用者间保留；Unknown撤销当前有效性，历史位置可保留供诊断，不能冒充当前观测。统一take_state的快照读取与新帧判断契约。

验收：仅发一帧后断流，上层仍可看到历史值但必须明确失效，碰撞/VR控制不能将其重新打戳为有效。

### R3 停止、断链与恢复的状态转换不完整

证据：[UdpMaster](../../../../unistackbot_hardware/udp_board_master/src/udp_master.cpp):392、485。失鲜分支重发eff_[i]；enable(node)无条件清全局quick_stop，旧cmd_rx/命令seq未随恢复作废。BoardSafety的safety_stop目前等同断能。

后果：冻结远端位置目标或非零速度不代表停车；持续TX也不会天然触发板通信看门狗。任一节点enable可能解除全局停止并重新执行旧目标；对重力负载统一断能与产品要求的软停保持并不等价。

修正：分别定义产品软停保持、驱动断能、通信失效的板侧处置；恢复应是显式、校验过的状态转换，要求有效反馈、正确模式、配置授权及重新锚定/新命令，不由任意enable顺带解除所有节点停止。

验收：VR/控制源断流、RX单向中断、停止后旧目标缓存、仅enable一个节点均覆盖；不会继续执行旧的升降限位目标，不自动恢复其他节点运动。

### R4 臂与底盘/升降使用了不兼容的使能状态解释

证据：[V2解码](../../../../unistackbot_hardware/protocol/src/board_protocol.cpp):427、[BoardSafety](../../../../unistackbot_hardware/statemachine/src/board_safety.cpp):32。臂反馈将enable打包在bit8；底盘/升降反馈保留16位status，codec另写占位mode=kRun。两者却共用始终读取state_raw bit8的安全机。

本次纯状态探针：底盘status=0x04、mode=kRun，update→request_enable→update后仍READY、enable_req=true。代码会持续发使能锚定命令而非正常目标，或误读原status位。现有主站测试把bus4设为0x00，只验证腰被阻断，没有验证腰成功运行。

修正：按协议能力定义不同状态映射/子实现或明确的反馈能力标记；无真实enable反馈时保持未知语义，通过已确认的模式/握手证据处理，不能捏造enable位。

验收：bus4模式已确认的正向升降控制、状态无enable位、状态不同合法值和禁用恢复都要覆盖；不能只测其“不能运动”。

### R5 故障清除缺少原故障消失与Reset确认条件

证据：[UdpMaster](../../../../unistackbot_hardware/udp_board_master/src/udp_master.cpp):295、[NodeSafety](../../../../unistackbot_hardware/statemachine/include/unistackbot_statemachine/node_safety.hpp):128。当前只要clear请求在、error_raw=0就ack并confirm；confirm只检查error，不检查仍存在的0x7E，也不验证该帧发生在复位事务确认之后。

本次纯状态探针确认：status仍0x7E且error=0，FAULT经现有清除调用序列可变READY。

修正：记录故障原因与复位事务阶段，只有有效的复位后反馈证明全部阻塞故障已消失才能解除；失败/超时保持锁存。清故障与重新使能仍分开。

验收：0x7E持续且error=0、error恢复但模式未确认、旧回包/超时不能清锁存，正常复位确认路径可以完成。

### R6 状态机没有维持泵线程单写者

证据：[UdpMaster](../../../../unistackbot_hardware/udp_board_master/src/udp_master.cpp):291、485、503、513，[NodeSafety](../../../../unistackbot_hardware/statemachine/include/unistackbot_statemachine/node_safety.hpp):87、137。泵更新普通state_/last_fb_/bool请求；ROS/控制线程通过enable/disable/fault_clear/state直接读写同一对象，无可见互斥或原子同步。

这是C++数据竞争，不因周期低或单测通过而成立。

修正：外部只发布请求，泵内消费并执行NodeSafety守卫；状态通过完整快照/原子汇总向外发布，避免把分散的多个字段简单逐个改成atomic后仍留下不一致状态。

验收：不接硬件的并发请求/反馈测试，条件允许时用ThreadSanitizer；运行环无新增阻塞锁。

### R11 本批复审新增：收包校验与被解码字节不属于同一数据报

证据：[UdpMaster](../../../../unistackbot_hardware/udp_board_master/src/udp_master.cpp):268–287。排空循环每次recvfrom都覆盖同一rx_；have仅记录“此前出现过合格来源与长度”，循环结束后却解码最后留在rx_的字节。

确定的触发路径：先收到合法板回包A，have=true；随后陌生来源的等长B覆盖rx_并continue；再遇EAGAIN退出，实际解码的是B。若B具有正确id，它可进入快照并刷新last_rx。合法A后再收到短包，也可能将短包前缀与A的尾部拼成一次通过id检查的解码。另一个长度缺口是普通recvfrom在缓冲区装满时不能区分“恰好474B”与“超长包被截断至474B”。

修正：每个数据报独立收取、验证来源/完整长度/id/载荷后才提交；拒绝包不得覆盖已接受快照。使用能报告截断的接收方式。协议握手反馈逐包处理，业务状态可在本周期结束时发布最后一份合格快照，保持接收预算有界。

验收：合法→陌生来源、合法→短包、合法→错误id、超长包、畸形包→合法、全拒绝六组；快照、握手确认与反馈时间只来自通过完整校验的那份数据报。该问题不同于codec失败事务性，后者已修复不能覆盖主站接收缓冲区问题。

## 3. P1：通用边界与配置契约

### R7 MOS专用结构进入通用硬件接口

[MasterConfig](../../../../unistackbot_hardware/bus/include/unistackbot_bus/master_base.hpp):10、84直接包含BoardLayout、四个board控制字和3×8 PCL参数；[RobotSystem](../../../../unistackbot_robot_system/src/robot_system.cpp):30、104、136直接解析板槽和臂槽类型。其他总线被迫携带这些具体知识，违背多形态/多后端目标。

建议把UDP板布局/模式/增益放回具体后端配置与装配适配；通用层保留命名节点、接口、控制允许集和正式配置入口。禁用后的hold/disable由配置决定，不能按arm_head类型自动推定所有机器人都采用同一策略。用另一已有机型加载/构建回归验证无MOS强制依赖。

### R8 配置缺项可静默变为空槽，且权限源头尚未统一

[parseSlot](../../../../unistackbot_robot_system/src/robot_system.cpp):30使用atoi/atof并默认bus/motor=0；缺少或写错slot_kind返回kUnused。已安装节点的配置错误可能被当成空槽，随后零值被当正常状态，破坏完整反馈要求。字符串数值还可能截断/回绕。

控制权限目前分布在Xacro motion、控制器配置与产品入口；command接口仍按URDF声明导出，未按motion过滤，activate又请求全部节点使能。底层屏蔽目标并不保证上层请求被明确拒绝。

建议：硬件拓扑与产品控制profile分别定义；完整拓扑严格校验已安装节点，显式保留槽才可kUnused；解析数值完整校验类型/范围。单一profile解析出允许集，再驱动命令接口/控制器与最终门控，日志输出同一配置版本与解析结果。

### R9 握手确认粒度与参数闭包不足

[UdpMaster](../../../../unistackbot_hardware/udp_board_master/src/udp_master.cpp):172、303使用任一在册槽匹配status即确认整条bus；PCL参数全空会跳过补充帧。当前RobotSystem未见将有效PCL参数表完整装配到board_pcl。一个电机确认不自动证明其余目标电机已配置。

建议：按真实板协议定义所有受控节点/事务的确认条件，若协议保证bus级原子确认，列明证据；运动所需增益/限制缺项时配置拒启，不能通过默认0或FakeBoard回显放行。bus4=0x00仍是已知阻塞值，不能宣称15轴可运行。

### R10 反馈能力与物理单位未形成明确契约

NodeFeedback默认零值不能区分未支持/未采集与真实零；原始enable含义、温度、线性轴effort与旋转轴tau需要逐字段声明。NodeCommand/Feedback注释当前统一rad/rad/s/Nm，升降实际m/m/s，不能把电机力矩直接声称为URDF平移关节的N。

建议按硬件/URDF声明关节类型、支持字段及单位；普通状态与诊断可分载体，但valid/时间语义一致。全部关节反馈验收应检查每个配置节点和字段，不只检查数组长度。

## 4. 已验证的三个反例

本次仅在宿主机编译运行纯C++探针，不连接网络或硬件，输出：

```text
chassis_status_0x04: ready=1 enabled=0 enable_request_pending=1
same_0x7e_error_0_clear: before_fault=1 after_fault=0 after_ready=1
same_snapshot_reread: first=1 second=1 seq1=4 seq2=4
```

前两项使用当前BoardSafety/NodeSafety；第三项使用当前DynamicSpLatest。它们证明现有状态/读取接口行为，不能代替实机协议确认。本轮未重跑codec、主站套件、ROS、lumos-dev或算法动态测试。

## 5. 修复顺序与设计收口

1. 先统一**完整拓扑、完整反馈、控制授权、驱动生命周期**四份契约；完整反馈不自动使能，关闭控制不删除反馈。
2. 修复单写者与状态/事务模型：R4/R5/R6，并明确模式确认条件R9。
3. 接通状态有效性R2、初始锚定R1和停止/恢复R3，修正现有“失鲜继续发包/恢复即运动”的测试预期，覆盖错误模式、旧命令和重配置反例。
4. 收紧配置R8及后端私有边界R7，保留原维护仓；不用全量重写原算法。
5. 在lumos-dev跑完整反馈＋15轴授权的同一产品链，完成本地反例与独立HAL对拍，再现场确认映射、握手与停止行为。

今天仍可继续离线开发，但实机运动以P0关闭及有效现场证据为前提。若源码已被执行方修复，按对应新版本逐项提供反例测试与结果关闭本报告条目，不机械重复已完成工作。

## 6. V2迁移批次复审与验收结论

本节对应执行方“codec V2＋UdpMaster迁移＋RobotSystem门控＋HAL独立对拍”回报，是较第4节更新的一次检查。本助手仍只改文档、运行无硬件纯C++测试，未启动ROS、UDP主站或机器人。

### 6.1 可接受的阶段成果

- 源码确认V2接入、地址与重复槽校验、RX空槽跳过、失败事务性、逐总线模式字与最终写入过滤已落地。执行方的V2-only FakeBoard链证据支持双臂本地链进展；本助手未独立重跑该ROS链。
- 宿主机独立编译复跑V1、V2和HAL对拍三套纯C++测试，均退出0、零失败；V1报告56 pass。HAL对拍另在UBSan构建下通过。运行环境为当前宿主机，不能记作lumos-dev复验或实机结果。
- HAL对拍证明这些输入下与冻结67a0a0c表达式一致；整帧参考仍由测试侧装配。它不证明该SHA等于实机部署版本，也不证明真实固件的握手、使能或标定。
- 升降0.3命令保持0.4991的结果，只接受为“bus4未确认时运动被阻断”的负向测试；15轴权限计数不等于15轴运动成功。

### 6.2 尚不能关闭的条目

逐段复读RobotSystem、UdpMaster和NodeSafety后，R1–R6仍在；R9的任一槽确认整条bus、空PCL参数继续运行也仍在。新增R11。现有正常路径测试不能关闭这些特定反例。

完整反馈尚未交付：当前ros2_control仍缺right_rear_wheel_joint，不能仅注记后把对应已安装槽视为空槽。应依据实机配置补入状态节点与诊断；本批保持其运动授权关闭。字段能力、温度、有效性/时间及单位继续按第16节执行单对账。

命令权限目前主要来自Xacro逐关节motion参数，独立arm_lift产品profile、配套remote_hal、原遥操作能力过滤、完整ArmController运行桥仍待接入。因此本批接受为“V2协议与双臂模拟链阶段通过”，尚不作为原遥操作双臂＋升降产品链完成或实机运动放行。

下一批具体顺序、测试和交付要求见[当日执行单第17节](../plans/mos_arm_lift_today_2026-11-04.md#17-v2迁移批次后的下一批执行单)。
