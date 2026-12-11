# MOS SDK外部兼容性约束

状态：**完整保留外部接口是用户已确定的硬性条件**。2026-11-05已确定ros2_control唯一管理，实施按[总计划v2](../history/2026-11-06_rc00r_migration_plans/robot_control_execution_plan_v1.1.md)连续推进；本文件是外部兼容约束，不是暂停指令。

**评审配套**：[统一接口评审稿](../history/reviews/robot_control_interface_spec_v0.1.md)、[固定源码基线全文](mos_sdk_external_baseline_c54fc11.md)和[来源/hash清单](mos_sdk_external_baseline_c54fc11.json)。公共头、实际Python绑定和全部IDL已从固定Git对象提取；它们提供对比依据，不替代原业务运行及ABI验收。

目标：既有业务代码、调用方式及已约定的外部行为无需修改。不能让业务更换消息包、改成Action客户端、添加ROS初始化/spin、改控制器名字或自行处理新的内部通信协议。必要的后端部署与兼容转换由SDK和控制栈提供。

基线为mos_sdk/SDK_V2/c54fc1190d31de12efd4d692eb1068e4b8283b63的公共接口，加实际业务使用的依赖、安装产物和配置。现有业务二进制及实际配套remote_hal等尚需取得，不把接口设计完成记作二进制/实机兼容已通过。

## 1. 保留原入口，内部替换后端

```mermaid
flowchart TD
  C[原C++业务] --> M[原sdk::MosController公共API]
  P[原Python业务\nimport mos_sdk] --> B[原pybind绑定]
  B --> M
  R[原ROS业务\n原Topic / Service / Action] --> I[原MosRosInterface\n原mos_sdk_msgs]
  I --> M
  M --> X[MosController::Impl\n内部ROS 2客户端与状态缓存]
  X <-->|内部Topic / Service / Receipt| K[robot_control中的控制器与状态接口]
  X --> V[原ROSViz / 状态适配\n原监控Topic与TF]
```

保留原头文件、MosRosInterface、pybind、teleop与ROSViz等外部壳，移除Impl对原HAL/算法的持有与整机参考循环，公共方法直接提交业务目标。旧mos_compat代码可作参考和内部复用，不与原SDK同时对外提供第二套同名网关。外部SDK名字与内部控制器名字分离，防止SDK调用自己的旧服务形成回环。

## 2. ROS通信面完整保留

保留实体名称和命名空间/remapping行为、消息包及类型、字段及数组布局、枚举、单位/坐标系、QoS、发布开关及原约定的状态/时序语义。以下为源码默认根命名空间下的入口，实际启动的命名空间映射也要入基线。

### 2.1 已核实的13个命令订阅

| 原话题 | 原消息类型 | 原语义要点 |
|---|---|---|
| /sdk/arm/joint_servo_cmd | sensor_msgs/JointState | 原关节序、position载荷 |
| /sdk/arm/left_cartesian_servo_cmd | geometry_msgs/PoseStamped | 左目标、帧/时间约定 |
| /sdk/arm/right_cartesian_servo_cmd | geometry_msgs/PoseStamped | 右目标、双侧目标缓存合并语义 |
| /sdk/arm/joint_plan_cmd | std_msgs/Float64MultiArray | 14关节目标＋speed_rate |
| /sdk/arm/cartesian_plan_cmd | std_msgs/Float64MultiArray | 左右xyz/quat_xyzw＋speed_rate |
| /sdk/arm/cartesian_plan_offset_cmd | std_msgs/Float64MultiArray | 左右xyz/rpy偏移＋speed_rate＋tcp_frame |
| /sdk/chassis/velocity_cmd | geometry_msgs/Twist | vx/vy/wz |
| /sdk/body/height_cmd | std_msgs/Float64MultiArray | height[m]＋可选speed_rate，保留默认值与rate=0行为 |
| /sdk/head/cmd | std_msgs/Float64MultiArray | MOS2 yaw/pitch[rad] |
| /sdk/gripper/left_cmd | std_msgs/Float64 | 原开合比例 |
| /sdk/gripper/right_cmd | std_msgs/Float64 | 原开合比例 |
| /sdk/hand/left_cmd | std_msgs/UInt8MultiArray | 原pos/力矩/速度/加速度拼接布局 |
| /sdk/hand/right_cmd | std_msgs/UInt8MultiArray | 同原右手布局 |

源码CmdQoS为KeepLast(1)/best_effort/volatile；三个规划Topic为KeepLast(1)/reliable/volatile。内部采用Action时，旧规划Topic继续接收原消息，经原SDK方法提交，不要求调用方改发送方式。

原Topic回调的非阻塞约定也保留：SDK内部应提供异步转交，不把新增的同步受理等待直接堵在Topic回调。C++ bool方法需要的短时受理等待由对应调用路径内部封装，两者共用同一后端任务入口；结果处理与停止回调不得等待同一个被阻塞的执行器。

### 2.2 服务与Action

九个服务继续提供：set_control_mode、set_tcp_offset、emergency_stop、lookup_transform、transform_pose、lookup_current_transform、transform_current_pose、set_motor_inhibit_policy、get_motor_inhibit_policy，前缀仍为原sdk命名空间；保留原请求/响应类型、默认值与行为。

三个Action继续提供：/sdk/arm/joint_plan_action、/sdk/arm/cartesian_plan_action、/sdk/arm/cartesian_plan_offset_action。Goal受理、执行拒绝、Feedback、Result、取消和被替代的映射按原SDK行为逐项对账，不因内部换Action就任意改变外部状态转换。

对外继续使用mos_sdk_msgs。当前其IDL为7个msg、9个srv、3个action；不改用字段相似的robot_control_interface类型冒充兼容，也不把内部通用关节数组强加到原固定14轴的MOS业务接口。

### 2.3 状态、可视化与TF同样属于外部接口

保留/sdk/status、/sdk/chassis/wheel_twist，以及原ROSViz的desired_robot/joint_states、real_robot/joint_states、手部目标/实测话题、末端目标/状态话题、base_vel_cmd、body_height_cmd和碰撞显示等。TF保留desired_robot/、real_robot/的树与原frame含义。

内部状态转换到原RobotState/ROSViz后发布。关节顺序按原SDK表映射，不能直接照搬硬件快照顺序；坐标变换需要真实计算，不只是替换frame_id。实测、期望、参考完成与真实到位继续分开，旧数据不因兼容发布而重新变新。

内部增加元数据可以使用内部类型，不修改冻结的公共结构布局。按原有有效性字段和失败约定表达失效，不填正常零值伪装健康。

## 3. C++接口与二进制兼容

- 保留include路径mos_sdk/mos_sdk.h及其余已安装公共头，sdk命名空间、MosController方法签名/重载、默认参数、枚举及公共数据类型。
- SE3、RobotState、PlanStatus、PlanReceipt等原类型身份与内存布局保持；统一算法和内部ROS使用独立类型并转换，不能用新类型替换原公开别名。
- 保留libmos_sdk.so名称、实际SONAME/符号、pkg-config模块mos_sdk及对外构建入口。依赖调整须尊重公共头实际需要，不能为“变薄”删除仍被外部头依赖的声明。
- Impl内部持有ROS客户端与缓存；不要求原应用增加ROS线程或初始化。SDK只管理自己拥有的上下文和线程，不替应用关闭共享ROS环境。
- setJointPlan等保持短时受理与异步执行；PlanReceipt.result由Action结果在SDK本地兑现，保留取消、被替代和原结果码。publish/发送成功不等于算法已受理。
- 旧已编译业务程序直接链接/加载新SDK运行是独立验收项。仅重编源码成功或使用pimpl不足以证明ABI兼容；如果旧业务必须改源码/重编才能运行，不能按完整无改动兼容发布。

## 4. Python接口

继续使用原pybind绑定同一MosController实现，不另写一套具有不同语义的Python SDK。

保留import mos_sdk、from mos_sdk import MosController、类/方法/属性/枚举、参数名/默认值、返回形态、numpy/SE3转换和已有异常约定。仅按当前绑定实际导出的接口冻结，不能假定所有C++方法已经有同名Python绑定。

原Python代码不需要增加rclpy.init、spin、ActionClient或控制器地址；内部ROS通信对它透明。Python版本/扩展ABI、安装路径和依赖纳入发布组合，阻塞时长与线程行为纳入回归。

## 5. 其他模块与部署边界

| 对象 | 保留方式 |
|---|---|
| 原遥操作 | TeleopManager/ControlManager继续在原SDK；原按键、clutch、HOME、精细模式和腰rate=0语义保留，经同一公共API接后端 |
| remote_hal | 保留原VR连接/API与实际配套数据类型；新鲜度/元数据改造不能擅改已有对外布局，先冻结原业务真正使用的版本 |
| 监控、RViz、记录程序 | 保留原Topic、TF、状态字段及来源；订阅端无需改成新内部命名空间 |
| motor_inhibit诊断 | 保留原服务、策略持久化与对上语义，实际运动权限和停止在控制侧落实，避免SDK状态与执行端分叉 |
| 感知、视频、数采、SLAM等 | 原仓与原入口保留；SDK示例中的mos_sensor、remote_hal和collection调用不因控制架构改变而重写 |
| 原维护算法库 | 原API及维护边界优先保留；统一ControlAlgorithm适配在内部实现。用户允许重设计的旧算法插件契约属于控制实现迁移，不转嫁给业务 |

保留原SDK可执行入口、Python导入位置、配置路径/MOS_TYPE等原调用约定。robot_control后台启动、命名空间映射和部署由安装/launch/服务层提供；原业务不新增一串启动后端或填写内部地址的步骤。

诊断策略的有效版本和执行结果必须在控制侧确认，原持久化路径与格式保持兼容；不能仅在SDK本地保存策略就向业务返回“已生效”。

connect/disconnect继续完成原业务可见的连接/初始化与退出语义，内部转换为后端会话及相应停止；不能再启动第二个硬件拥有者。enableRosPublisher(false)仅控制原外部发布开关，不关闭保持SDK工作所需的内部状态订阅与通信。

阶段profile可以关闭未测试部位，但所有原接口仍存在，按既有拒绝/不可用语义响应，不能假成功。部分profile的测试成绩不是全功能兼容发布；原业务依赖的功能必须在对应启用配置下全部验证。

## 6. 架构冻结前后应交付的证据

架构阶段先冻结清单：公共头/导出符号、Python绑定、所有ROS实体/IDL/QoS、Topic与TF、配置与安装入口、旧业务及依赖组合；逐项标来源和内部映射，未知项保留待核实。

实施后用同一套原客户端和原业务输入验证：

1. 原C++源码不修改；另跑原已编译程序，核验动态链接/ABI和行为。
2. 原Python脚本不修改，核验导入、类型、默认值、返回和异常。
3. 原ROS发布者、服务/Action客户端和监控订阅者不修改，核验类型/QoS、载荷/坐标、状态转换与取消。
4. 原遥操、监控、视频/数采等适用业务原样执行；不要求其添加ROS初始化或新后端调用。
5. 对断流、拒绝、停止、恢复及通信应答丢失做内部处置与兼容映射，不把新增传输协议任务交给业务代码。

任一原业务必须改调用、改消息包、改布局或添加新内部通信代码才能通过，该版本即未满足本约束。当前未执行上述测试，不能声称兼容已经完成。

## 7. 本轮核对的源码入口

- [MosController公共面](/home/work/project/git_project/mos/mos_sdk/include/mos_sdk/mos_sdk.h)与[公共类型](/home/work/project/git_project/mos/mos_sdk/include/mos_sdk/types.h)。
- [原ROS wrapper](/home/work/project/git_project/mos/mos_sdk/src/ros_interface/ros_interface.cpp)和[原消息生成清单](/home/work/project/git_project/mos/mos_sdk/mos_sdk_msgs/CMakeLists.txt)。
- [原pybind绑定](/home/work/project/git_project/mos/mos_sdk/bindings/pybind_mos_sdk.cpp)及[原遥操作Python示例](/home/work/project/git_project/mos/mos_sdk/example/python/mos2/example_teleop.py)。
- [ROSViz发布与TF](/home/work/project/git_project/mos/mos_sdk/src/ros_viz.cpp)、[构建/安装规则](/home/work/project/git_project/mos/mos_sdk/CMakeLists.txt)和[pkg-config入口](/home/work/project/git_project/mos/mos_sdk/mos_sdk.pc)。

## 单一管理落位补充（2026-11-05）

原固定14维命令、27位LUT/枚举/IDL布局保持；JointState及按名字的动态反馈只包含本次已选逻辑关节，不补不存在的实测。完整启用配置仍须验证原整机业务，部分配置不能宣称全部业务兼容。disconnect/析构的原停控含义通过后端停止与CM/RM策略承接；仅关闭观察器不暗中取消运动。原future、Action和到达观测分别投影同一任务，不重复执行。内部通信字段与端点以[ROS v2](robot_control_ros_api_v1.md)为准。
