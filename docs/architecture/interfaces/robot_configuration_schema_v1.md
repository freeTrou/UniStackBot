# 配置 schema v2：一份部署选择、按关节装配

更新：2026-11-06。用户入口沿用deploy/2；v2表示本规范修订，不新建另一解析路线。当前代码已有部分parts装配，尚需按RC-03闭合；样例是目标资产，解析成功不等于硬件可运行。责任见[配置所有权](configuration_ownership_and_composition.md)。

## 1. 部署入口

完整机型模板提供引用和连接值，使用者只改robot、parts/motion及必要连接。mode必须明确mock或production；--fake-board只允许mock，不能把production配置静默改为模拟。

```yaml
schema: deploy/2
mode: mock
robot: mos_p20
parts:
  arms: {motion: true}
  torso: {motion: true}
assets:
  parts_catalog: mos_p20_parts.yaml
  topology: mos_p20_topology.yaml
  hardware: "<选定的MOS硬件资产>"
  arm_algorithm: "<原臂主yaml>"
  torso_algorithm: mos_p20_torso_algorithm.yaml
  model: "<选定的实际模型或xacro>"
xacro_args:
  backend: udp_board
  board_ip: 127.0.0.1
  board_port: 13086
  bind_port: 13090
```

尖括号路径须由机型维护者替换成实际资产，例子不是可直接上机命令。已有board_layout可作为冻结的硬件装配生成件，不再手写一套PCL/方向/enable；来自原HAL的字段需记录SHA/引用关系。

## 2. 资产族

| 资产 | 内容 |
|---|---|
| topology | 已知总线/设备/关节/组，命名、类型、传动、物理库存引用 |
| parts_catalog | 部位→topology组＋算法/硬件模式绑定；不重抄关节表 |
| 原algorithm配置 | 限位/规划/WBC/碰撞等私有值，保持原仓解析与安装 |
| hardware | 槽位、协议、安全机、校准、方向、硬件模式/PCL与证据 |
| deploy | 组合选择、引用、允许的连接/部署覆盖 |
| effective输出 | 装配器生成的profile/URDF接口/控制器/后端配置与摘要，只读消费 |

用户不分别维护profile、URDF motion布尔、cmd_lift/head/gripper与控制器名单。通道掩码由选定硬件模式与算法能力生成，未选部位不创建逻辑接口。

## 3. 关节与后端的通用词汇

每个逻辑关节必须有name、type、设备绑定、支持的state/command接口及单位。revolute以rad/rad/s/Nm；prismatic以m/m/s/N或明确effort不支持，不能把驱动电机Nm伪装为线性力。

每个物理设备声明总线、地址、协议profile与设备状态机；传感器只读且不认领命令。总线可聚合多类设备；整板槽位与CANFD节点地址由各后端检查，通用层不要求“每条总线只有一种关节”。

部位目录引用组，用户选motion仅决定普通命令权。ROS接口是(joint,interface)集合；一个关节可有position/effort组合但只有一个控制器拥有这组输出。MOS双臂原子组不可被单臂选择静默裁剪。

## 4. 物理库存与逻辑选择

- installed_inventory描述实际存在的设备/整板槽，reserved才映射kUnused。
- parts未选：没有逻辑反馈/普通命令，但仍保留物理报文布局和所需设备安全策略。
- parts已选motion=false：读真实状态且不导出普通命令；全部已选均为false时只启动硬件观测/广播器，运动集合可为空，不能沿用旧profile的空允许集拒启。保持/失能策略由设备证据配置，不统一零位置或断能。
- 已安装设备缺映射、地址重复、总线未知、非法方向/模式/PCL位宽等拒启；明确未安装与漏配不混。
- 必需观测没选中，不暗中补资源。模型确认为固定部位可以用固定几何；否则拒启并说明依赖。

## 5. 引用和数据变换

私有文件优先直接引用原解析器。跨YAML取单字段时沿用唯一语法file:<asset_id>#<key.path>[index]；引用缺文件/键/类型错误拒配，不引入第二表达式语言。相对路径按配置所属目录解析，ROS包路径解析到实际安装位。

原HAL真实键为socket.bus1..bus4的joint_name、direction、enable及PCL.k_p/k_d/k_i/limit_tor/limit_vel等。PCL归硬件资产，不归WBC；现场参数覆盖须显式、有来源，不能默用全0。

codec处理raw↔device；传动处理device↔joint。迁移按每族TX/RX复合表达式逐项对拍，明确方向、齿比、丝杆lead_m、偏置所在域。升降TX/RX非互逆，0.5m偏置与固有符号不能按统一公式猜；不为满足分层口号改变已确认字节。

若当前codec已经包含joint方向/标定，RC-03搬移时一次移走对应变换并在传动只应用一次；不能保留两处再靠相反注释抵消。后端专有校验归协议/后端，不写MOS if分支到RobotSystem。

## 6. 装配校验与输出

顺序：解析引用→验证模型/关节/单位→展开部位/观测依赖→校验算法能力和命令通道→后端库存/协议/传动校验→冻结配置→生成同一资源表供URDF/宿主/硬件使用。必须在启动设备前拒绝漏配。

有效摘要覆盖规范化的解析值、模型/碰撞/算法/传动/校准/模式/teleop/部署以及所有引用资产和schema/后端版本。记录实际绝对路径，但不能仅哈希路径而漏内容。动态LUT生效revision另列。

证据字段使用source_verified、field_verified、deployment_choice、sim_only、pending_f0；production拒绝所选运动链必须的sim_only/pending项，mock可用明确模拟值。反馈窗口、worker/CM/总线频率及停止预算按来源分别配置，不能用500ms命令超时冒充反馈窗口实证。

MOS首版例子是15逻辑关节、臂position+effort和腰position；物理整板库存按真实配置。第二例为3关节torso或stationlite装配fixture，必须标sim_only；不宣称真实CANFD/新机型已通过。实际库存缺失如旧右后驱动轮缺项保留记录，不能因新15轴选择把问题改为不存在。
